#!/usr/bin/env python3
"""Serve an OpenPI JAX Pi0/Pi0.5 checkpoint with true RTC guidance.

This is an additive adapter around an unmodified OpenPI checkout. It implements
the model-side VJP correction from LeRobot/Physical Intelligence RTC and extends
the websocket payload with the model-space action chunk required by the next
RTC inference.
"""

from __future__ import annotations

import argparse
import logging
import pathlib
import time
import types
from typing import Any

import einops
import jax
import jax.numpy as jnp
import numpy as np

from openpi.models import model as _model
from openpi.models.pi0 import make_attn_mask
from openpi.policies import policy as _policy
from openpi.policies import policy_config as _policy_config
from openpi.serving import websocket_policy_server
from openpi.shared import nnx_utils
from openpi.training import config as _config

from rtc_runtime import (
    RTCConfig,
    RTC_ORIGINAL_ACTIONS_KEY,
    RTC_PROTOCOL_VERSION,
    RTC_REQUEST_KEY,
    RTC_RESPONSE_INFO_KEY,
    RTC_SCHEDULES,
    prefix_weights,
)


LOGGER = logging.getLogger("openpi_rtc")
FLOW_MATCHING_STEPS = 10


def _guidance_weight(time_value: jax.Array, max_guidance_weight: jax.Array) -> jax.Array:
    """RTC guidance coefficient for OpenPI's noise=1 -> action=0 convention."""

    tau = 1.0 - time_value
    time_squared = jnp.square(time_value)
    inv_r2 = (time_squared + jnp.square(tau)) / time_squared
    coefficient = jnp.nan_to_num(
        time_value / tau,
        nan=max_guidance_weight,
        posinf=max_guidance_weight,
        neginf=0.0,
    )
    guidance = jnp.nan_to_num(
        coefficient * inv_r2,
        nan=max_guidance_weight,
        posinf=max_guidance_weight,
        neginf=0.0,
    )
    return jnp.minimum(guidance, max_guidance_weight)


def _guided_velocity(
    denoiser,
    x_t: jax.Array,
    previous_actions: jax.Array,
    weights: jax.Array,
    time_value: jax.Array,
    max_guidance_weight: jax.Array,
) -> jax.Array:
    """Apply RTC endpoint guidance to one OpenPI flow-matching step."""

    def endpoint_and_velocity(latent: jax.Array) -> tuple[jax.Array, jax.Array]:
        velocity = denoiser(latent)
        predicted_actions = latent - time_value * velocity
        return predicted_actions, velocity

    predicted_actions, pullback, velocity = jax.vjp(endpoint_and_velocity, x_t, has_aux=True)
    error = (previous_actions - predicted_actions) * weights[None, :, None]
    correction = pullback(jax.lax.stop_gradient(error))[0]
    guidance = _guidance_weight(time_value, max_guidance_weight)
    return velocity - guidance * correction


def _sample_actions_rtc(
    model,
    rng: jax.Array,
    observation: _model.Observation,
    previous_actions: jax.Array,
    weights: jax.Array,
    max_guidance_weight: jax.Array,
) -> jax.Array:
    """OpenPI Pi0 sampler with RTC correction at every denoising step."""

    observation = _model.preprocess_observation(None, observation, train=False)
    batch_size = observation.state.shape[0]
    noise = jax.random.normal(rng, (batch_size, model.action_horizon, model.action_dim))

    prefix_tokens, prefix_mask, prefix_ar_mask = model.embed_prefix(observation)
    prefix_attn_mask = make_attn_mask(prefix_mask, prefix_ar_mask)
    prefix_positions = jnp.cumsum(prefix_mask, axis=1) - 1
    _, kv_cache = model.PaliGemma.llm(
        [prefix_tokens, None], mask=prefix_attn_mask, positions=prefix_positions
    )

    def denoise_velocity(x_t: jax.Array, time_value: jax.Array) -> jax.Array:
        suffix_tokens, suffix_mask, suffix_ar_mask, adarms_cond = model.embed_suffix(
            observation, x_t, jnp.broadcast_to(time_value, batch_size)
        )
        suffix_attn_mask = make_attn_mask(suffix_mask, suffix_ar_mask)
        prefix_to_suffix_mask = einops.repeat(
            prefix_mask, "b p -> b s p", s=suffix_tokens.shape[1]
        )
        full_attn_mask = jnp.concatenate([prefix_to_suffix_mask, suffix_attn_mask], axis=-1)
        suffix_positions = (
            jnp.sum(prefix_mask, axis=-1)[:, None]
            + jnp.cumsum(suffix_mask, axis=-1)
            - 1
        )
        (prefix_output, suffix_output), _ = model.PaliGemma.llm(
            [None, suffix_tokens],
            mask=full_attn_mask,
            positions=suffix_positions,
            kv_cache=kv_cache,
            adarms_cond=[None, adarms_cond],
        )
        if prefix_output is not None:
            raise AssertionError("cached RTC denoising unexpectedly returned prefix output")
        return model.action_out_proj(suffix_output[:, -model.action_horizon :])

    dt = -1.0 / FLOW_MATCHING_STEPS

    def step(_index: int, carry: tuple[jax.Array, jax.Array]) -> tuple[jax.Array, jax.Array]:
        x_t, time_value = carry
        velocity = _guided_velocity(
            lambda latent: denoise_velocity(latent, time_value),
            x_t,
            previous_actions,
            weights,
            time_value,
            max_guidance_weight,
        )
        return x_t + dt * velocity, time_value + dt

    actions, _ = jax.lax.fori_loop(
        0,
        FLOW_MATCHING_STEPS,
        step,
        (noise, jnp.asarray(1.0, dtype=noise.dtype)),
    )
    return actions


class OpenPiRTCPolicy:
    """RTC-aware policy wrapper that leaves the loaded OpenPI policy untouched."""

    def __init__(self, policy: _policy.Policy, rtc_config: RTCConfig) -> None:
        if getattr(policy, "_is_pytorch_model", False):
            raise TypeError("this adapter supports OpenPI JAX checkpoints only")
        model = policy._model
        required = ("embed_prefix", "embed_suffix", "PaliGemma", "action_out_proj")
        missing = [name for name in required if not hasattr(model, name)]
        if missing:
            raise TypeError(
                "RTC requires the OpenPI JAX Pi0/Pi0.5 flow-matching model; "
                f"missing attributes: {missing}"
            )
        sample_kwargs = dict(getattr(policy, "_sample_kwargs", {}))
        num_steps = int(sample_kwargs.pop("num_steps", FLOW_MATCHING_STEPS))
        if sample_kwargs or num_steps != FLOW_MATCHING_STEPS:
            raise ValueError(
                "RTC adapter currently requires exactly 10 flow-matching steps "
                f"and no additional sample kwargs, got num_steps={num_steps}, extra={sample_kwargs}"
            )

        self._policy = policy
        self._model = model
        self._rtc_config = rtc_config
        rtc_method = types.MethodType(_sample_actions_rtc, model)
        self._sample_actions_rtc = nnx_utils.module_jit(rtc_method)
        self._rng = getattr(policy, "_rng", jax.random.key(0))

    @property
    def metadata(self) -> dict[str, Any]:
        metadata = dict(self._policy.metadata)
        metadata[RTC_REQUEST_KEY] = {
            "protocol_version": RTC_PROTOCOL_VERSION,
            "action_horizon": int(self._model.action_horizon),
            "model_action_dim": int(self._model.action_dim),
            "flow_matching_steps": FLOW_MATCHING_STEPS,
            "execution_horizon": self._rtc_config.execution_horizon,
            "max_guidance_weight": self._rtc_config.max_guidance_weight,
            "prefix_attention_schedule": self._rtc_config.prefix_attention_schedule,
        }
        return metadata

    def _parse_request(self, observation: dict) -> tuple[dict, int, np.ndarray | None]:
        request = dict(observation)
        rtc_request = request.pop(RTC_REQUEST_KEY, None)
        if not isinstance(rtc_request, dict):
            raise ValueError(
                f"request is missing {RTC_REQUEST_KEY!r}; use execute_openpi_rokae_final.py"
            )
        if int(rtc_request.get("protocol_version", -1)) != RTC_PROTOCOL_VERSION:
            raise ValueError("RTC protocol version mismatch")
        inference_delay = int(rtc_request.get("inference_delay", 0))
        if inference_delay < 0:
            raise ValueError("inference_delay must be >= 0")
        previous = rtc_request.get("prev_chunk_left_over")
        if previous is None:
            return request, inference_delay, None
        previous = np.asarray(previous, dtype=np.float32)
        if previous.ndim != 2 or previous.shape[1] != self._model.action_dim:
            raise ValueError(
                "prev_chunk_left_over must have shape [T,model_action_dim], got "
                f"{previous.shape}, model_action_dim={self._model.action_dim}"
            )
        if not np.all(np.isfinite(previous)):
            raise ValueError("prev_chunk_left_over contains non-finite values")
        return request, inference_delay, previous

    def infer(self, observation: dict) -> dict:
        request, inference_delay, previous = self._parse_request(observation)
        inputs = jax.tree.map(lambda value: value, request)
        inputs = self._policy._input_transform(inputs)
        inputs = jax.tree.map(lambda value: jnp.asarray(value)[None, ...], inputs)
        model_observation = _model.Observation.from_dict(inputs)

        self._rng, sample_rng = jax.random.split(self._rng)
        infer_started = time.monotonic()
        if previous is None:
            raw_actions = self._policy._sample_actions(sample_rng, model_observation)
            rtc_applied = False
            effective_horizon = 0
        else:
            effective_horizon = min(self._rtc_config.execution_horizon, len(previous))
            padded = np.zeros(
                (self._model.action_horizon, self._model.action_dim), dtype=np.float32
            )
            copy_steps = min(len(previous), self._model.action_horizon)
            padded[:copy_steps] = previous[:copy_steps]
            weights = prefix_weights(
                inference_delay,
                effective_horizon,
                self._model.action_horizon,
                self._rtc_config.prefix_attention_schedule,
            )
            raw_actions = self._sample_actions_rtc(
                sample_rng,
                model_observation,
                jnp.asarray(padded)[None, ...],
                jnp.asarray(weights),
                jnp.asarray(self._rtc_config.max_guidance_weight, dtype=jnp.float32),
            )
            rtc_applied = True
        model_infer_ms = (time.monotonic() - infer_started) * 1000.0

        raw_actions_np = np.asarray(raw_actions[0], dtype=np.float32)
        outputs = {
            "state": np.asarray(inputs["state"][0]),
            "actions": raw_actions_np.copy(),
        }
        processed = self._policy._output_transform(outputs)
        processed[RTC_ORIGINAL_ACTIONS_KEY] = raw_actions_np
        processed[RTC_RESPONSE_INFO_KEY] = {
            "protocol_version": RTC_PROTOCOL_VERSION,
            "rtc_applied": rtc_applied,
            "inference_delay": inference_delay,
            "execution_horizon": effective_horizon,
            "model_infer_ms": model_infer_ms,
        }
        processed["policy_timing"] = {"infer_ms": model_infer_ms}
        return processed


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="OpenPI JAX Pi0/Pi0.5 RTC websocket server")
    parser.add_argument("--config", required=True, help="OpenPI training config name")
    parser.add_argument("--checkpoint-dir", required=True, type=pathlib.Path)
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=8000)
    parser.add_argument("--default-prompt")
    parser.add_argument("--execution-horizon", type=int, default=10)
    parser.add_argument("--max-guidance-weight", type=float, default=10.0)
    parser.add_argument(
        "--prefix-attention-schedule",
        choices=RTC_SCHEDULES,
        default="exp",
    )
    args = parser.parse_args()
    if not 1 <= args.port <= 65535:
        parser.error("--port must be in [1, 65535]")
    if not args.checkpoint_dir.exists():
        parser.error(f"checkpoint directory does not exist: {args.checkpoint_dir}")
    return args


def main() -> None:
    args = parse_args()
    rtc_config = RTCConfig(
        execution_horizon=args.execution_horizon,
        max_guidance_weight=args.max_guidance_weight,
        prefix_attention_schedule=args.prefix_attention_schedule,
    )
    LOGGER.info("loading OpenPI config=%s checkpoint=%s", args.config, args.checkpoint_dir)
    policy = _policy_config.create_trained_policy(
        _config.get_config(args.config),
        args.checkpoint_dir,
        default_prompt=args.default_prompt,
        sample_kwargs={"num_steps": FLOW_MATCHING_STEPS},
    )
    rtc_policy = OpenPiRTCPolicy(policy, rtc_config)
    LOGGER.info("RTC metadata: %s", rtc_policy.metadata[RTC_REQUEST_KEY])
    websocket_policy_server.WebsocketPolicyServer(
        policy=rtc_policy,
        host=args.host,
        port=args.port,
        metadata=rtc_policy.metadata,
    ).serve_forever()


if __name__ == "__main__":
    logging.basicConfig(level=logging.INFO, force=True)
    main()
