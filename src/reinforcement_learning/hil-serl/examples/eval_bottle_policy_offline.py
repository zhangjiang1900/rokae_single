#!/usr/bin/env python3
"""Hardware-free Bottle Policy evaluation on checksummed replay episodes.

The metric engine in this module depends only on NumPy.  Framework-specific
checkpoint adapters are imported lazily by the command-line entry point so the
same core can be used by learner publication gates and focused unit tests.
"""

from __future__ import annotations

import hashlib
import json
import math
import re
from collections.abc import Mapping, Sequence
from pathlib import Path

import numpy as np

from experiments.bottle_insertion.action_contract import (
    ACTION_CONTRACT_VERSION,
    CARTESIAN_ACTION_FRAME,
    CARTESIAN_ACTION_NORMALIZATION,
    EE_ROTATION_MAX_NORM_RAD,
    EE_TRANSLATION_MAX_NORM_M,
)

EVALUATOR_REVISION = "bottle-offline-policy-evaluator-v1"
POLICY_CAMERA_KEYS = ("left", "right")
DEFAULT_GATE_SEED = 0
DEFAULT_GATE_SAMPLE_COUNT = 8
DEFAULT_GATE_BATCH_SIZE = 64
DEFAULT_SAC_GATE_THRESHOLDS = {
    "deterministic.continuous_abs_max": {"max": 0.8},
    "deterministic.saturation_rate_ge_0_8": {"max": 0.0},
    "deterministic.saturation_rate_ge_0_9": {"max": 0.0},
    "deterministic.translation_norm_mm.p95": {"max": 12.0},
    "deterministic.translation_norm_mm.max": {"max": 30.0},
    "deterministic.rotation_norm_deg.p95": {"max": 1.0},
    "deterministic.rotation_norm_deg.max": {"max": 2.0},
    "deterministic.adjacent_translation_jump_mm.p95": {"max": 12.0},
    "deterministic.adjacent_translation_jump_mm.max": {"max": 30.0},
    "deterministic.adjacent_rotation_jump_deg.p95": {"max": 1.0},
    "deterministic.adjacent_rotation_jump_deg.max": {"max": 2.0},
    "deterministic.translation_direction_cosine.mean": {"min": 0.25},
    "deterministic.gripper_sign_accuracy": {"min": 0.9},
    "deterministic.continuous_error_norm.p95": {"max": 0.4},
    "sampled.continuous_std.p95": {"max": 0.3},
    "sampled.saturation_rate_ge_0_9": {"max": 0.01},
    "sampled.translation_norm_mm.p95": {"max": 20.0},
    "sampled.rotation_norm_deg.p95": {"max": 1.5},
}
_CONTINUOUS_DIM = 6
_ACTION_DIM = 7
_PERCENTILES = (10.0, 50.0, 95.0, 99.0)


class EpisodeEvaluation:
    """One teacher-forced episode and any Policy/critic predictions for it."""

    __slots__ = (
        "episode",
        "observations",
        "expert_actions",
        "deterministic_actions",
        "sampled_actions",
        "expert_q",
        "policy_q",
    )

    def __init__(
        self,
        *,
        episode,
        expert_actions,
        observations=None,
        deterministic_actions=None,
        sampled_actions=None,
        expert_q=None,
        policy_q=None,
    ):
        self.episode = str(episode)
        self.observations = observations
        self.expert_actions = np.asarray(expert_actions)
        self.deterministic_actions = (
            None if deterministic_actions is None else np.asarray(deterministic_actions)
        )
        self.sampled_actions = (
            None if sampled_actions is None else np.asarray(sampled_actions)
        )
        self.expert_q = None if expert_q is None else np.asarray(expert_q)
        self.policy_q = None if policy_q is None else np.asarray(policy_q)


def _json_value(value):
    if isinstance(value, Mapping):
        return {
            str(key): _json_value(value[key])
            for key in sorted(value, key=lambda item: str(item))
        }
    if isinstance(value, (list, tuple)):
        return [_json_value(item) for item in value]
    if isinstance(value, np.ndarray):
        return _json_value(value.tolist())
    if isinstance(value, np.generic):
        return _json_value(value.item())
    if value is None or isinstance(value, (str, bool, int)):
        return value
    if isinstance(value, float):
        if not math.isfinite(value):
            raise ValueError("evaluation reports cannot contain non-finite values")
        return value
    raise TypeError(f"unsupported report value {type(value).__name__}")


def canonical_report_bytes(report):
    """Return deterministic UTF-8 JSON bytes with finite numeric values."""
    return json.dumps(
        _json_value(report),
        sort_keys=True,
        separators=(",", ":"),
        ensure_ascii=False,
        allow_nan=False,
    ).encode("utf-8")


def _summary(values):
    array = np.asarray(values, dtype=np.float64).reshape(-1)
    if not np.all(np.isfinite(array)):
        raise ValueError("metric input contains a non-finite value")
    if array.size == 0:
        return {
            "count": 0,
            "min": 0.0,
            "p10": 0.0,
            "p50": 0.0,
            "p95": 0.0,
            "p99": 0.0,
            "max": 0.0,
            "mean": 0.0,
        }
    percentiles = np.percentile(array, _PERCENTILES)
    return {
        "count": int(array.size),
        "min": float(np.min(array)),
        "p10": float(percentiles[0]),
        "p50": float(percentiles[1]),
        "p95": float(percentiles[2]),
        "p99": float(percentiles[3]),
        "max": float(np.max(array)),
        "mean": float(np.mean(array)),
    }


def _require_actions(actions, *, name, transitions):
    value = np.asarray(actions, dtype=np.float64)
    if value.shape != (transitions, _ACTION_DIM):
        raise ValueError(
            f"{name} must have shape {(transitions, _ACTION_DIM)}, got {value.shape}"
        )
    if not np.all(np.isfinite(value)):
        raise ValueError(f"{name} contains a non-finite value")
    if np.any(np.abs(value[:, :_CONTINUOUS_DIM]) > 1.0):
        raise ValueError(f"{name} is outside the normalized continuous cube")
    return value


def _decode_continuous(actions):
    if CARTESIAN_ACTION_NORMALIZATION != "cube_to_ball_v1":
        raise ValueError("the Bottle evaluator requires cube-to-ball actions")

    def decode_ball(values, maximum):
        l2 = np.linalg.norm(values, axis=-1)
        linf = np.max(np.abs(values), axis=-1)
        direction = np.zeros_like(values)
        np.divide(values, l2[:, None], out=direction, where=l2[:, None] != 0.0)
        return direction * (float(maximum) * linf)[:, None]

    translation_m = decode_ball(actions[:, :3], EE_TRANSLATION_MAX_NORM_M)
    rotation_rad = decode_ball(actions[:, 3:6], EE_ROTATION_MAX_NORM_RAD)
    return translation_m, rotation_rad


def _critic_values(values, *, name, transitions):
    array = np.asarray(values, dtype=np.float64)
    if array.ndim != 2:
        raise ValueError(f"{name} must have shape (ensemble, transitions)")
    if array.shape[1] != transitions and array.shape[0] == transitions:
        array = array.T
    if array.shape[1] != transitions:
        raise ValueError(
            f"{name} transition dimension must be {transitions}, got {array.shape}"
        )
    if not np.all(np.isfinite(array)):
        raise ValueError(f"{name} contains a non-finite value")
    return array


def compute_policy_metrics(episodes):
    """Aggregate expert/Policy metrics while preserving episode boundaries."""
    episodes = tuple(episodes)
    if not episodes:
        raise ValueError("at least one episode is required")

    expert_all = []
    policy_all = []
    translation_all = []
    rotation_all = []
    translation_jumps = []
    rotation_jumps = []
    direction_cosines = []
    sampled_stds = []
    sampled_action_values = []
    sample_count = None
    expert_q_all = []
    policy_q_all = []
    expert_q_means = []
    policy_q_means = []
    expert_disagreement = []
    policy_disagreement = []

    for episode in episodes:
        expert = np.asarray(episode.expert_actions)
        if expert.ndim != 2:
            raise ValueError("expert_actions must be a rank-2 action array")
        transitions = int(expert.shape[0])
        expert = _require_actions(
            expert, name=f"{episode.episode} expert_actions", transitions=transitions
        )
        if episode.deterministic_actions is None:
            raise ValueError(f"{episode.episode} has no deterministic Policy actions")
        policy = _require_actions(
            episode.deterministic_actions,
            name=f"{episode.episode} deterministic_actions",
            transitions=transitions,
        )
        expert_translation, _ = _decode_continuous(expert)
        policy_translation, policy_rotation = _decode_continuous(policy)

        expert_all.append(expert)
        policy_all.append(policy)
        translation_all.append(np.linalg.norm(policy_translation, axis=-1) * 1000.0)
        rotation_all.append(
            np.linalg.norm(policy_rotation, axis=-1) * (180.0 / math.pi)
        )
        if transitions > 1:
            translation_jumps.append(
                np.linalg.norm(np.diff(policy_translation, axis=0), axis=-1) * 1000.0
            )
            rotation_jumps.append(
                np.linalg.norm(np.diff(policy_rotation, axis=0), axis=-1)
                * (180.0 / math.pi)
            )

        expert_norm = np.linalg.norm(expert_translation, axis=-1)
        policy_norm = np.linalg.norm(policy_translation, axis=-1)
        nonzero = (expert_norm > 1e-12) & (policy_norm > 1e-12)
        if np.any(nonzero):
            direction_cosines.append(
                np.sum(
                    expert_translation[nonzero] * policy_translation[nonzero],
                    axis=-1,
                )
                / (expert_norm[nonzero] * policy_norm[nonzero])
            )

        if episode.sampled_actions is not None:
            sampled = np.asarray(episode.sampled_actions, dtype=np.float64)
            if (
                sampled.ndim != 3
                or sampled.shape[1:] != (transitions, _ACTION_DIM)
                or sampled.shape[0] <= 0
            ):
                raise ValueError(
                    f"{episode.episode} sampled_actions must have shape "
                    f"(samples, {transitions}, {_ACTION_DIM})"
                )
            if not np.all(np.isfinite(sampled)):
                raise ValueError("sampled_actions contains a non-finite value")
            if np.any(np.abs(sampled[..., :_CONTINUOUS_DIM]) > 1.0):
                raise ValueError("sampled_actions lies outside the continuous cube")
            if sample_count is None:
                sample_count = int(sampled.shape[0])
            elif sample_count != sampled.shape[0]:
                raise ValueError("sample count must be identical for every episode")
            sampled_stds.append(np.std(sampled[..., :_CONTINUOUS_DIM], axis=0))
            sampled_action_values.append(sampled.reshape(-1, _ACTION_DIM))

        have_expert_q = episode.expert_q is not None
        have_policy_q = episode.policy_q is not None
        if have_expert_q != have_policy_q:
            raise ValueError("expert_q and policy_q must be provided together")
        if have_expert_q:
            expert_q = _critic_values(
                episode.expert_q,
                name=f"{episode.episode} expert_q",
                transitions=transitions,
            )
            policy_q = _critic_values(
                episode.policy_q,
                name=f"{episode.episode} policy_q",
                transitions=transitions,
            )
            if expert_q.shape != policy_q.shape:
                raise ValueError("expert_q and policy_q ensemble shapes must match")
            expert_q_all.append(expert_q.reshape(-1))
            policy_q_all.append(policy_q.reshape(-1))
            expert_q_means.append(np.mean(expert_q, axis=0))
            policy_q_means.append(np.mean(policy_q, axis=0))
            expert_disagreement.append(np.std(expert_q, axis=0))
            policy_disagreement.append(np.std(policy_q, axis=0))

    expert = np.concatenate(expert_all, axis=0)
    policy = np.concatenate(policy_all, axis=0)
    continuous_error = policy[:, :_CONTINUOUS_DIM] - expert[:, :_CONTINUOUS_DIM]
    abs_error = np.abs(continuous_error)
    error_norm = np.linalg.norm(continuous_error, axis=-1)
    continuous_abs = np.abs(policy[:, :_CONTINUOUS_DIM])
    translation_jump_values = (
        np.concatenate(translation_jumps) if translation_jumps else np.empty(0)
    )
    rotation_jump_values = (
        np.concatenate(rotation_jumps) if rotation_jumps else np.empty(0)
    )
    cosine_values = (
        np.concatenate(direction_cosines) if direction_cosines else np.empty(0)
    )

    deterministic = {
        "continuous_abs_max": float(np.max(continuous_abs)),
        "continuous_mae": float(np.mean(abs_error)),
        "continuous_rmse": float(np.sqrt(np.mean(np.square(continuous_error)))),
        "continuous_error_norm": _summary(error_norm),
        "translation_norm_mm": _summary(np.concatenate(translation_all)),
        "rotation_norm_deg": _summary(np.concatenate(rotation_all)),
        "adjacent_translation_jump_mm": _summary(translation_jump_values),
        "adjacent_rotation_jump_deg": _summary(rotation_jump_values),
        "translation_direction_cosine": _summary(cosine_values),
        "gripper_sign_accuracy": float(
            np.mean(np.sign(policy[:, 6]) == np.sign(expert[:, 6]))
        ),
        "saturation_rate_ge_0_8": float(
            np.mean(np.any(continuous_abs >= 0.8, axis=-1))
        ),
        "saturation_rate_ge_0_9": float(
            np.mean(np.any(continuous_abs >= 0.9, axis=-1))
        ),
    }
    if sampled_action_values:
        sampled_actions = np.concatenate(sampled_action_values, axis=0)
        sampled_translation, sampled_rotation = _decode_continuous(sampled_actions)
        sampled_abs = np.abs(sampled_actions[:, :_CONTINUOUS_DIM])
    else:
        sampled_translation = np.empty((0, 3), dtype=np.float64)
        sampled_rotation = np.empty((0, 3), dtype=np.float64)
        sampled_abs = np.empty((0, _CONTINUOUS_DIM), dtype=np.float64)
    sampled = {
        "sample_count": int(sample_count or 0),
        "continuous_std": _summary(
            np.concatenate(sampled_stds, axis=0) if sampled_stds else np.empty(0)
        ),
        "continuous_abs_max": (float(np.max(sampled_abs)) if sampled_abs.size else 0.0),
        "saturation_rate_ge_0_8": (
            float(np.mean(np.any(sampled_abs >= 0.8, axis=-1)))
            if sampled_abs.size
            else 0.0
        ),
        "saturation_rate_ge_0_9": (
            float(np.mean(np.any(sampled_abs >= 0.9, axis=-1)))
            if sampled_abs.size
            else 0.0
        ),
        "translation_norm_mm": _summary(
            np.linalg.norm(sampled_translation, axis=-1) * 1000.0
        ),
        "rotation_norm_deg": _summary(
            np.linalg.norm(sampled_rotation, axis=-1) * (180.0 / math.pi)
        ),
    }

    critic = {
        "available": bool(expert_q_all),
        "expert_q_mean": 0.0,
        "policy_q_mean": 0.0,
        "policy_q_exceeds_expert_rate": 0.0,
        "expert_ensemble_disagreement_mean": 0.0,
        "policy_ensemble_disagreement_mean": 0.0,
    }
    if expert_q_all:
        expert_q_mean_per_transition = np.concatenate(expert_q_means)
        policy_q_mean_per_transition = np.concatenate(policy_q_means)
        critic.update(
            {
                "expert_q_mean": float(np.mean(np.concatenate(expert_q_all))),
                "policy_q_mean": float(np.mean(np.concatenate(policy_q_all))),
                "policy_q_exceeds_expert_rate": float(
                    np.mean(policy_q_mean_per_transition > expert_q_mean_per_transition)
                ),
                "expert_ensemble_disagreement_mean": float(
                    np.mean(np.concatenate(expert_disagreement))
                ),
                "policy_ensemble_disagreement_mean": float(
                    np.mean(np.concatenate(policy_disagreement))
                ),
            }
        )

    return {
        "episodes": len(episodes),
        "transitions": int(policy.shape[0]),
        "deterministic": deterministic,
        "sampled": sampled,
        "critic": critic,
    }


def _metric_at_path(metrics, path):
    value = metrics
    for component in str(path).split("."):
        if not isinstance(value, Mapping) or component not in value:
            raise KeyError(path)
        value = value[component]
    if isinstance(value, bool) or not isinstance(
        value, (int, float, np.integer, np.floating)
    ):
        raise TypeError(f"metric {path!r} is not numeric")
    value = float(value)
    if not math.isfinite(value):
        raise ValueError(f"metric {path!r} is not finite")
    return value


def evaluate_thresholds(metrics, thresholds):
    """Evaluate explicit min/max checks and fail closed on malformed inputs."""
    if not isinstance(thresholds, Mapping) or not thresholds:
        raise ValueError("thresholds must be a non-empty mapping")
    checks = []
    for metric in sorted(thresholds):
        rule = thresholds[metric]
        check = {"metric": str(metric), "passed": False}
        try:
            if not isinstance(rule, Mapping) or not rule:
                raise ValueError("threshold rule must be a non-empty mapping")
            unknown = set(rule) - {"min", "max"}
            if unknown:
                raise ValueError(f"unsupported threshold keys {sorted(unknown)}")
            actual = _metric_at_path(metrics, metric)
            check["actual"] = actual
            passed = True
            if "min" in rule:
                minimum = float(rule["min"])
                if not math.isfinite(minimum):
                    raise ValueError("minimum threshold is not finite")
                check["min"] = minimum
                passed = passed and actual >= minimum
            if "max" in rule:
                maximum = float(rule["max"])
                if not math.isfinite(maximum):
                    raise ValueError("maximum threshold is not finite")
                check["max"] = maximum
                passed = passed and actual <= maximum
            check["passed"] = bool(passed)
        except Exception as exc:  # noqa: BLE001
            check["error"] = str(exc)
        checks.append(check)
    return {
        "passed": bool(checks) and all(item["passed"] for item in checks),
        "checks": checks,
    }


def action_contract_document():
    return {
        "version": ACTION_CONTRACT_VERSION,
        "normalization": CARTESIAN_ACTION_NORMALIZATION,
        "frame": CARTESIAN_ACTION_FRAME,
        "translation_max_norm_m": EE_TRANSLATION_MAX_NORM_M,
        "rotation_max_norm_rad": EE_ROTATION_MAX_NORM_RAD,
    }


def probe_fingerprint(
    *,
    manifest_sha256,
    split_sha256,
    entries,
    thresholds,
    seed,
    sample_count,
    batch_size,
):
    """Bind the complete ordered held-out probe and inference protocol."""
    payload = {
        "evaluator_revision": EVALUATOR_REVISION,
        "action_contract": action_contract_document(),
        "policy_camera_keys": list(POLICY_CAMERA_KEYS),
        "manifest_sha256": str(manifest_sha256),
        "split_sha256": str(split_sha256),
        "episodes": [
            {
                "episode": str(_entry_value(item, "episode")),
                "path": str(_entry_value(item, "path")),
                "sha256": str(_entry_value(item, "sha256")),
                "transitions": int(_entry_value(item, "transitions")),
            }
            for item in entries
        ],
        "thresholds": thresholds,
        "inference": {
            "seed": int(seed),
            "sample_count": int(sample_count),
            "batch_size": int(batch_size),
        },
    }
    return hashlib.sha256(canonical_report_bytes(payload)).hexdigest()


def build_evaluation_report(
    metrics,
    *,
    thresholds,
    probe_fingerprint,
    policy_family,
):
    threshold_result = evaluate_thresholds(metrics, thresholds)
    return {
        "schema_version": 1,
        "evaluator_revision": EVALUATOR_REVISION,
        "policy_family": str(policy_family),
        "probe_fingerprint": str(probe_fingerprint),
        "action_contract": action_contract_document(),
        "policy_camera_keys": list(POLICY_CAMERA_KEYS),
        "passed": threshold_result["passed"],
        "thresholds": thresholds,
        "threshold_result": threshold_result,
        "metrics": metrics,
    }


def _entry_value(entry, key):
    if isinstance(entry, Mapping):
        return entry[key]
    return getattr(entry, key)


def _entry_file(entry):
    if isinstance(entry, Mapping):
        value = entry.get("absolute_path", entry.get("path"))
    else:
        value = getattr(entry, "absolute_path", getattr(entry, "path"))
    return Path(value).expanduser().resolve()


def load_probe_episodes(entries):
    """Verify each episode's bytes, then load only state/left/right/actions."""
    import pickle

    episodes = []
    for entry in entries:
        path = _entry_file(entry)
        expected_sha256 = str(_entry_value(entry, "sha256"))
        expected_transitions = int(_entry_value(entry, "transitions"))
        payload = path.read_bytes()
        actual_sha256 = hashlib.sha256(payload).hexdigest()
        if actual_sha256 != expected_sha256:
            raise ValueError(
                f"probe checksum mismatch for {path}: "
                f"expected {expected_sha256}, got {actual_sha256}"
            )
        transitions = pickle.loads(payload)
        if not isinstance(transitions, Sequence) or isinstance(
            transitions, (str, bytes, bytearray)
        ):
            raise ValueError(f"probe episode {path} must contain a transition sequence")
        if len(transitions) != expected_transitions:
            raise ValueError(
                f"probe transition count mismatch for {path}: "
                f"expected {expected_transitions}, got {len(transitions)}"
            )
        actions = []
        observations = {key: [] for key in ("state", *POLICY_CAMERA_KEYS)}
        for index, transition in enumerate(transitions):
            if not isinstance(transition, Mapping):
                raise ValueError(f"probe transition {path}:{index} is not a mapping")
            observation = transition.get("observations")
            if not isinstance(observation, Mapping):
                raise ValueError(
                    f"probe transition {path}:{index} has no observation mapping"
                )
            for key in observations:
                if key not in observation:
                    raise ValueError(
                        f"probe transition {path}:{index} is missing {key!r}"
                    )
                observations[key].append(np.asarray(observation[key]))
            actions.append(np.asarray(transition.get("actions")))
        stacked_observations = {
            key: np.stack(values, axis=0) for key, values in observations.items()
        }
        episodes.append(
            EpisodeEvaluation(
                episode=_entry_value(entry, "episode"),
                observations=stacked_observations,
                expert_actions=_require_actions(
                    np.stack(actions, axis=0),
                    name=f"{path} actions",
                    transitions=expected_transitions,
                ).astype(np.float32),
            )
        )
    return tuple(episodes)


def _q_batch_as_ensemble_first(values, transitions):
    array = np.asarray(values, dtype=np.float64)
    if array.ndim != 2:
        raise ValueError("SAC critic output must be rank 2")
    if array.shape[1] == transitions:
        return array
    if array.shape[0] == transitions:
        return array.T
    raise ValueError(
        "SAC critic output has no matching transition dimension: "
        f"shape={array.shape}, transitions={transitions}"
    )


def evaluate_sac_candidate(
    agent,
    params,
    episodes,
    *,
    thresholds,
    probe_fingerprint,
    seed=DEFAULT_GATE_SEED,
    sample_count=DEFAULT_GATE_SAMPLE_COUNT,
    batch_size=DEFAULT_GATE_BATCH_SIZE,
):
    """Evaluate one exact hybrid-SAC parameter tree on teacher-forced PKLs."""
    import jax
    import jax.numpy as jnp

    if isinstance(seed, bool) or int(seed) < 0:
        raise ValueError("evaluation seed must be a nonnegative integer")
    if isinstance(sample_count, bool) or int(sample_count) <= 0:
        raise ValueError("sample_count must be a positive integer")
    if isinstance(batch_size, bool) or int(batch_size) <= 0:
        raise ValueError("batch_size must be a positive integer")
    sample_count = int(sample_count)
    batch_size = int(batch_size)
    candidate = agent.replace(state=agent.state.replace(params=params))
    root_key = jax.random.PRNGKey(int(seed))
    evaluated = []
    global_batch = 0

    for episode in episodes:
        if not isinstance(episode.observations, Mapping):
            raise ValueError(f"{episode.episode} has no observation mapping")
        transitions = int(np.asarray(episode.expert_actions).shape[0])
        deterministic_parts = []
        sampled_parts = [[] for _ in range(sample_count)]
        expert_q_parts = []
        policy_q_parts = []
        for start in range(0, transitions, batch_size):
            stop = min(start + batch_size, transitions)
            count = stop - start
            observations = {
                key: jnp.asarray(np.asarray(episode.observations[key])[start:stop])
                for key in ("state", *POLICY_CAMERA_KEYS)
            }
            deterministic_key = jax.random.fold_in(root_key, global_batch)
            deterministic = np.asarray(
                jax.device_get(
                    candidate.sample_actions(
                        observations=observations,
                        seed=deterministic_key,
                        argmax=True,
                    )
                ),
                dtype=np.float64,
            ).reshape(count, _ACTION_DIM)
            deterministic_parts.append(deterministic)

            for sample_index in range(sample_count):
                sample_key = jax.random.fold_in(deterministic_key, sample_index + 1)
                sampled = np.asarray(
                    jax.device_get(
                        candidate.sample_actions(
                            observations=observations,
                            seed=sample_key,
                            argmax=False,
                        )
                    ),
                    dtype=np.float64,
                ).reshape(count, _ACTION_DIM)
                sampled_parts[sample_index].append(sampled)

            expert_actions = jnp.asarray(
                np.asarray(episode.expert_actions)[start:stop, :_CONTINUOUS_DIM]
            )
            policy_actions = jnp.asarray(deterministic[:, :_CONTINUOUS_DIM])
            expert_q_parts.append(
                _q_batch_as_ensemble_first(
                    jax.device_get(
                        candidate.forward_critic(
                            observations,
                            expert_actions,
                            rng=None,
                            train=False,
                        )
                    ),
                    count,
                )
            )
            policy_q_parts.append(
                _q_batch_as_ensemble_first(
                    jax.device_get(
                        candidate.forward_critic(
                            observations,
                            policy_actions,
                            rng=None,
                            train=False,
                        )
                    ),
                    count,
                )
            )
            global_batch += 1

        evaluated.append(
            EpisodeEvaluation(
                episode=episode.episode,
                observations=episode.observations,
                expert_actions=episode.expert_actions,
                deterministic_actions=np.concatenate(deterministic_parts, axis=0),
                sampled_actions=np.stack(
                    [np.concatenate(parts, axis=0) for parts in sampled_parts],
                    axis=0,
                ),
                expert_q=np.concatenate(expert_q_parts, axis=1),
                policy_q=np.concatenate(policy_q_parts, axis=1),
            )
        )

    metrics = compute_policy_metrics(evaluated)
    return build_evaluation_report(
        metrics,
        thresholds=thresholds,
        probe_fingerprint=probe_fingerprint,
        policy_family="sac_hybrid_single",
    )


def probe_sample_spec(episodes):
    """Derive one unbatched observation/action spec directly from a PKL row."""
    episodes = tuple(episodes)
    if not episodes or not isinstance(episodes[0].observations, Mapping):
        raise ValueError("a loaded probe episode is required")
    first = episodes[0]
    observations = {
        key: np.asarray(first.observations[key])[0]
        for key in ("state", *POLICY_CAMERA_KEYS)
    }
    action = np.asarray(first.expert_actions)[0]
    if action.shape != (_ACTION_DIM,):
        raise ValueError("probe sample action must have shape (7,)")
    return observations, action


def evaluate_bc_candidate(
    agent,
    params,
    episodes,
    *,
    thresholds,
    probe_fingerprint,
    seed=DEFAULT_GATE_SEED,
    sample_count=DEFAULT_GATE_SAMPLE_COUNT,
    batch_size=DEFAULT_GATE_BATCH_SIZE,
):
    """Evaluate one exact BC parameter tree on the same teacher-forced PKLs."""
    import jax
    import jax.numpy as jnp

    if isinstance(seed, bool) or int(seed) < 0:
        raise ValueError("evaluation seed must be a nonnegative integer")
    if isinstance(sample_count, bool) or int(sample_count) <= 0:
        raise ValueError("sample_count must be a positive integer")
    if isinstance(batch_size, bool) or int(batch_size) <= 0:
        raise ValueError("batch_size must be a positive integer")
    sample_count = int(sample_count)
    batch_size = int(batch_size)
    candidate = agent.replace(state=agent.state.replace(params=params))
    root_key = jax.random.PRNGKey(int(seed))
    evaluated = []
    global_batch = 0

    for episode in episodes:
        if not isinstance(episode.observations, Mapping):
            raise ValueError(f"{episode.episode} has no observation mapping")
        transitions = int(np.asarray(episode.expert_actions).shape[0])
        deterministic_parts = []
        sampled_parts = [[] for _ in range(sample_count)]
        for start in range(0, transitions, batch_size):
            stop = min(start + batch_size, transitions)
            count = stop - start
            observations = {
                key: jnp.asarray(np.asarray(episode.observations[key])[start:stop])
                for key in ("state", *POLICY_CAMERA_KEYS)
            }
            deterministic_key = jax.random.fold_in(root_key, global_batch)
            deterministic_parts.append(
                np.asarray(
                    jax.device_get(
                        candidate.sample_actions(
                            observations=observations,
                            seed=deterministic_key,
                            argmax=True,
                        )
                    ),
                    dtype=np.float64,
                ).reshape(count, _ACTION_DIM)
            )
            for sample_index in range(sample_count):
                sample_key = jax.random.fold_in(deterministic_key, sample_index + 1)
                sampled_parts[sample_index].append(
                    np.asarray(
                        jax.device_get(
                            candidate.sample_actions(
                                observations=observations,
                                seed=sample_key,
                                argmax=False,
                            )
                        ),
                        dtype=np.float64,
                    ).reshape(count, _ACTION_DIM)
                )
            global_batch += 1
        evaluated.append(
            EpisodeEvaluation(
                episode=episode.episode,
                observations=episode.observations,
                expert_actions=episode.expert_actions,
                deterministic_actions=np.concatenate(deterministic_parts, axis=0),
                sampled_actions=np.stack(
                    [np.concatenate(parts, axis=0) for parts in sampled_parts],
                    axis=0,
                ),
            )
        )

    return build_evaluation_report(
        compute_policy_metrics(evaluated),
        thresholds=thresholds,
        probe_fingerprint=probe_fingerprint,
        policy_family="bc",
    )


def build_checkpoint_agent(policy_family, episodes, *, seed, encoder_type):
    """Construct a checkpoint-compatible network from array-derived specs."""
    from serl_launcher.utils.launcher import (
        make_bc_agent,
        make_sac_pixel_agent_hybrid_single_arm,
    )

    sample_observation, sample_action = probe_sample_spec(episodes)
    common = {
        "seed": int(seed),
        "sample_obs": sample_observation,
        "sample_action": sample_action,
        "image_keys": POLICY_CAMERA_KEYS,
        "encoder_type": str(encoder_type),
    }
    if policy_family == "bc":
        return make_bc_agent(**common)
    if policy_family == "sac":
        return make_sac_pixel_agent_hybrid_single_arm(
            **common,
            discount=0.97,
            policy_init_final=0.05,
        )
    raise ValueError(f"unsupported policy family {policy_family!r}")


def restore_exact_checkpoint(agent, checkpoint_path, *, checkpoint_step=None):
    """Restore one explicitly named checkpoint, never an implicit latest one."""
    from flax.training import checkpoints

    path = Path(checkpoint_path).expanduser().resolve()
    match = re.fullmatch(r"checkpoint_([0-9]+)", path.name)
    if checkpoint_step is None:
        if match is None:
            raise ValueError(
                "checkpoint_path must name checkpoint_<step> when no step is given"
            )
        exact_path = path
    else:
        if isinstance(checkpoint_step, bool) or int(checkpoint_step) < 0:
            raise ValueError("checkpoint_step must be a nonnegative integer")
        step = int(checkpoint_step)
        if match is not None:
            if int(match.group(1)) != step:
                raise ValueError("checkpoint path and explicit step disagree")
            exact_path = path
        else:
            exact_path = path / f"checkpoint_{step}"
    if not exact_path.exists():
        raise FileNotFoundError(f"exact checkpoint is missing: {exact_path}")
    restored_state = checkpoints.restore_checkpoint(str(exact_path), agent.state)
    return agent.replace(state=restored_state), exact_path


def _load_thresholds(path):
    if path is None:
        return json.loads(json.dumps(DEFAULT_SAC_GATE_THRESHOLDS))
    document = json.loads(Path(path).expanduser().read_text(encoding="utf-8"))
    if not isinstance(document, Mapping) or not document:
        raise ValueError("threshold JSON must be a non-empty object")
    return document


def _main():
    import argparse

    from experiments.bottle_insertion.bottle_preflight import (
        ensure_artifact_family,
        validate_demo_split,
        validate_sac_run_contract_binding,
    )

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--demo-split", required=True)
    parser.add_argument("--policy-family", choices=("sac", "bc"), required=True)
    parser.add_argument("--checkpoint-path", required=True)
    parser.add_argument("--checkpoint-step", type=int)
    parser.add_argument("--thresholds-json")
    parser.add_argument("--seed", type=int, default=DEFAULT_GATE_SEED)
    parser.add_argument("--sample-count", type=int, default=DEFAULT_GATE_SAMPLE_COUNT)
    parser.add_argument("--batch-size", type=int, default=DEFAULT_GATE_BATCH_SIZE)
    parser.add_argument("--encoder-type", default="resnet-pretrained")
    parser.add_argument("--output")
    args = parser.parse_args()

    selection = validate_demo_split(args.demo_split, validate_rows=True)
    checkpoint_argument = Path(args.checkpoint_path).expanduser().resolve()
    checkpoint_root = (
        checkpoint_argument.parent
        if re.fullmatch(r"checkpoint_[0-9]+", checkpoint_argument.name)
        else checkpoint_argument
    )
    artifact_family = "sac" if args.policy_family == "sac" else "imitation"
    ensure_artifact_family(
        checkpoint_root,
        family=artifact_family,
        selection=selection,
        create=False,
    )
    if args.policy_family == "sac":
        validate_sac_run_contract_binding(checkpoint_root, selection, required=True)
    entries = selection.policy_gate.entries
    thresholds = _load_thresholds(args.thresholds_json)
    fingerprint = probe_fingerprint(
        manifest_sha256=selection.manifest_sha256,
        split_sha256=selection.split_sha256,
        entries=entries,
        thresholds=thresholds,
        seed=args.seed,
        sample_count=args.sample_count,
        batch_size=args.batch_size,
    )
    episodes = load_probe_episodes(entries)
    agent = build_checkpoint_agent(
        args.policy_family,
        episodes,
        seed=args.seed,
        encoder_type=args.encoder_type,
    )
    agent, exact_checkpoint = restore_exact_checkpoint(
        agent,
        args.checkpoint_path,
        checkpoint_step=args.checkpoint_step,
    )
    evaluate = (
        evaluate_sac_candidate if args.policy_family == "sac" else evaluate_bc_candidate
    )
    report = evaluate(
        agent,
        agent.state.params,
        episodes,
        thresholds=thresholds,
        probe_fingerprint=fingerprint,
        seed=args.seed,
        sample_count=args.sample_count,
        batch_size=args.batch_size,
    )
    report = {
        **report,
        "checkpoint": {
            "path": str(exact_checkpoint),
            "step": int(exact_checkpoint.name.split("_", 1)[1]),
        },
        "demo_split": {
            "path": str(selection.split_path),
            "sha256": selection.split_sha256,
            "manifest_sha256": selection.manifest_sha256,
        },
    }
    encoded = canonical_report_bytes(report) + b"\n"
    if args.output:
        output = Path(args.output).expanduser().resolve()
        output.parent.mkdir(parents=True, exist_ok=True)
        output.write_bytes(encoded)
    print(encoded.decode("utf-8"), end="")


if __name__ == "__main__":
    _main()
