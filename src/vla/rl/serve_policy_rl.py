"""
RL policy server for DSRL steering of pi0_rokae — a thin WRAPPER around openpi.

It imports openpi's own classes (create_trained_policy, the model's embed_prefix) and
exposes the two extra capabilities DSRL needs, WITHOUT modifying openpi or the frozen
src/vla/openpi-client:
  - infer WITH steering noise  (openpi's policy.infer already accepts noise=)
  - get_prefix_rep             (reuses the model's existing embed_prefix())

Run in the openpi env (it imports openpi + loads the checkpoint), e.g.:
    cd /home/zj/openpi && uv run python /home/zj/rokae_single/src/vla/rl/serve_policy_rl.py \
        --config pi0_rokae_lora \
        --dir checkpoints/pi0_rokae_lora/rokae_test1/18000 \
        --host 0.0.0.0 --port 8000

Pairs with src/vla/rl/rl_client.py. Protocol (msgpack_numpy):
    request  {"type":"infer"|"prefix_rep", "obs": <obs>, "noise": <np|None>}
    response {"actions": ...} | {"prefix_rep": <np>} | {"error": "..."}

NOTE: must be validated live in the openpi env (no GPU/checkpoint here). The prefix_rep
path reuses Policy internals (_input_transform/_model/_is_pytorch_model) exactly as
policy.infer() does, so it mirrors the same preprocessing.
"""

import argparse
import asyncio
import logging
import traceback

import numpy as np
import websockets.asyncio.server

from openpi_client import msgpack_numpy

from openpi.policies import policy_config as _policy_config
from openpi.training import config as _openpi_config
from openpi.models import model as _model


class RLPolicyWrapper:
    """Holds an openpi Policy; adds noise-infer + prefix_rep without touching openpi."""

    def __init__(self, policy):
        self._p = policy

    # action_horizon / action_dim so the RL agent can size its noise / action_chunk_shape
    def metadata(self) -> dict:
        meta = dict(getattr(self._p, "metadata", {}) or {})
        model = self._p._model
        meta["action_horizon"] = int(getattr(model, "action_horizon", 0) or 0)
        meta["action_dim"] = int(getattr(model, "action_dim", 0) or 0)
        return meta

    def infer(self, obs: dict, noise=None) -> dict:
        out = self._p.infer(obs, noise=noise)
        return {"actions": np.asarray(out["actions"])}

    def get_prefix_rep(self, obs: dict) -> np.ndarray:
        """pi0 prefix tokens (b, s, emb). Mirrors policy.infer() preprocessing, then embed_prefix."""
        import jax
        import jax.numpy as jnp

        p = self._p
        inputs = jax.tree.map(lambda x: x, obs)
        inputs = p._input_transform(inputs)
        if not p._is_pytorch_model:
            inputs = jax.tree.map(lambda x: jnp.asarray(x)[np.newaxis, ...], inputs)
            observation = _model.Observation.from_dict(inputs)
            tokens, _, _ = p._model.embed_prefix(observation)
            # model runs in bfloat16; cast to float32 so msgpack_numpy can serialize it
            return np.asarray(tokens.astype(jnp.float32))
        else:
            import torch
            inputs = jax.tree.map(
                lambda x: torch.from_numpy(np.array(x)).to(p._pytorch_device)[None, ...], inputs)
            observation = _model.Observation.from_dict(inputs)
            with torch.no_grad():
                tokens, _, _ = p._model.embed_prefix(observation)
            return tokens.detach().cpu().float().numpy()


async def _serve(wrapper: RLPolicyWrapper, host: str, port: int):
    packer = msgpack_numpy.Packer()
    metadata = wrapper.metadata()

    async def handler(ws):
        await ws.send(packer.pack(metadata))
        async for raw in ws:
            try:
                req = msgpack_numpy.unpackb(raw)
                rtype = req.get("type", "infer")
                obs = req["obs"]
                if rtype == "infer":
                    resp = wrapper.infer(obs, noise=req.get("noise"))
                elif rtype == "prefix_rep":
                    resp = {"prefix_rep": wrapper.get_prefix_rep(obs)}
                else:
                    resp = {"error": f"unknown request type: {rtype}"}
            except Exception:  # noqa: BLE001
                resp = {"error": traceback.format_exc()}
            await ws.send(packer.pack(resp))

    logging.info(f"[serve_policy_rl] listening on ws://{host}:{port}  metadata={metadata}")
    async with websockets.asyncio.server.serve(handler, host, port, compression=None, max_size=None):
        await asyncio.Future()  # run forever


def main():
    logging.basicConfig(level=logging.INFO, force=True)
    ap = argparse.ArgumentParser(description="RL (DSRL) wrapper policy server for pi0_rokae")
    ap.add_argument("--config", required=True, help="openpi training config name, e.g. pi0_rokae_lora")
    ap.add_argument("--dir", required=True, help="checkpoint dir, e.g. checkpoints/pi0_rokae_lora/rokae_test1/18000")
    ap.add_argument("--host", default="0.0.0.0")
    ap.add_argument("--port", type=int, default=8000)
    args = ap.parse_args()

    train_config = _openpi_config.get_config(args.config)
    logging.info(f"[serve_policy_rl] loading policy: config={args.config} dir={args.dir}")
    policy = _policy_config.create_trained_policy(train_config, args.dir)
    wrapper = RLPolicyWrapper(policy)
    asyncio.run(_serve(wrapper, args.host, args.port))


if __name__ == "__main__":
    main()
