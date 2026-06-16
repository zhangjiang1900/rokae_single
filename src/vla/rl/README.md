# src/vla/rl — real-robot RL (DSRL steering of pi0)

All RL work is isolated here. **Do not modify** `src/vla/openpi-client/` (frozen, VLA-inference)
or `/home/zj/openpi` training code. See the `rokae-vla-rl` skill for the full plan/boundaries.

DSRL = a JAX SAC that steers the (frozen) pi0 policy by choosing its diffusion **noise/latent**.
RL action = noise; RL state = `[joint(7), gripper(1), pi0 prefix-rep]` + pixels.

## P0 — RL-capable serving + client (done, needs live validation)

- `serve_policy_rl.py` — wrapper server. Imports openpi's `create_trained_policy` + the model's
  existing `embed_prefix`; adds `noise` passthrough (openpi `policy.infer` already supports it) and a
  `get_prefix_rep` endpoint. **Touches no openpi files.** Run in the openpi env:
  ```
  cd /home/zj/openpi && uv run python /home/zj/rokae_single/src/vla/rl/serve_policy_rl.py \
      --config pi0_rokae_lora --dir checkpoints/pi0_rokae_lora/rokae_test1/18000 --host 0.0.0.0 --port 8000
  ```
- `rl_client.py` — RL websocket client matching the dsrl_pi0 `agent_dp` API
  (`infer(obs, noise=)`, `get_prefix_rep(obs)`, `get_server_metadata()`). Reuses the frozen client's
  `msgpack_numpy` by import only.
- `validate_p0.py` — start the server, then (needs `openpi_client` on path, no GPU):
  ```
  python src/vla/rl/validate_p0.py --host 127.0.0.1 --port 8000
  ```
  Confirms: actions are (horizon, 8); different noise → different actions; prefix_rep is (1, s, emb).

## Next (not started)

- **P1** `rokae_env.py` — RokaeEnv with `reset()/get_observation()/step(action_t)` (shm + cameras,
  reuse `src/vla/openpi-client/execute_openpi_rokae.py`). Reward hook.
- **P2** wire dsrl_pi0 SAC to RokaeEnv (rokae env branch, action_chunk_shape, run_rokae.sh).
- **P3** real-machine online RL.
