"""
P0 validation: confirm the RL server steers pi0 with noise and returns a prefix rep.

Run AFTER starting serve_policy_rl.py. Needs only the openpi-client deps (no GPU):
    python src/vla/rl/validate_p0.py --host 127.0.0.1 --port 8000

Checks:
  1. infer(noise=None) returns actions of shape (action_horizon, 8).
  2. two different noises -> different actions (steering actually works).
  3. get_prefix_rep returns a (1, s, emb) vector; rep[:, -1, :] is the RL state slice.
"""

import argparse
import time

import numpy as np

from rl_client import RLWebsocketClient


def make_rokae_obs() -> dict:
    # keys must match openpi rokae_policy.make_rokae_example
    return {
        "observation/state": np.random.rand(8).astype(np.float32),
        "observation/images/top": np.random.randint(256, size=(480, 640, 3), dtype=np.uint8),
        "observation/images/left": np.random.randint(256, size=(480, 640, 3), dtype=np.uint8),
        "observation/images/right": np.random.randint(256, size=(480, 640, 3), dtype=np.uint8),
        "prompt": "Pick up the object.",
    }


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=8000)
    args = ap.parse_args()

    cli = RLWebsocketClient(host=args.host, port=args.port)
    meta = cli.get_server_metadata()
    print("server metadata:", meta)
    horizon = int(meta.get("action_horizon") or 30)
    adim = int(meta.get("action_dim") or 32)
    print(f"action_horizon={horizon} action_dim(model)={adim}")

    obs = make_rokae_obs()

    # measure end-to-end inference latency (network + GPU); first call includes JIT warmup
    lat = []
    for _ in range(6):
        t0 = time.monotonic()
        a0 = np.asarray(cli.infer(obs, noise=None)["actions"])
        lat.append((time.monotonic() - t0) * 1000)
    print(f"1) infer actions shape: {a0.shape}  | latency ms: first={lat[0]:.0f} "
          f"warm_avg={np.mean(lat[1:]):.0f} (1 call = {a0.shape[0]} actions = "
          f"{a0.shape[0]/30:.2f}s of 30Hz motion)")

    noise_a = np.random.randn(horizon, adim).astype(np.float32)
    noise_b = np.random.randn(horizon, adim).astype(np.float32)
    aa = np.asarray(cli.infer(obs, noise=noise_a)["actions"])
    ab = np.asarray(cli.infer(obs, noise=noise_b)["actions"])
    diff = float(np.abs(aa - ab).max())
    print(f"2) different noise -> max action diff = {diff:.4f}  ({'STEERS OK' if diff > 1e-4 else 'NO EFFECT?!'})")

    rep, _ = cli.get_prefix_rep(obs)
    rep = np.asarray(rep)
    print("3) prefix_rep shape:", rep.shape, "-> RL state slice rep[:, -1, :]:", rep[:, -1, :].shape)

    print("\nP0 PASS" if (a0.shape[-1] == 8 and diff > 1e-4 and rep.ndim == 3) else "\nP0 CHECK THE ABOVE")


if __name__ == "__main__":
    main()
