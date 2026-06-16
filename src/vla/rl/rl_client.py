"""
RL-side websocket client for DSRL steering of pi0 — ISOLATED from the frozen
src/vla/openpi-client (which is only imported, never modified).

It speaks a small superset of the openpi websocket protocol so we can:
  - infer WITH a steering noise:  infer(obs, noise=...)  -> {"actions": ...}
  - fetch pi0's prefix representation (RL state):  get_prefix_rep(obs) -> (tokens, info)

Server side = src/vla/rl/serve_policy_rl.py (we own both ends, so the protocol is ours).
Matches the method names dsrl_pi0/examples/train_utils_real.py expects on `agent_dp`:
    agent_dp.infer(request_data, noise=...)["actions"]
    agent_dp.get_prefix_rep(request_data)   # returns (rep, _)
    agent_dp.get_server_metadata()

Protocol (msgpack_numpy dict):
    request:  {"type": "infer"|"prefix_rep", "obs": <obs dict>, "noise": <np|None>}
    response: {"actions": ...} | {"prefix_rep": <np>} | {"error": "..."}
"""

import logging
import pathlib
import sys
import time
from typing import Optional

import websockets.sync.client

# The client modules live flat under src/vla/openpi-client/ (no openpi_client package),
# so add that dir to path and import the module directly. msgpack_numpy must be
# wire-compatible with the server's serializer (it is — both are the same vendored code).
_client_dir = pathlib.Path(__file__).resolve().parents[1] / "openpi-client"
if _client_dir.is_dir() and str(_client_dir) not in sys.path:
    sys.path.insert(0, str(_client_dir))
import msgpack_numpy  # noqa: E402


class RLWebsocketClient:
    def __init__(self, host: str = "127.0.0.1", port: Optional[int] = None, api_key: Optional[str] = None):
        self._uri = f"ws://{host}" + (f":{port}" if port is not None else "")
        self._packer = msgpack_numpy.Packer()
        self._api_key = api_key
        self._ws, self._server_metadata = self._wait_for_server()

    def get_server_metadata(self) -> dict:
        return self._server_metadata

    def _wait_for_server(self):
        logging.info(f"[rl_client] waiting for RL policy server at {self._uri} ...")
        while True:
            try:
                headers = {"Authorization": f"Api-Key {self._api_key}"} if self._api_key else None
                conn = websockets.sync.client.connect(
                    self._uri, compression=None, max_size=None, additional_headers=headers
                )
                metadata = msgpack_numpy.unpackb(conn.recv())
                return conn, metadata
            except ConnectionRefusedError:
                logging.info("[rl_client] still waiting for server...")
                time.sleep(2)

    def _request(self, payload: dict) -> dict:
        self._ws.send(self._packer.pack(payload))
        response = self._ws.recv()
        if isinstance(response, str):  # server sends a string only on error
            raise RuntimeError(f"RL policy server error:\n{response}")
        out = msgpack_numpy.unpackb(response)
        if isinstance(out, dict) and "error" in out:
            raise RuntimeError(f"RL policy server error:\n{out['error']}")
        return out

    def infer(self, obs: dict, *, noise=None) -> dict:
        """pi0 inference, optionally steered by `noise` (the DSRL latent)."""
        return self._request({"type": "infer", "obs": obs, "noise": noise})

    def get_prefix_rep(self, obs: dict):
        """Return pi0's prefix tokens (b, s, emb). dsrl uses rep[:, -1, :] as part of the RL state."""
        out = self._request({"type": "prefix_rep", "obs": obs})
        return out["prefix_rep"], out.get("info", {})

    def reset(self) -> None:
        pass
