"""Timestamp-aware motion quality metrics for record.py H5 outputs."""

from __future__ import annotations

from pathlib import Path

import h5py
import numpy as np


JOINT_REPEAT_EPS_RAD = 1e-7
JOINT_STATIONARY_SPEED_DEG_S = 0.1
TCP_REPEAT_EPS_M = 1e-9
TCP_REPEAT_EPS_RAD = 1e-7
TCP_STATIONARY_LINEAR_MM_S = 1.0
TCP_STATIONARY_ANGULAR_DEG_S = 0.1


def _relative_time_seconds(hf: h5py.File) -> np.ndarray:
    if "timestamp" in hf:
        timestamp = np.asarray(hf["timestamp"], dtype=np.float64)
    else:
        timestamp = np.asarray(hf["joints/timestamp"], dtype=np.float64)
    return timestamp * 1e-9


def _valid_intervals(timestamp_s: np.ndarray, count: int):
    if count < 2 or len(timestamp_s) != count:
        return np.empty((0,), dtype=np.float64), np.empty((0,), dtype=bool)
    dt = np.diff(timestamp_s)
    return dt, np.isfinite(dt) & (dt > 0.0)


def _joint_stats(values: np.ndarray, timestamp_s: np.ndarray) -> dict:
    values = np.asarray(values, dtype=np.float64)[:, :7]
    dt, valid = _valid_intervals(timestamp_s, len(values))
    if len(dt) == 0 or not np.any(valid):
        return {"repeat": 0.0, "stationary": 0.0, "speed_p95_deg_s": 0.0}

    delta = np.abs(np.diff(values, axis=0))
    repeat = np.all(delta < JOINT_REPEAT_EPS_RAD, axis=1)
    speed_deg_s = np.degrees(delta[valid]) / dt[valid, None]
    max_speed = np.max(speed_deg_s, axis=1)
    return {
        "repeat": float(np.mean(repeat[valid])),
        "stationary": float(np.mean(max_speed < JOINT_STATIONARY_SPEED_DEG_S)),
        "speed_p95_deg_s": float(np.quantile(max_speed, 0.95)),
    }


def _quaternion_step_angle_rad(orientation: np.ndarray) -> np.ndarray:
    orientation = np.asarray(orientation, dtype=np.float64)
    norm = np.linalg.norm(orientation, axis=1, keepdims=True)
    normalized = np.divide(
        orientation,
        norm,
        out=np.zeros_like(orientation),
        where=norm > 0.0,
    )
    dot = np.abs(np.sum(normalized[:-1] * normalized[1:], axis=1))
    return 2.0 * np.arccos(np.clip(dot, 0.0, 1.0))


def _tcp_stats(position: np.ndarray, orientation: np.ndarray,
               timestamp_s: np.ndarray) -> dict:
    position = np.asarray(position, dtype=np.float64)
    orientation = np.asarray(orientation, dtype=np.float64)
    dt, valid = _valid_intervals(timestamp_s, len(position))
    if len(dt) == 0 or not np.any(valid):
        return {
            "repeat": 0.0,
            "stationary": 0.0,
            "linear_p95_mm_s": 0.0,
            "angular_p95_deg_s": 0.0,
        }

    linear_step_m = np.linalg.norm(np.diff(position, axis=0), axis=1)
    angular_step_rad = _quaternion_step_angle_rad(orientation)
    repeat = (
        (linear_step_m < TCP_REPEAT_EPS_M)
        & (angular_step_rad < TCP_REPEAT_EPS_RAD)
    )
    linear_speed_mm_s = linear_step_m[valid] * 1000.0 / dt[valid]
    angular_speed_deg_s = np.degrees(angular_step_rad[valid]) / dt[valid]
    stationary = (
        (linear_speed_mm_s < TCP_STATIONARY_LINEAR_MM_S)
        & (angular_speed_deg_s < TCP_STATIONARY_ANGULAR_DEG_S)
    )
    return {
        "repeat": float(np.mean(repeat[valid])),
        "stationary": float(np.mean(stationary)),
        "linear_p95_mm_s": float(np.quantile(linear_speed_mm_s, 0.95)),
        "angular_p95_deg_s": float(np.quantile(angular_speed_deg_s, 0.95)),
    }


def h5_motion_stats(h5_path: str | Path) -> dict:
    """Return separate joint and TCP repeat/stationary metrics.

    Repeat means adjacent samples are numerically identical within a very small
    tolerance.  Stationary is derived from physical speed and the actual H5
    timestamps; it is not a per-frame displacement threshold.
    """
    with h5py.File(h5_path, "r") as hf:
        timestamp_s = _relative_time_seconds(hf)
        state_arm = np.asarray(hf["joints/state/arm/position"])
        action_arm = np.asarray(hf["joints/action/arm/position"])
        state_end_pos = np.asarray(hf["joints/state/end/position"])
        state_end_ori = np.asarray(hf["joints/state/end/orientation"])
        action_end_pos = np.asarray(hf["joints/action/end/position"])
        action_end_ori = np.asarray(hf["joints/action/end/orientation"])

    return {
        "n": int(len(state_arm)),
        "joint": {
            "action": _joint_stats(action_arm, timestamp_s),
            "state": _joint_stats(state_arm, timestamp_s),
        },
        "tcp": {
            "action": _tcp_stats(action_end_pos, action_end_ori, timestamp_s),
            "state": _tcp_stats(state_end_pos, state_end_ori, timestamp_s),
        },
    }

