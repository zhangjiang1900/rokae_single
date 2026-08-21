#!/usr/bin/env python3
"""Final Cartesian ROKAE executor using Real-Time Chunking (RTC).

This is the standalone production VLA Cartesian path. It consumes the paired
model-space/processed action queue from :mod:`rtc_runtime`; the OpenPI endpoint
must be ``serve_openpi_rtc.py`` so the model receives the previous model-space
prefix and applies RTC guidance during flow matching.

Dry run (no shared-memory writes or servo changes)::

    python execute_openpi_rokae_final.py --servo none

Motion requires an explicit authorization and the RTC server::

    ROKAE_VLA_ALLOW_MOTION=1 python execute_openpi_rokae_final.py --servo vla_cart
"""

from __future__ import annotations

import argparse
import ctypes
import csv
import datetime
import math
import os
import pathlib
import sys
import threading
import time
from dataclasses import dataclass
from types import SimpleNamespace
from typing import Any, Callable, Mapping

import numpy as np

_CLIENT_DIR = pathlib.Path(__file__).resolve().parent
if str(_CLIENT_DIR) not in sys.path:
    sys.path.insert(0, str(_CLIENT_DIR))

from rtc_runtime import (  # noqa: E402
    RTCConfig,
    RTCInferenceEngine,
    RTC_PROTOCOL_VERSION,
    RTC_REQUEST_KEY,
    RTC_SCHEDULES,
)


SERVER_HOST = "127.0.0.1"
SERVER_PORT = 8000
PROMPT = "Pick up the object."
ARM_DOF = 7
STATE_DIM = 8
SERVO_CHOICES = ("auto", "vla_cart", "none")
SERVO_SERVICE = "/arm/switch_servo_vla_cart"
MOTION_AUTH_ENV = "ROKAE_VLA_ALLOW_MOTION"
RTC_QUEUE_THRESHOLD = 30
RTC_MAX_CONSECUTIVE_ERRORS = 3
RTC_WARMUP_TIMEOUT_S = 120.0
INFERENCE_STALE_TIMEOUT_S = 1.0
CAMERA_MAX_AGE_S = 0.10
CAMERA_MAX_SKEW_S = 0.10
GRIPPER_THRESHOLD = 0.5
GRIPPER_OPEN = 0.0
GRIPPER_CLOSE = 1.0
QUATERNION_EPS = 1e-8
MIN_INTERPOLATION_SAMPLES = 2.0
CARTESIAN_MAX_LINEAR_SPEED_M_S = 0.10
CARTESIAN_MAX_ROTATION_SPEED_DEG_S = 10.0
CARTESIAN_MAX_COMMAND_FEEDBACK_GAP_M = 0.040
CARTESIAN_WORKSPACE_MIN_M = np.array([0.39, -0.10, 0.18], dtype=np.float64)
CARTESIAN_WORKSPACE_MAX_M = np.array([0.58, 0.12, 0.51], dtype=np.float64)
HOME_JOINTS_DEG = [0.0, 22.0, 0.0, 97.0, 0.0, 0.0, 0.0]
HOME_SETTLE_SEC = 2.0
SHM_FTOK_PATH = b"/home"
MARK_ARM_IN = 2192
MARK_ARM_OUT = 2193
MARK_GRIPPER_IN = 2196
MARK_GRIPPER_OUT = 2197


def normalize_quat_wxyz(quaternion: np.ndarray) -> np.ndarray:
    quat = np.asarray(quaternion, dtype=np.float64).reshape(4)
    norm = float(np.linalg.norm(quat))
    if not np.all(np.isfinite(quat)) or not math.isfinite(norm) or norm <= QUATERNION_EPS:
        raise ValueError(f"invalid wxyz quaternion: {quat}")
    quat = quat / norm
    if quat[0] < 0.0:
        quat = -quat
    elif abs(quat[0]) <= QUATERNION_EPS:
        index = int(np.argmax(np.abs(quat[1:]))) + 1
        if quat[index] < 0.0:
            quat = -quat
    return quat


def rpy_to_matrix(rpy_rad: np.ndarray) -> np.ndarray:
    roll, pitch, yaw = np.asarray(rpy_rad, dtype=np.float64).reshape(3)
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.array(
        [[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
         [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
         [-sp, cp * sr, cp * cr]], dtype=np.float64)


def matrix_to_rpy(matrix: np.ndarray) -> np.ndarray:
    rotation = np.asarray(matrix, dtype=np.float64).reshape(3, 3)
    r00, r10, r20 = rotation[0, 0], rotation[1, 0], rotation[2, 0]
    pitch = math.atan2(-r20, math.sqrt(r00 * r00 + r10 * r10))
    if abs(pitch) > (math.pi / 2.0 - 1e-12):
        roll = 0.0
        yaw = math.atan2(-rotation[0, 1], rotation[1, 1])
    else:
        roll = math.atan2(rotation[2, 1], rotation[2, 2])
        yaw = math.atan2(r10, r00)
    return np.array([roll, pitch, yaw], dtype=np.float64)


def quat_wxyz_to_matrix(quaternion: np.ndarray) -> np.ndarray:
    w, x, y, z = normalize_quat_wxyz(quaternion)
    return np.array(
        [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
         [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
         [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]],
        dtype=np.float64,
    )


def matrix_to_quat_wxyz(matrix: np.ndarray) -> np.ndarray:
    rotation = np.asarray(matrix, dtype=np.float64).reshape(3, 3)
    trace = float(np.trace(rotation))
    if trace > 0:
        scale = math.sqrt(trace + 1) * 2
        quat = np.array([0.25 * scale, (rotation[2, 1] - rotation[1, 2]) / scale,
                         (rotation[0, 2] - rotation[2, 0]) / scale,
                         (rotation[1, 0] - rotation[0, 1]) / scale])
    elif rotation[0, 0] > rotation[1, 1] and rotation[0, 0] > rotation[2, 2]:
        scale = math.sqrt(1 + rotation[0, 0] - rotation[1, 1] - rotation[2, 2]) * 2
        quat = np.array([(rotation[2, 1] - rotation[1, 2]) / scale, 0.25 * scale,
                         (rotation[0, 1] + rotation[1, 0]) / scale,
                         (rotation[0, 2] + rotation[2, 0]) / scale])
    elif rotation[1, 1] > rotation[2, 2]:
        scale = math.sqrt(1 + rotation[1, 1] - rotation[0, 0] - rotation[2, 2]) * 2
        quat = np.array([(rotation[0, 2] - rotation[2, 0]) / scale,
                         (rotation[0, 1] + rotation[1, 0]) / scale, 0.25 * scale,
                         (rotation[1, 2] + rotation[2, 1]) / scale])
    else:
        scale = math.sqrt(1 + rotation[2, 2] - rotation[0, 0] - rotation[1, 1]) * 2
        quat = np.array([(rotation[1, 0] - rotation[0, 1]) / scale,
                         (rotation[0, 2] + rotation[2, 0]) / scale,
                         (rotation[1, 2] + rotation[2, 1]) / scale, 0.25 * scale])
    return normalize_quat_wxyz(quat)


def quaternion_distance_rad(start: np.ndarray, target: np.ndarray) -> float:
    dot = abs(float(np.dot(normalize_quat_wxyz(start), normalize_quat_wxyz(target))))
    return 2.0 * math.acos(float(np.clip(dot, -1.0, 1.0)))


def slerp_wxyz(start: np.ndarray, target: np.ndarray, alpha: float) -> np.ndarray:
    q0, q1 = normalize_quat_wxyz(start), normalize_quat_wxyz(target)
    dot = float(np.dot(q0, q1))
    if dot < 0:
        q1, dot = -q1, -dot
    dot = float(np.clip(dot, -1.0, 1.0))
    weight = float(np.clip(alpha, 0.0, 1.0))
    if dot > 0.9995:
        return normalize_quat_wxyz(q0 + weight * (q1 - q0))
    theta = math.acos(dot)
    return normalize_quat_wxyz(
        math.sin((1 - weight) * theta) / math.sin(theta) * q0
        + math.sin(weight * theta) / math.sin(theta) * q1
    )


def cartesian_policy_state_from_mm_deg(cart_mm_deg: np.ndarray, gripper: float) -> np.ndarray:
    cart = np.asarray(cart_mm_deg, dtype=np.float64).reshape(6)
    if not np.all(np.isfinite(cart)):
        raise ValueError(f"non-finite Cartesian feedback: {cart}")
    quat = matrix_to_quat_wxyz(rpy_to_matrix(np.radians(cart[3:])))
    return np.concatenate([cart[:3] / 1000.0, quat, [float(gripper)]])


def cartesian_mm_deg_from_policy_state(state: np.ndarray) -> np.ndarray:
    values = np.asarray(state, dtype=np.float64).reshape(-1)
    if len(values) < STATE_DIM or not np.all(np.isfinite(values[:STATE_DIM])):
        raise ValueError(f"invalid Cartesian policy state: {values}")
    return np.concatenate([values[:3] * 1000.0,
                           np.degrees(matrix_to_rpy(quat_wxyz_to_matrix(values[3:7])))])


class CartesianCommandFilter:
    """Absolute Cartesian target filter with the existing RL safety envelope."""

    def __init__(self, initial_state: np.ndarray, *, period: float,
                 workspace_min_m: np.ndarray, workspace_max_m: np.ndarray,
                 max_linear_speed_m_s: float, max_rotation_speed_deg_s: float,
                 max_feedback_gap_m: float):
        initial = np.asarray(initial_state, dtype=np.float64).reshape(-1)
        if len(initial) < STATE_DIM or not np.all(np.isfinite(initial[:STATE_DIM])):
            raise ValueError(f"invalid initial Cartesian state: {initial}")
        self.command = initial[:STATE_DIM].copy()
        self.command[3:7] = normalize_quat_wxyz(self.command[3:7])
        self.period = float(period)
        self.workspace_min_m = np.asarray(workspace_min_m, dtype=np.float64).reshape(3)
        self.workspace_max_m = np.asarray(workspace_max_m, dtype=np.float64).reshape(3)
        self.max_linear_step_m = float(max_linear_speed_m_s) * self.period
        self.max_rotation_step_rad = math.radians(float(max_rotation_speed_deg_s)) * self.period
        self.max_feedback_gap_m = float(max_feedback_gap_m)
        if (not math.isfinite(self.period) or self.period <= 0 or
                np.any(self.workspace_min_m >= self.workspace_max_m) or
                self.max_linear_step_m <= 0 or self.max_rotation_step_rad <= 0 or
                self.max_feedback_gap_m <= 0):
            raise ValueError("invalid Cartesian filter limits")

    def _limit_feedback_lead(self, feedback: np.ndarray, delta: np.ndarray) -> tuple[np.ndarray, bool]:
        lead = self.command[:3] - np.asarray(feedback, dtype=np.float64).reshape(3)
        before = float(np.linalg.norm(lead))
        proposed = float(np.linalg.norm(lead + delta))
        if np.dot(delta, delta) <= np.finfo(float).eps:
            return delta, False
        if before >= self.max_feedback_gap_m:
            return np.zeros(3), True
        if proposed <= self.max_feedback_gap_m:
            return delta, False
        quadratic = float(np.dot(delta, delta))
        linear = 2.0 * float(np.dot(lead, delta))
        constant = float(np.dot(lead, lead) - self.max_feedback_gap_m ** 2)
        discriminant = max(0.0, linear * linear - 4 * quadratic * constant)
        roots = ((-linear - math.sqrt(discriminant)) / (2 * quadratic),
                 (-linear + math.sqrt(discriminant)) / (2 * quadratic))
        valid = [root for root in roots if 0 <= root <= 1]
        return delta * float(np.clip(max(valid, default=0.0), 0.0, 1.0)), True

    def update(self, raw_action: np.ndarray, actual_state: np.ndarray) -> tuple[np.ndarray, dict[str, Any]]:
        target = np.asarray(raw_action, dtype=np.float64).reshape(-1)
        actual = np.asarray(actual_state, dtype=np.float64).reshape(-1)
        if len(target) < STATE_DIM or not np.all(np.isfinite(target[:STATE_DIM])):
            raise ValueError(f"invalid Cartesian action: {target}")
        if len(actual) < STATE_DIM or not np.all(np.isfinite(actual[:STATE_DIM])):
            raise ValueError(f"invalid Cartesian feedback: {actual}")
        target, actual = target[:STATE_DIM].copy(), actual[:STATE_DIM].copy()
        target[3:7], actual[3:7] = normalize_quat_wxyz(target[3:7]), normalize_quat_wxyz(actual[3:7])
        limited = False
        position = np.clip(target[:3], self.workspace_min_m, self.workspace_max_m)
        limited |= not np.array_equal(position, target[:3])
        delta = position - self.command[:3]
        distance = float(np.linalg.norm(delta))
        if distance > self.max_linear_step_m:
            delta *= self.max_linear_step_m / distance
            limited = True
        delta, lead_limited = self._limit_feedback_lead(actual[:3], delta)
        limited |= lead_limited
        rotation = quaternion_distance_rad(self.command[3:7], target[3:7])
        alpha = min(1.0, self.max_rotation_step_rad / rotation) if rotation else 1.0
        limited |= alpha < 1.0
        self.command = np.concatenate([self.command[:3] + delta,
                                       slerp_wxyz(self.command[3:7], target[3:7], alpha),
                                       [GRIPPER_CLOSE if target[7] >= GRIPPER_THRESHOLD else GRIPPER_OPEN]])
        return self.command.copy(), {
            "translation_gap_m": float(np.linalg.norm(self.command[:3] - actual[:3])),
            "rotation_gap_deg": math.degrees(quaternion_distance_rad(self.command[3:7], actual[3:7])),
            "safety_limited": limited,
        }


@dataclass(frozen=True)
class ActionSelection:
    action: np.ndarray
    generation: int
    index: int
    skipped_ticks: int


class RTCActionClock:
    """Consume one real-time action tick, dropping ticks already in the past."""

    def __init__(self, period_s: float, start_time: float | None = None):
        if not math.isfinite(period_s) or period_s <= 0:
            raise ValueError("period_s must be finite and > 0")
        self.period_s = float(period_s)
        self.next_tick = time.monotonic() if start_time is None else float(start_time)

    def poll(self, now: float, get_action: Callable[[], tuple[np.ndarray, int, int] | None]) -> ActionSelection | None:
        if now < self.next_tick:
            return None
        due = max(1, int(math.floor((now - self.next_tick) / self.period_s)) + 1)
        self.next_tick += due * self.period_s
        selected = None
        for _ in range(due):
            candidate = get_action()
            if candidate is not None:
                selected = candidate
        if selected is None:
            return None
        action, generation, index = selected
        return ActionSelection(np.asarray(action, dtype=np.float64).copy(), generation, index, max(0, due - 1))


@dataclass(frozen=True)
class DeadlinePoll:
    due: bool
    skipped: int


class PeriodicDeadline:
    """Advance one monotonic periodic deadline without accumulating drift."""

    def __init__(self, period_s: float, start_time: float | None = None):
        if not math.isfinite(period_s) or period_s <= 0.0:
            raise ValueError("period_s must be finite and > 0")
        started_at = time.monotonic() if start_time is None else float(start_time)
        if not math.isfinite(started_at):
            raise ValueError("start_time must be finite")
        self.period_s = float(period_s)
        self.next_tick = started_at

    def poll(self, now: float) -> DeadlinePoll:
        timestamp = float(now)
        if not math.isfinite(timestamp):
            raise ValueError("deadline timestamp must be finite")
        if timestamp < self.next_tick:
            return DeadlinePoll(False, 0)
        due = max(
            1,
            int(math.floor((timestamp - self.next_tick) / self.period_s)) + 1,
        )
        self.next_tick += due * self.period_s
        return DeadlinePoll(True, max(0, due - 1))


def _validated_interpolation_action(action: np.ndarray) -> np.ndarray:
    values = np.asarray(action, dtype=np.float64).reshape(-1)
    if len(values) < STATE_DIM or not np.all(np.isfinite(values[:STATE_DIM])):
        raise ValueError(f"invalid Cartesian interpolation action: {values}")
    result = values[:STATE_DIM].copy()
    result[3:7] = normalize_quat_wxyz(result[3:7])
    result[7] = (
        GRIPPER_CLOSE if result[7] >= GRIPPER_THRESHOLD else GRIPPER_OPEN
    )
    return result


def validate_interpolation_cadence(
    action_period_s: float,
    interpolation_period_s: float,
    *,
    min_samples: float = MIN_INTERPOLATION_SAMPLES,
) -> float:
    """Return interpolation samples per policy action after validation."""

    periods = (action_period_s, interpolation_period_s, min_samples)
    if not all(math.isfinite(value) and value > 0.0 for value in periods):
        raise ValueError(
            "interpolation periods and minimum samples must be finite and > 0"
        )
    samples = float(action_period_s) / float(interpolation_period_s)
    if samples + 1e-9 < float(min_samples):
        raise ValueError(
            "Final SE(3) interpolation requires at least "
            f"{min_samples:g} interpolation samples per policy action; configured "
            f"action_period_s={action_period_s:.9f}, "
            f"interpolation_period_s={interpolation_period_s:.9f}, "
            f"samples={samples:.3f}."
        )
    return samples


@dataclass(frozen=True)
class InterpolatedAction:
    action: np.ndarray
    alpha: float
    generation: int
    index: int


class SE3ActionInterpolator:
    """Causally interpolate XYZ and WXYZ from the dispatched pose to a target."""

    def __init__(
        self,
        initial_action: np.ndarray,
        *,
        segment_duration_s: float,
        start_time: float | None = None,
    ) -> None:
        if not math.isfinite(segment_duration_s) or segment_duration_s <= 0.0:
            raise ValueError("segment_duration_s must be finite and > 0")
        now = time.monotonic() if start_time is None else float(start_time)
        if not math.isfinite(now):
            raise ValueError("start_time must be finite")
        initial = _validated_interpolation_action(initial_action)
        self.segment_duration_s = float(segment_duration_s)
        self._start = initial.copy()
        self._target = initial.copy()
        self._started_at = now
        self._generation = 0
        self._index = -1

    def sample(self, now: float) -> InterpolatedAction:
        timestamp = float(now)
        if not math.isfinite(timestamp):
            raise ValueError("interpolation timestamp must be finite")
        alpha = float(
            np.clip(
                (timestamp - self._started_at) / self.segment_duration_s,
                0.0,
                1.0,
            )
        )
        action = np.empty(STATE_DIM, dtype=np.float64)
        action[:3] = self._start[:3] + alpha * (
            self._target[:3] - self._start[:3]
        )
        action[3:7] = slerp_wxyz(
            self._start[3:7], self._target[3:7], alpha
        )
        action[7] = self._target[7]
        return InterpolatedAction(
            action, alpha, self._generation, self._index
        )

    def set_target(
        self,
        action: np.ndarray,
        *,
        now: float,
        generation: int,
        index: int,
    ) -> InterpolatedAction:
        timestamp = float(now)
        if not math.isfinite(timestamp):
            raise ValueError("interpolation timestamp must be finite")
        current = self.sample(timestamp)
        self._start = current.action.copy()
        self._target = _validated_interpolation_action(action)
        self._started_at = timestamp
        self._generation = int(generation)
        self._index = int(index)
        return self.sample(timestamp)


def validate_rtc_server_metadata(metadata: Mapping[str, Any], config: RTCConfig,
                                 queue_threshold: int) -> int:
    rtc = metadata.get(RTC_REQUEST_KEY) if isinstance(metadata, Mapping) else None
    if not isinstance(rtc, Mapping):
        raise ValueError(f"server metadata is missing {RTC_REQUEST_KEY!r}; use serve_openpi_rtc.py")
    if int(rtc.get("protocol_version", -1)) != RTC_PROTOCOL_VERSION:
        raise ValueError("RTC protocol version mismatch between client and server")
    if int(rtc.get("execution_horizon", -1)) != config.execution_horizon:
        raise ValueError("RTC execution_horizon differs from server metadata")
    if not math.isclose(float(rtc.get("max_guidance_weight", math.nan)),
                        config.max_guidance_weight, rel_tol=0, abs_tol=1e-6):
        raise ValueError("RTC max_guidance_weight differs from server metadata")
    if str(rtc.get("prefix_attention_schedule", "")) != config.prefix_attention_schedule:
        raise ValueError("RTC prefix_attention_schedule differs from server metadata")
    horizon = int(rtc.get("action_horizon", 0))
    action_dim = int(rtc.get("model_action_dim", 0))
    if horizon <= 0 or action_dim <= 0:
        raise ValueError("server RTC metadata has invalid model dimensions")
    if config.execution_horizon > horizon:
        raise ValueError("execution_horizon exceeds the model action horizon")
    if queue_threshold < 0 or queue_threshold > horizon:
        raise ValueError(f"rtc_queue_threshold must be in [0,{horizon}]")
    return horizon


def runtime_health_error(now: float, started_at: float, last_observation_at: float | None,
                         last_success_at: float | None, stale_timeout_s: float,
                         failure: BaseException | None) -> str | None:
    if failure is not None:
        return f"RTC inference failed: {failure}"
    if now - (last_observation_at if last_observation_at is not None else started_at) > stale_timeout_s:
        return "camera observation has been stale; servos must be disabled"
    if now - (last_success_at if last_success_at is not None else started_at) > stale_timeout_s:
        return "RTC action chunk has been stale; servos must be disabled"
    return None


class ArmStruct(ctypes.Structure):
    _fields_ = [("left_arm_joints", ctypes.c_double * 7), ("right_arm_joints", ctypes.c_double * 7),
                ("left_arm_cart", ctypes.c_double * 6), ("right_arm_cart", ctypes.c_double * 6),
                ("elbow_left", ctypes.c_double), ("elbow_right", ctypes.c_double),
                ("elbow_left_enabled", ctypes.c_bool), ("elbow_right_enabled", ctypes.c_bool)]


class GripperStruct(ctypes.Structure):
    _fields_ = [("gripper", ctypes.c_double * 2)]


_libc = ctypes.CDLL("libc.so.6", use_errno=True)
_libc.ftok.argtypes = [ctypes.c_char_p, ctypes.c_int]
_libc.ftok.restype = ctypes.c_int
_libc.shmget.argtypes = [ctypes.c_int, ctypes.c_size_t, ctypes.c_int]
_libc.shmget.restype = ctypes.c_int
_libc.shmat.argtypes = [ctypes.c_int, ctypes.c_void_p, ctypes.c_int]
_libc.shmat.restype = ctypes.c_void_p
_libc.shmdt.argtypes = [ctypes.c_void_p]


class ShmChannel:
    """Triple-buffered shared-memory channel matching the existing driver layout."""

    def __init__(self, proj_id: int, data_cls: type[ctypes.Structure]):
        self.data_cls = data_cls
        self.data_size = ctypes.sizeof(data_cls)
        key = _libc.ftok(SHM_FTOK_PATH, proj_id)
        if key == -1:
            raise OSError(ctypes.get_errno(), f"ftok failed proj_id={proj_id}")
        shmid = _libc.shmget(key, 8 + self.data_size * 3, 0o666)
        if shmid == -1:
            raise OSError(ctypes.get_errno(), f"shmget failed proj_id={proj_id}")
        address = _libc.shmat(shmid, None, 0)
        if not address or address == ctypes.c_void_p(-1).value:
            raise OSError(ctypes.get_errno(), f"shmat failed proj_id={proj_id}")
        self.addr = int(address)

    def read(self):
        slot = ctypes.c_int.from_address(self.addr).value % 3
        raw = ctypes.string_at(self.addr + 8 + self.data_size * slot, self.data_size)
        return self.data_cls.from_buffer_copy(raw)

    def set(self, data) -> None:
        position = ctypes.c_int.from_address(self.addr)
        heartbeat = ctypes.c_int.from_address(self.addr + 4)
        slot = (position.value + 1) % 3
        ctypes.memmove(self.addr + 8 + self.data_size * slot, ctypes.addressof(data), self.data_size)
        position.value = slot
        heartbeat.value += 1

    def close(self) -> None:
        if getattr(self, "addr", None):
            _libc.shmdt(ctypes.c_void_p(self.addr))
            self.addr = None


_LOG_FH = None
_STEP_WR = None
_STEP_FH = None
_LOG_LOCK = threading.Lock()


def open_log() -> pathlib.Path:
    global _LOG_FH, _STEP_WR, _STEP_FH
    log_dir = pathlib.Path(__file__).resolve().parents[3] / "logs"
    log_dir.mkdir(parents=True, exist_ok=True)
    stem = "vla_cartesian_final_" + datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    path = log_dir / f"{stem}.log"
    _LOG_FH = path.open("a", buffering=1)
    _STEP_FH = (log_dir / f"{stem}_steps.csv").open("a", buffering=1, newline="")
    _STEP_WR = csv.writer(_STEP_FH)
    _STEP_WR.writerow(["wall_time", "mono_time", "step", "action_tick", "mode", "generation",
                       "action_index", "queue_size", "inference_age_s", "safety_limited",
                       *[f"raw_{i}" for i in range(STATE_DIM)],
                       *[f"command_{i}" for i in range(STATE_DIM)],
                       *[f"actual_{i}" for i in range(STATE_DIM)]])
    return path


def flog(message: str) -> None:
    if _LOG_FH is not None:
        with _LOG_LOCK:
            _LOG_FH.write(datetime.datetime.now().strftime("%H:%M:%S.%f")[:-3] + "  " + message + "\n")


def close_log() -> None:
    global _LOG_FH, _STEP_WR, _STEP_FH
    if _STEP_FH is not None:
        _STEP_FH.close()
        _STEP_FH = None
    if _LOG_FH is not None:
        _LOG_FH.close()
        _LOG_FH = None
    _STEP_WR = None


def _runtime_dependencies() -> SimpleNamespace:
    """Load ROS/OpenPI dependencies only when the real executor is started."""
    import cv2
    import rclpy
    from arm_common.srv import SetJoints, SwitchServo
    from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import CompressedImage
    from openpi_client import websocket_client_policy

    period_dir = pathlib.Path(__file__).resolve().parents[3] / "src" / "config" / "period_config"
    if str(period_dir) not in sys.path:
        sys.path.insert(0, str(period_dir))
    from period_config import load_period_config

    return SimpleNamespace(cv2=cv2, rclpy=rclpy, SetJoints=SetJoints, SwitchServo=SwitchServo,
                            HistoryPolicy=HistoryPolicy, QoSProfile=QoSProfile,
                            ReliabilityPolicy=ReliabilityPolicy, CompressedImage=CompressedImage,
                            websocket_client_policy=websocket_client_policy,
                            period_config=load_period_config())


class RokaeRTCCartesianNode:
    """ROS wrapper for cameras, the existing shared-memory contract, and services."""

    def __init__(self, ros_node, args, runtime: SimpleNamespace):
        self.ros = ros_node
        self.args = args
        self.runtime = runtime
        self.action_period_s = float(
            runtime.period_config.vla.inference.action_period_s
        )
        self.interpolation_period_s = float(
            runtime.period_config.vla.inference.interpolation_period_s
        )
        self.write_period_s = float(
            runtime.period_config.vla.inference.cart_writer_period_s
        )
        self.arm_servo_period_s = float(
            runtime.period_config.arm.vla_cart.servo_period_s
        )
        self.arm_lookahead_s = float(
            runtime.period_config.arm.vla_cart.lookahead_s
        )
        self.arm_gain = float(runtime.period_config.arm.vla_cart.gain)
        self.interpolation_samples_per_action = validate_interpolation_cadence(
            self.action_period_s,
            self.interpolation_period_s,
        )
        self.motion_enabled = args.resolved_servo != "none"
        self._lock = threading.Lock()
        self.latest = {"top": None, "left": None, "right": None}
        self.latest_time = {key: None for key in self.latest}
        self.step = 0
        self.action_tick = 0
        self.write_count = 0
        self.servo_engaged = False
        qos = runtime.QoSProfile(reliability=runtime.ReliabilityPolicy.BEST_EFFORT,
                                 history=runtime.HistoryPolicy.KEEP_LAST, depth=2)
        topics = {"top": "/head/color/image_raw/compressed",
                  "left": "/left/color/image_raw/compressed",
                  "right": "/right/color/image_raw/compressed"}
        for key, topic in topics.items():
            self.ros.create_subscription(runtime.CompressedImage,
                                         topic, lambda msg, name=key: self._camera_callback(name, msg), qos)
        self.arm_out = ShmChannel(MARK_ARM_OUT, ArmStruct)
        self.arm_in = ShmChannel(MARK_ARM_IN, ArmStruct)
        self.grip_out = ShmChannel(MARK_GRIPPER_OUT, GripperStruct)
        self.grip_in = ShmChannel(MARK_GRIPPER_IN, GripperStruct)
        self.set_joint_cli = self.ros.create_client(runtime.SetJoints, "/arm/set_joint")
        self.switch_servo_client = self.ros.create_client(
            runtime.SwitchServo, SERVO_SERVICE
        )
        self.policy = runtime.websocket_client_policy.WebsocketClientPolicy(
            host=args.server_host, port=args.server_port)
        self.action_horizon = validate_rtc_server_metadata(
            self.policy.get_server_metadata(), args.rtc_config, args.rtc_queue_threshold)
        self.ros.get_logger().info(
            f"OpenPI RTC connected; action_horizon={self.action_horizon} "
            f"action_period_s={self.action_period_s:.9f} "
            f"interpolation_period_s={self.interpolation_period_s:.9f} "
            f"cart_writer_period_s={self.write_period_s:.9f} "
            f"arm_vla_cart_servo_period_s={self.arm_servo_period_s:.9f} "
            f"arm_vla_cart_lookahead_s={self.arm_lookahead_s:.9f} "
            f"arm_vla_cart_gain={self.arm_gain:.6f} "
            f"interpolation_samples_per_action="
            f"{self.interpolation_samples_per_action:.3f} "
            f"period_revision={runtime.period_config.revision} "
            f"period_fingerprint={runtime.period_config.fingerprint}"
        )

    def get_logger(self):
        return self.ros.get_logger()

    def _decode_image(self, msg):
        image = self.runtime.cv2.imdecode(np.frombuffer(msg.data, np.uint8), self.runtime.cv2.IMREAD_COLOR)
        if image is None:
            return None
        image = self.runtime.cv2.resize(image, (640, 480), interpolation=self.runtime.cv2.INTER_AREA)
        return self.runtime.cv2.cvtColor(image, self.runtime.cv2.COLOR_BGR2RGB)

    def _camera_callback(self, name: str, msg) -> None:
        image = self._decode_image(msg)
        if image is None:
            return
        with self._lock:
            self.latest[name] = image
            self.latest_time[name] = time.monotonic()

    def read_state(self) -> np.ndarray:
        arm = self.arm_out.read()
        grip = self.grip_out.read()
        gripper = GRIPPER_CLOSE if float(grip.gripper[0]) >= GRIPPER_THRESHOLD else GRIPPER_OPEN
        state = cartesian_policy_state_from_mm_deg(np.asarray(arm.left_arm_cart[:6]), gripper)
        if state.shape != (STATE_DIM,) or not np.all(np.isfinite(state)):
            raise RuntimeError(f"invalid Cartesian observation state: {state}")
        return state.astype(np.float32)

    def build_observation(self) -> dict[str, Any] | None:
        with self._lock:
            images = dict(self.latest)
            times = dict(self.latest_time)
        if any(images[key] is None or times[key] is None for key in images):
            return None
        now = time.monotonic()
        values = [float(times[key]) for key in ("top", "left", "right")]
        if now - min(values) > self.args.camera_max_age_s or max(values) - min(values) > self.args.camera_max_skew_s:
            return None
        return {"observation/state": self.read_state(), "observation/images/top": images["top"],
                "observation/images/left": images["left"], "observation/images/right": images["right"],
                "prompt": PROMPT}

    def _call(self, client, request, name: str, timeout: float = 30.0):
        if not client.wait_for_service(timeout_sec=5.0):
            self.get_logger().error(f"{name} unavailable")
            return None
        future = client.call_async(request)
        started = time.monotonic()
        while not future.done() and time.monotonic() - started < timeout:
            time.sleep(0.05)
        if not future.done():
            self.get_logger().error(f"{name} timed out")
            return None
        return future.result()

    def disable_servo(self, required: bool = False) -> bool:
        try:
            success = self.switch_servo(False)
        except Exception as error:  # noqa: BLE001
            self.get_logger().error(f"failed to disable vla_cart: {error}")
            success = False
        if required and not success:
            raise RuntimeError("failed to disable vla_cart servo")
        return success

    def go_home(self) -> bool:
        request = self.runtime.SetJoints.Request()
        request.key, request.start = 0, True
        request.joints_left = [float(value) for value in HOME_JOINTS_DEG]
        request.joints_right = [0.0] * ARM_DOF
        request.zone = 0.0
        result = self._call(self.set_joint_cli, request, "/arm/set_joint")
        return result is not None and bool(getattr(result, "success", False))

    def hold_current_in_shm(self) -> None:
        actual = self.arm_out.read()
        command = self.arm_in.read()
        values = np.asarray(actual.left_arm_cart[:6], dtype=np.float64)
        if not np.all(np.isfinite(values)):
            raise RuntimeError(f"non-finite Cartesian feedback: {values}")
        for index, value in enumerate(values):
            command.left_arm_cart[index] = float(value)
        command.elbow_left_enabled = False
        self.arm_in.set(command)

    def set_gripper(self, value: float) -> None:
        """Write the confirmed binary convention: 0=open, 1=closed."""
        if not self.motion_enabled:
            return
        gripper = GripperStruct()
        gripper.gripper[0] = float(value)
        gripper.gripper[1] = 0.0
        self.grip_in.set(gripper)

    def switch_servo(self, enabled: bool) -> bool:
        request = self.runtime.SwitchServo.Request()
        request.servo_mode = bool(enabled)
        result = self._call(
            self.switch_servo_client,
            request,
            SERVO_SERVICE,
            10.0,
        )
        success = result is not None and bool(getattr(result, "success", False))
        self.servo_engaged = bool(enabled and success)
        return success

    def validate_action(self, action: np.ndarray) -> np.ndarray:
        values = np.asarray(action, dtype=np.float64).reshape(-1)
        if len(values) < STATE_DIM or not np.all(np.isfinite(values[:STATE_DIM])):
            raise ValueError(f"invalid RTC Cartesian action: {values}")
        normalize_quat_wxyz(values[3:7])
        return values[:STATE_DIM].copy()

    def write_action(self, raw_action: np.ndarray, controller: CartesianCommandFilter,
                     *, mode: str, generation: int, action_index: int, queue_size: int,
                     inference_age_s: float) -> None:
        actual = np.asarray(self.read_state(), dtype=np.float64)
        command_state, metrics = controller.update(raw_action, actual)
        if self.motion_enabled:
            command = self.arm_in.read()
            for index, value in enumerate(cartesian_mm_deg_from_policy_state(command_state)):
                command.left_arm_cart[index] = float(value)
            command.elbow_left_enabled = False
            self.arm_in.set(command)
            gripper = GripperStruct()
            gripper.gripper[0] = float(command_state[7])
            self.grip_in.set(gripper)
        self.write_count += 1
        if _STEP_WR is not None:
            with _LOG_LOCK:
                _STEP_WR.writerow([datetime.datetime.now().isoformat(timespec="milliseconds"),
                                   f"{time.monotonic():.6f}", self.step, self.action_tick, mode,
                                   generation, action_index, queue_size, f"{inference_age_s:.6f}",
                                   int(metrics["safety_limited"]), *raw_action, *command_state, *actual])
        return metrics

    def close(self) -> None:
        if self.motion_enabled:
            self.disable_servo(required=False)
        for channel in (self.arm_in, self.arm_out, self.grip_in, self.grip_out):
            channel.close()


def wait_for_fresh_cameras(node: RokaeRTCCartesianNode) -> None:
    node.get_logger().info("waiting for fresh camera observations")
    while node.runtime.rclpy.ok() and node.build_observation() is None:
        time.sleep(0.1)


def warmup_rtc_policy(node: RokaeRTCCartesianNode) -> None:
    """Compile both unguided and guided samplers before any servo is enabled."""
    if node.args.skip_rtc_warmup:
        node.get_logger().warn("skipping RTC warmup by explicit request")
        return
    observation = node.build_observation()
    if observation is None:
        raise RuntimeError("no fresh camera observation available for RTC warmup")
    engine = RTCInferenceEngine(
        node.policy,
        node.args.rtc_config,
        action_period_s=node.action_period_s,
        # The 30-step queue immediately triggers the guided generation.
        queue_threshold=node.action_horizon,
        max_consecutive_errors=RTC_MAX_CONSECUTIVE_ERRORS,
        log=lambda message: (node.get_logger().info(f"warmup: {message}"), flog(message)),
    )
    engine.notify_observation(observation)
    engine.start()
    deadline = time.monotonic() + node.args.rtc_warmup_timeout_s
    try:
        while node.runtime.rclpy.ok() and time.monotonic() < deadline:
            failure = engine.failure()
            if failure is not None:
                raise RuntimeError(f"RTC warmup failed: {failure}") from failure
            if engine.queue.generation() >= 2:
                node.get_logger().info(
                    "RTC warmup complete: unguided and guided samplers are ready"
                )
                return
            latest = node.build_observation()
            engine.notify_observation(latest)
            time.sleep(0.05)
        raise RuntimeError(
            "RTC warmup did not complete two generations within "
            f"{node.args.rtc_warmup_timeout_s:.1f}s"
        )
    finally:
        engine.stop()


def home_servo_handoff(
    node: RokaeRTCCartesianNode, *, servos_already_disabled: bool = False
) -> None:
    if node.motion_enabled:
        if not servos_already_disabled:
            node.disable_servo(required=True)
        if not node.go_home():
            raise RuntimeError("failed to move home; aborting RTC start")
        node.set_gripper(GRIPPER_OPEN)
        node.get_logger().info("gripper set OPEN at Home (0=open, 1=closed)")
        node.hold_current_in_shm()
        if not node.switch_servo(True):
            raise RuntimeError("failed to switch vla_cart servo")
        time.sleep(HOME_SETTLE_SEC)
        node.hold_current_in_shm()
    else:
        node.get_logger().info("DRY-RUN: skipping Home, gripper writes, and servo changes")
    wait_for_fresh_cameras(node)


def _wait_for_first_actions(node: RokaeRTCCartesianNode, engine: RTCInferenceEngine,
                            timeout_s: float) -> None:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        if engine.wait_for_first_actions(min(0.05, max(0.0, deadline - time.monotonic()))):
            failure = engine.failure()
            if failure is not None:
                raise RuntimeError(f"RTC initial inference failed: {failure}") from failure
            return
        if not node.runtime.rclpy.ok():
            raise RuntimeError("ROS shut down while waiting for RTC actions")
    raise RuntimeError(f"no RTC action chunk received within {timeout_s:.3f}s")


def control_loop(node: RokaeRTCCartesianNode) -> None:
    initial_state = np.asarray(node.read_state(), dtype=np.float64)
    controller = CartesianCommandFilter(
        initial_state,
        period=node.write_period_s,
        workspace_min_m=node.args.workspace_min_m,
        workspace_max_m=node.args.workspace_max_m,
        max_linear_speed_m_s=node.args.max_linear_speed_m_s,
        max_rotation_speed_deg_s=node.args.max_rotation_speed_deg_s,
        max_feedback_gap_m=node.args.max_command_feedback_gap_m,
    )
    config = node.args.rtc_config
    engine = RTCInferenceEngine(
        node.policy,
        config,
        action_period_s=node.action_period_s,
        queue_threshold=node.args.rtc_queue_threshold,
        max_consecutive_errors=RTC_MAX_CONSECUTIVE_ERRORS,
        log=lambda message: (node.get_logger().info(message), flog(message)),
    )
    first_observation = node.build_observation()
    if first_observation is None:
        raise RuntimeError("no fresh camera observation available for RTC start")
    engine.notify_observation(first_observation)
    started_at = time.monotonic()
    engine.start()
    try:
        _wait_for_first_actions(node, engine, node.args.stale_timeout_s)
        schedule_started_at = time.monotonic()
        action_clock = RTCActionClock(
            node.action_period_s, schedule_started_at
        )
        observation_clock = PeriodicDeadline(
            node.action_period_s, schedule_started_at
        )
        interpolation_clock = PeriodicDeadline(node.interpolation_period_s, schedule_started_at)
        writer_clock = PeriodicDeadline(node.write_period_s, schedule_started_at)
        interpolator = SE3ActionInterpolator(
            initial_state,
            segment_duration_s=node.action_period_s,
            start_time=schedule_started_at,
        )
        latest_interpolated = interpolator.sample(schedule_started_at)
        last_observation_at = schedule_started_at
        last_action_at = engine.last_success_time()
        node.get_logger().info(
            f"Final RTC+SE3 loop started: "
            f"action_hz={1 / node.action_period_s:.3f} "
            f"interpolation_hz={1 / node.interpolation_period_s:.3f} "
            f"cart_writer_hz={1 / node.write_period_s:.3f} "
            f"arm_vla_cart_servo_hz={1 / node.arm_servo_period_s:.3f} "
            f"queue_threshold={node.args.rtc_queue_threshold} "
            f"execution_horizon={config.execution_horizon}"
        )
        while node.runtime.rclpy.ok():
            now = time.monotonic()
            selection = action_clock.poll(now, engine.get_action)
            mode = "rtc_interp_hold"
            if selection is not None:
                target = node.validate_action(selection.action)
                latest_interpolated = interpolator.set_target(
                    target,
                    now=now,
                    generation=selection.generation,
                    index=selection.index,
                )
                last_action_at = engine.last_success_time() or now
                node.action_tick += 1
                mode = "rtc_interp_retarget"
                flog(
                    "Final segment generation=%d index=%d skipped=%d target=%s"
                    % (
                        selection.generation,
                        selection.index,
                        selection.skipped_ticks,
                        np.array2string(target, precision=6, separator=","),
                    )
                )
                if selection.skipped_ticks:
                    node.get_logger().warn(
                        "Final RTC overrun dropped "
                        f"{selection.skipped_ticks} past action tick(s)"
                    )

            interpolation_poll = interpolation_clock.poll(now)
            if interpolation_poll.due:
                latest_interpolated = interpolator.sample(now)
                if selection is None:
                    mode = "rtc_interp_sample"
                if interpolation_poll.skipped:
                    node.get_logger().warn(
                        "Final interpolation overrun dropped "
                        f"{interpolation_poll.skipped} sample tick(s)"
                    )

            # Camera freshness is explicit: None clears the producer's observation,
            # so it cannot repeatedly infer from an old frame.
            observation_poll = observation_clock.poll(now)
            if observation_poll.due:
                observation = node.build_observation()
                if observation is None:
                    engine.notify_observation(None)
                else:
                    engine.notify_observation(observation)
                    last_observation_at = now

            health_error = runtime_health_error(
                now, started_at, last_observation_at, engine.last_success_time() or last_action_at,
                node.args.stale_timeout_s, engine.failure())
            if health_error is not None:
                raise RuntimeError(health_error)

            writer_poll = writer_clock.poll(now)
            if writer_poll.due:
                age = now - (engine.last_success_time() or last_action_at or now)
                metrics = node.write_action(
                    latest_interpolated.action,
                    controller,
                    mode=mode,
                    generation=latest_interpolated.generation,
                    action_index=latest_interpolated.index,
                    queue_size=engine.queue.qsize(),
                    inference_age_s=age,
                )
                if writer_poll.skipped:
                    node.get_logger().warn(
                        "Final Cartesian writer overrun dropped "
                        f"{writer_poll.skipped} write tick(s)"
                    )
                if (
                    node.step % max(1, int(round(1.0 / node.write_period_s))) == 0
                    or selection is not None
                ):
                    node.get_logger().info(
                        f"step={node.step} {mode} "
                        f"generation={latest_interpolated.generation} "
                        f"index={latest_interpolated.index} "
                        f"alpha={latest_interpolated.alpha:.3f} "
                        f"queue={engine.queue.qsize()} age={age:.3f}s "
                        f"limited={metrics['safety_limited']} "
                        f"gap_mm={metrics['translation_gap_m'] * 1000:.1f} "
                        f"gap_deg={metrics['rotation_gap_deg']:.1f}"
                    )
                node.step += 1

            next_wakeup = min(
                action_clock.next_tick,
                observation_clock.next_tick,
                interpolation_clock.next_tick,
                writer_clock.next_tick,
            )
            time.sleep(max(0.0, next_wakeup - time.monotonic()))
    finally:
        engine.stop()


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Final Cartesian OpenPI RTC executor")
    parser.add_argument("--action-space", choices=("cartesian",), default="cartesian",
                        help="Final is limited to the trained Cartesian contract")
    parser.add_argument("--servo", choices=SERVO_CHOICES, default="auto")
    parser.add_argument("--server-host", default=SERVER_HOST)
    parser.add_argument("--server-port", type=int, default=SERVER_PORT)
    parser.add_argument("--workspace-min-m", nargs=3, type=float, default=CARTESIAN_WORKSPACE_MIN_M.tolist())
    parser.add_argument("--workspace-max-m", nargs=3, type=float, default=CARTESIAN_WORKSPACE_MAX_M.tolist())
    parser.add_argument("--max-linear-speed-m-s", type=float, default=CARTESIAN_MAX_LINEAR_SPEED_M_S)
    parser.add_argument("--max-rotation-speed-deg-s", type=float, default=CARTESIAN_MAX_ROTATION_SPEED_DEG_S)
    parser.add_argument("--max-command-feedback-gap-m", type=float, default=CARTESIAN_MAX_COMMAND_FEEDBACK_GAP_M)
    parser.add_argument("--stale-timeout-s", type=float, default=INFERENCE_STALE_TIMEOUT_S)
    parser.add_argument("--camera-max-age-s", type=float, default=CAMERA_MAX_AGE_S)
    parser.add_argument("--camera-max-skew-s", type=float, default=CAMERA_MAX_SKEW_S)
    parser.add_argument("--execution-horizon", type=int, default=10)
    parser.add_argument("--max-guidance-weight", type=float, default=10.0)
    parser.add_argument("--prefix-attention-schedule", choices=RTC_SCHEDULES, default="exp")
    parser.add_argument("--rtc-queue-threshold", type=int, default=RTC_QUEUE_THRESHOLD)
    parser.add_argument("--rtc-warmup-timeout-s", type=float, default=RTC_WARMUP_TIMEOUT_S)
    parser.add_argument("--skip-rtc-warmup", action="store_true")
    args = parser.parse_args(argv)
    if not args.server_host.strip() or not 1 <= args.server_port <= 65535:
        parser.error("server host must be non-empty and port must be in [1,65535]")
    positive = ("max_linear_speed_m_s", "max_rotation_speed_deg_s", "max_command_feedback_gap_m",
                "stale_timeout_s", "camera_max_age_s", "camera_max_skew_s", "max_guidance_weight",
                "rtc_warmup_timeout_s")
    for name in positive:
        if not math.isfinite(getattr(args, name)) or getattr(args, name) <= 0:
            parser.error(f"--{name.replace('_', '-')} must be finite and > 0")
    if args.rtc_queue_threshold < 0 or args.execution_horizon <= 0:
        parser.error("RTC queue threshold must be >= 0 and execution horizon must be > 0")
    args.workspace_min_m = np.asarray(args.workspace_min_m, dtype=np.float64)
    args.workspace_max_m = np.asarray(args.workspace_max_m, dtype=np.float64)
    if (not np.all(np.isfinite(args.workspace_min_m)) or not np.all(np.isfinite(args.workspace_max_m)) or
            np.any(args.workspace_min_m >= args.workspace_max_m)):
        parser.error("workspace bounds must be finite with min < max")
    args.resolved_servo = "vla_cart" if args.servo == "auto" else args.servo
    if args.resolved_servo not in ("vla_cart", "none"):
        parser.error("Final Cartesian executor only supports --servo vla_cart, auto, or none")
    if args.resolved_servo != "none" and os.environ.get(MOTION_AUTH_ENV) != "1":
        parser.error(f"motion requires explicit {MOTION_AUTH_ENV}=1")
    try:
        args.rtc_config = RTCConfig(execution_horizon=args.execution_horizon,
                                    max_guidance_weight=args.max_guidance_weight,
                                    prefix_attention_schedule=args.prefix_attention_schedule)
    except ValueError as error:
        parser.error(str(error))
    return args


def main() -> None:
    args = parse_args()
    log_path = open_log()
    runtime = _runtime_dependencies()
    ros_initialized = False
    ros_node = None
    node = None
    try:
        runtime.rclpy.init()
        ros_initialized = True
        ros_node = runtime.rclpy.create_node("rokae_vla_final")
        node = RokaeRTCCartesianNode(ros_node, args, runtime)
        spin = threading.Thread(target=runtime.rclpy.spin, args=(ros_node,), daemon=True)
        spin.start()
        servos_disabled = False
        if node.motion_enabled:
            node.disable_servo(required=True)
            servos_disabled = True
        wait_for_fresh_cameras(node)
        warmup_rtc_policy(node)
        home_servo_handoff(node, servos_already_disabled=servos_disabled)
        control_loop(node)
    except KeyboardInterrupt:
        if ros_node is not None:
            ros_node.get_logger().info("KeyboardInterrupt received; stopping Final RTC safely")
    finally:
        if node is not None:
            node.close()
        if ros_node is not None:
            ros_node.destroy_node()
        if ros_initialized and runtime.rclpy.ok():
            runtime.rclpy.shutdown()
        close_log()
        print(f"Final RTC log: {log_path}")


if __name__ == "__main__":
    main()
