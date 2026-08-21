#!/usr/bin/env python3
"""Replay a recorded Rokae single-arm HDF5 trajectory through shmArmIn.

Joint replay from a recording directory:

    python3 src/vla/openpi-client/replay_h5_rokae.py \
        --h5_path /path/to/recording --align joint --mode vr_joint \
        --write-period-ms 20

Cartesian replay (profile defaults from control_profile.json):

    python3 src/vla/openpi-client/replay_h5_rokae.py \
        --h5_path /home/zj/rokae_single/record_data/2026-08-07/11_01_35/11_01_35_align_camera.h5 --align camera --write-period-ms 33.3333

Default behavior:
  - call /arm/set_joint with --home-joints-deg and wait 3 seconds after success
  - activate /arm/switch_servo for joint or /arm/switch_servo_rl for Cartesian
  - for Cartesian, mirror live armOut.cart into armIn.cart for 3 seconds after
    servo engage, then use a 3-second smooth SE(3) transition to H5 frame zero
  - replay every H5 row once on its recorded timestamp interval; the 20 ms
    write period is used by the Cartesian hold/transition handoff
  - use --prepare-mode manual to retain the old no-home/no-auto-switch behavior

This is intentionally separate from OpenPI inference. It is for replaying
recorded demos from record.py / bag_to_h5.py outputs.

When --mode is omitted, control_profile.json selects the exact six-way servo
profile. Older recordings without the sidecar retain H5 command-space inference
and the legacy joint/Cartesian service fallback.
"""

from __future__ import annotations

import argparse
import csv
import ctypes
import datetime as _dt
import json
import math
import pathlib
import select
import sys
import termios
import threading
import time
import tty
from typing import NamedTuple

import h5py
import numpy as np


ARM_DOF = 7
GRIPPER_THRESHOLD = 0.5

SHM_FTOK_PATH = b"/home"
MARK_ARM_IN = 2192
MARK_ARM_OUT = 2193
MARK_GRIPPER_IN = 2196
MARK_GRIPPER_OUT = 2197

DEFAULT_FILE_SOURCE = "/home/zj/rokae_single/record_data/2026-07-19/14_24_33/14_24_33_align.h5"
DEFAULT_COMMAND_SPACE = "auto"
DEFAULT_WRITE_PERIOD_MS = 20.0

ALIGN_PATTERNS = {
    "camera": "*_align_camera.h5",
    "joint": "*_align_joint.h5",
}

EXACT_PROFILES = (
    "vr_joint",
    "vr_cart",
    "vla_joint",
    "vla_cart",
    "rl_joint",
    "rl_cart",
)
PROFILE_COMMAND_SPACE = {
    "vr_joint": "joint",
    "vr_cart": "cartesian",
    "vla_joint": "joint",
    "vla_cart": "cartesian",
    "rl_joint": "joint",
    "rl_cart": "cartesian",
    "cartesian": "cartesian",
}
PROFILE_SERVO_SERVICE = {
    "vr_joint": "vr_joint",
    "vr_cart": "vr_cart",
    "vla_joint": "vla_joint",
    "vla_cart": "vla_cart",
    "rl_joint": "rl_joint",
    "rl_cart": "rl_cart",
    "cartesian": "rl",
}
SERVO_SERVICE_NAMES = {
    "vr": "/arm/switch_servo",
    "vla": "/arm/switch_servo_vla",
    "rl": "/arm/switch_servo_rl",
    "vr_joint": "/arm/switch_servo_vr_joint",
    "vr_cart": "/arm/switch_servo_vr_cart",
    "vla_joint": "/arm/switch_servo_vla_joint",
    "vla_cart": "/arm/switch_servo_vla_cart",
    "rl_joint": "/arm/switch_servo_rl_joint",
    "rl_cart": "/arm/switch_servo_rl_cart",
}

DEFAULT_SOURCE = "action"

DEFAULT_SERVO_SERVICE = "manual"
DEFAULT_HOME_JOINTS_DEG = (0.0, 22.0, 0.0, 97.0, 0.0, 0.0, 0.0)

DEFAULT_FRAME_HZ = 30.0
DEFAULT_PREPARE_MODE = "home"
DEFAULT_SETTLE_SEC = 3.0
DEFAULT_SERVO_ENGAGE_SEC = 3.0
DEFAULT_TRANSITION_SEC = 3.0
DEFAULT_LOG_EVERY = 20
DEFAULT_SHM_WAIT_SEC = 10.0

LOG_DIR = pathlib.Path(__file__).resolve().parents[3] / "logs"

_STOP_REQUESTED = False
_LOG_FH = None
_STEP_CSV_FH = None
_STEP_CSV = None

SHM_NAMES = {
    MARK_ARM_IN: "shmArmIn",
    MARK_ARM_OUT: "shmArmOut",
    MARK_GRIPPER_IN: "shmGripperIn",
    MARK_GRIPPER_OUT: "shmGripperOut",
}


def resolve_replay_h5_path(input_path: pathlib.Path, align: str) -> pathlib.Path:
    path = pathlib.Path(input_path).expanduser().resolve()
    if path.is_file():
        return path
    if not path.is_dir():
        raise FileNotFoundError(f"replay input not found: {path}")
    if align not in ALIGN_PATTERNS:
        raise ValueError(f"unsupported alignment: {align}")
    pattern = ALIGN_PATTERNS[align]
    matches = sorted(path.glob(pattern))
    if not matches:
        raise FileNotFoundError(f"no {pattern} found in: {path}")
    if len(matches) != 1:
        raise ValueError(f"expected one {pattern} in {path}, found {len(matches)}")
    return matches[0].resolve()


def load_and_resolve_control_profile(
    recording_dir: pathlib.Path,
    requested_profile: str | None,
) -> tuple[str | None, str]:
    if requested_profile is not None and requested_profile not in EXACT_PROFILES:
        raise ValueError(f"unsupported --mode profile: {requested_profile}")

    sidecar_path = pathlib.Path(recording_dir) / "control_profile.json"
    if not sidecar_path.is_file():
        return requested_profile, "cli" if requested_profile is not None else "legacy-h5"

    try:
        payload = json.loads(sidecar_path.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError) as exc:
        raise ValueError(f"invalid control_profile.json: {exc}") from exc
    if not isinstance(payload, dict):
        raise ValueError("invalid control_profile.json: root must be an object")

    for field in ("profiles_match", "profile_consistent"):
        if payload.get(field) is not True:
            raise ValueError(f"control_profile.json requires {field}=true")
    if payload.get("events") != []:
        raise ValueError("control_profile.json events must be empty for replay")

    arm = payload.get("arm")
    system = payload.get("system")
    top_profile = payload.get("profile")
    arm_profile = arm.get("profile") if isinstance(arm, dict) else None
    system_profile = system.get("profile") if isinstance(system, dict) else None
    if not top_profile or not (top_profile == arm_profile == system_profile):
        raise ValueError(
            "control_profile.json top-level, arm, and system profiles must agree"
        )
    if top_profile not in PROFILE_COMMAND_SPACE:
        raise ValueError(f"unsupported profile in control_profile.json: {top_profile}")
    if requested_profile is not None and requested_profile != top_profile:
        raise ValueError(
            f"--mode {requested_profile} does not match control_profile.json "
            f"profile {top_profile}"
        )
    source = "cli+control_profile.json" if requested_profile is not None else "control_profile.json"
    return top_profile, source


def open_logs(command_space: str = DEFAULT_COMMAND_SPACE) -> tuple[pathlib.Path, pathlib.Path]:
    global _LOG_FH, _STEP_CSV_FH, _STEP_CSV
    LOG_DIR.mkdir(parents=True, exist_ok=True)
    stem = "h5_replay_" + _dt.datetime.now().strftime("%Y%m%d_%H%M%S")
    log_path = LOG_DIR / f"{stem}.log"
    csv_path = LOG_DIR / f"{stem}_steps.csv"
    _LOG_FH = open(log_path, "a", buffering=1)
    _STEP_CSV_FH = open(csv_path, "a", buffering=1, newline="")
    _STEP_CSV = csv.writer(_STEP_CSV_FH)
    common = ["step", "src_idx", "alpha", "cmd_time_s", "cmd_gripper", "actual_gripper"]
    if command_space == "cartesian":
        _STEP_CSV.writerow(
            common
            + [
                "gap_xyz_mm",
                "cmd_x_mm",
                "cmd_y_mm",
                "cmd_z_mm",
                "cmd_rx_deg",
                "cmd_ry_deg",
                "cmd_rz_deg",
                "actual_x_mm",
                "actual_y_mm",
                "actual_z_mm",
                "actual_rx_deg",
                "actual_ry_deg",
                "actual_rz_deg",
            ]
        )
    else:
        _STEP_CSV.writerow(
            common
            + [
                "gap_max_deg",
                "cmd_j1_deg",
                "cmd_j2_deg",
                "cmd_j3_deg",
                "cmd_j4_deg",
                "cmd_j5_deg",
                "cmd_j6_deg",
                "cmd_j7_deg",
                "actual_j1_deg",
                "actual_j2_deg",
                "actual_j3_deg",
                "actual_j4_deg",
                "actual_j5_deg",
                "actual_j6_deg",
                "actual_j7_deg",
            ]
        )
    return log_path, csv_path


def close_logs() -> None:
    global _LOG_FH, _STEP_CSV_FH, _STEP_CSV
    if _LOG_FH is not None:
        _LOG_FH.close()
        _LOG_FH = None
    if _STEP_CSV_FH is not None:
        _STEP_CSV_FH.close()
        _STEP_CSV_FH = None
    _STEP_CSV = None


def flog(msg: str) -> None:
    if _LOG_FH is not None:
        _LOG_FH.write(_dt.datetime.now().strftime("%H:%M:%S.%f")[:-3] + "  " + msg + "\n")


def trigger_stop() -> None:
    global _STOP_REQUESTED
    if _STOP_REQUESTED:
        return
    _STOP_REQUESTED = True
    print("\nStop requested (q/Ctrl+C).")


def keyboard_listener_thread() -> None:
    if not sys.stdin.isatty():
        return
    old_settings = termios.tcgetattr(sys.stdin)
    try:
        tty.setcbreak(sys.stdin.fileno())
        print("Press 'q' to stop replay.")
        while not _STOP_REQUESTED:
            if select.select([sys.stdin], [], [], 0.1)[0]:
                ch = sys.stdin.read(1)
                if ch.lower() == "q":
                    trigger_stop()
                    break
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old_settings)


_libc = ctypes.CDLL("libc.so.6", use_errno=True)
_libc.ftok.argtypes = [ctypes.c_char_p, ctypes.c_int]
_libc.ftok.restype = ctypes.c_int
_libc.shmget.argtypes = [ctypes.c_int, ctypes.c_size_t, ctypes.c_int]
_libc.shmget.restype = ctypes.c_int
_libc.shmat.argtypes = [ctypes.c_int, ctypes.c_void_p, ctypes.c_int]
_libc.shmat.restype = ctypes.c_void_p
_libc.shmdt.argtypes = [ctypes.c_void_p]


class ArmStruct(ctypes.Structure):
    _fields_ = [
        ("left_arm_joints", ctypes.c_double * 7),
        ("right_arm_joints", ctypes.c_double * 7),
        ("left_arm_cart", ctypes.c_double * 6),
        ("right_arm_cart", ctypes.c_double * 6),
        ("elbow_left", ctypes.c_double),
        ("elbow_right", ctypes.c_double),
        ("elbow_left_enabled", ctypes.c_bool),
        ("elbow_right_enabled", ctypes.c_bool),
    ]


class GripperStruct(ctypes.Structure):
    _fields_ = [("gripper", ctypes.c_double * 2)]


class ShmChannel:
    """Triple-buffered shm channel compatible with wheel_utils shareMemClass."""

    def __init__(self, proj_id: int, data_cls, wait_sec: float = 0.0):
        self.data_cls = data_cls
        self.data_size = ctypes.sizeof(data_cls)
        shm_size = 8 + self.data_size * 3
        key = _libc.ftok(SHM_FTOK_PATH, proj_id)
        if key == -1:
            raise OSError(ctypes.get_errno(), f"ftok failed proj_id={proj_id}")
        name = SHM_NAMES.get(proj_id, f"proj_id={proj_id}")
        deadline = time.monotonic() + max(0.0, float(wait_sec))
        shmid = -1
        while True:
            shmid = _libc.shmget(key, shm_size, 0o666)
            if shmid != -1:
                break
            if time.monotonic() >= deadline:
                break
            time.sleep(0.2)
        if shmid == -1:
            raise FileNotFoundError(
                ctypes.get_errno(),
                f"{name} not found (proj_id={proj_id}). Start exactly one backend first: "
                "real arm driver OR Isaac sim bridge. For sim, run rokae_isaaclab_bridge.py first; "
                "for real robot, run rokae_arm_driver_node_ar5 first."
            )
        addr = _libc.shmat(shmid, None, 0)
        if not addr or addr == ctypes.c_void_p(-1).value:
            raise OSError(ctypes.get_errno(), f"shmat failed proj_id={proj_id}")
        self.addr = int(addr)

    def read(self):
        slot = ctypes.c_int.from_address(self.addr).value % 3
        raw = ctypes.string_at(self.addr + 8 + self.data_size * slot, self.data_size)
        return self.data_cls.from_buffer_copy(raw)

    def set(self, data) -> None:
        pos_ptr = ctypes.c_int.from_address(self.addr)
        hb_ptr = ctypes.c_int.from_address(self.addr + 4)
        nxt = (pos_ptr.value + 1) % 3
        ctypes.memmove(self.addr + 8 + self.data_size * nxt, ctypes.addressof(data), self.data_size)
        pos_ptr.value = nxt
        hb_ptr.value = hb_ptr.value + 1

    def close(self) -> None:
        if getattr(self, "addr", None):
            _libc.shmdt(ctypes.c_void_p(self.addr))
            self.addr = None


def quat_wxyz_to_matrix(quat: np.ndarray) -> np.ndarray:
    q = np.asarray(quat, dtype=np.float64).reshape(4)
    norm = np.linalg.norm(q)
    if norm <= 0.0:
        return np.eye(3, dtype=np.float64)
    w, x, y, z = q / norm
    return np.array(
        [
            [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)],
            [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)],
            [2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)],
        ],
        dtype=np.float64,
    )


def matrix_to_rpy(matrix: np.ndarray) -> np.ndarray:
    """Return static XYZ rpy, matching the RokaeEnv/SDK posture convention."""
    r = np.asarray(matrix, dtype=np.float64).reshape(3, 3)
    r00, r10, r20 = r[0, 0], r[1, 0], r[2, 0]
    r01, r11 = r[0, 1], r[1, 1]
    r21, r22 = r[2, 1], r[2, 2]
    pitch = np.arctan2(-r20, np.sqrt(r00 ** 2 + r10 ** 2))
    if abs(pitch) > (np.pi / 2.0 - 1e-12):
        yaw = np.arctan2(-r01, r11)
        roll = 0.0
    else:
        roll = np.arctan2(r21, r22)
        yaw = np.arctan2(r10, r00)
    return np.array([roll, pitch, yaw], dtype=np.float64)


def rpy_to_matrix(rpy: np.ndarray) -> np.ndarray:
    """Convert static XYZ roll/pitch/yaw to a rotation matrix."""
    roll, pitch, yaw = np.asarray(rpy, dtype=np.float64).reshape(3)
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.array(
        [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ],
        dtype=np.float64,
    )


def matrix_to_quat_wxyz(matrix: np.ndarray) -> np.ndarray:
    r = np.asarray(matrix, dtype=np.float64).reshape(3, 3)
    trace = float(np.trace(r))
    if trace > 0.0:
        s = math.sqrt(trace + 1.0) * 2.0
        q = np.array(
            [0.25 * s, (r[2, 1] - r[1, 2]) / s,
             (r[0, 2] - r[2, 0]) / s, (r[1, 0] - r[0, 1]) / s],
            dtype=np.float64,
        )
    elif r[0, 0] > r[1, 1] and r[0, 0] > r[2, 2]:
        s = math.sqrt(1.0 + r[0, 0] - r[1, 1] - r[2, 2]) * 2.0
        q = np.array(
            [(r[2, 1] - r[1, 2]) / s, 0.25 * s,
             (r[0, 1] + r[1, 0]) / s, (r[0, 2] + r[2, 0]) / s],
            dtype=np.float64,
        )
    elif r[1, 1] > r[2, 2]:
        s = math.sqrt(1.0 + r[1, 1] - r[0, 0] - r[2, 2]) * 2.0
        q = np.array(
            [(r[0, 2] - r[2, 0]) / s, (r[0, 1] + r[1, 0]) / s,
             0.25 * s, (r[1, 2] + r[2, 1]) / s],
            dtype=np.float64,
        )
    else:
        s = math.sqrt(1.0 + r[2, 2] - r[0, 0] - r[1, 1]) * 2.0
        q = np.array(
            [(r[1, 0] - r[0, 1]) / s, (r[0, 2] + r[2, 0]) / s,
             (r[1, 2] + r[2, 1]) / s, 0.25 * s],
            dtype=np.float64,
        )
    norm = float(np.linalg.norm(q))
    if norm <= 1e-12 or not math.isfinite(norm):
        raise ValueError("cannot convert invalid rotation matrix to quaternion")
    return q / norm


def slerp_wxyz(q0: np.ndarray, q1: np.ndarray, alpha: float) -> np.ndarray:
    """Shortest-path unit-quaternion interpolation."""
    a = np.asarray(q0, dtype=np.float64).reshape(4)
    b = np.asarray(q1, dtype=np.float64).reshape(4)
    a /= np.linalg.norm(a)
    b /= np.linalg.norm(b)
    dot = float(np.dot(a, b))
    if dot < 0.0:
        b = -b
        dot = -dot
    dot = float(np.clip(dot, -1.0, 1.0))
    u = float(np.clip(alpha, 0.0, 1.0))
    if dot > 0.9995:
        q = a + u * (b - a)
        return q / np.linalg.norm(q)
    theta = math.acos(dot)
    sin_theta = math.sin(theta)
    return (
        math.sin((1.0 - u) * theta) / sin_theta * a
        + math.sin(u * theta) / sin_theta * b
    )


def quintic_blend(alpha: float) -> float:
    """Zero-velocity/zero-acceleration blend at both endpoints."""
    u = float(np.clip(alpha, 0.0, 1.0))
    return u * u * u * (10.0 + u * (-15.0 + 6.0 * u))


def interpolate_cartesian_se3(
    start_mm_deg: np.ndarray,
    target_mm_deg: np.ndarray,
    alpha: float,
) -> np.ndarray:
    start = np.asarray(start_mm_deg, dtype=np.float64).reshape(6)
    target = np.asarray(target_mm_deg, dtype=np.float64).reshape(6)
    u = quintic_blend(alpha)
    out = np.empty(6, dtype=np.float64)
    out[:3] = start[:3] + u * (target[:3] - start[:3])
    q0 = matrix_to_quat_wxyz(rpy_to_matrix(np.radians(start[3:])))
    q1 = matrix_to_quat_wxyz(rpy_to_matrix(np.radians(target[3:])))
    out[3:] = np.degrees(matrix_to_rpy(quat_wxyz_to_matrix(slerp_wxyz(q0, q1, u))))
    return out


def cart_pose_from_h5(pos_m: np.ndarray, quat_wxyz: np.ndarray) -> np.ndarray:
    pos_m = np.asarray(pos_m, dtype=np.float64)
    quat_wxyz = np.asarray(quat_wxyz, dtype=np.float64)
    if pos_m.ndim != 2 or pos_m.shape[1] < 3:
        raise ValueError(f"invalid Cartesian position shape: {pos_m.shape}")
    if quat_wxyz.ndim != 2 or quat_wxyz.shape[1] < 4:
        raise ValueError(f"invalid Cartesian orientation shape: {quat_wxyz.shape}")
    n = min(pos_m.shape[0], quat_wxyz.shape[0])
    out = np.zeros((n, 6), dtype=np.float64)
    out[:, :3] = pos_m[:n, :3] * 1000.0
    for i in range(n):
        out[i, 3:] = np.degrees(matrix_to_rpy(quat_wxyz_to_matrix(quat_wxyz[i, :4])))
    return out


class Trajectory:
    def __init__(self, h5_path: pathlib.Path, source: str, command_space: str,
                 timestamps_s: np.ndarray, arm_rad: np.ndarray | None,
                 cart_mm_deg: np.ndarray | None, gripper: np.ndarray):
        self.h5_path = h5_path
        self.source = source
        self.command_space = command_space
        self.timestamps_s = timestamps_s
        self.arm_rad = arm_rad
        self.cart_mm_deg = cart_mm_deg
        self.gripper = gripper

    @property
    def steps(self) -> int:
        if self.command_space == "cartesian":
            return int(self.cart_mm_deg.shape[0])
        return int(self.arm_rad.shape[0])

    @property
    def duration_s(self) -> float:
        if self.steps < 2:
            return 0.0
        return float(max(0.0, self.timestamps_s[self.steps - 1] - self.timestamps_s[0]))


class ReplaySelection(NamedTuple):
    h5_path: pathlib.Path
    recording_dir: pathlib.Path
    alignment: str
    profile: str | None
    profile_source: str
    command_space: str
    servo_service: str


def resolve_h5_dataset_keys(source: str) -> tuple[str, str]:
    if source == "action":
        return "joints/action/arm/position", "joints/action/effector/position"
    if source == "state":
        return "joints/state/arm/position", "joints/state/effector/position"
    if source == "action_cmd_backup":
        return "joints/action_cmd_backup/arm/position", "joints/action_cmd_backup/effector/position"
    raise ValueError(f"unsupported source: {source}")


def resolve_cartesian_h5_dataset_keys(source: str) -> tuple[str, str, str]:
    if source == "action":
        return (
            "joints/action/end/position",
            "joints/action/end/orientation",
            "joints/action/effector/position",
        )
    if source == "state":
        return (
            "joints/state/end/position",
            "joints/state/end/orientation",
            "joints/state/effector/position",
        )
    raise ValueError("cartesian replay supports --source action or state, not action_cmd_backup")


def _read_primary_action_space(h) -> str | None:
    if "metadata.json" not in h:
        return None
    try:
        raw = h["metadata.json"][()]
        if isinstance(raw, bytes):
            raw = raw.decode("utf-8")
        metadata = json.loads(str(raw))
        value = metadata.get("notes", {}).get("primary_action_space")
        return value if value in ("joint", "cartesian") else None
    except (TypeError, ValueError, UnicodeDecodeError):
        return None


def resolve_h5_command_space(
    h5_path: pathlib.Path,
    requested: str = DEFAULT_COMMAND_SPACE,
    source: str = DEFAULT_SOURCE,
) -> str:
    """Resolve auto mode from the H5 action-space contract.

    New record.py files carry an authoritative primary_action_space metadata
    field.  The dataset fallback is only for older H5 files: a valid joint
    command wins unless it is entirely zero while a valid Cartesian pose is
    present, which matches Cartesian recordings made by the current stack.
    """
    if requested in ("joint", "cartesian"):
        return requested
    if requested != "auto":
        raise ValueError(f"unsupported command space: {requested!r}")

    with h5py.File(h5_path, "r") as h:
        metadata_mode = _read_primary_action_space(h)
        if metadata_mode is not None:
            return metadata_mode

        if source == "action_cmd_backup":
            return "joint"

        arm_key, _ = resolve_h5_dataset_keys(source)
        pos_key, ori_key, _ = resolve_cartesian_h5_dataset_keys(source)
        joint_valid = False
        joint_nonzero = False
        if arm_key in h:
            arm = np.asarray(h[arm_key], dtype=np.float64)
            joint_valid = (
                arm.ndim == 2
                and arm.shape[0] > 0
                and arm.shape[1] >= ARM_DOF
                and np.all(np.isfinite(arm[:, :ARM_DOF]))
            )
            joint_nonzero = joint_valid and bool(np.any(np.abs(arm[:, :ARM_DOF]) > 1e-12))

        cartesian_valid = False
        if pos_key in h and ori_key in h:
            pos = np.asarray(h[pos_key], dtype=np.float64)
            ori = np.asarray(h[ori_key], dtype=np.float64)
            cartesian_valid = (
                pos.ndim == 2
                and ori.ndim == 2
                and pos.shape[0] > 0
                and pos.shape[0] == ori.shape[0]
                and pos.shape[1] >= 3
                and ori.shape[1] >= 4
                and np.all(np.isfinite(pos[:, :3]))
                and np.all(np.isfinite(ori[:, :4]))
                and np.all(np.linalg.norm(ori[:, :4], axis=1) > 0.5)
            )

        if cartesian_valid and (not joint_valid or not joint_nonzero):
            return "cartesian"
        if joint_valid:
            return "joint"
        if cartesian_valid:
            return "cartesian"

    raise ValueError(
        "cannot infer H5 command space; provide control_profile.json or an H5 "
        "with notes.primary_action_space metadata"
    )


def resolve_profile_command_space(
    h5_path: pathlib.Path,
    source: str,
    profile: str | None,
) -> str:
    h5_command_space = resolve_h5_command_space(h5_path, "auto", source)
    if profile is None:
        return h5_command_space
    profile_command_space = PROFILE_COMMAND_SPACE.get(profile)
    if profile_command_space is None:
        raise ValueError(f"unsupported control profile: {profile}")
    if profile_command_space != h5_command_space:
        raise ValueError(
            f"control profile {profile} requires {profile_command_space} commands, "
            f"but H5 reports {h5_command_space}"
        )
    return profile_command_space


def resolve_replay_selection(args: argparse.Namespace) -> ReplaySelection:
    input_path = pathlib.Path(args.h5_path).expanduser().resolve()
    input_is_directory = input_path.is_dir()
    h5_path = resolve_replay_h5_path(input_path, args.align)
    recording_dir = h5_path.parent
    profile, profile_source = load_and_resolve_control_profile(
        recording_dir, args.profile
    )
    command_space = resolve_profile_command_space(h5_path, args.source, profile)

    servo_service = args.servo_service
    if servo_service == "manual" and args.prepare_mode in ("home", "first"):
        if profile is not None:
            servo_service = PROFILE_SERVO_SERVICE[profile]
        else:
            servo_service = "vr" if command_space == "joint" else "rl"

    return ReplaySelection(
        h5_path=h5_path,
        recording_dir=recording_dir,
        alignment=args.align if input_is_directory else "explicit-file",
        profile=profile,
        profile_source=profile_source,
        command_space=command_space,
        servo_service=servo_service,
    )


def _load_timestamps(h, n: int, fallback_frame_hz: float) -> np.ndarray:
    timestamp_key = None
    if "timestamp" in h:
        timestamp_key = "timestamp"
    elif "joints/timestamp" in h:
        # normalize keeps native timelines, so its robot command clock lives
        # under joints rather than on a shared aligned root timeline.
        timestamp_key = "joints/timestamp"
    if timestamp_key is not None:
        timestamps_ns = np.asarray(h[timestamp_key], dtype=np.int64).reshape(-1)
        return (timestamps_ns - timestamps_ns[0]).astype(np.float64) * 1e-9
    if fallback_frame_hz <= 0.0:
        raise ValueError("--fallback-frame-hz must be > 0 when timestamp is missing")
    return np.arange(n, dtype=np.float64) / float(fallback_frame_hz)


def load_trajectory(
    h5_path: pathlib.Path,
    source: str,
    fallback_frame_hz: float,
    command_space: str = DEFAULT_COMMAND_SPACE,
) -> Trajectory:
    command_space = resolve_h5_command_space(h5_path, command_space, source)
    with h5py.File(h5_path, "r") as h:
        if command_space == "cartesian":
            pos_key, ori_key, gripper_key = resolve_cartesian_h5_dataset_keys(source)
            if pos_key not in h:
                raise KeyError(f"missing dataset: {pos_key}")
            if ori_key not in h:
                raise KeyError(f"missing dataset: {ori_key}")
            cart = cart_pose_from_h5(np.asarray(h[pos_key]), np.asarray(h[ori_key]))
            arm = None
        else:
            arm_key, gripper_key = resolve_h5_dataset_keys(source)
            if arm_key not in h:
                raise KeyError(f"missing dataset: {arm_key}")
            arm = np.asarray(h[arm_key], dtype=np.float64)
            if arm.ndim != 2 or arm.shape[1] < ARM_DOF:
                raise ValueError(f"invalid arm dataset shape: {arm.shape}")
            arm = arm[:, :ARM_DOF]
            cart = None

        n_src = cart.shape[0] if command_space == "cartesian" else arm.shape[0]
        if gripper_key in h:
            gripper = np.asarray(h[gripper_key], dtype=np.float64).reshape(-1)
        else:
            gripper = np.zeros((n_src,), dtype=np.float64)
        timestamps_s = _load_timestamps(h, n_src, fallback_frame_hz)

    n = min(len(timestamps_s), len(gripper), cart.shape[0] if command_space == "cartesian" else arm.shape[0])
    if n <= 0:
        raise ValueError("trajectory is empty")
    arm_out = None if arm is None else np.asarray(arm[:n], dtype=np.float64)
    cart_out = None if cart is None else np.asarray(cart[:n], dtype=np.float64)
    return Trajectory(
        h5_path=h5_path,
        source=source,
        command_space=command_space,
        timestamps_s=np.asarray(timestamps_s[:n], dtype=np.float64),
        arm_rad=arm_out,
        cart_mm_deg=cart_out,
        gripper=np.asarray(gripper[:n], dtype=np.float64),
    )


class H5ReplayNode:
    def __init__(self, args, traj: Trajectory):
        self.args = args
        self.traj = traj
        self.ros = None
        self.SetJoints = None
        self.SwitchServo = None
        wait_sec = float(args.shm_wait_sec)
        self.arm_out = ShmChannel(MARK_ARM_OUT, ArmStruct, wait_sec=wait_sec)
        self.arm_in = ShmChannel(MARK_ARM_IN, ArmStruct, wait_sec=wait_sec)
        self.grip_out = ShmChannel(MARK_GRIPPER_OUT, GripperStruct, wait_sec=wait_sec)
        self.grip_in = ShmChannel(MARK_GRIPPER_IN, GripperStruct, wait_sec=wait_sec)
        self.write_step = 0

        self.set_joint_cli = None
        self.switch_servo_cli = None
        self.switch_servo_service_name = SERVO_SERVICE_NAMES.get(
            self.args.servo_service
        )
        if self._needs_ros_clients():
            self._init_ros_clients()

    def _needs_ros_clients(self) -> bool:
        return (
            self.args.servo_service in ("vr", "vla", "rl")
            or self.args.prepare_mode in ("legacy_servo_only", "legacy_first", "first", "home")
        )

    def _init_ros_clients(self) -> None:
        import rclpy
        from arm_common.srv import SetJoints, SwitchServo

        if not rclpy.ok():
            rclpy.init()
        self.ros = rclpy.create_node("rokae_h5_replay")
        self.SetJoints = SetJoints
        self.SwitchServo = SwitchServo
        self.set_joint_cli = self.ros.create_client(SetJoints, "/arm/set_joint")
        if self.switch_servo_service_name is not None:
            self.switch_servo_cli = self.ros.create_client(SwitchServo, self.switch_servo_service_name)

    def log_info(self, msg: str) -> None:
        if self.ros is not None:
            self.ros.get_logger().info(msg)
        else:
            print(f"[rokae_h5_replay] {msg}")
        flog(msg)

    def _call(self, cli, req, name: str, timeout: float) -> object | None:
        import rclpy

        if cli is None:
            return None
        if not cli.wait_for_service(timeout_sec=5.0):
            self.log_info(f"ERROR: {name} unavailable")
            return None
        fut = cli.call_async(req)
        deadline = time.monotonic() + timeout
        while rclpy.ok() and not fut.done() and not _STOP_REQUESTED:
            remaining = deadline - time.monotonic()
            if remaining <= 0.0:
                break
            rclpy.spin_once(self.ros, timeout_sec=min(0.05, remaining))
        if not fut.done():
            self.log_info(f"ERROR: {name} timed out")
            return None
        return fut.result()

    def set_joint_pose(self, joint_deg: np.ndarray, label: str) -> bool:
        joint_deg = np.asarray(joint_deg, dtype=np.float64).reshape(-1)
        if joint_deg.shape != (ARM_DOF,) or not np.all(np.isfinite(joint_deg)):
            self.log_info(f"ERROR: invalid {label} joint values: {joint_deg}")
            return False
        req = self.SetJoints.Request()
        req.key = 0
        req.start = True
        req.joints_left = [float(v) for v in joint_deg]
        req.joints_right = [0.0] * ARM_DOF
        req.zone = 0.0
        self.log_info(
            f"moving to {label} via /arm/set_joint: "
            f"{np.array2string(joint_deg, precision=2)} deg"
        )
        res = self._call(self.set_joint_cli, req, "/arm/set_joint", timeout=60.0)
        if res is None:
            return False
        self.log_info(f"/arm/set_joint result: success={res.success} msg='{res.message}'")
        return bool(res.success)

    def go_home_pose(self) -> bool:
        return self.set_joint_pose(
            np.asarray(self.args.home_joints_deg, dtype=np.float64),
            "configured replay Home",
        )

    def go_first_pose(self) -> bool:
        if self.traj.arm_rad is None or self.traj.arm_rad.shape[0] == 0:
            self.log_info(
                "ERROR: first H5 joint frame unavailable; H5 needs the selected "
                "joints/{source}/arm/position stream"
            )
            return False
        return self.set_joint_pose(
            np.degrees(self.traj.arm_rad[0]),
            "H5 first joint frame",
        )

    def switch_servo_on(self) -> bool:
        if self.switch_servo_service_name is None:
            return True
        req = self.SwitchServo.Request()
        req.servo_mode = True
        res = self._call(self.switch_servo_cli, req, self.switch_servo_service_name, timeout=10.0)
        if res is None:
            return False
        self.log_info(f"{self.switch_servo_service_name} result: success={res.success} msg='{res.message}'")
        return bool(res.success)

    def hold_current_in_shm(self) -> None:
        actual = self.arm_out.read()
        try:
            cmd = self.arm_in.read()
        except Exception:  # noqa: BLE001
            cmd = ArmStruct()
        if self.traj.command_space == "cartesian":
            for i in range(6):
                cmd.left_arm_cart[i] = float(actual.left_arm_cart[i])
        else:
            for i in range(ARM_DOF):
                cmd.left_arm_joints[i] = float(actual.left_arm_joints[i])
        self.arm_in.set(cmd)

    def _period_s(self) -> float:
        return float(self.args.write_period_ms) / 1000.0

    @staticmethod
    def _sleep_until(deadline: float) -> bool:
        remaining = deadline - time.monotonic()
        if remaining > 0.0:
            time.sleep(remaining)
            return True
        return False

    def hold_current_feedback(self, duration_s: float) -> int:
        """Continuously mirror live armOut into armIn during servo handoff."""
        duration_s = max(0.0, float(duration_s))
        period_s = self._period_s()
        start = time.monotonic()
        end = start + duration_s
        next_tick = start
        writes = 0
        while not _STOP_REQUESTED:
            self.hold_current_in_shm()
            writes += 1
            next_tick += period_s
            if next_tick >= end:
                self._sleep_until(end)
                break
            self._sleep_until(next_tick)
        return writes

    def transition_cartesian_to(
        self,
        target_mm_deg: np.ndarray,
        target_gripper: float,
        duration_s: float,
    ) -> tuple[np.ndarray, float]:
        """Smoothly connect live TCP feedback to an absolute H5 Cartesian pose."""
        if self.traj.command_space != "cartesian":
            return self.write_pose(target_mm_deg, target_gripper)

        _, start_cart, start_gripper = self.read_actual_state()
        target = np.asarray(target_mm_deg, dtype=np.float64).reshape(6)
        if not np.all(np.isfinite(start_cart)) or not np.all(np.isfinite(target)):
            raise RuntimeError("non-finite Cartesian pose in replay handoff")

        duration_s = max(0.0, float(duration_s))
        if duration_s <= 0.0:
            return self.write_pose(target, target_gripper)

        steps = max(1, int(math.ceil(duration_s / self._period_s())))
        step_period_s = duration_s / float(steps)
        start_time = time.monotonic()
        actual_target = start_cart
        actual_gripper = start_gripper
        for step in range(1, steps + 1):
            if _STOP_REQUESTED:
                raise RuntimeError("replay stopped during Cartesian handoff")
            self._sleep_until(start_time + step * step_period_s)
            alpha = float(step) / float(steps)
            command = interpolate_cartesian_se3(start_cart, target, alpha)
            gripper = target_gripper if step == steps else start_gripper
            actual_target, actual_gripper = self.write_pose(command, gripper)
        return actual_target, actual_gripper

    def read_actual_state(self) -> tuple[np.ndarray, np.ndarray, float]:
        arm = self.arm_out.read()
        grip = self.grip_out.read()
        arm_rad = np.asarray(arm.left_arm_joints[:ARM_DOF], dtype=np.float64)
        cart_mm_deg = np.asarray(arm.left_arm_cart[:6], dtype=np.float64)
        grip_raw = float(grip.gripper[0])
        return arm_rad, cart_mm_deg, grip_raw

    def write_pose(self, target: np.ndarray, gripper_raw: float) -> tuple[np.ndarray, float]:
        actual_arm_rad, actual_cart, actual_grip = self.read_actual_state()

        try:
            cmd = self.arm_in.read()
        except Exception:  # noqa: BLE001
            cmd = ArmStruct()
        if self.traj.command_space == "cartesian":
            for i in range(6):
                value = float(target[i])
                cmd.left_arm_cart[i] = value if math.isfinite(value) else float(actual_cart[i])
        else:
            for i in range(ARM_DOF):
                value = float(target[i])
                cmd.left_arm_joints[i] = value if math.isfinite(value) else float(actual_arm_rad[i])
        self.arm_in.set(cmd)

        grip = GripperStruct()
        grip.gripper[0] = 1.0 if float(gripper_raw) >= self.args.gripper_threshold else 0.0
        grip.gripper[1] = 0.0
        self.grip_in.set(grip)
        return (actual_cart if self.traj.command_space == "cartesian" else actual_arm_rad), actual_grip

    def record_step(self, src_idx: int, alpha: float, cmd_time_s: float,
                    cmd_target: np.ndarray, cmd_gripper: float,
                    actual_target: np.ndarray, actual_gripper: float) -> None:
        global _STEP_CSV
        self.write_step += 1
        common = [
            self.write_step,
            src_idx,
            f"{alpha:.6f}",
            f"{cmd_time_s:.6f}",
            float(1.0 if cmd_gripper >= self.args.gripper_threshold else 0.0),
            float(1.0 if actual_gripper >= self.args.gripper_threshold else 0.0),
        ]
        if self.traj.command_space == "cartesian":
            cmd = np.asarray(cmd_target, dtype=np.float64).reshape(6)
            actual = np.asarray(actual_target, dtype=np.float64).reshape(6)
            gap = float(np.linalg.norm(cmd[:3] - actual[:3]))
            if _STEP_CSV is not None:
                _STEP_CSV.writerow(common + [f"{gap:.6f}", *[f"{v:.6f}" for v in cmd], *[f"{v:.6f}" for v in actual]])
            cmd_for_log = np.array2string(cmd, precision=1, suppress_small=True)
            actual_for_log = np.array2string(actual, precision=1, suppress_small=True)
            gap_label = f"|gap_xyz|={gap:.2f}mm"
        else:
            cmd = np.degrees(np.asarray(cmd_target, dtype=np.float64).reshape(ARM_DOF))
            actual = np.degrees(np.asarray(actual_target, dtype=np.float64).reshape(ARM_DOF))
            gap = float(np.max(np.abs(cmd - actual)))
            if _STEP_CSV is not None:
                _STEP_CSV.writerow(common + [f"{gap:.6f}", *[f"{v:.6f}" for v in cmd], *[f"{v:.6f}" for v in actual]])
            cmd_for_log = np.array2string(cmd, precision=1, suppress_small=True)
            actual_for_log = np.array2string(actual, precision=1, suppress_small=True)
            gap_label = f"|gap|max={gap:.2f}deg"

        if self.write_step == 1 or (self.args.log_every > 0 and self.write_step % self.args.log_every == 0):
            self.log_info(
                "step#%d src=%d alpha=%.3f cmd=%s actual=%s %s grip cmd=%.0f actual=%.0f"
                % (
                    self.write_step,
                    src_idx,
                    alpha,
                    cmd_for_log,
                    actual_for_log,
                    gap_label,
                    1.0 if cmd_gripper >= self.args.gripper_threshold else 0.0,
                    1.0 if actual_gripper >= self.args.gripper_threshold else 0.0,
                )
            )

    def prepare_robot(self) -> None:
        first_grip = float(self.traj.gripper[0])
        first_target = self._target_at(0)
        if self.args.prepare_mode == "manual":
            self.log_info("prepare_mode=manual: operator owns servo; writing first frame only")
            actual_target, actual_grip = self.write_pose(first_target, first_grip)
            self.record_step(0, 0.0, float(self.traj.timestamps_s[0]), first_target, first_grip,
                             actual_target, actual_grip)
            return

        if self.args.prepare_mode == "none":
            self.log_info("prepare_mode=none: no service calls and no first-frame prewrite")
            return

        if self.args.prepare_mode in ("legacy_servo_only", "servo_only"):
            self.log_info(
                f"prepare_mode={self.args.prepare_mode}: engage {self.switch_servo_service_name or 'manual/no service'}"
            )
            if self.args.servo_service == "vla" or self.traj.command_space == "cartesian":
                self.hold_current_in_shm()
            if not self.switch_servo_on():
                raise RuntimeError(f"failed to engage {self.switch_servo_service_name}")
            if self.traj.command_space == "cartesian":
                self.log_info(
                    f"holding live Cartesian feedback for {self.args.servo_engage_sec:.2f}s "
                    f"at {self.args.write_period_ms:.3f}ms"
                )
                self.hold_current_feedback(self.args.servo_engage_sec)
                self.log_info(
                    f"transitioning live TCP to H5 frame zero over "
                    f"{self.args.transition_sec:.2f}s"
                )
                actual_target, actual_grip = self.transition_cartesian_to(
                    first_target, first_grip, self.args.transition_sec
                )
                self.record_step(
                    0, 0.0, float(self.traj.timestamps_s[0]), first_target,
                    first_grip, actual_target, actual_grip,
                )
            else:
                self.log_info(f"waiting {self.args.servo_engage_sec:.2f}s for servo engage")
                time.sleep(self.args.servo_engage_sec)
            return

        if self.args.prepare_mode not in ("legacy_first", "first", "home"):
            raise RuntimeError(f"unsupported prepare_mode={self.args.prepare_mode}")

        moving_home = self.args.prepare_mode == "home"
        move_succeeded = self.go_home_pose() if moving_home else self.go_first_pose()
        target_label = "configured replay Home" if moving_home else "H5 first joint frame"
        if not move_succeeded:
            raise RuntimeError(f"failed to move to {target_label}")
        self.log_info(f"settling {self.args.settle_sec:.2f}s at {target_label}")
        time.sleep(self.args.settle_sec)
        self.hold_current_in_shm()

        if self.traj.command_space != "cartesian":
            self.write_pose(first_target, first_grip)

        if not self.switch_servo_on():
            raise RuntimeError(f"failed to engage {self.switch_servo_service_name}")
        if self.traj.command_space == "cartesian":
            self.log_info(
                f"holding live Cartesian feedback for {self.args.servo_engage_sec:.2f}s "
                f"at {self.args.write_period_ms:.3f}ms"
            )
            self.hold_current_feedback(self.args.servo_engage_sec)
            self.log_info(
                f"transitioning live TCP to H5 frame zero over "
                f"{self.args.transition_sec:.2f}s"
            )
            actual_target, actual_grip = self.transition_cartesian_to(
                first_target, first_grip, self.args.transition_sec
            )
        else:
            self.log_info(f"waiting {self.args.servo_engage_sec:.2f}s for servo engage")
            time.sleep(self.args.servo_engage_sec)
            actual_target, actual_grip = self.write_pose(first_target, first_grip)
        self.record_step(0, 0.0, float(self.traj.timestamps_s[0]), first_target, first_grip,
                         actual_target, actual_grip)

    def _target_at(self, idx: int) -> np.ndarray:
        if self.traj.command_space == "cartesian":
            return self.traj.cart_mm_deg[idx]
        return self.traj.arm_rad[idx]

    def run_replay(self) -> None:
        if self.traj.steps <= 0:
            raise RuntimeError("empty trajectory")

        command_field = (
            "shmArmIn.left_arm_cart[6]"
            if self.traj.command_space == "cartesian"
            else "shmArmIn.left_arm_joints[7]"
        )

        self.log_info(
            "loaded %s source=%s mode=%s output=%s steps=%d duration=%.3fs "
            "handoff_period=%.3fms replay_timing=h5-timestamps speed=%.3f"
            % (
                self.traj.h5_path,
                self.traj.source,
                self.traj.command_space,
                command_field,
                self.traj.steps,
                self.traj.duration_s,
                self.args.write_period_ms,
                self.args.speed,
            )
        )
        self.prepare_robot()
        self.log_info("starting h5 replay")

        if self.write_step == 0 and not _STOP_REQUESTED:
            first_target = self._target_at(0)
            first_grip = float(self.traj.gripper[0])
            actual_target, actual_grip = self.write_pose(first_target, first_grip)
            self.record_step(
                0, 1.0, float(self.traj.timestamps_s[0]), first_target,
                first_grip, actual_target, actual_grip,
            )

        next_tick = time.monotonic()
        for idx in range(1, self.traj.steps):
            if _STOP_REQUESTED:
                break

            prev_t = float(self.traj.timestamps_s[idx - 1])
            cur_t = float(self.traj.timestamps_s[idx])
            dt_s = max(0.0, cur_t - prev_t) / max(self.args.speed, 1e-6)
            next_tick += dt_s
            if not self._sleep_until(next_tick):
                # Rebase after an overrun so late processing never creates a
                # burst of back-to-back catch-up commands.
                next_tick = time.monotonic()

            target_cmd = self._target_at(idx)
            grip_cmd = float(self.traj.gripper[idx])
            actual_target, actual_grip = self.write_pose(target_cmd, grip_cmd)
            self.record_step(
                idx, 1.0, cur_t, target_cmd, grip_cmd,
                actual_target, actual_grip,
            )

        if _STOP_REQUESTED:
            self.log_info("replay stopped by user; last command remains in shmArmIn")
        else:
            self.log_info("replay finished; final pose remains in shmArmIn")

    def close(self) -> None:
        for ch in (self.arm_in, self.arm_out, self.grip_in, self.grip_out):
            ch.close()
        if self.ros is not None:
            self.ros.destroy_node()
            self.ros = None


def build_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="Replay a record.py H5 trajectory to Rokae shm")
    parser.add_argument(
        "--h5_path",
        help="recording directory or complete H5 path",
        default=DEFAULT_FILE_SOURCE,
    )
    parser.add_argument(
        "--align",
        choices=list(ALIGN_PATTERNS),
        default="camera",
        help="aligned H5 to select when --h5_path is a directory (default: camera)",
    )
    parser.add_argument("--source", choices=["action", "state", "action_cmd_backup"], default=DEFAULT_SOURCE,
                        help="which stream inside h5 to replay")
    parser.add_argument(
        "--mode",
        dest="profile",
        choices=EXACT_PROFILES,
        default=None,
        help="exact control profile; default reads control_profile.json",
    )
    parser.add_argument("--home-joints-deg", type=float, nargs=ARM_DOF,
                        default=DEFAULT_HOME_JOINTS_DEG,
                        metavar=("J1", "J2", "J3", "J4", "J5", "J6", "J7"),
                        help="seven degree values sent to /arm/set_joint before default replay")
    parser.add_argument("--servo-service", choices=["manual", "vr", "vla", "rl"],
                        default=DEFAULT_SERVO_SERVICE,
                        help="with default Home preparation, manual resolves from the exact profile; "
                             "vr/vla/rl explicitly select the legacy service endpoints")
    parser.add_argument("--write-period-ms", type=float, default=DEFAULT_WRITE_PERIOD_MS,
                        help="Cartesian servo-hold and SE(3)-transition write period in ms; "
                             "H5 replay rows themselves follow recorded timestamps")
    parser.add_argument("--speed", type=float, default=1.0,
                        help="replay speed multiplier; 1.0 = recorded speed, 2.0 = 2x faster")
    parser.add_argument("--fallback-frame-hz", type=float, default=DEFAULT_FRAME_HZ,
                        help="used only when h5 lacks a timestamp dataset")
    parser.add_argument("--prepare-mode",
                        choices=["home", "manual", "none", "servo_only", "first",
                                 "legacy_servo_only", "legacy_first"],
                        default=DEFAULT_PREPARE_MODE,
                        help="'home' (default): /arm/set_joint to --home-joints-deg, settle, "
                             "activate the matching servo, then replay; "
                             "'manual': assume servo is already engaged and write shm only; "
                             "'none': skip even the first-frame prewrite; "
                             "'servo_only': engage the selected servo before replay; "
                             "'first': legacy joint-only move to the first H5 joint frame; "
                             "legacy_* aliases preserve older VLA-only behavior")
    parser.add_argument("--settle-sec", type=float, default=DEFAULT_SETTLE_SEC,
                        help="wait after /arm/set_joint before servo engage")
    parser.add_argument("--servo-engage-sec", type=float, default=DEFAULT_SERVO_ENGAGE_SEC,
                        help="after Cartesian servo switch, continuously mirror live feedback for this duration")
    parser.add_argument("--transition-sec", type=float, default=DEFAULT_TRANSITION_SEC,
                        help="smooth Cartesian SE(3) transition from live TCP to H5 frame zero")
    parser.add_argument("--gripper-threshold", type=float, default=GRIPPER_THRESHOLD,
                        help="threshold for binary gripper shm command")
    parser.add_argument("--log-every", type=int, default=DEFAULT_LOG_EVERY,
                        help="print every N internal writes; 0 disables periodic prints")
    parser.add_argument("--shm-wait-sec", type=float, default=DEFAULT_SHM_WAIT_SEC,
                        help="seconds to wait for shmArmIn/Out and gripper shm to appear at startup")
    return parser


def validate_replay_args(args: argparse.Namespace) -> argparse.Namespace:
    if args.write_period_ms <= 0.0:
        raise ValueError("--write-period-ms must be > 0")
    if args.speed <= 0.0:
        raise ValueError("--speed must be > 0")
    if args.fallback_frame_hz <= 0.0:
        raise ValueError("--fallback-frame-hz must be > 0")
    if args.shm_wait_sec < 0.0:
        raise ValueError("--shm-wait-sec must be >= 0")
    if args.servo_engage_sec < 0.0:
        raise ValueError("--servo-engage-sec must be >= 0")
    if args.transition_sec < 0.0:
        raise ValueError("--transition-sec must be >= 0")
    home_joints_deg = np.asarray(args.home_joints_deg, dtype=np.float64).reshape(-1)
    if home_joints_deg.shape != (ARM_DOF,) or not np.all(np.isfinite(home_joints_deg)):
        raise ValueError("--home-joints-deg requires seven finite degree values")
    args.home_joints_deg = [float(value) for value in home_joints_deg]
    command_space = getattr(args, "command_space", "auto")
    joint_incompatible_services = ("rl", "vr_cart", "vla_cart", "rl_cart")
    cartesian_incompatible_services = (
        "vr", "vla", "vr_joint", "vla_joint", "rl_joint"
    )
    if command_space == "joint" and args.servo_service in joint_incompatible_services:
        raise ValueError(
            "joint replay writes left_arm_joints; select a joint servo service or manual"
        )
    if command_space == "cartesian" and args.servo_service in cartesian_incompatible_services:
        raise ValueError(
            "cartesian replay writes left_arm_cart; select a Cartesian servo service or manual"
        )
    if command_space == "cartesian" and args.source == "action_cmd_backup":
        raise ValueError("cartesian replay supports --source action or state")
    if args.prepare_mode == "none" and args.servo_service != "manual":
        raise ValueError("--prepare-mode none cannot be combined with an automatic servo service")
    if args.prepare_mode in ("legacy_servo_only", "legacy_first"):
        if args.servo_service == "manual":
            args.servo_service = "vla"
        if args.servo_service != "vla":
            raise ValueError("legacy prepare modes are VLA joint replay only")
        args.prepare_mode = "servo_only" if args.prepare_mode == "legacy_servo_only" else "first"
    if args.prepare_mode == "first" and command_space not in ("auto", "joint"):
        raise ValueError("--prepare-mode first is only supported for joint replay")
    if args.prepare_mode in ("home", "first"):
        if args.servo_service == "manual" and command_space != "auto":
            args.servo_service = "vr" if command_space == "joint" else "rl"
    if args.servo_service != "manual" and args.prepare_mode == "manual":
        args.prepare_mode = "servo_only"
    return args


def parse_args() -> argparse.Namespace:
    parser = build_arg_parser()
    args = parser.parse_args()
    try:
        return validate_replay_args(args)
    except ValueError as exc:
        parser.error(str(exc))


def main() -> None:
    args = parse_args()
    selection = resolve_replay_selection(args)
    h5_path = selection.h5_path
    args.profile = selection.profile
    args.command_space = selection.command_space
    args.servo_service = selection.servo_service
    args = validate_replay_args(args)
    print(
        f"[replay_h5_rokae] recording_dir={selection.recording_dir} "
        f"h5={h5_path} align={selection.alignment} "
        f"profile={selection.profile or 'legacy-h5'} "
        f"profile_source={selection.profile_source} "
        f"command_space={args.command_space} "
        f"servo_service={args.servo_service} source={args.source}"
    )

    traj = load_trajectory(
        h5_path,
        source=args.source,
        fallback_frame_hz=args.fallback_frame_hz,
        command_space=args.command_space,
    )
    log_path, csv_path = open_logs(args.command_space)

    kbd_thread = threading.Thread(target=keyboard_listener_thread, daemon=True)
    kbd_thread.start()

    node = None

    try:
        node = H5ReplayNode(args, traj)
        node.log_info(f"log_path={log_path}")
        node.log_info(f"steps_csv={csv_path}")
        node.run_replay()
    except FileNotFoundError as exc:
        print(f"[replay_h5_rokae] backend shm is not ready: {exc}", file=sys.stderr)
        flog(f"backend shm is not ready: {exc}")
    except KeyboardInterrupt:
        trigger_stop()
    finally:
        try:
            if node is not None:
                node.close()
        finally:
            if args.servo_service != "manual" or args.prepare_mode in ("servo_only", "first"):
                try:
                    import rclpy
                    if rclpy.ok():
                        rclpy.shutdown()
                except Exception:  # noqa: BLE001
                    pass
            close_logs()


if __name__ == "__main__":
    main()
