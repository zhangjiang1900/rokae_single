#!/usr/bin/env python3
"""
Rokae single-arm VLA execution node with selectable joint/Cartesian contracts.

Pipeline:
    head/left/right camera (ROS) + arm/gripper state (shm) -> observation
    -> OpenPI policy server (websocket) -> action chunk (H, 8)
    -> joint:
         [q1..q7 rad, gripper] -> /arm/switch_servo_vla_joint -> shmArmIn.left_arm_joints
       cartesian:
         [x,y,z m, qw,qx,qy,qz, gripper]
         -> /arm/switch_servo_vla_cart -> shmArmIn.left_arm_cart
            [x,y,z mm, Rx,Ry,Rz deg]

The selected action space MUST match the policy checkpoint. Incompatible
action-space/servo combinations are rejected before ROS or shared memory starts.

Run order (separate terminals, env sourced via scripts/ros_setup.sh):
    1. ros2 run bridge bridge_node
    2. ros2 run rokae_arm rokae_arm_driver_node_ar5
    3. ros2 run driver effector_node
    4. ros2 run sampler_py rs_camera_node          (publishes /head, /left, /right color)
    5. OpenPI server (separate machine/env):
       uv run scripts/serve_policy.py policy:checkpoint \
         --policy.config=pi05_rokae_cartesian_image_lora_v1 \
         --policy.dir=/mnt/data/openpi_checkpoints/pi05_rokae_cartesian_image_lora_v1/rokae_cartesian_image_v1_official_clean/49999
    6. dry-run: python execute_openpi_rokae_v3.py --action-space cartesian --servo none
    7. motion: ROKAE_VLA_ALLOW_MOTION=1 python execute_openpi_rokae_v3.py \
         --action-space cartesian --servo rl

SAFETY: motion requires ROKAE_VLA_ALLOW_MOTION=1. The default Cartesian path
normalizes quaternion output, applies demonstration-envelope workspace bounds,
limits translation/rotation speed and command-feedback lead, rejects stale
inference, and disables the selected servo on every normal/exceptional exit.
"""

import ctypes
import csv
import datetime
import argparse
import math
import os
import pathlib
import sys
import threading
import time
from collections import deque

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage
from arm_common.srv import SetJoints, SwitchServo

import websocket_client_policy

_WORKSPACE_ROOT = pathlib.Path(__file__).resolve().parents[3]
_PERIOD_CONFIG_DIR = (
    _WORKSPACE_ROOT / "src" / "config" / "period_config"
)
if str(_PERIOD_CONFIG_DIR) not in sys.path:
    sys.path.insert(0, str(_PERIOD_CONFIG_DIR))

from period_config import load_period_config  # noqa: E402


PERIOD_CONFIG = load_period_config()

# ───────────────────────── configuration ─────────────────────────
SERVER_HOST = "127.0.0.1"
SERVER_PORT = 8000
PROMPT = "Pick up the object."

HEAD_TOPIC = "/head/color/image_raw/compressed"    # -> observation.images.top
LEFT_TOPIC = "/left/color/image_raw/compressed"    # -> observation.images.left
RIGHT_TOPIC = "/right/color/image_raw/compressed"  # -> observation.images.right

VLA_ACTION_PERIOD_S = PERIOD_CONFIG.vla.inference.action_period_s
CONTROL_HZ = 1.0 / VLA_ACTION_PERIOD_S
ACTIONS_PER_CHUNK = 5      # Receding-horizon chunk cache: execute first N actions, then re-infer.
CHUNK_QUEUE_MAX = 2        # Keep only fresh chunks; stale predictions are worse than no prediction.
ARM_DOF = 7
STATE_DIM = 8
ACTION_SPACES = ("joint", "cartesian")
SERVO_CHOICES = ("auto", "vla", "rl", "none")
SERVO_FOR_ACTION_SPACE = {"joint": "vla", "cartesian": "rl"}
SERVO_SERVICE = {
    "vla": "/arm/switch_servo_vla_joint",
    "rl": "/arm/switch_servo_vla_cart",
}
MOTION_AUTH_ENV = "ROKAE_VLA_ALLOW_MOTION"
FILTER_LIMIT_DIVISOR = 4.0 # VR used /4; lower value is faster, e.g. /2.
FILTER_TAU = 0.5           # First-order target velocity tau; lower value follows raw target faster.
JOINT_RANGE_RAD = 1.0      # RL reference: clamp absolute targets to home +/- 1 rad.

# Bottle RL physical execution limits, converted continuously at the selected
# servo write period. Cartesian OpenPI actions remain absolute targets.
CARTESIAN_MAX_LINEAR_SPEED_M_S = 0.10
CARTESIAN_MAX_ROTATION_SPEED_DEG_S = 10.0
CARTESIAN_MAX_COMMAND_FEEDBACK_GAP_M = 0.040
INFERENCE_STALE_TIMEOUT_S = 1.0
CAMERA_MAX_AGE_S = 0.10
CAMERA_MAX_SKEW_S = 0.10
QUATERNION_EPS = 1e-8

# Demonstration envelope from record_data/2026-07-27 state+action positions,
# rounded outward by roughly 10-15 mm. Override only with calibrated bounds.
CARTESIAN_WORKSPACE_MIN_M = np.array([0.39, -0.10, 0.18], dtype=np.float64)
CARTESIAN_WORKSPACE_MAX_M = np.array([0.58, 0.12, 0.51], dtype=np.float64)

# ── file logging: tee key lines to logs/vla_<ts>.log under the repo root ──
LOG_DIR = pathlib.Path(__file__).resolve().parents[3] / "logs"

# ── start-of-run homing: move to a fixed pose via /arm/set_joint, then settle ──
# Exact SetJoint Home used by bottle_insertion/run_actor.sh through
# examples/experiments/rokae_grasp/config.py.
HOME_JOINTS_DEG = [0.0, 22.0, 0.0, 97.0, 0.0, 0.0, 0.0]
HOME_SETTLE_SEC = 2.0

# shm marks (ftok proj_id): BASE 2178 + compat offset 14, in data_center.h declaration order.
# Verify against src/arm/src/share_memory/data_center.cpp if motion looks wrong.
SHM_FTOK_PATH = b"/home"
MARK_ARM_IN = 2192
MARK_ARM_OUT = 2193
MARK_GRIPPER_IN = 2196
MARK_GRIPPER_OUT = 2197

# Gripper (matches HIL-SERL and the recorded demonstrations):
#   - driver reads dc.shmGripperIn.gripper[0]  -> clamp_binary_gripper(v)=v>=0.5?1:0  -> *ctrl_to_tgt
#     so we MUST write shmGripperIn (NOT effectorCtrl); 0.5 is the binarization threshold.
#   - convention: 0 = OPEN, 1 = CLOSED.
#   - dc.shmGripperOut.gripper[0] is already exactly {0,1} -> use directly as state[7].
GRIPPER_THRESHOLD = 0.5
GRIPPER_OPEN = 0.0
GRIPPER_CLOSE = 1.0

BRINGUP_CHECKLIST = """
[ ] First run uses --servo none; inspect policy chunks without any shm writes
[ ] Motion run has explicit ROKAE_VLA_ALLOW_MOTION=1
[ ] --action-space matches the served checkpoint
[ ] joint uses --servo vla; cartesian uses --servo rl
[ ] This node disables both servo services before SetJoint Home
[ ] arm driver / effector / cameras up; openpi server up on SERVER_PORT
[ ] HOME_JOINTS_DEG=[0,22,0,97,0,0,0] is clear of obstacles
[ ] Cartesian workspace/velocity/rotation limits are appropriate for this setup
[ ] gripper: 0=open / 1=closed; confirm physically
[ ] first powered run: hand on e-stop
"""

# ───────────────────────── file logging ─────────────────────────
_LOG_FH = None
_STEP_CSV_FH = None
_STEP_CSV_WR = None
_CHUNK_CSV_FH = None
_CHUNK_CSV_WR = None
_CSV_LOCK = threading.Lock()


def _vector_cols(prefix: str) -> list[str]:
    return [f"{prefix}_{index}" for index in range(STATE_DIM)]


def open_log(action_space: str) -> pathlib.Path:
    """Open logs/vla_<timestamp>.log plus CSV traces for post-run motion analysis."""
    global _LOG_FH, _STEP_CSV_FH, _STEP_CSV_WR, _CHUNK_CSV_FH, _CHUNK_CSV_WR
    LOG_DIR.mkdir(parents=True, exist_ok=True)
    stem = f"vla_{action_space}_" + datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    path = LOG_DIR / f"{stem}.log"
    _LOG_FH = open(path, "a", buffering=1)

    _STEP_CSV_FH = open(LOG_DIR / f"{stem}_steps.csv", "a", buffering=1, newline="")
    _STEP_CSV_WR = csv.writer(_STEP_CSV_FH)
    _STEP_CSV_WR.writerow([
        "wall_time",
        "mono_time",
        "action_space",
        "step",
        "mode",
        "source",
        "chunk_t0",
        "chunk_age",
        "ensemble_depth",
        "ensemble_weight_max",
        "ensemble_weight_min",
        "action_index",
        "write_count",
        "raw_action_gripper",
        "cmd_gripper",
        "actual_gripper",
        "translation_gap_m",
        "rotation_gap_deg",
        "safety_limited",
        *_vector_cols("raw"),
        *_vector_cols("command"),
        *_vector_cols("actual"),
    ])

    _CHUNK_CSV_FH = open(LOG_DIR / f"{stem}_chunks.csv", "a", buffering=1, newline="")
    _CHUNK_CSV_WR = csv.writer(_CHUNK_CSV_FH)
    _CHUNK_CSV_WR.writerow([
        "wall_time",
        "action_space",
        "chunk_id",
        "obs_step",
        "infer_ms",
        "k",
        "obs_gripper",
        "target_gripper",
        "target_delta_gripper",
        *_vector_cols("target"),
        *_vector_cols("observation"),
    ])
    return path


def flog(msg: str) -> None:
    if _LOG_FH is not None:
        _LOG_FH.write(datetime.datetime.now().strftime("%H:%M:%S.%f")[:-3] + "  " + msg + "\n")


def _now_iso() -> str:
    return datetime.datetime.now().isoformat(timespec="milliseconds")


def record_step_csv(
    *,
    action_space,
    step,
    mode,
    source,
    chunk_t0,
    chunk_age,
    action_index,
    write_count,
    raw_action,
    command_state,
    actual_state,
    translation_gap_m="",
    rotation_gap_deg="",
    safety_limited=False,
) -> None:
    if _STEP_CSV_WR is None:
        return
    raw_action = np.asarray(raw_action, dtype=np.float64).reshape(-1)[:STATE_DIM]
    command_state = np.asarray(command_state, dtype=np.float64).reshape(-1)[:STATE_DIM]
    actual_state = np.asarray(actual_state, dtype=np.float64).reshape(-1)[:STATE_DIM]
    with _CSV_LOCK:
        _STEP_CSV_WR.writerow([
            _now_iso(),
            f"{time.monotonic():.6f}",
            action_space,
            step,
            mode,
            source,
            chunk_t0,
            chunk_age,
            1,
            1.0,
            1.0,
            action_index,
            write_count,
            f"{raw_action[7]:.9f}",
            f"{command_state[7]:.9f}",
            f"{actual_state[7]:.9f}",
            translation_gap_m,
            rotation_gap_deg,
            int(bool(safety_limited)),
            *[f"{v:.9f}" for v in raw_action],
            *[f"{v:.9f}" for v in command_state],
            *[f"{v:.9f}" for v in actual_state],
        ])


def record_chunk_csv(action_space: str, chunk_id: int, obs_step: int, infer_ms: float,
                     obs_state: np.ndarray, chunk: np.ndarray) -> None:
    if _CHUNK_CSV_WR is None:
        return
    obs_state = np.asarray(obs_state, dtype=np.float64).reshape(-1)[:STATE_DIM]
    obs_gripper = float(obs_state[7])
    chunk = np.asarray(chunk, dtype=np.float64)
    if chunk.ndim == 1:
        chunk = chunk[None, :]
    with _CSV_LOCK:
        for k, action in enumerate(chunk):
            target = np.asarray(action, dtype=np.float64).reshape(-1)[:STATE_DIM]
            target_gripper = float(target[7])
            _CHUNK_CSV_WR.writerow([
                _now_iso(),
                action_space,
                chunk_id,
                obs_step,
                f"{infer_ms:.3f}",
                k,
                obs_gripper,
                target_gripper,
                target_gripper - obs_gripper,
                *[f"{v:.9f}" for v in target],
                *[f"{v:.9f}" for v in obs_state],
            ])


def close_log() -> None:
    global _LOG_FH, _STEP_CSV_FH, _STEP_CSV_WR, _CHUNK_CSV_FH, _CHUNK_CSV_WR
    for fh in (_STEP_CSV_FH, _CHUNK_CSV_FH):
        if fh is not None:
            fh.close()
    _STEP_CSV_FH = None
    _STEP_CSV_WR = None
    _CHUNK_CSV_FH = None
    _CHUNK_CSV_WR = None
    if _LOG_FH is not None:
        _LOG_FH.close()
        _LOG_FH = None


def log_info(node, msg: str) -> None:
    """Mirror an info line to both the ROS logger (terminal) and the logfile."""
    node.get_logger().info(msg)
    flog(msg)


def normalize_quat_wxyz(quaternion: np.ndarray) -> np.ndarray:
    """Normalize a wxyz quaternion and use the training-time qw>=0 representation."""
    quat = np.asarray(quaternion, dtype=np.float64).reshape(4)
    norm = float(np.linalg.norm(quat))
    if not np.all(np.isfinite(quat)) or not math.isfinite(norm) or norm <= QUATERNION_EPS:
        raise ValueError(f"invalid wxyz quaternion: {quat}")
    quat = quat / norm
    if quat[0] < 0.0:
        quat = -quat
    elif abs(quat[0]) <= QUATERNION_EPS:
        vector_index = int(np.argmax(np.abs(quat[1:]))) + 1
        if quat[vector_index] < 0.0:
            quat = -quat
    return quat


def quat_wxyz_to_matrix(quaternion: np.ndarray) -> np.ndarray:
    w, x, y, z = normalize_quat_wxyz(quaternion)
    return np.array(
        [
            [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)],
            [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)],
            [2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)],
        ],
        dtype=np.float64,
    )


def rpy_to_matrix(rpy_rad: np.ndarray) -> np.ndarray:
    """Convert static XYZ roll/pitch/yaw to a rotation matrix."""
    roll, pitch, yaw = np.asarray(rpy_rad, dtype=np.float64).reshape(3)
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


def matrix_to_rpy(matrix: np.ndarray) -> np.ndarray:
    """Return static XYZ RPY, matching Rokae Utils and the Cartesian driver."""
    rotation = np.asarray(matrix, dtype=np.float64).reshape(3, 3)
    r00, r10, r20 = rotation[0, 0], rotation[1, 0], rotation[2, 0]
    r01, r11 = rotation[0, 1], rotation[1, 1]
    r21, r22 = rotation[2, 1], rotation[2, 2]
    pitch = math.atan2(-r20, math.sqrt(r00 * r00 + r10 * r10))
    if abs(pitch) > (math.pi / 2.0 - 1e-12):
        yaw = math.atan2(-r01, r11)
        roll = 0.0
    else:
        roll = math.atan2(r21, r22)
        yaw = math.atan2(r10, r00)
    return np.array([roll, pitch, yaw], dtype=np.float64)


def matrix_to_quat_wxyz(matrix: np.ndarray) -> np.ndarray:
    rotation = np.asarray(matrix, dtype=np.float64).reshape(3, 3)
    trace = float(np.trace(rotation))
    if trace > 0.0:
        scale = math.sqrt(trace + 1.0) * 2.0
        quat = np.array(
            [
                0.25 * scale,
                (rotation[2, 1] - rotation[1, 2]) / scale,
                (rotation[0, 2] - rotation[2, 0]) / scale,
                (rotation[1, 0] - rotation[0, 1]) / scale,
            ],
            dtype=np.float64,
        )
    elif rotation[0, 0] > rotation[1, 1] and rotation[0, 0] > rotation[2, 2]:
        scale = math.sqrt(1.0 + rotation[0, 0] - rotation[1, 1] - rotation[2, 2]) * 2.0
        quat = np.array(
            [
                (rotation[2, 1] - rotation[1, 2]) / scale,
                0.25 * scale,
                (rotation[0, 1] + rotation[1, 0]) / scale,
                (rotation[0, 2] + rotation[2, 0]) / scale,
            ],
            dtype=np.float64,
        )
    elif rotation[1, 1] > rotation[2, 2]:
        scale = math.sqrt(1.0 + rotation[1, 1] - rotation[0, 0] - rotation[2, 2]) * 2.0
        quat = np.array(
            [
                (rotation[0, 2] - rotation[2, 0]) / scale,
                (rotation[0, 1] + rotation[1, 0]) / scale,
                0.25 * scale,
                (rotation[1, 2] + rotation[2, 1]) / scale,
            ],
            dtype=np.float64,
        )
    else:
        scale = math.sqrt(1.0 + rotation[2, 2] - rotation[0, 0] - rotation[1, 1]) * 2.0
        quat = np.array(
            [
                (rotation[1, 0] - rotation[0, 1]) / scale,
                (rotation[0, 2] + rotation[2, 0]) / scale,
                (rotation[1, 2] + rotation[2, 1]) / scale,
                0.25 * scale,
            ],
            dtype=np.float64,
        )
    return normalize_quat_wxyz(quat)


def slerp_wxyz(start: np.ndarray, target: np.ndarray, alpha: float) -> np.ndarray:
    """Shortest-path unit-quaternion interpolation."""
    q0 = normalize_quat_wxyz(start)
    q1 = normalize_quat_wxyz(target)
    dot = float(np.dot(q0, q1))
    if dot < 0.0:
        q1 = -q1
        dot = -dot
    dot = float(np.clip(dot, -1.0, 1.0))
    weight = float(np.clip(alpha, 0.0, 1.0))
    if dot > 0.9995:
        return normalize_quat_wxyz(q0 + weight * (q1 - q0))
    theta = math.acos(dot)
    sin_theta = math.sin(theta)
    return normalize_quat_wxyz(
        math.sin((1.0 - weight) * theta) / sin_theta * q0
        + math.sin(weight * theta) / sin_theta * q1
    )


def quaternion_distance_rad(start: np.ndarray, target: np.ndarray) -> float:
    q0 = normalize_quat_wxyz(start)
    q1 = normalize_quat_wxyz(target)
    dot = abs(float(np.dot(q0, q1)))
    return 2.0 * math.acos(float(np.clip(dot, -1.0, 1.0)))


def cartesian_policy_state_from_mm_deg(cart_mm_deg: np.ndarray, gripper: float) -> np.ndarray:
    """Convert driver [mm, RPY deg] feedback to policy [m, wxyz, gripper]."""
    cart = np.asarray(cart_mm_deg, dtype=np.float64).reshape(6)
    if not np.all(np.isfinite(cart)):
        raise ValueError(f"non-finite Cartesian feedback: {cart}")
    quaternion = matrix_to_quat_wxyz(rpy_to_matrix(np.radians(cart[3:])))
    return np.concatenate([cart[:3] / 1000.0, quaternion, [float(gripper)]])


def cartesian_mm_deg_from_policy_state(state: np.ndarray) -> np.ndarray:
    """Convert policy [m, wxyz, gripper] to driver [mm, RPY deg]."""
    state = np.asarray(state, dtype=np.float64).reshape(-1)
    if state.shape[0] < STATE_DIM or not np.all(np.isfinite(state[:STATE_DIM])):
        raise ValueError(f"invalid Cartesian policy state: {state}")
    quaternion = normalize_quat_wxyz(state[3:7])
    return np.concatenate(
        [state[:3] * 1000.0, np.degrees(matrix_to_rpy(quat_wxyz_to_matrix(quaternion)))]
    )


class ArmVelPlannerPy:
    """Python port of src/system/src/motion/arm_vel_planner.hpp."""

    def __init__(self, max_velocity: float, max_acceleration: float,
                 max_jerk: float, tau: float, period: float):
        self.max_velocity = self._positive(max_velocity, 1.2)
        self.max_acceleration = self._positive(max_acceleration, 6.0)
        self.max_jerk = self._positive(max_jerk, 200.0)
        self.tau = self._positive(tau, 0.03)
        self.period = self._positive(period, 0.001)
        self.min_stop_velocity = max(self.max_velocity * 0.02, 1e-3)
        self.pos = 0.0
        self.vel = 0.0
        self.acc = 0.0
        self.initialized = False

    @staticmethod
    def _positive(value: float, fallback: float) -> float:
        return float(value) if math.isfinite(float(value)) and float(value) > 0.0 else fallback

    def reset(self, current: float) -> None:
        self.pos = float(current) if math.isfinite(float(current)) else 0.0
        self.vel = 0.0
        self.acc = 0.0
        self.initialized = True

    def update(self, target: float, current: float = math.nan) -> float:
        if not self.initialized:
            self.reset(current if math.isfinite(float(current)) else target)
        if not math.isfinite(float(target)):
            return self.pos

        target = float(target)
        err = target - self.pos
        if abs(err) <= 1e-4 and abs(self.vel) <= 2e-3 and abs(self.acc) <= 1e-2:
            self.pos = target
            self.vel = 0.0
            self.acc = 0.0
            return self.pos

        desired_velocity = err / self.tau
        desired_velocity = float(np.clip(desired_velocity, -self.max_velocity, self.max_velocity))
        braking_speed = math.sqrt(max(0.0, 2.0 * self.max_acceleration * abs(err)))
        desired_velocity = math.copysign(min(abs(desired_velocity), braking_speed), desired_velocity)

        desired_acceleration = (desired_velocity - self.vel) / self.period
        desired_acceleration = float(np.clip(
            desired_acceleration, -self.max_acceleration, self.max_acceleration))

        max_acc_step = self.max_jerk * self.period
        self.acc += float(np.clip(desired_acceleration - self.acc, -max_acc_step, max_acc_step))
        self.acc = float(np.clip(self.acc, -self.max_acceleration, self.max_acceleration))

        self.vel += self.acc * self.period
        self.vel = float(np.clip(self.vel, -self.max_velocity, self.max_velocity))
        self.pos += self.vel * self.period

        remain = target - self.pos
        if (err > 0.0 and remain <= 0.0) or (err < 0.0 and remain >= 0.0):
            self.pos = target
            self.vel = 0.0
            self.acc = 0.0
            return self.pos

        stop_distance = abs(self.vel) * abs(self.vel) / (2.0 * self.max_acceleration)
        if abs(remain) <= stop_distance and abs(self.vel) <= self.min_stop_velocity:
            self.pos = target
            self.vel = 0.0
            self.acc = 0.0
        return self.pos


def make_vr_joint_filters(actual_joints_rad: np.ndarray, *,
                          limit_divisor: float,
                          tau: float,
                          period: float) -> list[ArmVelPlannerPy]:
    vmax_deg = [175.0, 175.0, 270.0, 270.0, 240.0, 240.0, 240.0]
    amax_deg = [1300.0, 1000.0, 2500.0, 2500.0, 5000.0, 5000.0, 5000.0]
    jmax_deg = [13000.0, 10000.0, 20000.0, 20000.0, 40000.0, 40000.0, 40000.0]
    limit_divisor = max(0.1, float(limit_divisor))
    tau = max(0.02, float(tau))
    filters: list[ArmVelPlannerPy] = []
    for i in range(ARM_DOF):
        planner = ArmVelPlannerPy(
            max_velocity=math.radians(vmax_deg[i] / limit_divisor),
            max_acceleration=math.radians(amax_deg[i] / limit_divisor),
            max_jerk=math.radians(jmax_deg[i] / limit_divisor),
            tau=tau,
            period=period,
        )
        planner.reset(float(actual_joints_rad[i]))
        filters.append(planner)
    return filters


def filter_action(raw_action: np.ndarray, actual_joints_rad: np.ndarray,
                  filters: list[ArmVelPlannerPy]) -> np.ndarray:
    action = np.asarray(raw_action, dtype=np.float64).copy()
    for i in range(ARM_DOF):
        action[i] = filters[i].update(float(action[i]), float(actual_joints_rad[i]))
    return action


class CartesianCommandFilter:
    """Rate- and feedback-limited absolute Cartesian command filter."""

    def __init__(
        self,
        initial_state: np.ndarray,
        *,
        period: float,
        workspace_min_m: np.ndarray,
        workspace_max_m: np.ndarray,
        max_linear_speed_m_s: float,
        max_rotation_speed_deg_s: float,
        max_feedback_gap_m: float,
    ):
        initial = np.asarray(initial_state, dtype=np.float64).reshape(-1)
        if initial.shape[0] < STATE_DIM or not np.all(np.isfinite(initial[:STATE_DIM])):
            raise ValueError(f"invalid initial Cartesian state: {initial}")
        initial = initial[:STATE_DIM].copy()
        initial[3:7] = normalize_quat_wxyz(initial[3:7])
        self.command = initial
        self.period = float(period)
        self.workspace_min_m = np.asarray(workspace_min_m, dtype=np.float64).reshape(3)
        self.workspace_max_m = np.asarray(workspace_max_m, dtype=np.float64).reshape(3)
        self.max_linear_step_m = float(max_linear_speed_m_s) * self.period
        self.max_rotation_step_rad = math.radians(float(max_rotation_speed_deg_s)) * self.period
        self.max_feedback_gap_m = float(max_feedback_gap_m)
        if (
            not math.isfinite(self.period)
            or self.period <= 0.0
            or not np.all(np.isfinite(self.workspace_min_m))
            or not np.all(np.isfinite(self.workspace_max_m))
            or np.any(self.workspace_min_m >= self.workspace_max_m)
            or not math.isfinite(self.max_linear_step_m)
            or self.max_linear_step_m <= 0.0
            or not math.isfinite(self.max_rotation_step_rad)
            or self.max_rotation_step_rad <= 0.0
            or not math.isfinite(self.max_feedback_gap_m)
            or self.max_feedback_gap_m <= 0.0
        ):
            raise ValueError("invalid Cartesian filter limits")

    def _limit_feedback_lead(
        self,
        feedback_position_m: np.ndarray,
        requested_delta_m: np.ndarray,
    ) -> tuple[np.ndarray, bool]:
        """Mirror the RL command-feedback lead limiter without snapping backward."""
        feedback = np.asarray(feedback_position_m, dtype=np.float64).reshape(3)
        delta = np.asarray(requested_delta_m, dtype=np.float64).reshape(3)
        lead = self.command[:3] - feedback
        gap_before = float(np.linalg.norm(lead))
        gap_proposed = float(np.linalg.norm(lead + delta))
        tolerance = max(1e-12, self.max_feedback_gap_m * 1e-12)
        if float(np.dot(delta, delta)) <= np.finfo(np.float64).eps:
            return delta, False
        if gap_before >= self.max_feedback_gap_m - tolerance:
            return np.zeros(3, dtype=np.float64), True
        if gap_proposed <= self.max_feedback_gap_m + tolerance:
            return delta, False

        quadratic = float(np.dot(delta, delta))
        linear = 2.0 * float(np.dot(lead, delta))
        constant = float(np.dot(lead, lead) - self.max_feedback_gap_m**2)
        discriminant = max(0.0, linear * linear - 4.0 * quadratic * constant)
        sqrt_discriminant = math.sqrt(discriminant)
        roots = (
            (-linear - sqrt_discriminant) / (2.0 * quadratic),
            (-linear + sqrt_discriminant) / (2.0 * quadratic),
        )
        valid = [root for root in roots if -tolerance <= root <= 1.0 + tolerance]
        alpha = float(np.clip(max(valid, default=0.0), 0.0, 1.0))
        return delta * alpha, True

    def update(
        self,
        raw_action: np.ndarray,
        actual_state: np.ndarray,
    ) -> tuple[np.ndarray, dict]:
        target = np.asarray(raw_action, dtype=np.float64).reshape(-1)
        actual = np.asarray(actual_state, dtype=np.float64).reshape(-1)
        if target.shape[0] < STATE_DIM or not np.all(np.isfinite(target[:STATE_DIM])):
            raise ValueError(f"invalid Cartesian action: {target}")
        if actual.shape[0] < STATE_DIM or not np.all(np.isfinite(actual[:STATE_DIM])):
            raise ValueError(f"invalid Cartesian feedback: {actual}")
        target = target[:STATE_DIM].copy()
        actual = actual[:STATE_DIM].copy()
        target[3:7] = normalize_quat_wxyz(target[3:7])
        actual[3:7] = normalize_quat_wxyz(actual[3:7])

        limited = False
        clipped_position = np.clip(
            target[:3], self.workspace_min_m, self.workspace_max_m
        )
        if not np.allclose(clipped_position, target[:3], atol=0.0, rtol=0.0):
            limited = True
        requested_translation = clipped_position - self.command[:3]
        translation_norm = float(np.linalg.norm(requested_translation))
        if translation_norm > self.max_linear_step_m:
            requested_translation *= self.max_linear_step_m / translation_norm
            limited = True
        requested_translation, feedback_limited = self._limit_feedback_lead(
            actual[:3], requested_translation
        )
        limited = limited or feedback_limited
        next_position = self.command[:3] + requested_translation

        rotation_distance = quaternion_distance_rad(self.command[3:7], target[3:7])
        rotation_alpha = 1.0
        if rotation_distance > self.max_rotation_step_rad:
            rotation_alpha = self.max_rotation_step_rad / rotation_distance
            limited = True
        next_quaternion = slerp_wxyz(
            self.command[3:7], target[3:7], rotation_alpha
        )
        next_gripper = (
            GRIPPER_CLOSE if target[7] >= GRIPPER_THRESHOLD else GRIPPER_OPEN
        )
        self.command = np.concatenate(
            [next_position, next_quaternion, [next_gripper]]
        )
        return self.command.copy(), {
            "translation_gap_m": float(np.linalg.norm(self.command[:3] - actual[:3])),
            "rotation_gap_deg": math.degrees(
                quaternion_distance_rad(self.command[3:7], actual[3:7])
            ),
            "safety_limited": limited,
        }


# ───────────────────────── ctypes shared memory ─────────────────────────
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
    """Triple-buffered shm channel, same layout/protocol as wheel_utils shareMemClass:
    [pos:int32][heartBeat:int32][data * 3]. Supports read (latest slot) and set (write next)."""

    def __init__(self, proj_id: int, data_cls):
        self.data_cls = data_cls
        self.data_size = ctypes.sizeof(data_cls)
        shm_size = 8 + self.data_size * 3
        key = _libc.ftok(SHM_FTOK_PATH, proj_id)
        if key == -1:
            raise OSError(ctypes.get_errno(), f"ftok failed proj_id={proj_id}")
        shmid = _libc.shmget(key, shm_size, 0o666)
        if shmid == -1:
            raise OSError(ctypes.get_errno(), f"shmget failed proj_id={proj_id} (is the C++ side running?)")
        addr = _libc.shmat(shmid, None, 0)
        if not addr or addr == ctypes.c_void_p(-1).value:
            raise OSError(ctypes.get_errno(), f"shmat failed proj_id={proj_id}")
        self.addr = int(addr)

    def read(self):
        slot = ctypes.c_int.from_address(self.addr).value % 3
        raw = ctypes.string_at(self.addr + 8 + self.data_size * slot, self.data_size)
        return self.data_cls.from_buffer_copy(raw)

    def set(self, data) -> None:
        """Write `data` into the next slot then publish it (matches C++ shareMemClass::set)."""
        pos_ptr = ctypes.c_int.from_address(self.addr)
        hb_ptr = ctypes.c_int.from_address(self.addr + 4)
        nxt = (pos_ptr.value + 1) % 3
        ctypes.memmove(self.addr + 8 + self.data_size * nxt, ctypes.addressof(data), self.data_size)
        pos_ptr.value = nxt
        hb_ptr.value = hb_ptr.value + 1

    def close(self):
        if getattr(self, "addr", None):
            _libc.shmdt(ctypes.c_void_p(self.addr))
            self.addr = None


# ───────────────────────── VLA node ─────────────────────────
class RokaeVLANode(Node):
    def __init__(self, args):
        super().__init__("rokae_vla")
        self.args = args
        self.action_space = args.action_space
        self.servo_name = args.resolved_servo
        self.motion_enabled = self.servo_name != "none"
        self.action_period_s = PERIOD_CONFIG.vla.inference.action_period_s
        self.write_period_s = (
            PERIOD_CONFIG.vla.inference.joint_writer_period_s
            if self.action_space == "joint"
            else PERIOD_CONFIG.vla.inference.cart_writer_period_s
        )
        self.log_every_steps = max(1, int(round(1.0 / self.write_period_s)))
        self._lock = threading.Lock()
        self.latest_head_image = None
        self.latest_left_image = None
        self.latest_right_image = None
        self.latest_head_time = None
        self.latest_left_time = None
        self.latest_right_time = None
        self.step = 0   # control-loop step index; the inference thread tags chunks with it
        self.write_count = 0
        self.chunk_id = 0
        self._chunk_id_lock = threading.Lock()
        self.active_chunk_id = None
        self.active_chunk_t0 = None
        self.active_chunk_infer_ms = 0.0
        self.last_cmd_rad = None
        self.servo_engaged = False

        qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                         history=HistoryPolicy.KEEP_LAST, depth=2)
        self.create_subscription(CompressedImage, HEAD_TOPIC,
                                 self.head_cam_callback, qos)
        self.create_subscription(CompressedImage, LEFT_TOPIC,
                                 self.left_cam_callback, qos)
        self.create_subscription(CompressedImage, RIGHT_TOPIC,
                                 self.right_cam_callback, qos)

        # shm: read actual state from *Out, write command to *In
        self.arm_out = ShmChannel(MARK_ARM_OUT, ArmStruct)
        self.arm_in = ShmChannel(MARK_ARM_IN, ArmStruct)
        self.grip_out = ShmChannel(MARK_GRIPPER_OUT, GripperStruct)
        self.grip_in = ShmChannel(MARK_GRIPPER_IN, GripperStruct)

        # Keep both clients so startup/exit can fail closed across servo modes.
        self.set_joint_cli = self.create_client(SetJoints, "/arm/set_joint")
        self.switch_servo_clients = {
            name: self.create_client(SwitchServo, service)
            for name, service in SERVO_SERVICE.items()
        }

        self.get_logger().info(
            f"connecting openpi server {args.server_host}:{args.server_port}"
        )
        self.policy = websocket_client_policy.WebsocketClientPolicy(
            host=args.server_host, port=args.server_port
        )
        self.get_logger().info(
            "openpi connected; action_space=%s servo=%s motion=%s "
            "action_period_s=%.12f write_period_s=%.12f execute=%d/chunk"
            % (
                self.action_space,
                self.servo_name,
                self.motion_enabled,
                self.action_period_s,
                self.write_period_s,
                ACTIONS_PER_CHUNK,
            )
        )
        self.get_logger().warn("BRINGUP CHECKLIST:\n" + BRINGUP_CHECKLIST)

    def next_chunk_id(self) -> int:
        with self._chunk_id_lock:
            self.chunk_id += 1
            return self.chunk_id

    # ── camera ──
    def _decode_img(self, msg):
        img = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)
        if img is None:
            return None
        img = cv2.resize(img, (640, 480), interpolation=cv2.INTER_AREA)
        return cv2.cvtColor(img, cv2.COLOR_BGR2RGB)

    def head_cam_callback(self, msg):
        img = self._decode_img(msg)
        if img is None:
            return
        received_at = time.monotonic()
        with self._lock:
            self.latest_head_image = img
            self.latest_head_time = received_at
        if not hasattr(self, "_head_logged"):
            self._head_logged = True
            log_info(self, "Head camera image received")

    def left_cam_callback(self, msg):
        img = self._decode_img(msg)
        if img is None:
            return
        received_at = time.monotonic()
        with self._lock:
            self.latest_left_image = img
            self.latest_left_time = received_at
        if not hasattr(self, "_left_logged"):
            self._left_logged = True
            log_info(self, "Left camera image received")

    def right_cam_callback(self, msg):
        img = self._decode_img(msg)
        if img is None:
            return
        received_at = time.monotonic()
        with self._lock:
            self.latest_right_image = img
            self.latest_right_time = received_at
        if not hasattr(self, "_right_logged"):
            self._right_logged = True
            log_info(self, "Right camera image received")

    def read_state(self):
        arm = self.arm_out.read()
        grip = self.grip_out.read()
        g = 1.0 if float(grip.gripper[0]) >= GRIPPER_THRESHOLD else 0.0
        if self.action_space == "joint":
            joints = np.array(arm.left_arm_joints[:ARM_DOF], dtype=np.float64)
            state = np.concatenate([joints, [g]])
        else:
            state = cartesian_policy_state_from_mm_deg(
                np.asarray(arm.left_arm_cart[:6], dtype=np.float64), g
            )
        if state.shape != (STATE_DIM,) or not np.all(np.isfinite(state)):
            raise RuntimeError(
                f"invalid {self.action_space} observation state: {state}"
            )
        return state.astype(np.float32)

    def build_observation(self):
        with self._lock:
            head = self.latest_head_image
            left = self.latest_left_image
            right = self.latest_right_image
            camera_times = (
                self.latest_head_time,
                self.latest_left_time,
                self.latest_right_time,
            )
        missing_images = head is None or left is None or right is None
        missing_times = any(value is None for value in camera_times)
        now = time.monotonic()
        stale = (
            not missing_times
            and now - min(camera_times) > self.args.camera_max_age_s
        )
        skewed = (
            not missing_times
            and max(camera_times) - min(camera_times) > self.args.camera_max_skew_s
        )
        if missing_images or missing_times or stale or skewed:
            if not hasattr(self, "_missing_log_counter"):
                self._missing_log_counter = 0
            self._missing_log_counter += 1
            if self._missing_log_counter % 60 == 0:
                missing = []
                if head is None:
                    missing.append("HEAD_IMAGE")
                if left is None:
                    missing.append("LEFT_IMAGE")
                if right is None:
                    missing.append("RIGHT_IMAGE")
                if stale:
                    missing.append(
                        f"STALE_CAMERA age={now - min(camera_times):.3f}s"
                    )
                if skewed:
                    missing.append(
                        f"CAMERA_SKEW={max(camera_times) - min(camera_times):.3f}s"
                    )
                self.get_logger().warn("Missing inputs: " + ", ".join(missing))
            return None
        return {
            "observation/state": self.read_state(),
            "observation/images/top": head,
            "observation/images/left": left,
            "observation/images/right": right,
            "prompt": PROMPT,
        }

    # ── generic blocking service call (the bg spin thread fills the future) ──
    def _call(self, cli, req, name, timeout=30.0):
        if not cli.wait_for_service(timeout_sec=5.0):
            self.get_logger().error(f"{name} unavailable (is the arm driver up?)")
            return None
        fut = cli.call_async(req)
        t0 = time.monotonic()
        while not fut.done() and time.monotonic() - t0 < timeout:
            time.sleep(0.05)
        if not fut.done():
            self.get_logger().error(f"{name} timed out")
            return None
        return fut.result()

    def go_home(self) -> bool:
        """Planned move to HOME_JOINTS_DEG via /arm/set_joint (servo must be OFF here)."""
        req = SetJoints.Request()
        req.key = 0
        req.start = True
        # /arm/set_joint expects DEGREES (the driver does deg2rad internally) — send as-is.
        req.joints_left = [float(d) for d in HOME_JOINTS_DEG]
        req.joints_right = [0.0] * ARM_DOF
        req.zone = 0.0
        self.get_logger().info(f"homing to {HOME_JOINTS_DEG} deg via /arm/set_joint ...")
        res = self._call(self.set_joint_cli, req, "/arm/set_joint")
        if res is None:
            return False
        self.get_logger().info(f"home result: success={res.success} msg='{res.message}'")
        return bool(res.success)

    def hold_current_in_shm(self) -> None:
        """Prime the selected command channel from live feedback."""
        actual = self.arm_out.read()
        try:
            cmd = self.arm_in.read()
        except Exception:  # noqa: BLE001
            cmd = ArmStruct()
        if self.action_space == "joint":
            values = np.asarray(actual.left_arm_joints[:ARM_DOF], dtype=np.float64)
            if not np.all(np.isfinite(values)):
                raise RuntimeError(f"cannot prime non-finite joint feedback: {values}")
            for i, value in enumerate(values):
                cmd.left_arm_joints[i] = float(value)
        else:
            values = np.asarray(actual.left_arm_cart[:6], dtype=np.float64)
            if not np.all(np.isfinite(values)):
                raise RuntimeError(
                    f"cannot prime non-finite Cartesian feedback: {values}"
                )
            for i, value in enumerate(values):
                cmd.left_arm_cart[i] = float(value)
            cmd.elbow_left_enabled = False
        self.arm_in.set(cmd)

    def set_gripper(self, value: float) -> None:
        """Write a binary gripper command: 0=open, 1=closed."""
        if not self.motion_enabled:
            return
        g = GripperStruct()
        g.gripper[0] = float(value)
        g.gripper[1] = 0.0
        self.grip_in.set(g)

    def switch_servo(self, servo_name: str, on: bool) -> bool:
        if servo_name not in SERVO_SERVICE:
            raise ValueError(f"unknown servo {servo_name!r}")
        service = SERVO_SERVICE[servo_name]
        req = SwitchServo.Request()
        req.servo_mode = bool(on)
        self.get_logger().info(
            f"switching servo {servo_name} {'ON' if on else 'OFF'} via {service} ..."
        )
        res = self._call(
            self.switch_servo_clients[servo_name], req, service, timeout=10.0
        )
        if res is None:
            return False
        success = bool(getattr(res, "success", False))
        message = getattr(res, "message", "")
        self.get_logger().info(
            f"{service}(servo_mode={on}) result: success={success} msg='{message}'"
        )
        if servo_name == self.servo_name:
            self.servo_engaged = bool(on and success)
        return success

    def disable_all_servos(self, *, required: bool) -> bool:
        successes = []
        for servo_name in ("vla", "rl"):
            try:
                successes.append(self.switch_servo(servo_name, False))
            except Exception as error:  # noqa: BLE001
                self.get_logger().error(
                    f"failed to disable {servo_name} servo: {error}"
                )
                successes.append(False)
        ok = all(successes)
        if required and not ok:
            raise RuntimeError("failed to disable all servo modes")
        return ok

    def validate_action_chunk(self, chunk: np.ndarray) -> None:
        if (
            chunk.ndim != 2
            or chunk.shape[0] == 0
            or chunk.shape[1] < STATE_DIM
            or not np.all(np.isfinite(chunk[:, :STATE_DIM]))
        ):
            raise ValueError(f"invalid action chunk: shape={chunk.shape}")
        if self.action_space == "cartesian":
            for index, action in enumerate(chunk):
                try:
                    normalize_quat_wxyz(action[3:7])
                except ValueError as error:
                    raise ValueError(
                        f"invalid Cartesian quaternion at action[{index}]"
                    ) from error

    def write_action(
        self,
        raw_action,
        controller,
        *,
        step,
        mode,
        source,
        chunk_t0,
        chunk_age,
        action_index,
    ):
        actual_state = self.read_state()
        actual_state = np.asarray(actual_state, dtype=np.float64)
        raw_action = np.asarray(raw_action, dtype=np.float64).reshape(-1)
        if raw_action.shape[0] < STATE_DIM or not np.all(
            np.isfinite(raw_action[:STATE_DIM])
        ):
            raise ValueError(f"invalid raw action: {raw_action}")
        raw_action = raw_action[:STATE_DIM].copy()
        raw_action[7] = (
            GRIPPER_CLOSE
            if raw_action[7] >= GRIPPER_THRESHOLD
            else GRIPPER_OPEN
        )

        if self.action_space == "joint":
            joint_low = np.radians(np.asarray(HOME_JOINTS_DEG)) - self.args.joint_range_rad
            joint_high = np.radians(np.asarray(HOME_JOINTS_DEG)) + self.args.joint_range_rad
            target_joints = np.clip(raw_action[:ARM_DOF], joint_low, joint_high)
            safety_limited = not np.allclose(
                target_joints, raw_action[:ARM_DOF], atol=0.0, rtol=0.0
            )
            filtered = filter_action(
                np.concatenate([target_joints, [raw_action[7]]]),
                actual_state[:ARM_DOF],
                controller,
            )
            command_state = np.concatenate(
                [filtered[:ARM_DOF], [raw_action[7]]]
            )
            metrics = {
                "translation_gap_m": "",
                "rotation_gap_deg": float(
                    np.max(
                        np.abs(
                            np.degrees(
                                command_state[:ARM_DOF]
                                - actual_state[:ARM_DOF]
                            )
                        )
                    )
                ),
                "safety_limited": safety_limited,
            }
            if self.motion_enabled:
                try:
                    command = self.arm_in.read()
                except Exception:  # noqa: BLE001
                    command = ArmStruct()
                for i in range(ARM_DOF):
                    command.left_arm_joints[i] = float(command_state[i])
                self.arm_in.set(command)
        else:
            command_state, metrics = controller.update(raw_action, actual_state)
            cart_mm_deg = cartesian_mm_deg_from_policy_state(command_state)
            if self.motion_enabled:
                try:
                    command = self.arm_in.read()
                except Exception:  # noqa: BLE001
                    command = ArmStruct()
                for i in range(6):
                    command.left_arm_cart[i] = float(cart_mm_deg[i])
                command.elbow_left_enabled = False
                self.arm_in.set(command)

        if self.motion_enabled:
            gripper = GripperStruct()
            gripper.gripper[0] = float(command_state[7])
            gripper.gripper[1] = 0.0
            self.grip_in.set(gripper)
        self.write_count += 1
        record_step_csv(
            action_space=self.action_space,
            step=step,
            mode=mode,
            source=source,
            chunk_t0=chunk_t0,
            chunk_age=chunk_age,
            action_index=action_index,
            write_count=self.write_count,
            raw_action=raw_action,
            command_state=command_state,
            actual_state=actual_state,
            translation_gap_m=metrics["translation_gap_m"],
            rotation_gap_deg=metrics["rotation_gap_deg"],
            safety_limited=metrics["safety_limited"],
        )
        return command_state, actual_state, metrics

    def close(self):
        if self.motion_enabled:
            self.disable_all_servos(required=False)
        for ch in (self.arm_in, self.arm_out, self.grip_in, self.grip_out):
            ch.close()


# ───────────────────────── control loop ─────────────────────────
def home_servo_handoff(node: RokaeVLANode):
    """Optionally home and engage the compatible servo, then wait for cameras."""
    if node.motion_enabled:
        node.disable_all_servos(required=True)
        if not node.go_home():
            raise RuntimeError("failed to move home; aborting VLA start")
        node.set_gripper(GRIPPER_OPEN)
        log_info(node, f"gripper set OPEN at home value={GRIPPER_OPEN:.1f}")
        node.hold_current_in_shm()
        if not node.switch_servo(node.servo_name, True):
            raise RuntimeError(
                f"failed to switch {node.servo_name} servo; aborting VLA start"
            )
        log_info(node, f"settling {HOME_SETTLE_SEC}s at home …")
        time.sleep(HOME_SETTLE_SEC)
        node.hold_current_in_shm()
    else:
        log_info(
            node,
            "DRY-RUN: --servo none; skipping servo changes, home, gripper, and all shm writes",
        )
    log_info(node, "waiting for first camera frames…")
    while rclpy.ok() and node.build_observation() is None:
        time.sleep(0.1)


def inference_worker(node: RokaeVLANode, chunk_queue: deque, queue_lock: threading.Lock,
                     stop_evt: threading.Event):
    """Continuously prefetch policy chunks so the control loop never blocks on inference."""
    while rclpy.ok() and not stop_evt.is_set():
        with queue_lock:
            queue_full = len(chunk_queue) >= CHUNK_QUEUE_MAX
        if queue_full:
            time.sleep(0.005)
            continue

        obs = node.build_observation()
        if obs is None:
            time.sleep(0.02)
            continue

        obs_step = node.step
        infer_t0 = time.monotonic()
        try:
            result = node.policy.infer(obs)
        except Exception as e:  # noqa: BLE001
            node.get_logger().error(f"infer failed: {e}")
            time.sleep(0.2)
            continue
        infer_ms = (time.monotonic() - infer_t0) * 1000.0

        chunk = np.asarray(result["actions"], dtype=np.float64)
        if chunk.ndim == 1:
            chunk = chunk[None, :]
        try:
            node.validate_action_chunk(chunk)
        except ValueError as error:
            node.get_logger().error(f"invalid action chunk shape from policy: {chunk.shape}")
            node.get_logger().error(str(error))
            time.sleep(0.05)
            continue

        full_chunk_len = int(len(chunk))
        exec_chunk = chunk[:ACTIONS_PER_CHUNK].copy()
        chunk_id = node.next_chunk_id()
        record_chunk_csv(
            node.action_space,
            chunk_id,
            obs_step,
            infer_ms,
            obs["observation/state"],
            exec_chunk,
        )

        current = np.asarray(obs["observation/state"], dtype=np.float64)
        if node.action_space == "joint":
            first_gap = (
                f"joint_gap_deg={np.max(np.abs(np.degrees(exec_chunk[0, :7] - current[:7]))):.2f}"
            )
        else:
            first_gap = (
                f"xyz_gap_mm={np.linalg.norm(exec_chunk[0, :3] - current[:3]) * 1000.0:.2f} "
                f"rot_gap_deg={math.degrees(quaternion_distance_rad(exec_chunk[0, 3:7], current[3:7])):.2f}"
            )
        log_info(
            node,
            f"chunk#{chunk_id}@step{obs_step} infer={infer_ms:.0f}ms "
            f"{first_gap} grip0={exec_chunk[0, 7]:.3f} raw_horizon={full_chunk_len}",
        )
        with queue_lock:
            chunk_queue.append({
                "id": chunk_id,
                "obs_step": obs_step,
                "infer_ms": infer_ms,
                "actions": exec_chunk,
                "received_at": time.monotonic(),
            })


def control_loop(node: RokaeVLANode):
    target_period = node.action_period_s
    write_period = node.write_period_s
    home_servo_handoff(node)
    initial_state = node.read_state().astype(np.float64)
    if node.action_space == "joint":
        controller = make_vr_joint_filters(
            initial_state[:ARM_DOF],
            limit_divisor=node.args.filter_limit_divisor,
            tau=node.args.filter_tau,
            period=write_period,
        )
        controller_summary = (
            f"joint_filter_limit=/{node.args.filter_limit_divisor:.2f} "
            f"tau_s={node.args.filter_tau:.3f} "
            f"home_range_rad=+/-{node.args.joint_range_rad:.3f}"
        )
    else:
        controller = CartesianCommandFilter(
            initial_state,
            period=write_period,
            workspace_min_m=node.args.workspace_min_m,
            workspace_max_m=node.args.workspace_max_m,
            max_linear_speed_m_s=node.args.max_linear_speed_m_s,
            max_rotation_speed_deg_s=node.args.max_rotation_speed_deg_s,
            max_feedback_gap_m=node.args.max_command_feedback_gap_m,
        )
        controller_summary = (
            f"workspace_m={node.args.workspace_min_m.tolist()}.."
            f"{node.args.workspace_max_m.tolist()} "
            f"linear_m_s={node.args.max_linear_speed_m_s:.3f} "
            f"rotation_deg_s={node.args.max_rotation_speed_deg_s:.3f} "
            f"feedback_gap_m={node.args.max_command_feedback_gap_m:.3f}"
        )

    chunk_queue: deque = deque(maxlen=CHUNK_QUEUE_MAX)
    queue_lock = threading.Lock()
    stop_evt = threading.Event()
    worker = threading.Thread(
        target=inference_worker,
        args=(node, chunk_queue, queue_lock, stop_evt),
        daemon=True,
    )
    worker.start()

    log_info(
        node,
        "starting VLA control loop "
        f"(action_space={node.action_space}, servo={node.servo_name}, "
        f"action_period_s={target_period:.12f}, "
        f"servo_period_s={write_period:.12f}, "
        f"target_hz={1.0 / target_period:.3f}, "
        f"servo_hz={1.0 / write_period:.3f}, "
        f"execute={ACTIONS_PER_CHUNK} actions/chunk, "
        f"stale_timeout_s={node.args.stale_timeout_s:.3f}, "
        f"{controller_summary})",
    )
    active = None
    action_index = 0
    last_raw_action = None
    last_source = ""
    last_chunk_t0 = ""
    last_chunk_age = ""
    last_action_index = ""
    next_target_t = time.monotonic()
    first_chunk_deadline = next_target_t + node.args.stale_timeout_s
    try:
        while rclpy.ok():
            loop_t0 = time.monotonic()
            s = node.step
            mode = "filter_hold"
            target_updated = False

            now = time.monotonic()
            if now >= next_target_t:
                if active is None or action_index >= len(active["actions"]):
                    item = None
                    skipped = 0
                    with queue_lock:
                        if chunk_queue:
                            skipped = max(0, len(chunk_queue) - 1)
                            item = chunk_queue[-1]
                            chunk_queue.clear()
                    if item is not None:
                        active = item
                        action_index = 0
                        node.active_chunk_id = item["id"]
                        node.active_chunk_t0 = item["obs_step"]
                        node.active_chunk_infer_ms = item["infer_ms"]
                        if skipped:
                            log_info(node, f"switching to chunk#{item['id']} skipped_stale={skipped}")

                if active is not None and action_index < len(active["actions"]):
                    last_raw_action = np.asarray(active["actions"][action_index], dtype=np.float64).copy()
                    last_source = "c%s[%d]" % (active["id"], action_index)
                    last_chunk_t0 = active["obs_step"]
                    last_action_index = action_index
                    action_index += 1
                    mode = "filter_target_update"
                    target_updated = True
                elif last_raw_action is not None:
                    mode = "filter_no_fresh_chunk"

                next_target_t += target_period
                if now - next_target_t > target_period:
                    next_target_t = now + target_period

            if active is None:
                if now > first_chunk_deadline:
                    if node.motion_enabled:
                        node.disable_all_servos(required=False)
                    raise RuntimeError(
                        "no policy action chunk received within "
                        f"{node.args.stale_timeout_s:.3f}s; "
                        + (
                            "servos disabled"
                            if node.motion_enabled
                            else "dry-run stopped"
                        )
                    )
            else:
                last_chunk_age = now - float(active["received_at"])
                if last_chunk_age > node.args.stale_timeout_s:
                    if node.motion_enabled:
                        node.disable_all_servos(required=False)
                    raise RuntimeError(
                        f"policy action chunk#{active['id']} is stale "
                        f"({last_chunk_age:.3f}s > "
                        f"{node.args.stale_timeout_s:.3f}s); "
                        + (
                            "servos disabled"
                            if node.motion_enabled
                            else "dry-run stopped"
                        )
                    )

            if last_raw_action is None:
                time.sleep(write_period)
                continue

            command_state, actual_state, metrics = node.write_action(
                last_raw_action,
                controller,
                step=s,
                mode=mode,
                source=last_source or "repeat_last",
                chunk_t0=last_chunk_t0,
                chunk_age=last_chunk_age,
                action_index=last_action_index,
            )
            if s % node.log_every_steps == 0 or target_updated:
                if node.action_space == "joint":
                    raw_gap_deg = float(
                        np.max(
                            np.abs(
                                np.degrees(
                                    last_raw_action[:ARM_DOF]
                                    - actual_state[:ARM_DOF]
                                )
                            )
                        )
                    )
                    log_info(
                        node,
                        "step %d %s %s chunk_age=%.3fs "
                        "|raw-actual|max=%.2f |cmd-actual|max=%.2f deg "
                        "limited=%s raw(deg)=%s cmd(deg)=%s actual(deg)=%s "
                        "grip=%.0f"
                        % (
                            s,
                            mode,
                            last_source or "repeat_last",
                            last_chunk_age,
                            raw_gap_deg,
                            metrics["rotation_gap_deg"],
                            metrics["safety_limited"],
                            np.array2string(
                                np.degrees(last_raw_action[:ARM_DOF]),
                                precision=1,
                                suppress_small=True,
                            ),
                            np.array2string(
                                np.degrees(command_state[:ARM_DOF]),
                                precision=1,
                                suppress_small=True,
                            ),
                            np.array2string(
                                np.degrees(actual_state[:ARM_DOF]),
                                precision=1,
                                suppress_small=True,
                            ),
                            command_state[7],
                        ),
                    )
                else:
                    raw_translation_gap_mm = (
                        float(
                            np.linalg.norm(
                                last_raw_action[:3] - actual_state[:3]
                            )
                        )
                        * 1000.0
                    )
                    raw_rotation_gap_deg = math.degrees(
                        quaternion_distance_rad(
                            last_raw_action[3:7], actual_state[3:7]
                        )
                    )
                    log_info(
                        node,
                        "step %d %s %s chunk_age=%.3fs "
                        "raw_gap=(%.2fmm,%.2fdeg) "
                        "cmd_gap=(%.2fmm,%.2fdeg) limited=%s "
                        "raw_xyz_m=%s cmd_xyz_m=%s actual_xyz_m=%s grip=%.0f"
                        % (
                            s,
                            mode,
                            last_source or "repeat_last",
                            last_chunk_age,
                            raw_translation_gap_mm,
                            raw_rotation_gap_deg,
                            metrics["translation_gap_m"] * 1000.0,
                            metrics["rotation_gap_deg"],
                            metrics["safety_limited"],
                            np.array2string(
                                last_raw_action[:3],
                                precision=4,
                                suppress_small=True,
                            ),
                            np.array2string(
                                command_state[:3],
                                precision=4,
                                suppress_small=True,
                            ),
                            np.array2string(
                                actual_state[:3],
                                precision=4,
                                suppress_small=True,
                            ),
                            command_state[7],
                        ),
                    )
            node.step = s + 1
            time.sleep(max(0.0, write_period - (time.monotonic() - loop_t0)))
    finally:
        stop_evt.set()
        worker.join(timeout=1.0)


def parse_args():
    parser = argparse.ArgumentParser(
        description=(
            "Rokae OpenPI executor with selectable joint/Cartesian contracts "
            "and centrally configured timing."
        )
    )
    parser.add_argument(
        "--action-space",
        choices=ACTION_SPACES,
        default="cartesian",
        help=(
            "Policy state/action contract. cartesian is "
            "[x_m,y_m,z_m,qw,qx,qy,qz,gripper]; joint is "
            "[q1..q7 rad,gripper]. Default: cartesian."
        ),
    )
    parser.add_argument(
        "--servo",
        choices=SERVO_CHOICES,
        default="auto",
        help=(
            "Servo channel: auto selects rl for Cartesian and vla for joint; "
            "none is a no-motion dry-run."
        ),
    )
    parser.add_argument("--server-host", default=SERVER_HOST)
    parser.add_argument("--server-port", type=int, default=SERVER_PORT)
    parser.add_argument(
        "--workspace-min-m",
        nargs=3,
        type=float,
        default=CARTESIAN_WORKSPACE_MIN_M.tolist(),
        metavar=("X_MIN", "Y_MIN", "Z_MIN"),
        help="Cartesian lower workspace bound in metres.",
    )
    parser.add_argument(
        "--workspace-max-m",
        nargs=3,
        type=float,
        default=CARTESIAN_WORKSPACE_MAX_M.tolist(),
        metavar=("X_MAX", "Y_MAX", "Z_MAX"),
        help="Cartesian upper workspace bound in metres.",
    )
    parser.add_argument(
        "--max-linear-speed-m-s",
        type=float,
        default=CARTESIAN_MAX_LINEAR_SPEED_M_S,
    )
    parser.add_argument(
        "--max-rotation-speed-deg-s",
        type=float,
        default=CARTESIAN_MAX_ROTATION_SPEED_DEG_S,
    )
    parser.add_argument(
        "--max-command-feedback-gap-m",
        type=float,
        default=CARTESIAN_MAX_COMMAND_FEEDBACK_GAP_M,
    )
    parser.add_argument(
        "--stale-timeout-s",
        type=float,
        default=INFERENCE_STALE_TIMEOUT_S,
        help="Fail closed when no fresh policy chunk arrives within this time.",
    )
    parser.add_argument(
        "--camera-max-age-s",
        type=float,
        default=CAMERA_MAX_AGE_S,
    )
    parser.add_argument(
        "--camera-max-skew-s",
        type=float,
        default=CAMERA_MAX_SKEW_S,
    )
    parser.add_argument(
        "--joint-range-rad",
        type=float,
        default=JOINT_RANGE_RAD,
        help="Joint mode absolute target range around HOME_JOINTS_DEG.",
    )
    parser.add_argument(
        "--filter-limit-divisor",
        type=float,
        default=FILTER_LIMIT_DIVISOR,
        help="Velocity/acceleration/jerk divisor for VR filter. Smaller is faster: 4=VR default, 2=faster.",
    )
    parser.add_argument(
        "--filter-tau",
        type=float,
        default=FILTER_TAU,
        help="First-order filter time constant in seconds. Smaller follows raw VLA target faster.",
    )
    args = parser.parse_args()

    if not args.server_host.strip():
        parser.error("--server-host must not be empty")
    if not 1 <= args.server_port <= 65535:
        parser.error("--server-port must be in [1, 65535]")

    positive_args = {
        "--max-linear-speed-m-s": args.max_linear_speed_m_s,
        "--max-rotation-speed-deg-s": args.max_rotation_speed_deg_s,
        "--max-command-feedback-gap-m": args.max_command_feedback_gap_m,
        "--stale-timeout-s": args.stale_timeout_s,
        "--camera-max-age-s": args.camera_max_age_s,
        "--camera-max-skew-s": args.camera_max_skew_s,
        "--joint-range-rad": args.joint_range_rad,
        "--filter-limit-divisor": args.filter_limit_divisor,
        "--filter-tau": args.filter_tau,
    }
    for name, value in positive_args.items():
        if not math.isfinite(value) or value <= 0.0:
            parser.error(f"{name} must be finite and > 0")

    args.workspace_min_m = np.asarray(args.workspace_min_m, dtype=np.float64)
    args.workspace_max_m = np.asarray(args.workspace_max_m, dtype=np.float64)
    if (
        not np.all(np.isfinite(args.workspace_min_m))
        or not np.all(np.isfinite(args.workspace_max_m))
        or np.any(args.workspace_min_m >= args.workspace_max_m)
    ):
        parser.error(
            "--workspace-min-m and --workspace-max-m must be finite, with "
            "min < max on every axis"
        )

    args.resolved_servo = (
        SERVO_FOR_ACTION_SPACE[args.action_space]
        if args.servo == "auto"
        else args.servo
    )
    expected_servo = SERVO_FOR_ACTION_SPACE[args.action_space]
    if args.resolved_servo not in (expected_servo, "none"):
        parser.error(
            f"--action-space {args.action_space} requires --servo "
            f"{expected_servo}, auto, or none; got {args.servo}"
        )
    if (
        args.resolved_servo != "none"
        and os.environ.get(MOTION_AUTH_ENV) != "1"
    ):
        parser.error(
            f"motion requires explicit authorization: "
            f"{MOTION_AUTH_ENV}=1"
        )
    return args


def main():
    args = parse_args()
    log_path = open_log(args.action_space)
    node = None
    ros_initialized = False
    try:
        rclpy.init()
        ros_initialized = True
        node = RokaeVLANode(args)
        log_info(node, PERIOD_CONFIG.summary())
        log_info(node, f"logging to {log_path}")
        log_info(
            node,
            f"step trace csv: "
            f"{log_path.with_name(log_path.stem + '_steps.csv')}",
        )
        log_info(
            node,
            f"chunk trace csv: "
            f"{log_path.with_name(log_path.stem + '_chunks.csv')}",
        )
        spin = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
        spin.start()
        try:
            control_loop(node)
        except KeyboardInterrupt:
            log_info(node, "KeyboardInterrupt received; shutting down safely")
    finally:
        if node is not None:
            try:
                node.close()
            finally:
                node.destroy_node()
        if ros_initialized and rclpy.ok():
            rclpy.shutdown()
        close_log()


if __name__ == "__main__":
    main()
