#!/usr/bin/env python3
"""
Rokae single-arm VLA execution node (openpi inference -> shared-memory joint command).

Pipeline (mirrors how the training data was produced, in reverse):
    head/scene camera (ROS) + arm/gripper state (shm)  ->  observation
    -> openpi policy server (websocket)                ->  action chunk (H, 8)
    -> write 7 joints to shmArmIn + gripper to shmGripperIn
    -> rokae_arm_driver (servo mode) follows the command

State / action layout MUST match training (see /home/zj/openpi/convert_rokae_to_lerobot.py
and rokae_policy.py): 8-dim = [arm_1..arm_7, gripper].
    state  = ACTUAL joints (dc.armOut.left_arm_joints) + actual gripper   <- like joints/state
    action = policy output written to dc.armIn.left_arm_joints + gripper  <- like joints/action

Run order (separate terminals, env sourced via scripts/ros_setup.sh):
    1. ros2 run bridge bridge_node
    2. ros2 run rokae_arm rokae_arm_driver_node_ar5
    3. ros2 run driver effector_node
    4. ros2 run sampler_py rs_camera_node          (publishes /head, /scene color)
    5. openpi server (separate machine/env):
       uv run scripts/serve_policy.py policy:checkpoint \
         --policy.config=pi0_rokae_lora --policy.dir=checkpoints/.../18000
    6. (this) python execute_openpi_rokae.py
       -> it does set_joint(home) -> settle -> switch_servo (powers on) -> infer.
          DO NOT call /arm/switch_servo manually (that would yank the arm to a stale shmArmIn).

SAFETY: this writes joint targets straight into shmArmIn. Bench-test first with the
arm de-energized or hand on e-stop. Verify the items in BRINGUP_CHECKLIST below.
"""

import ctypes
import csv
import datetime
import math
import pathlib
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

# ───────────────────────── configuration ─────────────────────────
SERVER_HOST = "127.0.0.1"
SERVER_PORT = 8000
PROMPT = "grasp the costa coffee"   # MUST match the training task string (lerobot meta/tasks.jsonl)

HEAD_TOPIC = "/head/color/image_raw/compressed"    # -> observation.images.top   (base_0_rgb)
LEFT_TOPIC = "/left/color/image_raw/compressed"    # -> observation.images.left
RIGHT_TOPIC = "/right/color/image_raw/compressed"  # -> observation.images.right
# Training (convert_rokae_to_lerobot.py) uses 3 INDEPENDENT cameras head/left/right -> top/left/right.
# (The old head+scene "duplicate scene to left&right" path no longer matches; /scene doesn't exist.)

INFERENCE_HZ = 30.0        # policy inference cadence; matches 30fps training observations.
SHM_WRITE_PERIOD_S = 0.008 # write one action frame to shmArmIn every 8ms.
ACTIONS_PER_CHUNK = 5      # execute this many frames from each inferred chunk (5 * 8ms = 40ms).
CONTINUITY_SWITCH = True   # for no-ensemble: choose the chunk frame closest to the previous command,
                           # instead of always restarting at action[0] and yanking back toward actual.
MAX_CONTINUITY_START = 4   # guardrail: do not jump to the end of the chunk just to match stale commands.
                           # Late frames (20+) can put the command 15-20deg ahead of actual and cause lag.
CMD_STEP_LIMIT_DEG = 0.35  # python-side tracking guard: max commanded joint jump per 8ms write; <=0 disables.
ACTUAL_GAP_LIMIT_DEG = 3.0 # max command-vs-actual joint gap; keeps VLA targets from running far ahead.
ARM_DOF = 7
STATE_DIM = 8              # 7 joints + 1 gripper

# ── temporal ensembling (ACT-style) — the fix for the A->B->A retreat ──────────
# Root cause of the retreat: we replanned open-loop and HARD-SWITCHED chunks every ~1s, so
# each new chunk's frame-0 (8-12 deg from current) yanked the arm. Instead, infer continuously
# in a background thread and, at every shm write step, command a recency-weighted AVERAGE of
# all overlapping chunks that predict THIS timestep. Overlapping predictions vote -> the
# between-chunk discontinuity (and the overspeed) is smoothed away, while a single chunk's own
# 30-step A->B ramp still moves you to far targets gradually.
ENSEMBLE = False           # pure model output: execute the inferred chunk's frames DIRECTLY, no temporal
                           # averaging (legacy open-loop replan). Trade-off: can show the A->B->A retreat at
                           # chunk boundaries (the very thing ensembling was added to fix). Set True to re-enable.
ENSEMBLE_M = 0.3           # exp weight vs chunk age in steps: larger=favor newest (responsive/decisive),
                           # smaller=smoother/laggier. m=0.1 averaged ~10 chunks -> 1deg/s crawl + dither;
                           # 0.3 makes the newest plan dominate (effective ~3-4 chunks). Try 0.5 for snappier.
ENSEMBLE_LOG_EVERY = 125   # log the blended command + buffer depth every N shm-write steps (~1s at 8ms)

# ── file logging: tee key lines to logs/vla_<ts>.log under the repo root ──
LOG_DIR = pathlib.Path(__file__).resolve().parents[3] / "logs"

# ── start-of-run homing: move to a fixed pose via /arm/set_joint, then settle ──
# HOME_JOINTS_DEG should match the pose your TRAINING episodes start from (so inference
# starts in-distribution). Default = teleop home (system init_joint_[0]). Adjust if needed.
HOME_JOINTS_DEG = [0.0, 11.729, 0.0, 47.249, 0.0, 31.022, 0.0]
HOME_SETTLE_SEC = 2.0      # sleep after reaching home before inference starts
# The node does the home->servo handoff so you DON'T switch servo manually (doing it before
# homing makes the servo yank the arm back to a stale shmArmIn). switch_servo(servo_mode=true)
# already powers on (AR5::switchServoMode_v4 -> setPowerState), so no separate enable is needed.
# Sequence: set_joint(home) -> settle -> write home into shmArmIn -> switch_servo(ON) -> infer.
AUTO_SWITCH_SERVO = True
SERVO_ENGAGE_SEC = 2.0     # after switch_servo, hold home this long before inference starts

# NO python-side smoothing: the VLA outputs ABSOLUTE joint targets (rad); we push them
# straight to shmArmIn at SHM_WRITE_PERIOD_S. The driver's VLA servo path passes shmArmIn RAW to the RT
# controller (follow_position / setServoJoint) — there is NO Stage1Filter on this path. The only
# smoothing is the RT controller interpolating to each target over servo_period_vla_s_. So the joint
# ANGLES the arm tracks are EXACTLY what we write here — the one thing that alters them is the
# temporal ensembling below (a weighted average of overlapping chunks), NOT the driver.

# shm marks (ftok proj_id): BASE 2178 + compat offset 14, in data_center.h declaration order.
# Verify against src/arm/src/share_memory/data_center.cpp if motion looks wrong.
SHM_FTOK_PATH = b"/home"
MARK_ARM_IN = 2192
MARK_ARM_OUT = 2193
MARK_GRIPPER_IN = 2196
MARK_GRIPPER_OUT = 2197

# Gripper (verified against src/driver/modbus_dev/effector_task.cpp):
#   - driver reads dc.shmGripperIn.gripper[0]  -> clamp_binary_gripper(v)=v>=0.5?1:0  -> *ctrl_to_tgt
#     so we MUST write shmGripperIn (NOT effectorCtrl); 0.5 is the binarization threshold.
#   - convention: 1 = OPEN, 0 = CLOSE (same as teleop's gripper_pose_exp = open?1:0, so training-consistent).
#   - dc.shmGripperOut.gripper[0] is already exactly {0,1} -> use directly as state[7].
GRIPPER_THRESHOLD = 0.5
GRIPPER_OPEN = 0.0         # value written to shmGripperIn at startup to PHYSICALLY OPEN the gripper.
                           # NOTE/CONFLICT: driver+training analysis said 1=open; user set 0.0 here as the
                           # physical ground truth. If 0=open physically, the model (trained open=1) outputs
                           # grip0~1 while approaching -> would CLOSE mid-approach. Worth re-checking on hardware.
GRIPPER_CLOSE = 1.0

BRINGUP_CHECKLIST = """
[ ] DO NOT switch_servo manually — this node does set_joint(home) -> switch_servo (which powers on)
[ ] arm driver / effector / cameras up; openpi server up on SERVER_PORT
[ ] HOME_JOINTS_DEG matches your training start pose
[ ] shmArmOut reads sane actual joints (compare to monitor_arm_shm.py)
[ ] gripper: 1=open / 0=close — confirm physically (write path shmGripperIn is verified)
[ ] first run hand on e-stop (smoothing/limits are the driver's Stage1Filter, not python-side)
"""

# ───────────────────────── file logging ─────────────────────────
_LOG_FH = None
_STEP_CSV_FH = None
_STEP_CSV_WR = None
_CHUNK_CSV_FH = None
_CHUNK_CSV_WR = None
_CSV_LOCK = threading.Lock()


def _joint_cols(prefix: str, unit: str) -> list[str]:
    return [f"{prefix}_j{i}_{unit}" for i in range(1, ARM_DOF + 1)]


def open_log() -> pathlib.Path:
    """Open the text log plus CSV traces for post-run motion analysis."""
    global _LOG_FH, _STEP_CSV_FH, _STEP_CSV_WR, _CHUNK_CSV_FH, _CHUNK_CSV_WR
    LOG_DIR.mkdir(parents=True, exist_ok=True)
    stem = "vla_" + datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    path = LOG_DIR / f"{stem}.log"
    _LOG_FH = open(path, "a", buffering=1)

    _STEP_CSV_FH = open(LOG_DIR / f"{stem}_steps.csv", "a", buffering=1, newline="")
    _STEP_CSV_WR = csv.writer(_STEP_CSV_FH)
    _STEP_CSV_WR.writerow([
        "wall_time",
        "mono_time",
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
        "max_abs_gap_deg",
        "max_cmd_step_deg",
        *_joint_cols("cmd", "deg"),
        *_joint_cols("actual", "deg"),
        *_joint_cols("gap", "deg"),
        *_joint_cols("cmd", "rad"),
        *_joint_cols("actual", "rad"),
        *_joint_cols("gap", "rad"),
    ])

    _CHUNK_CSV_FH = open(LOG_DIR / f"{stem}_chunks.csv", "a", buffering=1, newline="")
    _CHUNK_CSV_WR = csv.writer(_CHUNK_CSV_FH)
    _CHUNK_CSV_WR.writerow([
        "wall_time",
        "chunk_id",
        "obs_step",
        "infer_ms",
        "k",
        "obs_gripper",
        "target_gripper",
        "target_delta_gripper",
        *_joint_cols("target", "deg"),
        *_joint_cols("delta_from_obs", "deg"),
        *_joint_cols("target", "rad"),
        *_joint_cols("obs", "rad"),
    ])
    return path


def flog(msg: str) -> None:
    if _LOG_FH is not None:
        _LOG_FH.write(datetime.datetime.now().strftime("%H:%M:%S.%f")[:-3] + "  " + msg + "\n")


def _now_iso() -> str:
    return datetime.datetime.now().isoformat(timespec="milliseconds")


def _write_hz() -> float:
    return 1.0 / SHM_WRITE_PERIOD_S if SHM_WRITE_PERIOD_S > 0.0 else 0.0


def record_step_csv(step, mode, source, chunk_t0, chunk_age, ensemble_depth,
                    ensemble_weight_max, ensemble_weight_min, action_index,
                    write_count, raw_action_gripper, cmd_gripper, actual_gripper,
                    max_abs_gap_deg, max_cmd_step_deg, cmd_rad, actual_rad) -> None:
    if _STEP_CSV_WR is None:
        return
    cmd_rad = np.asarray(cmd_rad, dtype=np.float64)
    actual_rad = np.asarray(actual_rad, dtype=np.float64)
    gap_rad = cmd_rad - actual_rad
    cmd_deg = np.degrees(cmd_rad)
    actual_deg = np.degrees(actual_rad)
    gap_deg = cmd_deg - actual_deg
    with _CSV_LOCK:
        _STEP_CSV_WR.writerow([
            _now_iso(),
            f"{time.monotonic():.6f}",
            step,
            mode,
            source,
            chunk_t0,
            chunk_age,
            ensemble_depth,
            ensemble_weight_max,
            ensemble_weight_min,
            action_index,
            write_count,
            raw_action_gripper,
            cmd_gripper,
            actual_gripper,
            max_abs_gap_deg,
            max_cmd_step_deg,
            *[f"{v:.6f}" for v in cmd_deg],
            *[f"{v:.6f}" for v in actual_deg],
            *[f"{v:.6f}" for v in gap_deg],
            *[f"{v:.9f}" for v in cmd_rad],
            *[f"{v:.9f}" for v in actual_rad],
            *[f"{v:.9f}" for v in gap_rad],
        ])


def record_chunk_csv(chunk_id: int, obs_step: int, infer_ms: float,
                     obs_state: np.ndarray, chunk: np.ndarray) -> None:
    if _CHUNK_CSV_WR is None:
        return
    obs_state = np.asarray(obs_state, dtype=np.float64)
    obs_joints = obs_state[:ARM_DOF]
    obs_gripper = float(obs_state[ARM_DOF])
    with _CSV_LOCK:
        for k, action in enumerate(np.asarray(chunk, dtype=np.float64)):
            target = action[:ARM_DOF]
            target_gripper = float(action[ARM_DOF])
            delta = target - obs_joints
            _CHUNK_CSV_WR.writerow([
                _now_iso(),
                chunk_id,
                obs_step,
                f"{infer_ms:.3f}",
                k,
                obs_gripper,
                target_gripper,
                target_gripper - obs_gripper,
                *[f"{v:.6f}" for v in np.degrees(target)],
                *[f"{v:.6f}" for v in np.degrees(delta)],
                *[f"{v:.9f}" for v in target],
                *[f"{v:.9f}" for v in obs_joints],
            ])


def close_log() -> None:
    global _LOG_FH, _STEP_CSV_FH, _STEP_CSV_WR, _CHUNK_CSV_FH, _CHUNK_CSV_WR
    if _LOG_FH is not None:
        _LOG_FH.close()
        _LOG_FH = None
    if _STEP_CSV_FH is not None:
        _STEP_CSV_FH.close()
        _STEP_CSV_FH = None
        _STEP_CSV_WR = None
    if _CHUNK_CSV_FH is not None:
        _CHUNK_CSV_FH.close()
        _CHUNK_CSV_FH = None
        _CHUNK_CSV_WR = None


def log_info(node, msg: str) -> None:
    """Mirror an info line to both the ROS logger (terminal) and the logfile."""
    node.get_logger().info(msg)
    flog(msg)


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
    def __init__(self):
        super().__init__("rokae_vla")
        self._lock = threading.Lock()
        self._head = None
        self._left = None
        self._right = None
        self.step = 0   # control-loop step index; the inference thread tags chunks with it
        self._chunk_seq = 0

        qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                         history=HistoryPolicy.KEEP_LAST, depth=2)
        self.create_subscription(CompressedImage, HEAD_TOPIC,
                                 lambda m: self._on_img("head", m), qos)
        self.create_subscription(CompressedImage, LEFT_TOPIC,
                                 lambda m: self._on_img("left", m), qos)
        self.create_subscription(CompressedImage, RIGHT_TOPIC,
                                 lambda m: self._on_img("right", m), qos)

        # shm: read actual state from *Out, write command to *In
        self.arm_out = ShmChannel(MARK_ARM_OUT, ArmStruct)
        self.arm_in = ShmChannel(MARK_ARM_IN, ArmStruct)
        self.grip_out = ShmChannel(MARK_GRIPPER_OUT, GripperStruct)
        self.grip_in = ShmChannel(MARK_GRIPPER_IN, GripperStruct)

        # service clients for the home -> servo handoff
        self.set_joint_cli = self.create_client(SetJoints, "/arm/set_joint")
        self.switch_servo_cli = self.create_client(SwitchServo, "/arm/switch_servo_vla")

        self.get_logger().info(f"connecting openpi server {SERVER_HOST}:{SERVER_PORT}")
        self.policy = websocket_client_policy.WebsocketClientPolicy(host=SERVER_HOST, port=SERVER_PORT)
        self.get_logger().info("openpi connected")
        self.get_logger().warn("BRINGUP CHECKLIST:\n" + BRINGUP_CHECKLIST)

    def next_chunk_id(self) -> int:
        cid = self._chunk_seq
        self._chunk_seq += 1
        return cid

    # ── camera ──
    def _on_img(self, which, msg):
        img = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)
        if img is None:
            return
        rgb = cv2.cvtColor(cv2.resize(img, (640, 480), interpolation=cv2.INTER_AREA),
                           cv2.COLOR_BGR2RGB)
        with self._lock:
            if which == "head":
                self._head = rgb
            elif which == "left":
                self._left = rgb
            else:
                self._right = rgb

    # ── state from shm (actual joints + actual gripper), like joints/state in training ──
    def read_state(self):
        arm = self.arm_out.read()
        grip = self.grip_out.read()
        joints = np.array(arm.left_arm_joints[:ARM_DOF], dtype=np.float32)
        # shmGripperOut.gripper[0] is already {0,1} (1=open, 0=close); read directly.
        g = 1.0 if float(grip.gripper[0]) >= GRIPPER_THRESHOLD else 0.0
        return np.concatenate([joints, [g]]).astype(np.float32)

    def build_observation(self):
        with self._lock:
            head, left, right = self._head, self._left, self._right
        if head is None or left is None or right is None:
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
        """Write the current ACTUAL joints into shmArmIn so the servo holds this pose when it
        engages (prevents the arm snapping back to a stale shmArmIn value)."""
        actual = self.arm_out.read().left_arm_joints[:ARM_DOF]
        cmd = ArmStruct()
        for i in range(ARM_DOF):
            cmd.left_arm_joints[i] = float(actual[i])
        self.arm_in.set(cmd)

    def set_gripper(self, value: float) -> None:
        """Write a gripper command to shmGripperIn (1=open, 0=close). Independent of the arm
        servo — the effector task reads shmGripperIn directly."""
        g = GripperStruct()
        g.gripper[0] = float(value)
        g.gripper[1] = 0.0
        self.grip_in.set(g)

    def switch_servo_on(self) -> None:
        """Engage the VLA servo mode so the driver follows shmArmIn at the VLA rate
        (call AFTER hold_current_in_shm). switchServoMode_VLA powers on internally, so no separate
        enable/servo_move_enable needed. This is the dedicated /arm/switch_servo_vla path — it does
        NOT touch the VR / v4 (8ms) servo."""
        req = SwitchServo.Request(); req.servo_mode = True
        self._call(self.switch_servo_cli, req, "/arm/switch_servo_vla", timeout=10.0)

    # ── write one 8-dim action to shm (7 joints + gripper): RAW absolute target, like VR ──
    def write_action(self, action, *, step="", mode="", source="", chunk_t0="",
                     chunk_age="", ensemble_depth="", ensemble_weight_max="",
                     ensemble_weight_min="", action_index=""):
        arm = self.arm_out.read()
        grip = self.grip_out.read()
        cur = np.asarray(arm.left_arm_joints[:ARM_DOF], dtype=np.float64)  # ACTUAL joints, just before command
        actual_grip = 1.0 if float(grip.gripper[0]) >= GRIPPER_THRESHOLD else 0.0
        cmd = ArmStruct()
        target_arr = np.zeros(ARM_DOF, dtype=np.float64)
        for i in range(ARM_DOF):
            t = float(action[i])
            # Start from the absolute VLA target; non-finite inference holds the actual joint.
            target_arr[i] = t if math.isfinite(t) else float(cur[i])

        cmd_arr = target_arr.copy()
        last_cmd_rad = getattr(self, "_last_cmd_rad_for_switch", None)
        if CMD_STEP_LIMIT_DEG > 0.0 and last_cmd_rad is not None:
            step_lim = math.radians(float(CMD_STEP_LIMIT_DEG))
            cmd_arr = last_cmd_rad + np.clip(cmd_arr - last_cmd_rad, -step_lim, step_lim)
        if ACTUAL_GAP_LIMIT_DEG > 0.0:
            gap_lim = math.radians(float(ACTUAL_GAP_LIMIT_DEG))
            cmd_arr = cur + np.clip(cmd_arr - cur, -gap_lim, gap_lim)

        for i in range(ARM_DOF):
            cmd.left_arm_joints[i] = cmd_arr[i]
        self.arm_in.set(cmd)

        # write shmGripperIn; driver does clamp_binary_gripper(>=0.5) then scales (1=open,0=close)
        g = GripperStruct()
        raw_action_grip = float(action[ARM_DOF])
        g.gripper[0] = 1.0 if raw_action_grip >= GRIPPER_THRESHOLD else 0.0
        g.gripper[1] = 0.0
        self.grip_in.set(g)

        c = np.degrees(cmd_arr)
        a = np.degrees(cur)
        max_abs_gap_deg = float(np.max(np.abs(c - a)))
        last_step_cmd = getattr(self, "_last_step_cmd_deg", None)
        max_cmd_step_deg = "" if last_step_cmd is None else float(np.max(np.abs(c - last_step_cmd)))
        self._last_step_cmd_deg = c
        self._last_cmd_rad_for_switch = cmd_arr.copy()

        # ── tracking: every ~0.5s log commanded vs ACTUAL so we can see lag(gap) / repeats / real pos ──
        self._wcount = getattr(self, "_wcount", 0) + 1
        record_step_csv(
            step=step,
            mode=mode,
            source=source,
            chunk_t0=chunk_t0,
            chunk_age=chunk_age,
            ensemble_depth=ensemble_depth,
            ensemble_weight_max=ensemble_weight_max,
            ensemble_weight_min=ensemble_weight_min,
            action_index=action_index,
            write_count=self._wcount,
            raw_action_gripper=raw_action_grip,
            cmd_gripper=float(g.gripper[0]),
            actual_gripper=actual_grip,
            max_abs_gap_deg=max_abs_gap_deg,
            max_cmd_step_deg=max_cmd_step_deg,
            cmd_rad=cmd_arr,
            actual_rad=cur,
        )
        if self._wcount % max(1, int(_write_hz() // 2)) == 0:
            last = getattr(self, "_last_cmd_deg", None)
            rep = "  REPEAT" if (last is not None and np.allclose(c, last, atol=1e-3)) else ""
            self._last_cmd_deg = c
            flog("track#%d cmd=%s actual=%s gap(cmd-act)=%s |gap|max=%.2f%s"
                 % (self._wcount,
                    np.array2string(c, precision=1, suppress_small=True),
                    np.array2string(a, precision=1, suppress_small=True),
                    np.array2string(c - a, precision=1, suppress_small=True),
                    float(np.max(np.abs(c - a))), rep))

    def close(self):
        for ch in (self.arm_in, self.arm_out, self.grip_in, self.grip_out):
            ch.close()


# ───────────────────────── inference (background thread) ─────────────────────────
def inference_worker(node: RokaeVLANode, buf: deque, buf_lock: threading.Lock,
                     stop_evt: threading.Event):
    """Infer at INFERENCE_HZ and push (chunk_id, t0_step, chunk) into the ring buffer.

    t0_step is the 8ms shm-write step captured at obs time. In no-ensemble mode the writer
    finishes the current 5-frame chunk, then switches to the newest available chunk and drops
    stale ones. In ensemble mode chunk[k] still maps to t0_step + k.
    """
    infer_period = 1.0 / INFERENCE_HZ if INFERENCE_HZ > 0.0 else 0.0
    while not stop_evt.is_set() and rclpy.ok():
        loop_t0 = time.monotonic()
        obs = node.build_observation()
        if obs is None:
            time.sleep(min(0.02, infer_period) if infer_period > 0.0 else 0.02)
            continue
        t0 = node.step                                   # step at obs-capture time
        infer_t0 = time.monotonic()
        try:
            result = node.policy.infer(obs)
        except Exception as e:  # noqa: BLE001
            node.get_logger().error(f"infer failed: {e}")
            time.sleep(0.5)
            continue
        infer_ms = (time.monotonic() - infer_t0) * 1000.0
        chunk = np.asarray(result["actions"], dtype=np.float64)   # (H, 8)
        if chunk.ndim != 2 or chunk.shape[0] == 0 or chunk.shape[1] < STATE_DIM:
            node.get_logger().error(f"invalid action chunk shape from policy: {chunk.shape}")
            if infer_period > 0.0:
                time.sleep(max(0.0, infer_period - (time.monotonic() - loop_t0)))
            continue
        chunk_id = node.next_chunk_id()
        with buf_lock:
            buf.append((chunk_id, t0, chunk))
        record_chunk_csv(chunk_id, t0, infer_ms, obs["observation/state"], chunk)

        cur = np.asarray(obs["observation/state"][:ARM_DOF], dtype=np.float64)
        a0, aN = chunk[0][:ARM_DOF], chunk[-1][:ARM_DOF]
        log_info(node, "chunk#%d@step%d infer=%.0fms: |a0-cur|max=%.2f deg  a0-cur=%s  span=%s grip0=%.0f"
                 % (chunk_id, t0, infer_ms, float(np.max(np.abs(np.degrees(a0 - cur)))),
                    np.array2string(np.degrees(a0 - cur), precision=1, suppress_small=True),
                    np.array2string(np.degrees(aN - a0), precision=1, suppress_small=True),
                    float(chunk[0][ARM_DOF])))
        if infer_period > 0.0:
            time.sleep(max(0.0, infer_period - (time.monotonic() - loop_t0)))


def ensemble_action(buf: deque, buf_lock: threading.Lock, s: int):
    """Recency-weighted average over all buffered chunks that predict control step s
    (ACT temporal aggregation). Returns (blended_action[8] | None, metadata)."""
    acts, weights = [], []
    contrib = []
    with buf_lock:
        snapshot = list(buf)
    for (chunk_id, t0, chunk) in snapshot:
        age = s - t0
        if 0 <= age < len(chunk):
            acts.append(chunk[age])
            weights.append(math.exp(-ENSEMBLE_M * age))   # newer chunk (smaller age) -> larger weight
            contrib.append((chunk_id, t0, age))
    if not acts:
        return None, {"depth": 0}
    w = np.asarray(weights)
    w /= w.sum()
    order = np.argsort(-w)
    best = int(order[0])
    source = "|".join(
        f"c{contrib[int(i)][0]}@age{contrib[int(i)][2]}:w{w[int(i)]:.3f}"
        for i in order[:8]
    )
    return (np.stack(acts) * w[:, None]).sum(axis=0), {
        "depth": len(acts),
        "chunk_t0": contrib[best][1],
        "chunk_age": contrib[best][2],
        "weight_max": float(w.max()),
        "weight_min": float(w.min()),
        "source": source,
    }


def choose_chunk_start(node: RokaeVLANode, actions: np.ndarray, n: int) -> tuple[int, str]:
    """Pick where to start executing a freshly inferred chunk.

    A pi0 chunk is a full future trajectory. Restarting every chunk at action[0] pulls the
    command back toward the current actual pose. Instead, continue from the frame whose arm target
    is closest to the last command already sent to shmArmIn.
    """
    max_start = max(0, len(actions) - n)
    if not CONTINUITY_SWITCH:
        return 0, "disabled"
    last = getattr(node, "_last_cmd_rad_for_switch", None)
    if last is None:
        return 0, "first_chunk"
    capped_max_start = min(max_start, max(0, int(MAX_CONTINUITY_START)))
    candidates = np.asarray(actions[:capped_max_start + 1, :ARM_DOF], dtype=np.float64)
    dist_deg = np.max(np.abs(np.degrees(candidates - last[None, :])), axis=1)
    start = int(np.argmin(dist_deg))
    cap_note = "" if capped_max_start == max_start else f" cap<={capped_max_start}"
    return start, "nearest_prev_cmd%s maxerr=%.2fdeg" % (cap_note, float(dist_deg[start]))


# ───────────────────────── control loop ─────────────────────────
def home_servo_handoff(node: RokaeVLANode):
    """Shared startup: open gripper, plan to home (servo OFF), hold home, then engage VLA servo."""
    node.set_gripper(GRIPPER_OPEN)
    log_info(node, "opening gripper at startup (GRIPPER_OPEN=%.0f)" % GRIPPER_OPEN)
    node.go_home()                              # planned move to home while servo is OFF
    log_info(node, f"settling {HOME_SETTLE_SEC}s at home …")
    time.sleep(HOME_SETTLE_SEC)
    node.hold_current_in_shm()                  # write home into shmArmIn (hold home)
    if AUTO_SWITCH_SERVO:
        node.switch_servo_on()                  # switch_servo_vla powers on + servo -> follows held home
        time.sleep(SERVO_ENGAGE_SEC)
        node.hold_current_in_shm()              # re-affirm hold after engage
    log_info(node, "waiting for first camera frames…")
    while rclpy.ok() and node.build_observation() is None:
        time.sleep(0.1)


def control_loop(node: RokaeVLANode):
    write_period = SHM_WRITE_PERIOD_S
    home_servo_handoff(node)

    if not ENSEMBLE:
        _legacy_open_loop(node, write_period)
        return

    # === async inference + temporal ensembling ===
    buf: deque = deque(maxlen=64)
    buf_lock = threading.Lock()
    stop_evt = threading.Event()
    worker = threading.Thread(target=inference_worker,
                              args=(node, buf, buf_lock, stop_evt), daemon=True)
    worker.start()

    log_info(node, "starting VLA control loop (temporal ensembling m=%.3f, infer=%.0fHz, shm_write=%.1fms)"
             % (ENSEMBLE_M, INFERENCE_HZ, SHM_WRITE_PERIOD_S * 1000.0))
    while rclpy.ok() and not buf:               # wait for the first chunk
        time.sleep(0.02)

    held = 0
    try:
        while rclpy.ok():
            loop_t0 = time.monotonic()
            s = node.step
            act, meta = ensemble_action(buf, buf_lock, s)
            if act is not None:
                node.write_action(
                    act,
                    step=s,
                    mode="ensemble",
                    source=meta.get("source", ""),
                    chunk_t0=meta.get("chunk_t0", ""),
                    chunk_age=meta.get("chunk_age", ""),
                    ensemble_depth=meta.get("depth", ""),
                    ensemble_weight_max=meta.get("weight_max", ""),
                    ensemble_weight_min=meta.get("weight_min", ""),
                    action_index="blend",
                )
                held = 0
                if s % ENSEMBLE_LOG_EVERY == 0:
                    log_info(node, "step %d depth=%d cmd(deg)=%s grip=%.0f"
                             % (s, meta.get("depth", 0),
                                np.array2string(np.degrees(act[:ARM_DOF]), precision=1,
                                                suppress_small=True),
                                1.0 if act[ARM_DOF] >= GRIPPER_THRESHOLD else 0.0))
            else:
                held += 1
                if held == 1 or held % max(1, int(_write_hz())) == 0:
                    node.get_logger().warn(f"no chunk covers step {s} (inference stalled?) — holding")
            node.step = s + 1
            time.sleep(max(0.0, write_period - (time.monotonic() - loop_t0)))   # pace shm writes
    finally:
        stop_evt.set()
        worker.join(timeout=2.0)


def _legacy_open_loop(node: RokaeVLANode, period: float):
    """30Hz chunk producer + 8ms shm writer.

    The writer executes ACTIONS_PER_CHUNK frames from the current chunk at the 8ms shm
    cadence. If the inference thread produces newer chunks while those 5 frames are still
    being written, stale chunks are dropped and the next cycle starts from the latest chunk.
    """
    buf: deque = deque(maxlen=8)
    buf_lock = threading.Lock()
    stop_evt = threading.Event()
    worker = threading.Thread(target=inference_worker,
                              args=(node, buf, buf_lock, stop_evt), daemon=True)
    worker.start()

    log_info(node,
             "starting VLA control loop (chunk stream, infer=%.0fHz, shm_write=%.1fms, "
             "actions_per_chunk=%d)"
             % (INFERENCE_HZ, period * 1000.0, ACTIONS_PER_CHUNK))

    active = None
    k = 0
    end_k = 0
    last_chunk_id = None
    last_action = None
    held = 0
    try:
        while rclpy.ok():
            loop_t0 = time.monotonic()

            if active is None or k >= end_k:
                item = None
                skipped = 0
                with buf_lock:
                    if buf and buf[-1][0] != last_chunk_id:
                        skipped = max(0, len(buf) - 1)
                        item = buf[-1]
                        buf.clear()

                if item is not None:
                    chunk_id, chunk_t0, actions = item
                    actions = np.asarray(actions, dtype=np.float64)
                    n = min(ACTIONS_PER_CHUNK, len(actions))
                    if n <= 0:
                        node.get_logger().warn(f"chunk#{chunk_id} has no actions; holding")
                        active = None
                    else:
                        start_k, start_reason = choose_chunk_start(node, actions, n)
                        end_k = min(len(actions), start_k + n)
                        cur = np.asarray(node.read_state()[:ARM_DOF], dtype=np.float64)
                        a0 = actions[0][:ARM_DOF].astype(np.float64)
                        aS = actions[start_k][:ARM_DOF].astype(np.float64)
                        aE = actions[end_k - 1][:ARM_DOF].astype(np.float64)
                        log_info(node,
                                 "chunk#%d@step%d start=%d n=%d skipped=%d (%s): "
                                 "|a0-cur|max=%.2f |aStart-cur|max=%.2f deg  span_exec=%s gripStart=%.0f"
                                 % (chunk_id, chunk_t0, start_k, end_k - start_k, skipped, start_reason,
                                    float(np.max(np.abs(np.degrees(a0 - cur)))),
                                    float(np.max(np.abs(np.degrees(aS - cur)))),
                                    np.array2string(np.degrees(aE - aS), precision=1, suppress_small=True),
                                    float(actions[start_k][ARM_DOF])))
                        active = (chunk_id, chunk_t0, actions)
                        last_chunk_id = chunk_id
                        k = start_k
                        held = 0

            if active is not None and k < end_k:
                chunk_id, chunk_t0, actions = active
                s = node.step
                node.write_action(
                    actions[k],
                    step=s,
                    mode="chunk_stream",
                    source=f"c{chunk_id}[{k}]",
                    chunk_t0=chunk_t0,
                    chunk_age=k,
                    ensemble_depth=1,
                    ensemble_weight_max=1.0,
                    ensemble_weight_min=1.0,
                    action_index=k,
                )
                last_action = np.asarray(actions[k], dtype=np.float64).copy()
                node.step = s + 1
                k += 1
            elif last_action is not None:
                s = node.step
                node.write_action(
                    last_action,
                    step=s,
                    mode="hold",
                    source="repeat_last",
                    chunk_t0="",
                    chunk_age="",
                    ensemble_depth=0,
                    ensemble_weight_max="",
                    ensemble_weight_min="",
                    action_index="hold",
                )
                node.step = s + 1
                held += 1
                if held == 1 or held % max(1, int(_write_hz())) == 0:
                    node.get_logger().warn("no fresh chunk available — repeating last command at 8ms")
            else:
                time.sleep(min(0.02, period))
                continue

            time.sleep(max(0.0, period - (time.monotonic() - loop_t0)))   # pace shm writes
    finally:
        stop_evt.set()
        worker.join(timeout=2.0)


def main():
    import argparse
    global INFERENCE_HZ, SHM_WRITE_PERIOD_S
    global ENSEMBLE, ENSEMBLE_M, ACTIONS_PER_CHUNK, CONTINUITY_SWITCH, MAX_CONTINUITY_START
    global CMD_STEP_LIMIT_DEG, ACTUAL_GAP_LIMIT_DEG
    ap = argparse.ArgumentParser(description="Rokae VLA execution (openpi inference -> shm)")
    ap.add_argument("--inference-hz", "--hz", dest="inference_hz", type=float, default=INFERENCE_HZ,
                    help="policy inference rate; --hz is kept as a backwards-compatible alias")
    ap.add_argument("--write-period-ms", type=float, default=SHM_WRITE_PERIOD_S * 1000.0,
                    help="shmArmIn write period in milliseconds; default 8ms")
    ap.add_argument("--ensemble", dest="ensemble", action="store_true", default=ENSEMBLE,
                    help="temporal ensembling ON (smoother; blends overlapping chunks)")
    ap.add_argument("--no-ensemble", dest="ensemble", action="store_false",
                    help="pure model chunk frames (snappier; can retreat at chunk boundaries)")
    ap.add_argument("--ensemble-m", type=float, default=ENSEMBLE_M,
                    help="recency weight: LARGER=favor newest chunk (snappier, less lag), "
                         "smaller=smoother/laggier. Try ~1.5 if ensembling feels slow.")
    ap.add_argument("--actions-per-chunk", type=int, default=ACTIONS_PER_CHUNK,
                    help="(no-ensemble only) frames executed before re-inferring")
    ap.add_argument("--continuity-switch", dest="continuity_switch", action="store_true",
                    default=CONTINUITY_SWITCH,
                    help="(no-ensemble only) start each new chunk near the previous command")
    ap.add_argument("--no-continuity-switch", dest="continuity_switch", action="store_false",
                    help="(no-ensemble only) always execute from action[0], execute_openpi.py strict mode")
    ap.add_argument("--max-continuity-start", type=int, default=MAX_CONTINUITY_START,
                    help="(no-ensemble continuity only) largest chunk index allowed as a start frame")
    ap.add_argument("--cmd-step-limit-deg", type=float, default=CMD_STEP_LIMIT_DEG,
                    help="max per-write command jump in degrees; <=0 disables")
    ap.add_argument("--actual-gap-limit-deg", type=float, default=ACTUAL_GAP_LIMIT_DEG,
                    help="max command-vs-actual joint gap in degrees; <=0 disables")
    args, _ = ap.parse_known_args()
    if args.inference_hz <= 0.0:
        ap.error("--inference-hz/--hz must be > 0")
    if args.write_period_ms <= 0.0:
        ap.error("--write-period-ms must be > 0")
    if args.actions_per_chunk <= 0:
        ap.error("--actions-per-chunk must be > 0")
    INFERENCE_HZ, ENSEMBLE = args.inference_hz, args.ensemble
    SHM_WRITE_PERIOD_S = args.write_period_ms / 1000.0
    ENSEMBLE_M, ACTIONS_PER_CHUNK = args.ensemble_m, args.actions_per_chunk
    CONTINUITY_SWITCH = args.continuity_switch
    MAX_CONTINUITY_START = args.max_continuity_start
    CMD_STEP_LIMIT_DEG = args.cmd_step_limit_deg
    ACTUAL_GAP_LIMIT_DEG = args.actual_gap_limit_deg

    log_path = open_log()
    rclpy.init()
    node = RokaeVLANode()
    log_info(node, f"logging to {log_path}")
    log_info(node, "timing: inference_hz=%.2f shm_write_period=%.3fms actions_per_chunk=%d"
             % (INFERENCE_HZ, SHM_WRITE_PERIOD_S * 1000.0, ACTIONS_PER_CHUNK))
    log_info(node, "tracking guard: cmd_step_limit=%.2fdeg actual_gap_limit=%.2fdeg max_cont_start=%d"
             % (CMD_STEP_LIMIT_DEG, ACTUAL_GAP_LIMIT_DEG, MAX_CONTINUITY_START))
    log_info(node, f"step trace csv: {log_path.with_name(log_path.stem + '_steps.csv')}")
    log_info(node, f"chunk trace csv: {log_path.with_name(log_path.stem + '_chunks.csv')}")
    spin = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin.start()
    try:
        control_loop(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.destroy_node()
        rclpy.shutdown()
        close_log()


if __name__ == "__main__":
    main()
