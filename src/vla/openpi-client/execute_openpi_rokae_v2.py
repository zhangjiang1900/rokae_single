#!/usr/bin/env python3
"""Rokae single-arm OpenPI execution, implemented with execute_openpi.py-style
action-cache logic.

This v2 intentionally does not use temporal ensemble, 8 ms internal replay,
continuity switching, or Python-side command limiting. It mirrors
execute_openpi.py's core behavior:

  - run an AI control timer at 30 Hz
  - infer only when no cached actions remain
  - cache the returned action chunk
  - execute action_index 0..actions_to_execute-1 sequentially
  - then infer a fresh chunk

Hardware adaptation for this repo:

  - observation/state is 8-D: 7 left-arm joints in rad + gripper
  - action is 8-D: 7 absolute joint targets in rad + gripper
  - arm actions are executed through /arm/set_joint, one cached action at a time
  - the next cached action is sent only after /arm/set_joint reports the target reached
  - this path intentionally does not use VLA servo mode or shmArmIn joint writes
  - actual joints are read from /arm/get_info because set_joint does not always refresh shmArmOut
"""

from __future__ import annotations

import argparse
import ctypes
import datetime as _dt
import math
import pathlib
import select
import sys
import termios
import threading
import time
import tty

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage
from arm_common.msg import ArmInfo
from arm_common.srv import SetJoints, SwitchServo

from action_chunk_broker import ActionChunkBroker
import websocket_client_policy


SERVER_HOST = "127.0.0.1"
SERVER_PORT = 8000
PROMPT = "grasp the costa coffee"

HEAD_TOPIC = "/head/color/image_raw/compressed"
LEFT_TOPIC = "/left/color/image_raw/compressed"
RIGHT_TOPIC = "/right/color/image_raw/compressed"
ARM_INFO_TOPIC = "/arm/get_info"

AI_HZ = 30.0
ACTIONS_TO_EXECUTE = 5
ARM_DOF = 7
STATE_DIM = 8

GRIPPER_THRESHOLD = 0.5
HOLD_CURRENT_ON_START = False
REACH_THRESHOLD_DEG = 1.0
SET_JOINT_SERVICE_TIMEOUT_SEC = 12.0
SWITCH_SERVO_OFF_ON_START = True
SET_JOINT_ZONE_DEG = 0.0
ACTUAL_REACH_TIMEOUT_SEC = 4.0
GO_HOME_ON_START = True
HOME_JOINTS_DEG = [0.0, 11.729, 0.0, 47.249, 0.0, 31.022, 0.0]
HOME_REACH_THRESHOLD_DEG = 2.0
HOME_ACTUAL_REACH_TIMEOUT_SEC = 8.0

SHM_FTOK_PATH = b"/home"
MARK_ARM_IN = 2192
MARK_ARM_OUT = 2193
MARK_GRIPPER_IN = 2196
MARK_GRIPPER_OUT = 2197

LOG_DIR = pathlib.Path(__file__).resolve().parents[3] / "logs"

_STOP_REQUESTED = False
_LOG_FH = None


def open_log() -> pathlib.Path:
    global _LOG_FH
    LOG_DIR.mkdir(parents=True, exist_ok=True)
    path = LOG_DIR / ("vla_v2_" + _dt.datetime.now().strftime("%Y%m%d_%H%M%S") + ".log")
    _LOG_FH = open(path, "a", buffering=1)
    return path


def close_log() -> None:
    global _LOG_FH
    if _LOG_FH is not None:
        _LOG_FH.close()
        _LOG_FH = None


def flog(msg: str) -> None:
    if _LOG_FH is not None:
        _LOG_FH.write(_dt.datetime.now().strftime("%H:%M:%S.%f")[:-3] + "  " + msg + "\n")


def log_info(node: Node, msg: str) -> None:
    node.get_logger().info(msg)
    flog(msg)


def trigger_stop() -> None:
    global _STOP_REQUESTED
    if not _STOP_REQUESTED:
        _STOP_REQUESTED = True
        print("\nEmergency stop requested (q/Ctrl+C).")
        try:
            rclpy.shutdown()
        except Exception:
            pass


def keyboard_listener_thread() -> None:
    if not sys.stdin.isatty():
        return
    old_settings = termios.tcgetattr(sys.stdin)
    try:
        tty.setcbreak(sys.stdin.fileno())
        print("Press 'q' to stop.")
        while not _STOP_REQUESTED and rclpy.ok():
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

    def __init__(self, proj_id: int, data_cls):
        self.data_cls = data_cls
        self.data_size = ctypes.sizeof(data_cls)
        shm_size = 8 + self.data_size * 3
        key = _libc.ftok(SHM_FTOK_PATH, proj_id)
        if key == -1:
            raise OSError(ctypes.get_errno(), f"ftok failed proj_id={proj_id}")
        shmid = _libc.shmget(key, shm_size, 0o666)
        if shmid == -1:
            raise OSError(ctypes.get_errno(), f"shmget failed proj_id={proj_id}; is C++ side running?")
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


class RokaePolicyClient(Node):
    def __init__(self, args):
        super().__init__("rokae_vla_v2")
        self.args = args
        self.data_lock = threading.Lock()
        self.latest_head_image = None
        self.latest_left_image = None
        self.latest_right_image = None
        self.latest_arm_joints = None

        self.robot_ready_for_ai = False
        self.actions_to_execute = int(args.actions_to_execute)
        self.chunk_step = 0
        self.step = 0
        self.write_count = 0

        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=2,
        )
        self.create_subscription(CompressedImage, args.head_topic, self.head_cam_callback, qos)
        self.create_subscription(CompressedImage, args.left_topic, self.left_cam_callback, qos)
        self.create_subscription(CompressedImage, args.right_topic, self.right_cam_callback, qos)
        self.create_subscription(ArmInfo, args.arm_info_topic, self.arm_info_callback, 10)

        self.arm_out = ShmChannel(MARK_ARM_OUT, ArmStruct)
        self.arm_in = ShmChannel(MARK_ARM_IN, ArmStruct)
        self.grip_out = ShmChannel(MARK_GRIPPER_OUT, GripperStruct)
        self.grip_in = ShmChannel(MARK_GRIPPER_IN, GripperStruct)
        self.set_joint_cli = self.create_client(SetJoints, "/arm/set_joint")
        self.switch_servo_vla_cli = self.create_client(SwitchServo, "/arm/switch_servo_vla")

        log_info(self, f"connecting policy server {args.server_host}:{args.server_port}")
        base_policy = websocket_client_policy.WebsocketClientPolicy(
            host=args.server_host,
            port=args.server_port,
        )
        self.policy = ActionChunkBroker(base_policy, action_horizon=self.actions_to_execute)
        log_info(self, "policy client initialized")
        log_info(self, "set_joint execution via ActionChunkBroker: actions_to_execute=%d reach_threshold=%.2fdeg set_joint_zone=%.2fdeg"
                 % (self.actions_to_execute, args.reach_threshold_deg, args.set_joint_zone_deg))

        self.init_thread = threading.Thread(target=self._initialize_robot, daemon=True)
        self.init_thread.start()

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
        with self.data_lock:
            self.latest_head_image = img
        if not hasattr(self, "_head_logged"):
            self._head_logged = True
            log_info(self, "Head camera image received")

    def left_cam_callback(self, msg):
        img = self._decode_img(msg)
        if img is None:
            return
        with self.data_lock:
            self.latest_left_image = img
        if not hasattr(self, "_left_logged"):
            self._left_logged = True
            log_info(self, "Left camera image received")

    def right_cam_callback(self, msg):
        img = self._decode_img(msg)
        if img is None:
            return
        with self.data_lock:
            self.latest_right_image = img
        if not hasattr(self, "_right_logged"):
            self._right_logged = True
            log_info(self, "Right camera image received")

    def arm_info_callback(self, msg):
        if len(msg.joints_left) < ARM_DOF:
            return
        joints = np.asarray(msg.joints_left[:ARM_DOF], dtype=np.float32)
        with self.data_lock:
            self.latest_arm_joints = joints
        if not hasattr(self, "_arm_info_logged"):
            self._arm_info_logged = True
            log_info(self, "ArmInfo received from /arm/get_info")

    def read_state(self) -> np.ndarray:
        grip = self.grip_out.read()
        with self.data_lock:
            latest_arm_joints = None if self.latest_arm_joints is None else self.latest_arm_joints.copy()
        if latest_arm_joints is None:
            arm = self.arm_out.read()
            joints = np.asarray(arm.left_arm_joints[:ARM_DOF], dtype=np.float32)
        else:
            joints = latest_arm_joints
        gripper = 1.0 if float(grip.gripper[0]) >= GRIPPER_THRESHOLD else 0.0
        return np.concatenate([joints, [gripper]]).astype(np.float32)

    def get_observation_from_ros(self):
        with self.data_lock:
            head = self.latest_head_image
            left = self.latest_left_image
            right = self.latest_right_image
            arm_joints = self.latest_arm_joints
        if head is None or left is None or right is None or arm_joints is None:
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
                if arm_joints is None:
                    missing.append("ARM_INFO")
                self.get_logger().warn("Missing inputs: " + ", ".join(missing))
            return None
        return {
            "observation/state": self.read_state(),
            "observation/images/top": head,
            "observation/images/left": left,
            "observation/images/right": right,
            "prompt": self.args.prompt,
        }

    def wait_for_arm_info(self, timeout_sec: float = 5.0) -> bool:
        t0 = time.monotonic()
        while rclpy.ok() and not _STOP_REQUESTED:
            with self.data_lock:
                ready = self.latest_arm_joints is not None
            if ready:
                return True
            if time.monotonic() - t0 > timeout_sec:
                self.get_logger().error("Timed out waiting for /arm/get_info")
                return False
            time.sleep(0.05)

    def hold_current_in_shm(self) -> None:
        actual = self.arm_out.read().left_arm_joints[:ARM_DOF]
        cmd = ArmStruct()
        for i in range(ARM_DOF):
            cmd.left_arm_joints[i] = float(actual[i])
        self.arm_in.set(cmd)
        log_info(self, "startup hold: copied current actual joints into shmArmIn")

    def _call_set_joint(self, target_deg: np.ndarray) -> bool:
        if not self.set_joint_cli.wait_for_service(timeout_sec=5.0):
            self.get_logger().error("/arm/set_joint unavailable (is rokae_arm driver running?)")
            return False

        req = SetJoints.Request()
        req.key = 0
        req.start = True
        req.joints_left = [float(v) for v in target_deg]
        req.joints_right = [0.0] * ARM_DOF
        req.zone = float(math.radians(self.args.set_joint_zone_deg))

        fut = self.set_joint_cli.call_async(req)
        t0 = time.monotonic()
        timeout = float(self.args.set_joint_service_timeout_sec)
        while rclpy.ok() and not _STOP_REQUESTED and not fut.done():
            if time.monotonic() - t0 > timeout:
                self.get_logger().error("/arm/set_joint timed out after %.1fs" % timeout)
                return False
            time.sleep(0.02)
        if not fut.done():
            return False
        res = fut.result()
        ok = bool(getattr(res, "success", False))
        msg = getattr(res, "message", "")
        if not ok:
            self.get_logger().warn(f"/arm/set_joint returned success=false msg='{msg}'")
        return ok

    def wait_actual_reached(self, target_rad: np.ndarray) -> tuple[bool, np.ndarray, float]:
        t0 = time.monotonic()
        timeout = float(self.args.actual_reach_timeout_sec)
        threshold = float(self.args.reach_threshold_deg)
        last_actual = self.read_state()[:ARM_DOF].astype(np.float64)
        while rclpy.ok() and not _STOP_REQUESTED:
            last_actual = self.read_state()[:ARM_DOF].astype(np.float64)
            gap_deg = np.degrees(target_rad - last_actual)
            gap_max = float(np.max(np.abs(gap_deg)))
            if gap_max <= threshold:
                return True, last_actual, gap_max
            if time.monotonic() - t0 > timeout:
                return False, last_actual, gap_max
            time.sleep(0.04)

    def wait_actual_reached_with(self, target_rad: np.ndarray, *,
                                 threshold_deg: float,
                                 timeout_sec: float) -> tuple[bool, np.ndarray, float]:
        t0 = time.monotonic()
        last_actual = self.read_state()[:ARM_DOF].astype(np.float64)
        while rclpy.ok() and not _STOP_REQUESTED:
            last_actual = self.read_state()[:ARM_DOF].astype(np.float64)
            gap_deg = np.degrees(target_rad - last_actual)
            gap_max = float(np.max(np.abs(gap_deg)))
            if gap_max <= threshold_deg:
                return True, last_actual, gap_max
            if time.monotonic() - t0 > timeout_sec:
                return False, last_actual, gap_max
            time.sleep(0.04)

    def go_home(self) -> bool:
        target_deg = np.asarray(self.args.home_joints_deg, dtype=np.float64)
        target_rad = np.radians(target_deg)
        actual = self.read_state()[:ARM_DOF].astype(np.float64)
        pre_gap = float(np.max(np.abs(np.degrees(target_rad - actual))))
        log_info(
            self,
            "moving home via /arm/set_joint target=%s actual=%s |pre_gap|max=%.2fdeg"
            % (
                np.array2string(target_deg, precision=1, suppress_small=True),
                np.array2string(np.degrees(actual), precision=1, suppress_small=True),
                pre_gap,
            ),
        )
        if pre_gap <= float(self.args.home_reach_threshold_deg):
            log_info(self, "home skipped: already within %.2fdeg threshold"
                     % float(self.args.home_reach_threshold_deg))
            return True

        old_zone = self.args.set_joint_zone_deg
        self.args.set_joint_zone_deg = 0.0
        try:
            service_ok = self._call_set_joint(target_deg)
        finally:
            self.args.set_joint_zone_deg = old_zone
        actual_ok, post_actual, post_gap = self.wait_actual_reached_with(
            target_rad,
            threshold_deg=float(self.args.home_reach_threshold_deg),
            timeout_sec=float(self.args.home_actual_reach_timeout_sec),
        )
        log_info(
            self,
            "home result service_ok=%d actual_ok=%d |post_gap|max=%.2f post_actual=%s"
            % (
                1 if service_ok else 0,
                1 if actual_ok else 0,
                post_gap,
                np.array2string(np.degrees(post_actual), precision=1, suppress_small=True),
            ),
        )
        return bool(actual_ok)

    def switch_servo_vla_off(self) -> bool:
        if not self.switch_servo_vla_cli.wait_for_service(timeout_sec=2.0):
            self.get_logger().warn("/arm/switch_servo_vla unavailable; continuing set_joint mode")
            return False
        req = SwitchServo.Request()
        req.servo_mode = False
        fut = self.switch_servo_vla_cli.call_async(req)
        t0 = time.monotonic()
        while rclpy.ok() and not _STOP_REQUESTED and not fut.done():
            if time.monotonic() - t0 > 5.0:
                self.get_logger().warn("/arm/switch_servo_vla OFF timed out; continuing set_joint mode")
                return False
            time.sleep(0.02)
        if not fut.done():
            return False
        res = fut.result()
        ok = bool(getattr(res, "success", True))
        msg = getattr(res, "message", "")
        log_info(self, f"switch_servo_vla OFF result: success={ok} msg='{msg}'")
        return ok

    def execute_action_set_joint(self, action: np.ndarray, *, infer_ms: float | None = None) -> bool:
        arm = self.arm_out.read()
        grip = self.grip_out.read()
        actual = np.asarray(arm.left_arm_joints[:ARM_DOF], dtype=np.float64)
        actual_grip = 1.0 if float(grip.gripper[0]) >= GRIPPER_THRESHOLD else 0.0

        target_rad = np.asarray(action[:ARM_DOF], dtype=np.float64)
        if target_rad.size < ARM_DOF or np.any(~np.isfinite(target_rad)):
            self.get_logger().error("Invalid action vector from policy (size/NaN/Inf).")
            return False
        target_deg = np.degrees(target_rad)

        g = GripperStruct()
        raw_grip = float(action[ARM_DOF])
        g.gripper[0] = 1.0 if raw_grip >= GRIPPER_THRESHOLD else 0.0
        g.gripper[1] = 0.0
        self.grip_in.set(g)

        pre_gap = np.degrees(target_rad - actual)
        pre_gap_max = float(np.max(np.abs(pre_gap)))
        log_info(
            self,
            "set_joint action=%d/%d target=%s actual=%s |pre_gap|max=%.2f grip raw=%.3f cmd=%.0f actual=%.0f%s"
            % (
                self.chunk_step + 1,
                self.actions_to_execute,
                np.array2string(target_deg, precision=1, suppress_small=True),
                np.array2string(np.degrees(actual), precision=1, suppress_small=True),
                pre_gap_max,
                raw_grip,
                float(g.gripper[0]),
                actual_grip,
                (" infer_ms=%.1f" % infer_ms) if infer_ms is not None else "",
            ),
        )

        if pre_gap_max <= float(self.args.reach_threshold_deg):
            log_info(
                self,
                "set_joint skipped: target already within %.2fdeg threshold"
                % float(self.args.reach_threshold_deg),
            )
            service_ok = True
            ok = True
            post_actual = actual
            post_gap_max = pre_gap_max
        else:
            service_ok = self._call_set_joint(target_deg)
            if not service_ok:
                self.get_logger().warn(
                    "/arm/set_joint did not report success; waiting on actual joints anyway"
                )
            ok, post_actual, post_gap_max = self.wait_actual_reached(target_rad)
        self.write_count += 1
        self.step += 1
        log_info(
            self,
            "set_joint result service_ok=%d actual_ok=%d |post_gap|max=%.2f post_actual=%s"
            % (
                1 if service_ok else 0,
                1 if ok else 0,
                post_gap_max,
                np.array2string(np.degrees(post_actual), precision=1, suppress_small=True),
            ),
        )
        return ok

    def _initialize_robot(self) -> None:
        log_info(self, "set_joint mode: no shmArmIn joint writes; VLA servo will be turned off if enabled")
        if self.args.switch_servo_off_on_start:
            self.switch_servo_vla_off()
        if not self.wait_for_arm_info(timeout_sec=5.0):
            trigger_stop()
            return
        if self.args.go_home_on_start and not self.go_home():
            self.get_logger().error("home failed; stopping VLA v2 before inference")
            trigger_stop()
            return
        if self.args.hold_current_on_start:
            self.hold_current_in_shm()

        log_info(self, "waiting for first camera frames")
        while rclpy.ok() and self.get_observation_from_ros() is None:
            time.sleep(0.1)

        self.robot_ready_for_ai = True
        self.ai_thread = threading.Thread(target=self.ai_worker_loop, daemon=True)
        self.ai_thread.start()
        log_info(self, "robot init complete; set_joint AI worker started")

    def write_action_direct(self, action: np.ndarray, *, infer_ms: float | None = None) -> None:
        arm = self.arm_out.read()
        grip = self.grip_out.read()
        actual = np.asarray(arm.left_arm_joints[:ARM_DOF], dtype=np.float64)
        actual_grip = 1.0 if float(grip.gripper[0]) >= GRIPPER_THRESHOLD else 0.0

        cmd = ArmStruct()
        target = np.asarray(action[:ARM_DOF], dtype=np.float64)
        for i in range(ARM_DOF):
            value = float(target[i])
            cmd.left_arm_joints[i] = value if math.isfinite(value) else float(actual[i])
        self.arm_in.set(cmd)

        g = GripperStruct()
        raw_grip = float(action[ARM_DOF])
        g.gripper[0] = 1.0 if raw_grip >= GRIPPER_THRESHOLD else 0.0
        g.gripper[1] = 0.0
        self.grip_in.set(g)

        self.write_count += 1
        self.step += 1
        cmd_deg = np.degrees(np.asarray(cmd.left_arm_joints[:ARM_DOF], dtype=np.float64))
        actual_deg = np.degrees(actual)
        gap = cmd_deg - actual_deg
        if self.write_count % max(1, int(self.args.ai_hz // 2)) == 0:
            msg = (
                "track#%d action=%d/%d cmd=%s actual=%s |gap|max=%.2f grip raw=%.3f cmd=%.0f actual=%.0f"
                % (
                    self.write_count,
                    self.chunk_step + 1,
                    self.actions_to_execute,
                    np.array2string(cmd_deg, precision=1, suppress_small=True),
                    np.array2string(actual_deg, precision=1, suppress_small=True),
                    float(np.max(np.abs(gap))),
                    raw_grip,
                    float(g.gripper[0]),
                    actual_grip,
                )
            )
            if infer_ms is not None:
                msg += " infer_ms=%.1f" % infer_ms
            log_info(self, msg)

    def ai_worker_loop(self) -> None:
        while rclpy.ok() and not _STOP_REQUESTED:
            if self.robot_ready_for_ai:
                self.ai_control_loop()
            time.sleep(max(0.0, 1.0 / max(self.args.ai_hz, 1.0)))

    def ai_control_loop(self) -> None:
        """execute_openpi.py-style AI loop via ActionChunkBroker."""
        if _STOP_REQUESTED or not self.robot_ready_for_ai:
            return

        observation = self.get_observation_from_ros()
        if observation is None:
            self.get_logger().warn("Waiting for data... skip inference", throttle_duration_sec=2.0)
            return

        infer_ms = None
        try:
            if self.chunk_step == 0:
                log_info(self, "Running policy inference...")
                t0 = time.monotonic()
                result = self.policy.infer(observation)
                infer_ms = (time.monotonic() - t0) * 1000.0
                action = result.get("actions", None)
                if action is None:
                    self.get_logger().error("Policy response missing 'actions'.")
                    return
                action = np.asarray(action, dtype=np.float64)
                if action.ndim != 1 or action.size < STATE_DIM:
                    self.get_logger().error(f"Invalid action shape from broker: {action.shape}")
                    return
                obs_joints = observation["observation/state"][:ARM_DOF].astype(np.float64)
                log_info(
                    self,
                    "Broker fetched next chunk in %.1fms, executing %d cached actions. |a0-cur|max=%.2fdeg"
                    % (
                        infer_ms,
                        self.actions_to_execute,
                        float(np.max(np.abs(np.degrees(action[:ARM_DOF] - obs_joints)))),
                    ),
                )
            else:
                result = self.policy.infer(observation)
                action = result.get("actions", None)
                if action is None:
                    self.get_logger().error("Policy response missing 'actions'.")
                    return
                action = np.asarray(action, dtype=np.float64)
                if action.ndim != 1 or action.size < STATE_DIM:
                    self.get_logger().error(f"Invalid action shape from broker: {action.shape}")
                    return
            log_info(
                self,
                "Executing action %d/%d from cached sequence"
                % (self.chunk_step + 1, self.actions_to_execute),
            )

            if action.size < STATE_DIM or np.any(~np.isfinite(action[:STATE_DIM])):
                self.get_logger().error("Invalid action vector from policy (size/NaN/Inf).")
                return

            ok = self.execute_action_set_joint(action, infer_ms=infer_ms)
            if not ok:
                self.get_logger().error("Stopping VLA v2 because /arm/set_joint did not reach the requested target.")
                trigger_stop()
                return
            self.chunk_step = (self.chunk_step + 1) % self.actions_to_execute

        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f"Inference/control error: {exc}")

    def close(self) -> None:
        for ch in (self.arm_in, self.arm_out, self.grip_in, self.grip_out):
            ch.close()


def parse_args():
    parser = argparse.ArgumentParser(description="Rokae OpenPI execution, execute_openpi.py-style")
    parser.add_argument("--server-host", default=SERVER_HOST)
    parser.add_argument("--server-port", type=int, default=SERVER_PORT)
    parser.add_argument("--prompt", default=PROMPT)
    parser.add_argument("--hz", "--ai-hz", dest="ai_hz", type=float, default=AI_HZ)
    parser.add_argument("--actions-to-execute", "--actions-per-chunk", dest="actions_to_execute",
                        type=int, default=ACTIONS_TO_EXECUTE)
    parser.add_argument("--reach-threshold-deg", type=float, default=REACH_THRESHOLD_DEG,
                        help="/arm/set_joint zone threshold; next action is sent only after success")
    parser.add_argument("--set-joint-service-timeout-sec", type=float,
                        default=SET_JOINT_SERVICE_TIMEOUT_SEC)
    parser.add_argument("--set-joint-zone-deg", type=float, default=SET_JOINT_ZONE_DEG,
                        help="zone passed to /arm/set_joint. 0 uses the driver's blocking MoveAbsJ path")
    parser.add_argument("--actual-reach-timeout-sec", type=float, default=ACTUAL_REACH_TIMEOUT_SEC,
                        help="extra timeout for verifying shm actual joints reached the target")
    parser.add_argument("--go-home-on-start", dest="go_home_on_start", action="store_true",
                        default=GO_HOME_ON_START,
                        help="move to the training home pose via /arm/set_joint before inference")
    parser.add_argument("--no-go-home-on-start", dest="go_home_on_start", action="store_false")
    parser.add_argument("--home-joints-deg", nargs=ARM_DOF, type=float, default=HOME_JOINTS_DEG,
                        help="7 home joints in degrees")
    parser.add_argument("--home-reach-threshold-deg", type=float, default=HOME_REACH_THRESHOLD_DEG)
    parser.add_argument("--home-actual-reach-timeout-sec", type=float,
                        default=HOME_ACTUAL_REACH_TIMEOUT_SEC)
    parser.add_argument("--switch-servo-off-on-start", dest="switch_servo_off_on_start",
                        action="store_true", default=SWITCH_SERVO_OFF_ON_START,
                        help="turn /arm/switch_servo_vla off before using /arm/set_joint")
    parser.add_argument("--no-switch-servo-off-on-start", dest="switch_servo_off_on_start",
                        action="store_false")
    parser.add_argument("--head-topic", default=HEAD_TOPIC)
    parser.add_argument("--left-topic", default=LEFT_TOPIC)
    parser.add_argument("--right-topic", default=RIGHT_TOPIC)
    parser.add_argument("--arm-info-topic", default=ARM_INFO_TOPIC)
    parser.add_argument("--hold-current-on-start", dest="hold_current_on_start", action="store_true",
                        default=HOLD_CURRENT_ON_START,
                        help="copy current actual joints into shmArmIn before inference starts")
    parser.add_argument("--no-hold-current-on-start", dest="hold_current_on_start", action="store_false")
    args, _ = parser.parse_known_args()
    if args.ai_hz <= 0.0:
        parser.error("--hz/--ai-hz must be > 0")
    if args.actions_to_execute <= 0:
        parser.error("--actions-to-execute must be > 0")
    if args.reach_threshold_deg < 0.0:
        parser.error("--reach-threshold-deg must be >= 0")
    if args.set_joint_service_timeout_sec <= 0.0:
        parser.error("--set-joint-service-timeout-sec must be > 0")
    if args.set_joint_zone_deg < 0.0:
        parser.error("--set-joint-zone-deg must be >= 0")
    if args.actual_reach_timeout_sec <= 0.0:
        parser.error("--actual-reach-timeout-sec must be > 0")
    if args.home_reach_threshold_deg < 0.0:
        parser.error("--home-reach-threshold-deg must be >= 0")
    if args.home_actual_reach_timeout_sec <= 0.0:
        parser.error("--home-actual-reach-timeout-sec must be > 0")
    return args


def main() -> None:
    args = parse_args()
    log_path = open_log()

    kbd_thread = threading.Thread(target=keyboard_listener_thread, daemon=True)
    kbd_thread.start()

    rclpy.init()
    node = RokaePolicyClient(args)
    log_info(node, f"logging to {log_path}")

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        trigger_stop()
    finally:
        try:
            node.close()
            node.destroy_node()
        finally:
            if rclpy.ok():
                rclpy.shutdown()
            close_log()


if __name__ == "__main__":
    main()
