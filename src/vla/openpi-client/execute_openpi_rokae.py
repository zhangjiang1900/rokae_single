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
PROMPT = "Pick up the object."

HEAD_TOPIC = "/head/color/image_raw/compressed"   # -> observation.images.top  (base_0_rgb)
SCENE_TOPIC = "/scene/color/image_raw/compressed"  # -> images.left & images.right

CONTROL_HZ = 25.0          # = 40ms, MUST match the VLA servo period (switchServoMode_VLA / switch_servo_vla).
                           # We push raw targets at this rate; the arm servo loop also runs at 40ms so each
                           # target gets a fresh 40ms interpolation horizon -> no 8ms "reach-and-wait" 30Hz jitter.
                           # (Training was 30fps; replaying at 25Hz just plays the H-step chunk ~20% slower.)
ACTIONS_PER_CHUNK = 25     # (legacy open-loop path only) execute first N of H=30 then re-infer
ARM_DOF = 7
STATE_DIM = 8              # 7 joints + 1 gripper

# ── temporal ensembling (ACT-style) — the fix for the A->B->A retreat ──────────
# Root cause of the retreat: we replanned open-loop and HARD-SWITCHED chunks every ~1s, so
# each new chunk's frame-0 (8-12 deg from current) yanked the arm. Instead, infer continuously
# in a background thread and, at every 40ms control step, command a recency-weighted AVERAGE of
# all overlapping chunks that predict THIS timestep. Overlapping predictions vote -> the
# between-chunk discontinuity (and the overspeed) is smoothed away, while a single chunk's own
# 30-step A->B ramp still moves you to far targets gradually.
ENSEMBLE = True
ENSEMBLE_M = 0.3           # exp weight vs chunk age in steps: larger=favor newest (responsive/decisive),
                           # smaller=smoother/laggier. m=0.1 averaged ~10 chunks -> 1deg/s crawl + dither;
                           # 0.3 makes the newest plan dominate (effective ~3-4 chunks). Try 0.5 for snappier.
ENSEMBLE_LOG_EVERY = 25    # log the blended command + buffer depth every N control steps (~1s)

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
# straight to shmArmIn at CONTROL_HZ. The arm DRIVER already runs a vel/acc/jerk filter
# (RokaeArmNodeStage1Filter, tau=0.1, 8ms) on shmArmIn before servoing — same filter VR
# relies on. Adding a 2nd low-pass here only made the arm lag (one tiny step per 30Hz target).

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


def open_log() -> pathlib.Path:
    """Open logs/vla_<timestamp>.log (line-buffered) so the chunk diagnostics are persisted."""
    global _LOG_FH
    LOG_DIR.mkdir(parents=True, exist_ok=True)
    path = LOG_DIR / ("vla_" + datetime.datetime.now().strftime("%Y%m%d_%H%M%S") + ".log")
    _LOG_FH = open(path, "a", buffering=1)
    return path


def flog(msg: str) -> None:
    if _LOG_FH is not None:
        _LOG_FH.write(datetime.datetime.now().strftime("%H:%M:%S.%f")[:-3] + "  " + msg + "\n")


def close_log() -> None:
    global _LOG_FH
    if _LOG_FH is not None:
        _LOG_FH.close()
        _LOG_FH = None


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
        self._scene = None
        self.step = 0   # control-loop step index; the inference thread tags chunks with it

        qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                         history=HistoryPolicy.KEEP_LAST, depth=2)
        self.create_subscription(CompressedImage, HEAD_TOPIC,
                                 lambda m: self._on_img("head", m), qos)
        self.create_subscription(CompressedImage, SCENE_TOPIC,
                                 lambda m: self._on_img("scene", m), qos)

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
            else:
                self._scene = rgb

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
            head, scene = self._head, self._scene
        if head is None or scene is None:
            return None
        return {
            "observation/state": self.read_state(),
            "observation/images/top": head,
            "observation/images/left": scene,
            "observation/images/right": scene,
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
        """Engage the VLA servo mode (40ms period) so the driver follows shmArmIn at the VLA rate
        (call AFTER hold_current_in_shm). switchServoMode_VLA powers on internally, so no separate
        enable/servo_move_enable needed. This is the dedicated /arm/switch_servo_vla path — it does
        NOT touch the VR / v4 (8ms) servo."""
        req = SwitchServo.Request(); req.servo_mode = True
        self._call(self.switch_servo_cli, req, "/arm/switch_servo_vla", timeout=10.0)

    # ── write one 8-dim action to shm (7 joints + gripper): RAW absolute target, like VR ──
    def write_action(self, action):
        cur = self.arm_out.read().left_arm_joints[:ARM_DOF]
        cmd = ArmStruct()
        for i in range(ARM_DOF):
            t = float(action[i])
            # push the absolute target straight through; driver's Stage1Filter smooths it.
            # only guard against a non-finite inference (keep last actual on that joint).
            cmd.left_arm_joints[i] = t if math.isfinite(t) else float(cur[i])
        self.arm_in.set(cmd)

        # write shmGripperIn; driver does clamp_binary_gripper(>=0.5) then scales (1=open,0=close)
        g = GripperStruct()
        g.gripper[0] = 1.0 if float(action[ARM_DOF]) >= GRIPPER_THRESHOLD else 0.0
        g.gripper[1] = 0.0
        self.grip_in.set(g)

    def close(self):
        for ch in (self.arm_in, self.arm_out, self.grip_in, self.grip_out):
            ch.close()


# ───────────────────────── inference (background thread) ─────────────────────────
def inference_worker(node: RokaeVLANode, buf: deque, buf_lock: threading.Lock,
                     stop_evt: threading.Event):
    """Continuously infer the latest obs and push (t0_step, chunk) into the ring buffer.
    t0_step = control-loop step index captured at obs time, so chunk[k] maps to control step
    t0_step + k. Because we capture t0 BEFORE the ~100ms infer, the ensemble naturally skips the
    chunk's first ~3 (already-elapsed) frames — no latency-induced lag or snap."""
    while not stop_evt.is_set() and rclpy.ok():
        obs = node.build_observation()
        if obs is None:
            time.sleep(0.02)
            continue
        t0 = node.step                                   # step at obs-capture time
        try:
            result = node.policy.infer(obs)
        except Exception as e:  # noqa: BLE001
            node.get_logger().error(f"infer failed: {e}")
            time.sleep(0.5)
            continue
        chunk = np.asarray(result["actions"], dtype=np.float64)   # (H, 8)
        with buf_lock:
            buf.append((t0, chunk))

        cur = np.asarray(obs["observation/state"][:ARM_DOF], dtype=np.float64)
        a0, aN = chunk[0][:ARM_DOF], chunk[-1][:ARM_DOF]
        log_info(node, "chunk@step%d: |a0-cur|max=%.2f deg  a0-cur=%s  span=%s grip0=%.0f"
                 % (t0, float(np.max(np.abs(np.degrees(a0 - cur)))),
                    np.array2string(np.degrees(a0 - cur), precision=1, suppress_small=True),
                    np.array2string(np.degrees(aN - a0), precision=1, suppress_small=True),
                    float(chunk[0][ARM_DOF])))


def ensemble_action(buf: deque, buf_lock: threading.Lock, s: int):
    """Recency-weighted average over all buffered chunks that predict control step s
    (ACT temporal aggregation). Returns (blended_action[8] | None, num_contributing_chunks)."""
    acts, weights = [], []
    with buf_lock:
        snapshot = list(buf)
    for (t0, chunk) in snapshot:
        age = s - t0
        if 0 <= age < len(chunk):
            acts.append(chunk[age])
            weights.append(math.exp(-ENSEMBLE_M * age))   # newer chunk (smaller age) -> larger weight
    if not acts:
        return None, 0
    w = np.asarray(weights)
    w /= w.sum()
    return (np.stack(acts) * w[:, None]).sum(axis=0), len(acts)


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
    period = 1.0 / CONTROL_HZ
    home_servo_handoff(node)

    if not ENSEMBLE:
        _legacy_open_loop(node, period)
        return

    # === async inference + temporal ensembling ===
    buf: deque = deque(maxlen=64)
    buf_lock = threading.Lock()
    stop_evt = threading.Event()
    worker = threading.Thread(target=inference_worker,
                              args=(node, buf, buf_lock, stop_evt), daemon=True)
    worker.start()

    log_info(node, "starting VLA control loop (temporal ensembling m=%.3f, %.0fHz)"
             % (ENSEMBLE_M, CONTROL_HZ))
    while rclpy.ok() and not buf:               # wait for the first chunk
        time.sleep(0.02)

    held = 0
    try:
        while rclpy.ok():
            loop_t0 = time.monotonic()
            s = node.step
            act, depth = ensemble_action(buf, buf_lock, s)
            if act is not None:
                node.write_action(act)
                held = 0
                if s % ENSEMBLE_LOG_EVERY == 0:
                    log_info(node, "step %d depth=%d cmd(deg)=%s grip=%.0f"
                             % (s, depth,
                                np.array2string(np.degrees(act[:ARM_DOF]), precision=1,
                                                suppress_small=True),
                                1.0 if act[ARM_DOF] >= GRIPPER_THRESHOLD else 0.0))
            else:
                held += 1
                if held == 1 or held % 25 == 0:
                    node.get_logger().warn(f"no chunk covers step {s} (inference stalled?) — holding")
            node.step = s + 1
            time.sleep(max(0.0, period - (time.monotonic() - loop_t0)))   # pace at CONTROL_HZ
    finally:
        stop_evt.set()
        worker.join(timeout=2.0)


def _legacy_open_loop(node: RokaeVLANode, period: float):
    """Original open-loop replan (execute first ACTIONS_PER_CHUNK then re-infer). Kept for
    comparison / fallback when ENSEMBLE=False. This is the path that exhibits the A->B->A retreat."""
    log_info(node, "starting VLA control loop (legacy open-loop replan)")
    while rclpy.ok():
        obs = node.build_observation()
        if obs is None:
            time.sleep(period)
            continue
        try:
            result = node.policy.infer(obs)
        except Exception as e:  # noqa: BLE001
            node.get_logger().error(f"infer failed: {e}")
            time.sleep(0.5)
            continue

        actions = np.asarray(result["actions"])      # (H, 8)
        n = min(ACTIONS_PER_CHUNK, len(actions))
        cur = np.asarray(obs["observation/state"][:ARM_DOF], dtype=np.float64)
        a0, aN = actions[0][:ARM_DOF].astype(np.float64), actions[n - 1][:ARM_DOF].astype(np.float64)
        log_info(node, "chunk: |a0-cur|max=%.2f deg  a0-cur=%s  span=%s grip0=%.0f"
                 % (float(np.max(np.abs(np.degrees(a0 - cur)))),
                    np.array2string(np.degrees(a0 - cur), precision=1, suppress_small=True),
                    np.array2string(np.degrees(aN - a0), precision=1, suppress_small=True),
                    float(actions[0][ARM_DOF])))

        for k in range(n):
            if not rclpy.ok():
                break
            t0 = time.monotonic()
            node.write_action(actions[k])
            time.sleep(max(0.0, period - (time.monotonic() - t0)))   # pace at CONTROL_HZ


def main():
    log_path = open_log()
    rclpy.init()
    node = RokaeVLANode()
    log_info(node, f"logging to {log_path}")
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
