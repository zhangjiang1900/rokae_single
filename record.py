#!/usr/bin/env python
"""
Rokae single-arm data recording GUI (tkinter) — single-window edition.

ONE window, three phases (the camera grid is reused in place, no extra popups):
    record  : 2x2 live camera grid (head top-center, left & right below) + status.
    review  : after Stop the SAME 2x2 grid swaps to playback of the just-recorded bag.
    confirm : Keep / Discard inline (loops the playback so you can review).

VR right controller (read-only; does NOT touch the arm/teleop path):
    A  = Start recording (idle)  /  Keep  (review)      → "confirm"
    B  = Stop recording (recording) / Discard (review)  → "cancel"
Left controller (X/Y/LB/LT) still drives the arm via system_node_vr — untouched here.

Display previews are downscaled for a tidy 2x2 layout; the RECORDING itself is done
by the `sampler` node over WebSocket at full camera resolution (640x480) — unaffected.

Prerequisites (source conda+ros+install in each terminal):
    ros2 run sampler_bag_server tcp_bag_server
    ros2 run sampler_py rs_camera_node
    ros2 run sampler_py sampler
Joint/TCP/gripper display also needs:
    ros2 run sampler_py sampler_driver_state  (+ control stack)
VR buttons need the teleop stack running (system_node_vr publishing /system_vr/vr_state).

Data saved to: /home/zj/rokae_single/record_data/<date>/<name>/bag/
"""
# ── self-supervising launch ──────────────────────────────────────────────────
# OpenCV, Pillow and the ROS DDS libs each bundle their own copies of common
# shared libraries (libjpeg/png/tiff, …). On this machine, importing them together
# corrupts the interpreter heap a small fraction of the time → a random SIGSEGV or
# "impossible" TypeError (e.g. "'bool' object is not callable" in enum.py) *during
# startup*. The import ORDER below (Pillow → ROS → OpenCV) cuts that from ~25% to
# ~2%; this tiny stdlib-only supervisor relaunches the rare startup that still dies.
# The parent imports nothing heavy, so it can't crash. A real session lasts >10 s
# and a startup crash dies in <10 s, so only fast failures are retried.
import os, sys, time
if os.environ.get("RECORD_SUPERVISED") != "1":
    import subprocess
    _env = {**os.environ, "RECORD_SUPERVISED": "1"}
    for _attempt in range(1, 26):
        _t0 = time.time()
        _rc = subprocess.call([sys.executable, os.path.abspath(__file__)] + sys.argv[1:], env=_env)
        if _rc == 0 or (time.time() - _t0) >= 10:
            sys.exit(_rc)
        print(f"[record.py] startup crash (rc={_rc}); relaunching {_attempt}/25…", file=sys.stderr)
        time.sleep(0.3)
    sys.exit(1)

# ── (supervised child) numpy/h5py/websockets ABI guard ───────────────────────
# ~/.local holds numpy/h5py/websockets built for the *system* Python; importing
# those cross-ABI C-extensions into this (conda) Python also corrupts the heap.
# Put the active env's site-packages ahead of user-site so its ABI-matched builds
# win, while ~/.local still serves pure-Python deps. Must run before cv2/numpy.
import site as _site, sysconfig as _sysconfig
_envsite  = _sysconfig.get_paths().get("purelib")
_usersite = _site.getusersitepackages() if _site.ENABLE_USER_SITE else None
if (_envsite and _usersite and _envsite in sys.path and _usersite in sys.path
        and sys.path.index(_envsite) > sys.path.index(_usersite)):
    sys.path.remove(_envsite)
    sys.path.insert(sys.path.index(_usersite), _envsite)

import asyncio
import collections
import datetime
import json
import queue
import shutil
import threading
import tkinter as tk
from pathlib import Path
from tkinter import messagebox, ttk

# Heavy C-extensions, in the only order that's (mostly) crash-free on this box:
#   1) Pillow BEFORE OpenCV    2) ROS BEFORE OpenCV.   Do NOT reorder.
from PIL import Image, ImageTk
import rclpy
import rosbag2_py
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import CompressedImage
from driver_pvt.msg import DriverPVT
from end_pos.msg import EndPos
from control_profile_common.msg import ControlProfile
from remote_common.msg import VpControl   # VR controller buttons (read-only, published by system_node_vr)
from system_common.msg import SystemInfo
import cv2
import numpy as np
import websockets

from record_control_profile import (
    build_control_profile_snapshot,
    mark_profile_inconsistent,
    validate_profile_pair,
)

# bag_to_h5.py lives next to this file; imported lazily (it pulls in h5py) only when
# a recording is converted, to keep the startup import surface minimal.
sys.path.insert(0, str(Path(__file__).resolve().parent))

RECORD_ROOT = Path("/home/zj/rokae_single/record_data")
WS_URI      = "ws://localhost:18780"

CAMERAS = [
    ("/head/color/image_raw/compressed",  "head (D405)",    "640x480"),
    ("/left/color/image_raw/compressed",  "left (D435)",    "640x480"),
    ("/right/color/image_raw/compressed", "right (D435)",   "640x480"),
]
# Smaller on-screen previews so the 2x2 grid fits one screen with no scrolling.
# (Recording stays full-res; this only affects what we draw.)
DISP_W, DISP_H = 320, 240
ARM_LIMB     = 2   # DriverPVT.limbs[2] = left arm 7-DOF
GRIPPER_LIMB = 7   # DriverPVT.limbs[7] = lhand gripper
SERVO_MODE_TOPIC = "/system_vr/get_info"
SERVO_MODE_JOINT = 4
SERVO_MODE_CARTESIAN = 5
ARM_CONTROL_PROFILE_TOPIC = "/arm/control_profile"
SYSTEM_CONTROL_PROFILE_TOPIC = "/system_vr/control_profile"
CONTROL_PROFILE_MAX_AGE_S = 1.0

# Auto-discard quality gates: bad takes are AUTO-archived into <date>/discard/<name>/ with a
# reason file. A *manual* Discard (button / VR-B) still hard-deletes regardless of these.
AUTO_MIN_DURATION_S = 2.0    # too short → likely an accidental start/stop
AUTO_MIN_FPS        = 28.0   # a camera dropped below the 30Hz target during the take

BG = "#1e1e1e"


# ──────────────────────── bag reader ────────────────────────
def read_bag_frames(bag_path: Path) -> dict[str, list]:
    """Return {topic: [(timestamp_ns, bgr_ndarray), ...]} sorted by time."""
    topics = {t for t, _, _ in CAMERAS}
    frames: dict[str, list] = {t: [] for t in topics}

    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=str(bag_path), storage_id="sqlite3"),
        rosbag2_py.ConverterOptions("", ""),
    )
    reader.set_filter(rosbag2_py.StorageFilter(topics=list(topics)))

    while reader.has_next():
        topic, data, ts = reader.read_next()
        if topic not in topics:
            continue
        msg = deserialize_message(bytes(data), CompressedImage)
        img = cv2.imdecode(np.frombuffer(bytes(msg.data), np.uint8), cv2.IMREAD_COLOR)
        if img is not None:
            frames[topic].append((ts, img))

    for lst in frames.values():
        lst.sort(key=lambda x: x[0])
    return frames


def merge_bag_frames(frames: dict[str, list]) -> list:
    """Flatten {topic: [(ts, img)]} into a single time-sorted [(ts, topic, img)] list."""
    merged = []
    for topic, flist in frames.items():
        for ts, img in flist:
            merged.append((ts, topic, img))
    merged.sort(key=lambda x: x[0])
    return merged


# ──────────────────────── ROS preview node ────────────────────────
class PreviewNode(Node):
    def __init__(self):
        super().__init__("record_gui_preview")
        self.lock = threading.Lock()
        self.frames     = {t: None for t, _, _ in CAMERAS}
        self.driver_pvt = None
        self.end_pose   = None
        # per-camera receive timestamps → live FPS (status sidebar); state/vr freshness → online flags
        self.frame_times = {t: collections.deque(maxlen=120) for t, _, _ in CAMERAS}
        self.pvt_last_ts    = 0.0
        self.end_last_ts    = 0.0
        self.vr_online_flag = False
        self.servo_mode     = None
        self.servo_last_ts  = 0.0
        self.control_profiles = {"arm": None, "system": None}

        qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                         history=HistoryPolicy.KEEP_LAST, depth=2)
        for topic, _, _ in CAMERAS:
            self.create_subscription(CompressedImage, topic,
                                     lambda m, t=topic: self._on_img(t, m), qos)
        self.create_subscription(DriverPVT, "/sampler/driver_pvt", self._on_pvt, 10)
        self.create_subscription(EndPos, "/sampler/end_pos", self._on_end, 10)

        # VR right-controller buttons (A/B) → record control. Read-only subscribe to the state
        # system_node_vr already publishes (/system_vr/vr_state); touches no other module.
        # Edge-detect every system state message and queue events for the Tk thread to dispatch.
        self.vr_events  = queue.Queue()
        self._prev_a = self._prev_b = False
        self.vr_last_ts = 0.0
        vr_qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                            history=HistoryPolicy.KEEP_LAST, depth=10)
        self.create_subscription(VpControl, "/system_vr/vr_state", self._on_vr, vr_qos)
        # system_node_vr publishes the active teleop path in every SystemInfo:
        # ctrl_mode=4 is joint and ctrl_mode=5 is Cartesian.  Reading the same
        # live telemetry used by the recorder avoids depending on an async
        # parameter service, which can remain pending in the GUI executor.
        self.create_subscription(
            SystemInfo, SERVO_MODE_TOPIC, self._on_system_info, 10
        )
        profile_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.create_subscription(
            ControlProfile,
            ARM_CONTROL_PROFILE_TOPIC,
            lambda msg: self._on_control_profile("arm", msg),
            profile_qos,
        )
        self.create_subscription(
            ControlProfile,
            SYSTEM_CONTROL_PROFILE_TOPIC,
            lambda msg: self._on_control_profile("system", msg),
            profile_qos,
        )

    def _on_control_profile(self, expected_owner: str, msg: ControlProfile):
        state = {
            "owner": str(msg.owner),
            "profile": str(msg.profile),
            "active": bool(msg.active),
            "mode": int(msg.mode),
            "period_s": float(msg.period_s),
            "config_revision": str(msg.config_revision),
            "config_fingerprint": str(msg.config_fingerprint),
            "received_monotonic": time.monotonic(),
        }
        with self.lock:
            self.control_profiles[expected_owner] = state

    def _on_system_info(self, msg: SystemInfo):
        if msg.ctrl_mode == SERVO_MODE_CARTESIAN:
            mode = "cartesian"
        elif msg.ctrl_mode == SERVO_MODE_JOINT:
            mode = "joint"
        else:
            mode = None
        with self.lock:
            self.servo_mode = mode
            self.servo_last_ts = time.monotonic()

    def _on_vr(self, msg: VpControl):
        self.vr_last_ts = time.monotonic()
        self.vr_online_flag = bool(msg.online)
        if not msg.online:
            self._prev_a = self._prev_b = False
            return
        a, b = bool(msg.button_a), bool(msg.button_b)
        if a and not self._prev_a:          # rising edge only → one event per press
            self.vr_events.put("A")
        if b and not self._prev_b:
            self.vr_events.put("B")
        self._prev_a, self._prev_b = a, b

    def _on_img(self, topic, msg):
        self.frame_times[topic].append(time.monotonic())   # every received frame → FPS
        img = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)
        if img is not None:
            with self.lock:
                self.frames[topic] = img

    def _on_pvt(self, msg):
        with self.lock:
            self.driver_pvt = msg
            self.pvt_last_ts = time.monotonic()

    def _on_end(self, msg):
        with self.lock:
            self.end_pose = msg
            self.end_last_ts = time.monotonic()

    def get_frame(self, topic):
        with self.lock:
            f = self.frames[topic]
            return None if f is None else f.copy()

    def get_joints_gripper(self):
        with self.lock:
            msg = self.driver_pvt
        if msg is None or len(msg.limbs) <= GRIPPER_LIMB:
            return None, None
        arm  = [j.q for j in msg.limbs[ARM_LIMB].joints]
        grip = msg.limbs[GRIPPER_LIMB].joints[0].q if msg.limbs[GRIPPER_LIMB].joints else None
        return arm, grip

    def get_tcp_pose(self):
        """Return measured left TCP as [x, y, z, qw, qx, qy, qz] (m, wxyz)."""
        with self.lock:
            msg = self.end_pose
        if msg is None or len(msg.ee_pose_l) < 7:
            return None
        pose = [float(v) for v in msg.ee_pose_l[:7]]
        return pose if all(np.isfinite(pose)) else None

    def get_fps(self, topic, window=1.5):
        """Live receive rate (Hz) for a camera topic over the last `window` seconds."""
        now = time.monotonic()
        recent = [t for t in list(self.frame_times[topic]) if now - t <= window]
        return len(recent) / window if len(recent) >= 2 else 0.0

    def arm_gripper_online(self):
        """(arm_ok, gripper_ok): driver_pvt is fresh (<1s) AND that limb has joints."""
        with self.lock:
            msg   = self.driver_pvt
            fresh = (time.monotonic() - self.pvt_last_ts) < 1.0
        if not fresh or msg is None or len(msg.limbs) <= GRIPPER_LIMB:
            return False, False
        arm_ok  = len(msg.limbs[ARM_LIMB].joints) > 0
        grip_ok = len(msg.limbs[GRIPPER_LIMB].joints) > 0
        return arm_ok, grip_ok

    def tcp_online(self):
        with self.lock:
            msg = self.end_pose
            fresh = (time.monotonic() - self.end_last_ts) < 1.0
        return fresh and msg is not None and len(msg.ee_pose_l) >= 7

    def vr_online(self):
        return self.vr_online_flag and (time.monotonic() - self.vr_last_ts) < 1.0

    def get_servo_mode(self):
        with self.lock:
            mode = self.servo_mode
            fresh = (time.monotonic() - self.servo_last_ts) < 1.0
        return mode if fresh else None

    def get_control_profile_pair(self):
        with self.lock:
            system = self.control_profiles["system"]
            arm = self.control_profiles["arm"]
            return (
                None if system is None else dict(system),
                None if arm is None else dict(arm),
            )

    def get_control_profile_status(self):
        system, arm = self.get_control_profile_pair()
        return validate_profile_pair(
            system,
            arm,
            time.monotonic(),
            CONTROL_PROFILE_MAX_AGE_S,
        )

    def drain_vr_events(self):
        """Discard any buffered presses (e.g. from teleop before the GUI was ready)."""
        try:
            while True:
                self.vr_events.get_nowait()
        except queue.Empty:
            pass


# ──────────────────────── WebSocket recorder ────────────────────────
class RecorderWS:
    def __init__(self, uri):
        self.uri   = uri
        self.loop  = asyncio.new_event_loop()
        self.ws    = None
        self.ok    = threading.Event()
        self._stop = False
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self):
        asyncio.set_event_loop(self.loop)
        self.loop.run_until_complete(self._main())

    async def _main(self):
        # Keep (re)connecting so record.py can be launched BEFORE `sampler`, and so it
        # recovers automatically if the sampler node is restarted mid-session.
        while not self._stop:
            try:
                self.ws = await websockets.connect(self.uri)
                self.ok.set()
                async for _ in self.ws:          # block until the connection drops
                    pass
            except Exception:
                pass                              # sampler not up yet / dropped → retry below
            finally:
                self.ok.clear()
                self.ws = None
            if self._stop:
                break
            await asyncio.sleep(1.5)              # poll until the sampler node appears

    def _send(self, payload):
        if self.ws is None:
            raise RuntimeError("sampler not connected")
        fut = asyncio.run_coroutine_threadsafe(
            self.ws.send(json.dumps(payload)), self.loop)
        fut.result(timeout=10)

    def start(self, folder: str):
        self._send({"cmd": "START_TELEMETRY", "mid": 1, "type": "TelemetryPayload",
                    "data": {"temp_folder": folder, "data_folder": folder,
                             "equipment": "rokae", "fps": 30}})

    def stop(self):
        self._send({"cmd": "STOP_TELEMETRY", "mid": 2,
                    "type": "EmptyPayload", "data": {}})


# ──────────────────────── main GUI (single window) ────────────────────────
class App:
    """States: idle → counting → recording → loading → confirm → idle."""

    def __init__(self, root, node: PreviewNode, rec: RecorderWS):
        self.root = root
        self.node = node
        self.rec  = rec
        self.state = "idle"
        self.cur_folder = None
        self._t0 = None
        self.control_profile_snapshot = None

        # playback state (used in "confirm")
        self._pb_frames = []
        self._pb_cur    = {t: None for t, _, _ in CAMERAS}

        root.title("Rokae Data Recorder")
        root.configure(bg=BG)

        # ── outer layout (portrait): cameras stacked LEFT, status sidebar RIGHT, vertical split ──
        outer = tk.Frame(root, bg=BG)
        outer.pack(fill="both", expand=True)
        content = tk.Frame(outer, bg=BG)
        content.pack(side="left", fill="both", expand=True)
        tk.Frame(outer, bg="#3c3c3c", width=2).pack(side="left", fill="y")  # divider between cams|status
        self.sidebar = tk.Frame(outer, bg="#252526")
        self.sidebar.pack(side="left", fill="y")
        self._build_sidebar()

        # ── top bar: status + timer (left), recording name (right) ──
        top = tk.Frame(content, bg=BG)
        top.pack(fill="x", padx=10, pady=(8, 2))

        self.status = tk.Label(top, text="● Idle", fg="#aaaaaa", bg=BG,
                               font=("Monospace", 20, "bold"))
        self.status.pack(side="left")
        self.timer = tk.Label(top, text="", fg="#dcdcaa", bg=BG,
                              font=("Monospace", 15))
        self.timer.pack(side="left", padx=12)

        name_box = tk.Frame(top, bg=BG)
        name_box.pack(side="right")
        tk.Label(name_box, text="name:", fg="#d4d4d4", bg=BG,
                 font=("Monospace", 11)).pack(side="left")
        self.name_var = tk.StringVar(value=self._default_name())
        self.name_entry = tk.Entry(name_box, textvariable=self.name_var, width=18,
                                   font=("Monospace", 12))
        self.name_entry.pack(side="left", padx=(4, 0))

        # ── camera grid: head on top (full width), left + right below (reused live↔playback) ──
        grid = tk.Frame(content, bg=BG)
        grid.pack(padx=8, pady=6)
        grid.columnconfigure(0, weight=1)
        grid.columnconfigure(1, weight=1)
        self.cam_labels: dict[str, tk.Label] = {}
        positions = {  # topic-substr → (row, col, columnspan)
            "/head/":  (0, 0, 2),
            "/left/":  (1, 0, 1),
            "/right/": (1, 1, 1),
        }
        ph = self._to_tk(self._placeholder("waiting for stream…"))
        for topic, title, res in CAMERAS:
            r, c, cs = next(v for k, v in positions.items() if k in topic)
            box = tk.LabelFrame(grid, text=f"{title}  {res}", fg="#4ec9b0",
                                bg=BG, font=("Monospace", 10, "bold"))
            box.grid(row=r, column=c, columnspan=cs, padx=4, pady=4)
            lbl = tk.Label(box, bg="black", image=ph)    # image → label is sized in pixels
            lbl.image = ph                               # keep ref (shared placeholder is fine)
            lbl.pack()
            self.cam_labels[topic] = lbl

        # ── VR hint ──
        tk.Label(content, text="VR right:  A = Start / Keep        B = Stop / Discard",
                 fg="#9cdcfe", bg=BG, font=("Monospace", 11)).pack(pady=(0, 2))

        # ── button bar: record controls XOR confirm controls (toggled by state) ──
        self.bar = tk.Frame(content, bg=BG)
        self.bar.pack(pady=4)

        self.record_bar = tk.Frame(self.bar, bg=BG)
        self.start_btn = tk.Button(self.record_bar, text="● Start (A)",
                                   command=self.on_start, bg="#2d7d2d", fg="white",
                                   font=("Monospace", 13, "bold"), width=14, height=2)
        self.start_btn.pack(side="left", padx=6)
        self.stop_btn = tk.Button(self.record_bar, text="■ Stop (B)",
                                  command=self.on_stop, bg="#7d2d2d", fg="white",
                                  font=("Monospace", 13, "bold"), width=14, height=2,
                                  state="disabled")
        self.stop_btn.pack(side="left", padx=6)

        self.confirm_bar = tk.Frame(self.bar, bg=BG)
        self._time_lbl = tk.Label(self.confirm_bar, text="0.0 / 0.0 s", fg="#d4d4d4",
                                  bg=BG, font=("Monospace", 10))
        self._time_lbl.pack(side="left", padx=(0, 6))
        self._pb_seeking = False
        self._progress = ttk.Scale(self.confirm_bar, from_=0, to=100, orient="horizontal",
                                   length=240, command=self._on_seek)
        self._progress.pack(side="left", padx=4)
        self._pause_btn = tk.Button(self.confirm_bar, text="⏸", width=3, bg="#555555",
                                    fg="white", font=("Monospace", 11, "bold"),
                                    command=self._toggle_pause)
        self._pause_btn.pack(side="left", padx=6)
        tk.Button(self.confirm_bar, text="Keep (A)", command=self._keep,
                  bg="#2d7d2d", fg="white", font=("Monospace", 12, "bold"),
                  width=10, height=2).pack(side="left", padx=6)
        tk.Button(self.confirm_bar, text="Discard (B)", command=self._discard,
                  bg="#7d2d2d", fg="white", font=("Monospace", 12, "bold"),
                  width=10, height=2).pack(side="left", padx=6)
        tk.Button(self.confirm_bar, text="Keep & next", command=self._keep_and_next,
                  bg="#3a5d8c", fg="white", font=("Monospace", 12, "bold"),
                  width=12, height=2).pack(side="left", padx=6)

        self.record_bar.pack()   # default view

        # ── info bar: joints + h5 + sampler/VR status ──
        info = tk.Frame(content, bg=BG)
        info.pack(fill="x", padx=10, pady=(2, 8))
        self.joint_txt = tk.Label(info, text="", fg="#9cdcfe", bg=BG,
                                  font=("Monospace", 10), justify="left")
        self.joint_txt.pack(anchor="w")
        self.h5_status = tk.Label(info, text="", fg="#808080", bg=BG,
                                  font=("Monospace", 10), justify="left", wraplength=640)
        self.h5_status.pack(anchor="w")
        self.ws_status = tk.Label(info, text="sampler: connecting…", fg="#dcdcaa",
                                  bg=BG, font=("Monospace", 10))
        self.ws_status.pack(anchor="w")

        self.node.drain_vr_events()   # ignore presses buffered before the GUI was ready
        self._refresh_count()         # show today's episode count immediately
        self._tick()

    # ── left status sidebar: arm / gripper / per-camera FPS / sampler / VR + today's count ──
    def _build_sidebar(self):
        sb, SBG = self.sidebar, "#252526"

        def hdr(txt):
            tk.Label(sb, text=txt, fg="#569cd6", bg=SBG,
                     font=("Monospace", 11, "bold")).pack(anchor="w", padx=10, pady=(10, 2))

        def row():
            lbl = tk.Label(sb, text="", fg="#d4d4d4", bg=SBG,
                           font=("Monospace", 11), anchor="w", justify="left")
            lbl.pack(anchor="w", padx=12)
            return lbl

        hdr("STATUS")
        self.st_servo = tk.Label(sb, text="", fg="#dcdcaa", bg=SBG,
                                 font=("Monospace", 13, "bold"), anchor="w")
        self.st_servo.pack(anchor="w", padx=12, pady=(0, 3))
        self.st_arm  = row()
        self.st_tcp  = row()
        self.st_grip = row()
        self.st_cam  = {t: row() for t, _, _ in CAMERAS}   # head / left / right (30Hz?)
        self.st_samp = row()
        self.st_vr   = row()

        hdr("TODAY")
        self.st_date  = row()
        self.st_count = tk.Label(sb, text="", fg="#4ec9b0", bg=SBG,
                                 font=("Monospace", 18, "bold"), anchor="w")
        self.st_count.pack(anchor="w", padx=12, pady=(2, 0))
        self.st_discard = tk.Label(sb, text="", fg="#f14c4c", bg=SBG,
                                   font=("Monospace", 11), anchor="w")
        self.st_discard.pack(anchor="w", padx=12)
        tk.Label(sb, text="kept = folders w/ bag/\nauto-discarded → discard/\n(refresh on keep/discard)",
                 fg="#808080", bg=SBG, font=("Monospace", 8), justify="left"
                 ).pack(anchor="w", padx=12, pady=(2, 10))
        self._last_count_t = 0.0

    @staticmethod
    def _dot(label, name, ok):
        label.config(text=f"{'●' if ok else '○'} {name:<8}{'online' if ok else 'no data'}",
                     fg="#4ec9b0" if ok else "#f14c4c")

    def _update_sidebar(self):
        profile_status = self.node.get_control_profile_status()
        if profile_status["ready"]:
            profile = profile_status["profile"].upper()
            color = "#c586c0" if profile.endswith("_CART") else "#569cd6"
            self.st_servo.config(text=f"Profile: {profile}", fg=color)
        else:
            self.st_servo.config(
                text=f"Profile: {profile_status['reason']}", fg="#dcdcaa"
            )

        arm_ok, grip_ok = self.node.arm_gripper_online()
        self._dot(self.st_arm,  "Arm",     arm_ok)
        self._dot(self.st_tcp,  "TCP",     self.node.tcp_online())
        self._dot(self.st_grip, "Gripper", grip_ok)
        for topic, title, _ in CAMERAS:
            name = title.split()[0]
            fps  = self.node.get_fps(topic)
            if fps < 1:
                self.st_cam[topic].config(text=f"○ {name:<6} no stream", fg="#f14c4c")
            elif fps >= 27:                                   # at ~30Hz target
                self.st_cam[topic].config(text=f"● {name:<6}{fps:4.0f} Hz", fg="#4ec9b0")
            else:                                             # streaming but below 30 (e.g. 15)
                self.st_cam[topic].config(text=f"▲ {name:<6}{fps:4.0f} Hz", fg="#dcdcaa")
        self._dot(self.st_samp, "sampler", self.rec.ok.is_set())
        self._dot(self.st_vr,   "VR",      self.node.vr_online())
        if time.monotonic() - self._last_count_t > 1.0:       # keep live vs external moves/deletes
            self._refresh_count()

    def _refresh_count(self):
        date_dir = RECORD_ROOT / datetime.date.today().strftime("%Y-%m-%d")
        try:                                              # kept = real episodes (folder w/ bag/)
            n = sum(1 for p in date_dir.iterdir()
                    if p.is_dir() and p.name != "discard" and (p / "bag").exists())
        except FileNotFoundError:
            n = 0
        try:                                              # auto-discarded takes archived under discard/
            nd = sum(1 for p in (date_dir / "discard").iterdir() if p.is_dir())
        except FileNotFoundError:
            nd = 0
        self.st_date.config(text=f"  {date_dir.name}", fg="#d4d4d4")
        self.st_count.config(text=f"  {n} kept")
        self.st_discard.config(text=(f"  {nd} auto-discarded" if nd else "  0 auto-discarded"))
        self._last_count_t = time.monotonic()

    # ── helpers ──
    def _default_name(self):
        return datetime.datetime.now().strftime("%H_%M_%S")

    def _to_tk(self, img):
        if (img.shape[1], img.shape[0]) != (DISP_W, DISP_H):
            img = cv2.resize(img, (DISP_W, DISP_H))
        rgb = cv2.cvtColor(img, cv2.COLOR_BGR2RGB)
        return ImageTk.PhotoImage(Image.fromarray(rgb))

    def _placeholder(self, text):
        img = np.zeros((DISP_H, DISP_W, 3), np.uint8)
        cv2.putText(img, text, (24, DISP_H // 2), cv2.FONT_HERSHEY_SIMPLEX,
                    0.6, (136, 136, 136), 1, cv2.LINE_AA)
        return img

    def _set_label(self, topic, img):
        if img is None:        # no frame yet → keep current placeholder / last frame
            return
        lbl = self.cam_labels[topic]
        tkimg = self._to_tk(img)
        lbl.configure(image=tkimg)
        lbl.image = tkimg

    def _show_record_bar(self):
        self.confirm_bar.pack_forget()
        self.record_bar.pack()

    def _show_confirm_bar(self):
        self.record_bar.pack_forget()
        self.confirm_bar.pack()

    # ── main loop: VR dispatch + live/playback render + info panel (~30 Hz) ──
    def _tick(self):
        self._poll_vr()
        self._update_sidebar()

        if self.state == "confirm":
            self._tick_playback()
        elif self.state != "loading":
            for topic, _, _ in CAMERAS:
                self._set_label(topic, self.node.get_frame(topic))

        # sampler WS status, live (camera/joint previews self-heal via ROS discovery)
        if self.rec.ok.is_set():
            self.ws_status.config(text="sampler: connected ●", fg="#4ec9b0")
        else:
            self.ws_status.config(text="sampler: not connected — start `ros2 run sampler_py sampler`",
                                  fg="#f14c4c")

        arm, grip = self.node.get_joints_gripper()
        tcp = self.node.get_tcp_pose()
        if arm is None:
            self.joint_txt.config(text="Joint/TCP/gripper: no data "
                                       "(needs sampler_driver_state + control stack)")
        else:
            js = "  ".join(f"{np.degrees(v):+6.1f}" for v in arm)
            gs = f"{grip:.3f}" if grip is not None else "—"
            tcp_text = ("no data" if tcp is None else
                        " ".join(f"{v:+.3f}" for v in tcp[:3]) + " m")
            self.joint_txt.config(
                text=f"Arm (deg): {js}    Gripper: {gs}\nTCP xyz: {tcp_text}")

        if self.state == "recording" and self._t0 is not None:
            self._monitor_control_profile()
            dt = (datetime.datetime.now() - self._t0).total_seconds()
            self.timer.config(text=f"Recorded {dt:5.1f} s")

        self.root.after(33, self._tick)

    # ── VR right-controller A/B dispatch ──
    def _poll_vr(self):
        try:
            while True:
                ev = self.node.vr_events.get_nowait()
                if ev == "A":
                    if self.state == "idle":
                        self.on_start()
                    elif self.state == "confirm":
                        self._keep()
                elif ev == "B":
                    if self.state == "recording":
                        self.on_stop()
                    elif self.state == "confirm":
                        self._discard()
        except queue.Empty:
            pass

    # ── start: 3-second countdown ──
    def _require_control_profile(self):
        status = self.node.get_control_profile_status()
        if status["ready"]:
            return True
        messagebox.showerror(
            "Control profile mismatch",
            "Recording is blocked until Arm and System report the same active "
            f"profile and period config.\n\n{status['reason']}",
        )
        return False

    @staticmethod
    def _profile_timestamp():
        return datetime.datetime.now().astimezone().isoformat(timespec="milliseconds")

    def _write_control_profile_metadata(self):
        if self.cur_folder is None or self.control_profile_snapshot is None:
            return
        self.cur_folder.mkdir(parents=True, exist_ok=True)
        path = self.cur_folder / "control_profile.json"
        path.write_text(
            json.dumps(self.control_profile_snapshot, indent=2, sort_keys=True) + "\n",
            encoding="utf-8",
        )

    def _start_control_profile_snapshot(self):
        system_profile, arm_profile = self.node.get_control_profile_pair()
        self.control_profile_snapshot = build_control_profile_snapshot(
            system_profile,
            arm_profile,
            self._profile_timestamp(),
        )
        self._write_control_profile_metadata()

    def _monitor_control_profile(self):
        if self.control_profile_snapshot is None:
            return
        system_profile, arm_profile = self.node.get_control_profile_pair()
        status = validate_profile_pair(
            system_profile,
            arm_profile,
            time.monotonic(),
            CONTROL_PROFILE_MAX_AGE_S,
        )
        reason = None
        if not status["ready"]:
            reason = status["reason"]
        elif status["profile"] != self.control_profile_snapshot["profile"]:
            reason = (
                "profile changed during recording: "
                f"start={self.control_profile_snapshot['profile']} "
                f"current={status['profile']}"
            )
        if reason is None:
            return
        event_count = len(self.control_profile_snapshot.get("events", []))
        mark_profile_inconsistent(
            self.control_profile_snapshot, reason, self._profile_timestamp()
        )
        if len(self.control_profile_snapshot.get("events", [])) != event_count:
            self._write_control_profile_metadata()

    def on_start(self):
        if self.state != "idle":
            return
        if not self._require_control_profile():
            return
        if not self.rec.ok.is_set():
            messagebox.showerror("Error", "sampler node not connected.")
            return
        date_dir = RECORD_ROOT / datetime.date.today().strftime("%Y-%m-%d")
        folder   = date_dir / self.name_var.get().strip()
        if (folder / "bag").exists():
            messagebox.showerror("Error", f"Name already exists:\n{folder}/bag")
            return
        date_dir.mkdir(parents=True, exist_ok=True)
        self.cur_folder = folder
        self.state = "counting"
        self.start_btn.config(state="disabled")
        self._countdown(3)

    def _countdown(self, n):
        if n > 0:
            self.status.config(text=f"Starting in {n}…", fg="#dcdcaa")
            self.root.after(1000, lambda: self._countdown(n - 1))
            return
        if not self._require_control_profile():
            self._reset_idle()
            return
        try:
            self._start_control_profile_snapshot()
            self.rec.start(str(self.cur_folder))
        except Exception as e:
            messagebox.showerror("Error", f"Failed to start recording:\n{e}")
            self._reset_idle()
            return
        self.state = "recording"
        self._t0 = datetime.datetime.now()
        self.status.config(text="● Recording", fg="#f14c4c")
        self.stop_btn.config(state="normal")

    # ── stop → load bag → review/confirm ──
    def on_stop(self):
        if self.state != "recording":
            return
        self._monitor_control_profile()
        self._write_control_profile_metadata()
        try:
            self.rec.stop()
        except Exception as e:
            messagebox.showerror("Error", f"Failed to stop:\n{e}")
        self.state = "loading"
        self.stop_btn.config(state="disabled")
        self.status.config(text="Loading playback…", fg="#dcdcaa")
        self.timer.config(text="")
        self.root.after(800, self._open_playback)   # wait for bag to flush

    def _open_playback(self):
        bag_path = self.cur_folder / "bag"
        if not bag_path.exists():
            self._auto_discard(["bag 目录缺失（录制未生成任何数据）"])
            return
        self.status.config(text="Evaluating take…", fg="#dcdcaa")
        self.h5_status.config(text="Checking quality + converting h5…", fg="#dcdcaa")

        def work():
            # 1) read bag → per-camera frames
            try:
                frames = read_bag_frames(bag_path)
            except Exception as e:
                self.root.after(0, lambda e=e: self._auto_discard([f"bag 读取失败: {e}"]))
                return
            # 2) fast quality gates (duration / fps / empty camera) — no point converting a bad take
            reasons = self._quality_reasons(frames)
            if reasons:
                self.root.after(0, lambda: self._auto_discard(reasons))
                return
            # 3) good take → convert h5 (needed for kept data); conversion failure is also auto-discard
            try:
                import bag_to_h5   # lazy: pulls in h5py; only needed at conversion time
                out = bag_to_h5.convert_all(self.cur_folder)
                names = ", ".join(p.name for p in out.values())
            except Exception as e:
                self.root.after(0, lambda e=e: self._auto_discard([f"h5 转换失败: {e}"]))
                return
            # Timestamp-aware data quality. Repeat and physical stationary are
            # deliberately separate; a slow continuous move is not a repeat.
            from h5_quality import h5_motion_stats
            stat_lines = []
            for p in out.values():
                try:
                    st = h5_motion_stats(p)
                    ja, js = st["joint"]["action"], st["joint"]["state"]
                    ta, ts = st["tcp"]["action"], st["tcp"]["state"]
                    stat_lines.append(
                        f"{p.name} (n={st['n']}):\n"
                        f"  joint action 重复{ja['repeat']*100:.0f}% "
                        f"静止(<0.1deg/s){ja['stationary']*100:.0f}% | "
                        f"state 重复{js['repeat']*100:.0f}% "
                        f"静止(<0.1deg/s){js['stationary']*100:.0f}%\n"
                        f"  TCP action 重复{ta['repeat']*100:.0f}% "
                        f"静止(<1mm/s且<0.1deg/s){ta['stationary']*100:.0f}% | "
                        f"state 重复{ts['repeat']*100:.0f}% "
                        f"静止(<1mm/s且<0.1deg/s){ts['stationary']*100:.0f}%")
                except Exception as e:  # noqa: BLE001
                    stat_lines.append(f"{p.name}: 统计失败 {e}")
            stats_text = "\n".join(stat_lines)
            try:
                (self.cur_folder / "h5_quality.txt").write_text(stats_text + "\n", encoding="utf-8")
            except Exception:  # noqa: BLE001
                pass
            merged = merge_bag_frames(frames)
            self.root.after(0, lambda nm=names, stt=stats_text: (
                self.h5_status.config(text=f"h5 saved: {nm}\n{stt}", fg="#4ec9b0"),
                self._begin_confirm(merged)))

        threading.Thread(target=work, daemon=True).start()

    # ── auto-discard: archive a bad take into <date>/discard/ with a clear reason ──
    def _quality_reasons(self, frames: dict[str, list]) -> list[str]:
        """Reasons this take should be AUTO-discarded; [] = good. (manual Discard ignores this)"""
        reasons = []
        all_ts = sorted(ts for lst in frames.values() for ts, _ in lst)
        dur = (all_ts[-1] - all_ts[0]) / 1e9 if len(all_ts) >= 2 else 0.0
        if dur < AUTO_MIN_DURATION_S:
            reasons.append(f"录制过短: {dur:.2f}s (< {AUTO_MIN_DURATION_S:.0f}s)")
        for topic, title, _ in CAMERAS:
            lst = frames.get(topic, [])
            if len(lst) == 0:
                reasons.append(f"{title} 无图像帧 (相机掉线/空包)")
                continue
            if len(lst) < 2:
                reasons.append(f"{title} 帧数过少: {len(lst)} 帧")
                continue
            span = (lst[-1][0] - lst[0][0]) / 1e9
            fps = (len(lst) - 1) / span if span > 0 else 0.0
            if fps < AUTO_MIN_FPS:
                reasons.append(f"{title} 帧率过低: {fps:.1f}Hz (< {AUTO_MIN_FPS:.0f}Hz)")
        return reasons

    def _auto_discard(self, reasons: list[str]):
        """Move the just-recorded take into <date>/discard/<name>/ and write discard_reason.txt."""
        folder = self.cur_folder
        dest = folder
        if folder is not None and folder.exists():
            discard_dir = folder.parent / "discard"
            discard_dir.mkdir(parents=True, exist_ok=True)
            dest = discard_dir / folder.name
            if dest.exists():     # never clobber an earlier discard of the same name
                dest = discard_dir / f"{folder.name}_{datetime.datetime.now():%H%M%S}"
            try:
                shutil.move(str(folder), str(dest))
            except Exception as e:
                print("auto-discard move failed:", e)
                dest = folder
        try:
            if dest is not None and dest.exists():
                (dest / "discard_reason.txt").write_text(
                    "AUTO-DISCARDED\n"
                    f"time : {datetime.datetime.now().isoformat(timespec='seconds')}\n"
                    f"take : {folder.name if folder else '?'}\n"
                    "reasons:\n" + "".join(f"  - {r}\n" for r in reasons),
                    encoding="utf-8")
        except Exception as e:
            print("write discard_reason.txt failed:", e)
        # back to idle, but keep the reason visible in the info bar
        self._pb_frames = []
        self._pb_cur    = {t: None for t, _, _ in CAMERAS}
        self.state = "idle"
        self._show_record_bar()
        self.start_btn.config(state="normal")
        self.stop_btn.config(state="disabled")
        self.timer.config(text="")
        self.status.config(text="✗ Auto-discarded", fg="#f14c4c")
        self.h5_status.config(
            text=f"自动作废 → discard/{dest.name if dest else '?'}:  " + "; ".join(reasons),
            fg="#f14c4c")
        self.name_var.set(self._default_name())
        self.control_profile_snapshot = None
        self.node.drain_vr_events()
        self._refresh_count()

    # ── enter confirm state: swap grid to (looping) playback + show Keep/Discard ──
    def _begin_confirm(self, merged):
        self.state = "confirm"
        self.status.config(text="Review — Keep (A) / Discard (B)", fg="#3a9ad6")
        self._show_confirm_bar()

        self._pb_frames = merged
        self._pb_cur    = {t: None for t, _, _ in CAMERAS}
        self._pb_idx    = 0
        self._pb_paused = False
        self._pause_btn.config(text="⏸")
        if merged:
            self._pb_t0  = merged[0][0]
            self._pb_dur = (merged[-1][0] - merged[0][0]) or 1
        else:
            self._pb_t0 = 0
            self._pb_dur = 1
            self._time_lbl.config(text="no frames")
        self._pb_offset_ns    = 0
        self._pb_start_wall   = datetime.datetime.now()

    def _tick_playback(self):
        if not self._pb_frames:
            return
        if not self._pb_paused and not self._pb_seeking:
            elapsed_ns = ((datetime.datetime.now() - self._pb_start_wall).total_seconds() * 1e9
                          + self._pb_offset_ns)
            cur_ns = self._pb_t0 + elapsed_ns
            while self._pb_idx < len(self._pb_frames) and self._pb_frames[self._pb_idx][0] <= cur_ns:
                _, topic, img = self._pb_frames[self._pb_idx]
                self._pb_cur[topic] = img
                self._pb_idx += 1
            if self._pb_idx >= len(self._pb_frames):     # loop the review
                self._pb_idx = 0
                self._pb_cur = {t: None for t, _, _ in CAMERAS}
                self._pb_offset_ns  = 0
                self._pb_start_wall = datetime.datetime.now()
                elapsed_ns = 0
            pct = min(elapsed_ns / self._pb_dur * 100, 100)
            self._pb_seeking = True
            self._progress.set(pct)
            self._pb_seeking = False
            total_s = self._pb_dur / 1e9
            self._time_lbl.config(text=f"{min(elapsed_ns/1e9, total_s):4.1f} / {total_s:.1f} s")

        for topic, _, _ in CAMERAS:
            img = self._pb_cur.get(topic)
            if img is not None:
                self._set_label(topic, img)

    def _on_seek(self, val):
        if self.state != "confirm" or self._pb_seeking or not self._pb_frames:
            return
        target_ns = self._pb_dur * float(val) / 100.0
        new_idx = len(self._pb_frames)
        for i, (ts, _, _) in enumerate(self._pb_frames):
            if ts - self._pb_t0 >= target_ns:
                new_idx = i
                break
        self._pb_idx = new_idx
        self._pb_cur = {t: None for t, _, _ in CAMERAS}
        for _, topic, img in self._pb_frames[:new_idx]:
            self._pb_cur[topic] = img
        self._pb_offset_ns  = target_ns
        self._pb_start_wall = datetime.datetime.now()

    def _toggle_pause(self):
        if self.state != "confirm":
            return
        self._pb_paused = not self._pb_paused
        if self._pb_paused:
            self._pb_offset_ns = ((datetime.datetime.now() - self._pb_start_wall).total_seconds() * 1e9
                                  + self._pb_offset_ns)
            self._pause_btn.config(text="▶")
        else:
            self._pb_start_wall = datetime.datetime.now()
            self._pause_btn.config(text="⏸")

    # ── keep / discard (buttons + VR A/B) ──
    def _keep(self):
        if self.state != "confirm":
            return
        self._finish_confirm()

    def _discard(self):
        if self.state != "confirm":
            return
        # manual discard = hard delete (h5 is already converted before review → no writer race)
        try:
            shutil.rmtree(self.cur_folder)
        except Exception as e:
            print("Delete failed:", e)
        self.h5_status.config(text="")
        self._finish_confirm()

    def _keep_and_next(self):
        if self.state != "confirm":
            return
        self._finish_confirm()
        self.root.after(200, self.on_start)

    def _finish_confirm(self):
        self._pb_frames = []
        self._pb_cur    = {t: None for t, _, _ in CAMERAS}
        self._refresh_count()         # recount today's episodes after every keep / discard
        self.state = "idle"
        self.status.config(text="● Idle", fg="#aaaaaa")
        self.timer.config(text="")
        self.name_var.set(self._default_name())
        self.control_profile_snapshot = None
        self._show_record_bar()
        self.start_btn.config(state="normal")
        self.stop_btn.config(state="disabled")
        self.node.drain_vr_events()   # don't carry stray presses into the next take

    def _reset_idle(self):
        self.state = "idle"
        self.control_profile_snapshot = None
        self._show_record_bar()
        self.start_btn.config(state="normal")
        self.stop_btn.config(state="disabled")
        self.status.config(text="● Idle", fg="#aaaaaa")
        self.timer.config(text="")


# ──────────────────────── entry point ────────────────────────
def main():
    RECORD_ROOT.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    node = PreviewNode()
    threading.Thread(target=lambda: rclpy.spin(node), daemon=True).start()

    rec  = RecorderWS(WS_URI)
    root = tk.Tk()
    app  = App(root, node, rec)

    try:
        root.mainloop()
    finally:
        if app.state == "recording":
            try:
                rec.stop()
            except Exception:
                pass
        rclpy.shutdown()


if __name__ == "__main__":
    main()
