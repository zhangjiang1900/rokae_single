#!/usr/bin/env python
"""
Rokae single-arm data recording GUI (tkinter).

Left panel : two live camera feeds + joint/gripper values.
Buttons    : Start Recording (3-second countdown) / Stop Recording.
After stop : Playback window opens automatically (dual cameras, seek bar, pause).
After close: Keep / Discard / Keep & record next dialog.

Prerequisites (source conda+ros+install in each terminal):
    ros2 run sampler_bag_server tcp_bag_server
    ros2 run sampler_py rs_camera_node
    ros2 run sampler_py sampler
Joint/gripper display also needs:
    ros2 run sampler_py sampler_driver_state  (+ control stack)

Data saved to: /home/zj/rokae_single/record_data/<name>/bag/
"""
import asyncio
import datetime
import json
import shutil
import sys
import threading
import tkinter as tk
from pathlib import Path
from tkinter import messagebox, ttk

import cv2
import numpy as np
import rclpy
import rosbag2_py
import websockets
from PIL import Image, ImageTk
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import CompressedImage

from driver_pvt.msg import DriverPVT

# bag_to_h5.py lives next to this file; import it for auto h5 conversion on stop
sys.path.insert(0, str(Path(__file__).resolve().parent))
import bag_to_h5  # noqa: E402

RECORD_ROOT = Path("/home/zj/rokae_single/record_data")
WS_URI      = "ws://localhost:18780"
ALIGN_FPS   = 30.0   # synthetic-grid fps (only used when ALIGN_ON_CAMERA=False)
# True  -> align *_align.h5 onto the REAL RGB timeline (slowest color cam), NO frame duplication.
# False -> legacy synthetic 30Hz grid (duplicates a camera that records slower than 30fps).
ALIGN_ON_CAMERA = True

CAMERAS = [
    ("/head/color/image_raw/compressed",  "head (D405)",    "640x480"),
    ("/left/color/image_raw/compressed",  "left (D435)",    "640x480"),
    ("/right/color/image_raw/compressed", "right (Orbbec)", "640x480"),
]
ARM_LIMB     = 2   # DriverPVT.limbs[2] = left arm 7-DOF
GRIPPER_LIMB = 7   # DriverPVT.limbs[7] = lhand gripper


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


# ──────────────────────── playback window ────────────────────────
class PlaybackWindow:
    """Opens automatically after recording stops; calls on_done() when closed."""

    def __init__(self, parent: tk.Tk, bag_path: Path, on_done):
        self.parent    = parent
        self.bag_path  = bag_path
        self.on_done   = on_done
        self.paused    = False
        self._after_id = None

        self.win = tk.Toplevel(parent)
        self.win.title(f"Playback  —  {bag_path.parent.name}")
        self.win.configure(bg="#1e1e1e")
        self.win.protocol("WM_DELETE_WINDOW", self._close)

        self._loading = tk.Label(self.win, text="Loading bag…",
                                 fg="#dcdcaa", bg="#1e1e1e", font=("Monospace", 14))
        self._loading.pack(padx=40, pady=40)

        threading.Thread(target=self._load, daemon=True).start()

    # ── load in background thread ──
    def _load(self):
        try:
            frames = read_bag_frames(self.bag_path)
        except Exception as e:
            self.parent.after(0, lambda: messagebox.showerror(
                "Playback error", str(e), parent=self.win))
            self.parent.after(0, self._close)
            return

        merged = []
        for topic, flist in frames.items():
            for ts, img in flist:
                merged.append((ts, topic, img))
        merged.sort(key=lambda x: x[0])

        if not merged:
            self.parent.after(0, lambda: messagebox.showinfo(
                "Playback", "No camera frames found in bag.", parent=self.win))
            self.parent.after(0, self._close)
            return

        self.parent.after(0, lambda: self._build_ui(merged))

    # ── build playback UI ──
    def _build_ui(self, merged):
        self._loading.destroy()
        self._frames = merged
        self._idx    = 0
        self._t0_ns  = merged[0][0]
        self._dur_ns = merged[-1][0] - self._t0_ns if len(merged) > 1 else 1
        self._cur: dict[str, np.ndarray | None] = {t: None for t, _, _ in CAMERAS}

        # camera display row
        cam_row = tk.Frame(self.win, bg="#1e1e1e")
        cam_row.pack(padx=8, pady=8)
        self._cam_labels: dict[str, tk.Label] = {}
        for topic, title, res in CAMERAS:
            box = tk.LabelFrame(cam_row, text=f"{title}  {res}", fg="#4ec9b0",
                                bg="#1e1e1e", font=("Monospace", 11, "bold"))
            box.pack(side="left", padx=4)
            lbl = tk.Label(box, bg="black")
            lbl.pack()
            self._cam_labels[topic] = lbl

        # timeline controls
        ctrl = tk.Frame(self.win, bg="#1e1e1e")
        ctrl.pack(fill="x", padx=8, pady=(0, 6))

        self._time_lbl = tk.Label(ctrl, text="0.0 / 0.0 s", fg="#d4d4d4",
                                  bg="#1e1e1e", font=("Monospace", 11))
        self._time_lbl.pack(side="left", padx=(0, 8))

        self._progress = ttk.Scale(ctrl, from_=0, to=100, orient="horizontal",
                                   length=400, command=self._on_seek)
        self._progress.pack(side="left", padx=4)

        self._pause_btn = tk.Button(ctrl, text="⏸  Pause", width=9,
                                    bg="#555555", fg="white",
                                    font=("Monospace", 11, "bold"),
                                    command=self._toggle_pause)
        self._pause_btn.pack(side="left", padx=6)

        # close / proceed button
        bot = tk.Frame(self.win, bg="#1e1e1e")
        bot.pack(pady=(0, 8))
        tk.Button(bot, text="Close  →  Keep / Discard", command=self._close,
                  bg="#3a5d8c", fg="white", font=("Monospace", 12, "bold"),
                  width=24).pack()

        self._seek_active    = False
        self._play_offset_ns = 0
        self._play_start_wall = datetime.datetime.now()
        self._tick_playback()

    # ── frame-accurate playback ──
    def _tick_playback(self):
        if not hasattr(self, "_frames") or self._idx >= len(self._frames):
            return   # end of recording; freeze on last frame

        if self.paused or self._seek_active:
            self._after_id = self.win.after(30, self._tick_playback)
            return

        elapsed_ns = (
            (datetime.datetime.now() - self._play_start_wall).total_seconds() * 1e9
            + self._play_offset_ns
        )
        cur_ns = self._t0_ns + elapsed_ns

        while self._idx < len(self._frames) and self._frames[self._idx][0] <= cur_ns:
            _, topic, img = self._frames[self._idx]
            self._cur[topic] = img
            self._idx += 1

        for topic, _, _ in CAMERAS:
            img = self._cur.get(topic)
            lbl = self._cam_labels[topic]
            if img is not None:
                rgb   = cv2.cvtColor(img, cv2.COLOR_BGR2RGB)
                tkimg = ImageTk.PhotoImage(Image.fromarray(rgb))
                lbl.configure(image=tkimg)
                lbl.image = tkimg

        if self._dur_ns > 0:
            pct = min(elapsed_ns / self._dur_ns * 100, 100)
            self._seek_active = True
            self._progress.set(pct)
            self._seek_active = False

        total_s = self._dur_ns / 1e9
        cur_s   = min(elapsed_ns / 1e9, total_s)
        self._time_lbl.config(text=f"{cur_s:4.1f} / {total_s:.1f} s")

        self._after_id = self.win.after(16, self._tick_playback)   # ~60 Hz

    # ── pause / resume ──
    def _toggle_pause(self):
        self.paused = not self.paused
        if self.paused:
            self._pause_offset_ns = (
                (datetime.datetime.now() - self._play_start_wall).total_seconds() * 1e9
                + self._play_offset_ns
            )
            self._pause_btn.config(text="▶  Resume")
        else:
            self._play_start_wall = datetime.datetime.now()
            self._play_offset_ns  = self._pause_offset_ns
            self._pause_btn.config(text="⏸  Pause")

    # ── seek ──
    def _on_seek(self, val):
        if not hasattr(self, "_frames") or self._seek_active:
            return
        target_ns = self._dur_ns * float(val) / 100.0
        new_idx = len(self._frames)
        for i, (ts, _, _) in enumerate(self._frames):
            if ts - self._t0_ns >= target_ns:
                new_idx = i
                break
        self._idx = new_idx
        self._cur = {t: None for t, _, _ in CAMERAS}
        for _, topic, img in self._frames[:new_idx]:
            self._cur[topic] = img
        self._play_offset_ns  = target_ns
        self._play_start_wall = datetime.datetime.now()

    # ── close ──
    def _close(self):
        if self._after_id:
            self.win.after_cancel(self._after_id)
        self.win.destroy()
        self.on_done()


# ──────────────────────── ROS preview node ────────────────────────
class PreviewNode(Node):
    def __init__(self):
        super().__init__("record_gui_preview")
        self.lock = threading.Lock()
        self.frames     = {t: None for t, _, _ in CAMERAS}
        self.driver_pvt = None

        qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                         history=HistoryPolicy.KEEP_LAST, depth=2)
        for topic, _, _ in CAMERAS:
            self.create_subscription(CompressedImage, topic,
                                     lambda m, t=topic: self._on_img(t, m), qos)
        self.create_subscription(DriverPVT, "/sampler/driver_pvt", self._on_pvt, 10)

    def _on_img(self, topic, msg):
        img = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)
        if img is not None:
            with self.lock:
                self.frames[topic] = img

    def _on_pvt(self, msg):
        with self.lock:
            self.driver_pvt = msg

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
                             "equipment": "rokae", "fps": 15}})

    def stop(self):
        self._send({"cmd": "STOP_TELEMETRY", "mid": 2,
                    "type": "EmptyPayload", "data": {}})


# ──────────────────────── scrollable container ────────────────────────
class ScrollableFrame(tk.Frame):
    """A vertically scrollable container (mouse-wheel enabled). Put content in `.inner`.
    Used for the live camera column — three 640x480 feeds don't fit one screen."""

    def __init__(self, parent, bg="#1e1e1e", width=680, height=720, **kw):
        super().__init__(parent, bg=bg, **kw)
        self.canvas = tk.Canvas(self, bg=bg, highlightthickness=0,
                                width=width, height=height)
        vsb = tk.Scrollbar(self, orient="vertical", command=self.canvas.yview)
        self.canvas.configure(yscrollcommand=vsb.set)
        vsb.pack(side="right", fill="y")
        self.canvas.pack(side="left", fill="both", expand=True)

        self.inner = tk.Frame(self.canvas, bg=bg)
        self.canvas.create_window((0, 0), window=self.inner, anchor="nw")
        self.inner.bind(
            "<Configure>",
            lambda e: self.canvas.configure(scrollregion=self.canvas.bbox("all")))

        # bind the wheel only while the pointer is over this canvas
        self.canvas.bind("<Enter>", self._bind_wheel)
        self.canvas.bind("<Leave>", self._unbind_wheel)

    def _bind_wheel(self, _):
        self.canvas.bind_all("<MouseWheel>", self._on_wheel)   # Windows / macOS
        self.canvas.bind_all("<Button-4>", self._on_wheel)     # Linux scroll up
        self.canvas.bind_all("<Button-5>", self._on_wheel)     # Linux scroll down

    def _unbind_wheel(self, _):
        self.canvas.unbind_all("<MouseWheel>")
        self.canvas.unbind_all("<Button-4>")
        self.canvas.unbind_all("<Button-5>")

    def _on_wheel(self, e):
        if getattr(e, "num", None) == 4 or getattr(e, "delta", 0) > 0:
            self.canvas.yview_scroll(-1, "units")
        elif getattr(e, "num", None) == 5 or getattr(e, "delta", 0) < 0:
            self.canvas.yview_scroll(1, "units")


# ──────────────────────── main GUI ────────────────────────
class App:
    def __init__(self, root, node: PreviewNode, rec: RecorderWS):
        self.root = root
        self.node = node
        self.rec  = rec
        self.recording  = False
        self.cur_folder = None
        self.counting   = False
        self._convert_thread = None

        root.title("Rokae Data Recorder")
        root.configure(bg="#1e1e1e")

        main = tk.Frame(root, bg="#1e1e1e")
        main.pack(fill="both", expand=True, padx=8, pady=8)

        # ── left: live camera feeds (scrollable — 3 cams don't fit one screen; use wheel) ──
        left = ScrollableFrame(main, bg="#1e1e1e", width=680, height=720)
        left.pack(side="left", fill="y")
        self.cam_labels: dict[str, tk.Label] = {}
        for topic, title, res in CAMERAS:
            box = tk.LabelFrame(left.inner, text=f"{title}  {res}", fg="#4ec9b0",
                                bg="#1e1e1e", font=("Monospace", 11, "bold"))
            box.pack(side="top", padx=4, pady=4)
            lbl = tk.Label(box, bg="black")
            lbl.pack()
            self.cam_labels[topic] = lbl

        # ── right: control panel ──
        right = tk.Frame(main, bg="#1e1e1e")
        right.pack(side="left", fill="both", expand=True, padx=(12, 0))

        self.status = tk.Label(right, text="● Idle", fg="#aaaaaa", bg="#1e1e1e",
                               font=("Monospace", 22, "bold"))
        self.status.pack(anchor="w", pady=(0, 4))

        self.timer = tk.Label(right, text="", fg="#dcdcaa", bg="#1e1e1e",
                              font=("Monospace", 16))
        self.timer.pack(anchor="w")

        tk.Label(right, text="Recording name:", fg="#d4d4d4", bg="#1e1e1e",
                 font=("Monospace", 11)).pack(anchor="w", pady=(10, 0))
        self.name_var = tk.StringVar(value=self._default_name())
        tk.Entry(right, textvariable=self.name_var, width=28,
                 font=("Monospace", 12)).pack(anchor="w")

        self.joint_txt = tk.Label(right, text="", fg="#9cdcfe", bg="#1e1e1e",
                                  font=("Monospace", 11), justify="left")
        self.joint_txt.pack(anchor="w", pady=12)

        self.h5_status = tk.Label(right, text="", fg="#808080", bg="#1e1e1e",
                                  font=("Monospace", 10), justify="left", wraplength=320)
        self.h5_status.pack(anchor="w")

        btns = tk.Frame(right, bg="#1e1e1e")
        btns.pack(anchor="w", pady=10)
        self.start_btn = tk.Button(btns, text="● Start Recording",
                                   command=self.on_start,
                                   bg="#2d7d2d", fg="white",
                                   font=("Monospace", 13, "bold"), width=16, height=2)
        self.start_btn.pack(side="left", padx=4)
        self.stop_btn = tk.Button(btns, text="■ Stop Recording",
                                  command=self.on_stop,
                                  bg="#7d2d2d", fg="white",
                                  font=("Monospace", 13, "bold"), width=16, height=2,
                                  state="disabled")
        self.stop_btn.pack(side="left", padx=4)

        # live status — updated every tick so the stack can be started in any order
        self.ws_status = tk.Label(right, text="sampler: connecting…",
                                  fg="#dcdcaa", bg="#1e1e1e", font=("Monospace", 10))
        self.ws_status.pack(anchor="w", side="bottom")

        self._tick()

    def _default_name(self):
        return datetime.datetime.now().strftime("%H_%M_%S")

    # ── live preview refresh (~30 Hz) ──
    def _tick(self):
        for topic, _, _ in CAMERAS:
            img = self.node.get_frame(topic)
            lbl = self.cam_labels[topic]
            if img is not None:
                rgb   = cv2.cvtColor(img, cv2.COLOR_BGR2RGB)
                tkimg = ImageTk.PhotoImage(Image.fromarray(rgb))
                lbl.configure(image=tkimg)
                lbl.image = tkimg
            elif not getattr(lbl, "image", None):
                lbl.configure(text="  (waiting for stream…)  ", fg="#888888")

        # sampler WS status, live (camera/joint previews self-heal via ROS discovery)
        if self.rec.ok.is_set():
            self.ws_status.config(text="sampler: connected ●", fg="#4ec9b0")
        else:
            self.ws_status.config(text="sampler: not connected — start `ros2 run sampler_py sampler`",
                                  fg="#f14c4c")

        arm, grip = self.node.get_joints_gripper()
        if arm is None:
            self.joint_txt.config(
                text="Joints / gripper: no data\n"
                     "(needs sampler_driver_state + control stack)")
        else:
            js = "  ".join(f"{np.degrees(v):+6.1f}" for v in arm)
            gs = f"{grip:.3f}" if grip is not None else "—"
            self.joint_txt.config(text=f"Arm joints (deg):\n {js}\nGripper: {gs}")

        self.root.after(33, self._tick)

    # ── start: 3-second countdown ──
    def on_start(self):
        if self.recording or self.counting:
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
        self.counting = True
        self.start_btn.config(state="disabled")
        self._countdown(3)

    def _countdown(self, n):
        if n > 0:
            self.status.config(text=f"Starting in {n}…", fg="#dcdcaa")
            self.root.after(1000, lambda: self._countdown(n - 1))
        else:
            try:
                self.rec.start(str(self.cur_folder))
            except Exception as e:
                messagebox.showerror("Error", f"Failed to start recording:\n{e}")
                self._reset_idle()
                return
            self.recording = True
            self.counting  = False
            self._t0 = datetime.datetime.now()
            self.status.config(text="● Recording", fg="#f14c4c")
            self.stop_btn.config(state="normal")

    # ── stop → playback → keep/discard ──
    def on_stop(self):
        if not self.recording:
            return
        try:
            self.rec.stop()
        except Exception as e:
            messagebox.showerror("Error", f"Failed to stop:\n{e}")
        self.recording = False
        self.stop_btn.config(state="disabled")
        self.status.config(text="● Idle", fg="#aaaaaa")
        self.timer.config(text="")
        self.root.after(800, self._open_playback)   # wait for bag to flush

    def _open_playback(self):
        bag_path = self.cur_folder / "bag"
        if not bag_path.exists():
            messagebox.showwarning("Warning", "Bag directory not found, skipping playback.")
            self._ask_keep()
            return
        # auto-generate <name>_normalize.h5 + <name>_align.h5 alongside the bag,
        # in the background, while the user reviews the playback
        self._convert_h5_async(self.cur_folder)
        PlaybackWindow(self.root, bag_path, on_done=self._ask_keep)

    # ── background bag → h5 (normalize + align) ──
    def _convert_h5_async(self, folder: Path):
        self.h5_status.config(text="Converting bag → h5 (normalize + align)…", fg="#dcdcaa")

        def work():
            try:
                out = bag_to_h5.convert_both(folder, fps=ALIGN_FPS, on_camera=ALIGN_ON_CAMERA)
                names = ", ".join(p.name for p in out.values())
                self.root.after(0, lambda: self.h5_status.config(
                    text=f"h5 saved:\n {names}", fg="#4ec9b0"))
            except Exception as e:
                self.root.after(0, lambda e=e: self.h5_status.config(
                    text=f"h5 conversion failed:\n {e}", fg="#f14c4c"))

        self._convert_thread = threading.Thread(target=work, daemon=True)
        self._convert_thread.start()

    # ── keep / discard dialog ──
    def _ask_keep(self):
        folder = self.cur_folder
        dlg = tk.Toplevel(self.root)
        dlg.title("Keep recording?")
        dlg.configure(bg="#252526")
        dlg.grab_set()
        tk.Label(dlg, text=f"Recording finished:\n{folder}/bag",
                 fg="#d4d4d4", bg="#252526", font=("Monospace", 12),
                 justify="left").pack(padx=20, pady=16)
        row = tk.Frame(dlg, bg="#252526")
        row.pack(pady=(0, 16))

        def keep():
            dlg.destroy()
            self.name_var.set(self._default_name())
            self.start_btn.config(state="normal")

        def discard():
            # wait for the background h5 conversion so its writer can't recreate
            # the folder (write_one does mkdir) after we delete it
            if self._convert_thread and self._convert_thread.is_alive():
                self.h5_status.config(text="Finishing conversion before discard…",
                                      fg="#dcdcaa")
                self._convert_thread.join(timeout=30)
            try:
                shutil.rmtree(folder)
            except Exception as e:
                print("Delete failed:", e)
            self.h5_status.config(text="")
            dlg.destroy()
            self.name_var.set(self._default_name())
            self.start_btn.config(state="normal")

        def keep_and_next():
            keep()
            self.root.after(200, self.on_start)

        tk.Button(row, text="Keep", command=keep,
                  bg="#2d7d2d", fg="white",
                  font=("Monospace", 12, "bold"), width=10).pack(side="left", padx=6)
        tk.Button(row, text="Discard", command=discard,
                  bg="#7d2d2d", fg="white",
                  font=("Monospace", 12, "bold"), width=10).pack(side="left", padx=6)
        tk.Button(row, text="Keep & record next", command=keep_and_next,
                  bg="#3a5d8c", fg="white",
                  font=("Monospace", 12, "bold"), width=18).pack(side="left", padx=6)

    def _reset_idle(self):
        self.recording = False
        self.counting  = False
        self.start_btn.config(state="normal")
        self.stop_btn.config(state="disabled")
        self.status.config(text="● Idle", fg="#aaaaaa")


# ──────────────────────── entry point ────────────────────────
def main():
    RECORD_ROOT.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    node = PreviewNode()
    threading.Thread(target=lambda: rclpy.spin(node), daemon=True).start()

    rec  = RecorderWS(WS_URI)
    root = tk.Tk()
    app  = App(root, node, rec)

    def update_timer():
        if app.recording:
            dt = (datetime.datetime.now() - app._t0).total_seconds()
            app.timer.config(text=f"Recorded  {dt:5.1f} s")
        root.after(100, update_timer)
    update_timer()

    try:
        root.mainloop()
    finally:
        if app.recording:
            try:
                rec.stop()
            except Exception:
                pass
        rclpy.shutdown()


if __name__ == "__main__":
    main()
