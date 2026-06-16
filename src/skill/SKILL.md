---
name: rokae-ops
description: >
  Operational runbook for the Rokae single-arm (AR5) stack on a fresh host — environment, build,
  node startup ORDER, VR teleoperation, the 3-camera setup, gripper, and data recording, plus the
  USB / orphan-process / units gotchas that bite during bring-up. Use this to stand up, operate, and
  debug the robot quickly after migrating the code to a new machine. (For VLA inference + DSRL RL,
  see the separate `rokae-vla-rl` skill.)
---

# Rokae single-arm (AR5) — operations runbook

Goal: on a NEW host (code freshly copied), get from zero → recording data / VR teleop / cameras /
gripper, and know where to look when something is wrong. This is the "muscle memory" doc.

The repo root is assumed at `~/rokae_single` (adjust if you put it elsewhere).

---

## 0. New-host first-time setup (do once)

The conda/python env is **host-specific — set up your own**, then point the env script at it.

1. **Python env** (any name; ROS gives you `rclpy`). Install these deps into it:
   `numpy<2`, `opencv-python` (cv2), `pyrealsense2`, `h5py`, `toml`, `pydantic`, `pydantic-settings`,
   `coloredlogs`, `pyyaml`, `fastapi`, `uvicorn`, `websockets`. (VLA adds `msgpack`, `msgpack-numpy`.)
   `numpy` MUST be `<2` (pyrealsense2 / cv2 ABI).
2. **ROS 2 Humble** installed (`/opt/ros/humble`).
3. **Edit `scripts/ros_setup.sh`** — it is the canonical per-terminal env. Fix the 3 host paths:
   - your conda/venv activation line,
   - the underlay: `~/rokae_single/src/common/install/setup.bash`,
   - the main install: `~/rokae_single/install/setup.bash`.
   Every terminal below starts with: `source ~/rokae_single/scripts/ros_setup.sh`
4. **Camera config** lives in `src/config/sampler_config/config.toml` (serials, names, fps). The
   camera serials travel with the physical cameras, so they usually need no change. See §6.
5. **udev / permissions**: RealSense needs its udev rules; your user should be in groups `plugdev`,
   `video`, `dialout` (for the gripper's USB-serial / modbus). Re-plug cameras after installing rules.

---

## 1. Build (two colcon workspaces)

There is an **underlay** (`src/common`, holds the `*_common` msg/srv interface packages) and the
**main** workspace. Build the underlay first.

```bash
source /opt/ros/humble/setup.bash

# 1) underlay (interfaces): arm_common, system_common, sampler_*_common, ...
cd ~/rokae_single/src/common && colcon build

# 2) main workspace
source ~/rokae_single/src/common/install/setup.bash
cd ~/rokae_single
colcon build \
  --packages-up-to rokae_arm bridge system driver sampler_py sampler_bag_server gripper_ctrl \
  --symlink-install \
  --allow-overriding arm_common bridge_common camera_common chassis_common gripper_common \
                     io_common remote_common system_common task_common vision_common wheel_utils
```

- `--symlink-install` matters: **Python edits (sampler_py, record.py, VLA) go live without rebuild**.
  C++ (rokae_arm / driver / sampler_bag_server) DOES need a rebuild after edits.
- `--allow-overriding` is needed because the `*_common` packages exist in both src trees.
- `config.toml` is read from `src/...` at runtime (not from `install/`), so config edits are always live.

---

## 2. Node startup ORDER (the core)

One terminal per node; **every terminal first runs** `source ~/rokae_single/scripts/ros_setup.sh`.

| # | Purpose | Command |
|---|---------|---------|
| 1 | Arm driver (RT servo, shm) | `ros2 run rokae_arm rokae_arm_driver_node_ar5` |
| 2 | Bridge (VR/remote I/O)      | `ros2 run bridge bridge_node` |
| 3 | System (VR teleop logic)    | `ros2 run system system_node_vr` |
| 4 | Gripper / effector          | `ros2 run driver effector_node` |
| 5 | Cameras (3×)                | `ros2 run sampler_py rs_camera_node` |

Notes:
- Use **`system_node_vr`**, NOT `system_node` / `system_launch.launch` — those run a different
  (non-VR) path.
- Start 1–3 first and let them connect before issuing the prep services in §3.
- For recording you also start the recorder + sampler app + driver-state bridge (see §5).

---

## 3. Enable / servo prep (after nodes 1–3 are up)

```bash
ros2 service call /arm/clear_error  arm_common/srv/ClearError  "{}"
ros2 service call /arm/set_enable   arm_common/srv/SetEnable   "{enable: true, servo_mode: false}"
ros2 service call /system_vr/reset  system_common/srv/Reset    "{reset: true}"
```

Health check — confirm 3 things before driving anything:
```bash
ros2 topic echo /bridge/get_info     --once   # remote.online: true
ros2 topic echo /system_vr/vr_state  --once   # has data
ros2 topic echo /arm/get_info        --once   # arm online, servo engaged
```

---

## 4. VR teleoperation

After §3, engage servo, move to a start pose, then start the VR follow loop:
```bash
ros2 service call /arm/switch_servo arm_common/srv/SwitchServo "{servo_mode: true}"

# set_joint takes DEGREES (driver deg2rad's internally). Example home pose (deg):
ros2 service call /arm/set_joint arm_common/srv/SetJoints \
  "{key: 0, start: true, joints_left: [0.0, 11.729, 0.0, 47.249, 0.0, 31.022, 0.0], \
    joints_right: [0.0,0.0,0.0,0.0,0.0,0.0,0.0], zone: 0.0}"

ros2 service call /vr_loop arm_common/srv/VrLoop "{start: true}"
```

**VR controller key mapping** (defined in `vr_config.h`; entering Unity does NOT auto-move):
- **长按 X** : left-arm init / reset reference point
- **按住 LB** : left arm starts following
- **松开 LB** : stop following, hold current pose
- **短按 B** : reset teleop anchor
- **LT** : left gripper grasp amount

Gotcha: there is a known X-press → back-home latch issue; the live IK that VR drives is in
`src/system/.../qwheel_motion` (the arm-driver's own IK loop is dead). See memory
`vr-teleop-active-path-and-singularity` / `vr-back-home-deadlock` if the arm hangs near home.

---

## 5. Data recording

Recording captures whatever camera topics are in `config.toml` (auto-derived) + driver PVT/end-pos.
Five terminals (each: `source ~/rokae_single/scripts/ros_setup.sh`):

```bash
ros2 run rokae_arm rokae_arm_driver_node_ar5   # arm (also publishes shm state)
ros2 run sampler_py rs_camera_node             # 3 cameras -> /head /left /right color
ros2 run driver effector_node                  # gripper (so it physically moves while recording)
ros2 run sampler_bag_server tcp_bag_server     # recorder backend (TCP, port 19789)
ros2 run sampler_py sampler                     # ★ record WS server, port 18780 (record.py needs this)
ros2 run sampler_py sampler_driver_state       # forwards /system_vr/get_info -> /sampler/driver_pvt,/end_pos
```
Then the GUI:
```bash
cd ~/rokae_single && python record.py          # shows head/left/right live + joints/gripper
```
- record.py Start (3 s countdown) → Stop. **On Stop it auto-generates** `<name>_normalize.h5` and
  `<name>_align.h5` next to the bag (via `bag_to_h5.convert_both`), no manual step.
- Data lands in `~/rokae_single/record_data/<name>/bag/` (root from `config.toml [storage]`).
- If record.py prints `[ws] connection closed` → the **`sampler` app (port 18780) isn't running**.
- record.py's live panels read the topic names hardcoded in its `CAMERAS` list — keep it in sync
  with `config.toml` (currently `/head`, `/left`, `/right`).
- Verify a finished bag: `ros2 bag info <dir>` → each camera Count ≈ 30 × seconds.

---

## 6. Cameras (3×, mixed RealSense + Orbbec UVC)

Config: `src/config/sampler_config/config.toml`, one `[[cameras]]` block each. Publisher:
`src/sampler_py/app/camera_publisher.py` (one OS process per camera).

| name  | model         | serial (`sn`) | bus type | notes |
|-------|---------------|---------------|----------|-------|
| head  | RealSense D405 | 218622270843 | pyrealsense2 | color-only (depth off for fps) |
| left  | RealSense D435 | 254622073536 | pyrealsense2 | color-only |
| right | Orbbec Gemini  | AY6B95F003S  | **UVC (V4L2)** | `manufacturer="Orbbec"`, `uvc_format="MJPG"` |

- The publisher dispatches on `manufacturer`: `RealSense`→`pyrealsense2`; anything else→OpenCV/V4L2.
- RealSense `sn` = the **librealsense** serial (`rs-enumerate-devices`), which DIFFERS from the
  USB/by-id serial — use the librealsense one in config.
- Orbbec node `/dev/videoN` numbers are NOT stable; the publisher locates the color node by serial +
  YUYV format. MJPG is published **passthrough** (raw JPEG bytes, no decode/re-encode).
- All three are color-only 640×480@30 (downstream VLA uses color, no depth).

### Verify camera fps (reliable — better than `ros2 topic hz`)
```bash
source ~/rokae_single/scripts/ros_setup.sh
python3 - <<'PY'
import rclpy, time
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import CompressedImage
rclpy.init(); n=Node("probe")
q=QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,history=HistoryPolicy.KEEP_LAST,depth=5)
c={t:0 for t in ["/head/color/image_raw/compressed","/left/color/image_raw/compressed","/right/color/image_raw/compressed"]}
for t in c: n.create_subscription(CompressedImage,t,(lambda m,k=t:c.__setitem__(k,c[k]+1)),q)
t0=time.time()
while time.time()-t0<8: rclpy.spin_once(n,timeout_sec=0.1)
dt=time.time()-t0
[print(f"{t.split('/')[1]:6}: {v/dt:5.1f} fps") for t,v in c.items()]
PY
```

### ⚠ USB bandwidth (critical on a multi-camera host)
3 cameras on ONE USB3 controller saturate it (~50 fps aggregate cap = xHCI isochronous limit, NOT
data bytes, NOT CPU). On the new host with **4 USB3 ports, first check how many CONTROLLERS** and
spread cameras across them:
```bash
lspci -nn | grep -i usb          # how many xHCI host controllers
lsusb -t                          # which physical ports hang off which Bus/controller
```
- Put cameras on **different controllers** (Bus numbers) so each gets full bandwidth.
- RealSense MUST be on USB3; the Orbbec (MJPG, ~18 Mbps) is happy even on a USB2 port (USB2 is a
  separate schedule on the same controller → free offload trick).
- A camera silently falling to 15 fps = bandwidth starvation; move it to another controller.

### ⚠ Orphan-process gotcha (bit us repeatedly)
`rs_camera_node` spawns one worker per camera; `pkill -f rs_camera_node` kills only the **parent**,
leaving workers holding the cameras → next start fails `VIDIOC_S_FMT ... Device or resource busy`.
**Always kill both:**
```bash
pkill -9 -f "multiprocessing.spawn"; pkill -9 -f rs_camera_node
```

---

## 7. Gripper

- Physical motion needs `ros2 run driver effector_node` running (reads `shmGripperIn.gripper[0]`).
- Convention: **1 = OPEN, 0 = CLOSE** (verified in `src/driver/modbus_dev/effector_task.cpp`:
  `clamp_binary_gripper(v)=v>=0.5?1:0`). `shmGripperOut.gripper[0]` is already {0,1}.
- In VR teleop the gripper follows **LT**.
- Programmatically: write `shmGripperIn` (see `set_gripper()` in
  `src/vla/openpi-client/execute_openpi_rokae.py` for the ctypes shm pattern).

---

## 8. VLA inference (brief — full details in `rokae-vla-rl` skill)

```bash
# openpi server (its own env, in /home/zj/openpi):
cd /home/zj/openpi && uv run scripts/serve_policy.py policy:checkpoint \
  --policy.config=pi0_rokae_lora --policy.dir=checkpoints/.../<step>
# VLA node (writes joints to shmArmIn; uses the 40ms VLA servo, not VR's 8ms):
python src/vla/openpi-client/execute_openpi_rokae.py
```
- It auto: `set_joint(home, degrees)` → settle → **`/arm/switch_servo_vla`** (40ms servo) → infer.
  Do NOT manually `switch_servo` first.
- VLA arm path is otherwise UNFILTERED; smoothing is a Python vel/acc limiter in the node
  (`VMAX_DEG_S`/`AMAX_DEG_S`). `CONTROL_HZ` must match the VLA servo period (40ms↔25, 33ms↔30).

---

## 9. Debug cheat-sheet / gotchas

- **`set_joint` takes DEGREES** (driver deg2rad's). Sending radians → arm goes to ~0 pose.
- **`Device or resource busy`** on camera start → orphan workers (§6) or another node holds it.
- **record.py `[ws] connection closed`** → start `ros2 run sampler_py sampler` (port 18780).
- **Only some cameras show / one at 15 fps** → USB controller bandwidth (§6), or record.py `CAMERAS`
  list out of sync with `config.toml`.
- **Topic exists but 0 Hz** → publisher process crashed; check its terminal log.
- **`No module named sampler_common` / `*_common`** → underlay not sourced (build & source
  `src/common/install/setup.bash` before the main install).
- **Arm hangs near home / LB unresponsive after X** → VR back-home latch (see VR memories).
- Quick "is the stack alive": `ros2 node list`, `ros2 topic list | grep -E "head|left|right|get_info"`.
- Shared-memory marks (ctypes from Python): armIn=2192, armOut=2193, gripperIn=2196, gripperOut=2197.

---

## 10. Minimal bring-up checklist (new host)

1. `scripts/ros_setup.sh` edited for this host; python env has the deps (`numpy<2`).
2. Build underlay then main (§1); `source ~/rokae_single/scripts/ros_setup.sh` in each terminal.
3. Cameras: `lspci -nn | grep -i usb` → spread the 3 cameras across controllers; verify fps (§6).
4. Start nodes 1–5 (§2) → prep services (§3) → health check passes.
5. VR: §4. Recording: §5 (+ `python record.py`). Gripper: effector_node running, LT works.
