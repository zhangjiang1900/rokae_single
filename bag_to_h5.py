#!/usr/bin/env python
"""
Convert one immutable rokae_single Bag recording to three HDF5 views.

Usage:
    python bag_to_h5.py <bag_dir> [--mode all|normalize|align-camera|align-joint]

    bag_dir  : directory containing bag_0.db3 + metadata.yaml

Outputs:
    *_normalize.h5     every Bag stream keeps its native count and timestamps
    *_align_camera.h5  every stream is nearest-neighbor aligned to real RGB timestamps
    *_align_joint.h5   every stream is nearest-neighbor aligned to real joint timestamps

Structure written:
    cameras/head/color/{data, timestamp}          JPEG bytes, ns  (D405)
    cameras/left/color/{data, timestamp}          JPEG bytes, ns  (D435)
    cameras/right/color/{data, timestamp}         JPEG bytes, ns  (configured camera)
    cameras/{head,left,right}/depth/{...}         uint16 raw bytes, ns (only if depth recorded)
    joints/timestamp                              ns  (joint/end_pos rate)
    joints/state/arm/position          (N, 7) rad  actual
    joints/state/arm/velocity          (N, 7) rad/s
    joints/state/arm/torque            (N, 7) Nm
    joints/action/arm/position         (N, 7) rad  commanded
    joints/state/effector/position     (N, 1)  0=closed 1=open
    joints/action/effector/position    (N, 1)
    joints/state/end/position          (N, 3) m  measured TCP (/sampler/end_pos)
    joints/state/end/orientation       (N, 4) wxyz measured TCP (/sampler/end_pos)
    joints/action/end/position         (N, 3) recorded Cartesian action or joint FK
    joints/action/end/orientation      (N, 4) recorded Cartesian action or joint FK
    reward                             (N,) float32, terminal row 1, others 0
    parameters/camera/{head,left,right}.json
    metadata.json
"""

import json
import os
import sys
import time
from pathlib import Path

import cv2
import h5py
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import CameraInfo, CompressedImage, Image

# ── lazy imports to avoid requiring ROS at top level ──
from driver_pvt.msg import DriverPVT
from end_pos.msg import EndPos
from record_control_profile import action_space_for_profile

# ─── topic constants (3 cameras: head=D405, left=D435, right=Orbbec Gemini) ───
T_HEAD_COLOR  = "/head/color/image_raw/compressed"
T_HEAD_DEPTH  = "/head/aligned_depth_to_color/image_raw"
T_HEAD_INFO   = "/head/color/camera_info"
T_LEFT_COLOR  = "/left/color/image_raw/compressed"
T_LEFT_DEPTH  = "/left/aligned_depth_to_color/image_raw"
T_LEFT_INFO   = "/left/color/camera_info"
T_RIGHT_COLOR = "/right/color/image_raw/compressed"
T_RIGHT_DEPTH = "/right/aligned_depth_to_color/image_raw"
T_RIGHT_INFO  = "/right/color/camera_info"
T_PVT         = "/sampler/driver_pvt"
T_END         = "/sampler/end_pos"

ARM_LIMB     = 2   # limbs[2] = left arm 7-DOF
GRIPPER_LIMB = 7   # limbs[7] = lhand

# depth/info may be absent (depth disabled, right has no camera_info) — empty streams are skipped.
ALL_TOPICS = [T_HEAD_COLOR,  T_HEAD_DEPTH,  T_HEAD_INFO,
              T_LEFT_COLOR,  T_LEFT_DEPTH,  T_LEFT_INFO,
              T_RIGHT_COLOR, T_RIGHT_DEPTH, T_RIGHT_INFO,
              T_PVT, T_END]


def open_reader(bag_path: Path):
    r = rosbag2_py.SequentialReader()
    r.open(
        rosbag2_py.StorageOptions(uri=str(bag_path), storage_id="sqlite3"),
        rosbag2_py.ConverterOptions("", ""),
    )
    r.set_filter(rosbag2_py.StorageFilter(topics=ALL_TOPICS))
    return r


def read_all(bag_path: Path):
    """Read bag into per-topic lists of (timestamp_ns, message)."""
    data = {t: [] for t in ALL_TOPICS}
    reader = open_reader(bag_path)
    total = 0
    while reader.has_next():
        topic, raw, ts = reader.read_next()
        if topic not in data:
            continue
        data[topic].append((ts, raw))
        total += 1
    print(f"  read {total} messages")
    for t in ALL_TOPICS:
        print(f"    {t.split('/')[-1]:>30s}: {len(data[t])} msgs")
    return data


def _load_toml(path: Path) -> dict:
    try:
        import tomllib  # Python 3.11+
        with open(path, "rb") as f:
            return tomllib.load(f)
    except ModuleNotFoundError:
        import toml
        return toml.load(path)


def default_sampler_config_path() -> Path:
    root = Path(os.environ.get("WHEEL_CONFIG_HOME") or (Path(__file__).resolve().parent / "src"))
    return root / "config/sampler_config/config.toml"


def _normalize_camera_config(cam: dict, *, fallback_name: str = "") -> dict:
    name = str(cam.get("name", fallback_name))
    fps = cam.get("color_fps", cam.get("fps", 30))
    try:
        fps = int(fps) if float(fps).is_integer() else float(fps)
    except Exception:
        fps = 30
    return {
        "manufacturer": str(cam.get("manufacturer", "RealSense")),
        "mode": str(cam.get("mode", name)),
        "SN": str(cam.get("sn", cam.get("SN", ""))),
        "width": int(cam.get("width", 640)),
        "height": int(cam.get("height", 480)),
        "fps": fps,
    }


def load_camera_config_metadata(config_path: Path | str | None = None) -> dict:
    """Return camera metadata keyed by camera name from sampler_config/config.toml."""
    path = Path(config_path) if config_path is not None else default_sampler_config_path()
    try:
        data = _load_toml(path)
    except Exception as exc:
        print(f"  [warn] failed to read camera config {path}: {exc}; using built-in fallbacks")
        data = {}
    cameras = {}
    for cam in data.get("cameras", []):
        if "name" not in cam:
            continue
        cameras[str(cam["name"])] = _normalize_camera_config(cam)
    defaults = {
        "head": {"name": "head", "manufacturer": "RealSense", "mode": "D405", "width": 640, "height": 480, "color_fps": 30},
        "left": {"name": "left", "manufacturer": "RealSense", "mode": "D435", "width": 640, "height": 480, "color_fps": 30},
        "right": {"name": "right", "manufacturer": "RealSense", "mode": "D435", "width": 640, "height": 480, "color_fps": 30},
    }
    for name, default in defaults.items():
        cameras.setdefault(name, _normalize_camera_config(default))
    return cameras


def intrinsics_dict(raw_msgs: list, cam_cfg, w: int | None = None, h: int | None = None,
                    manufacturer: str = "RealSense") -> dict:
    """Build camera parameter dict from the first CameraInfo message."""
    if isinstance(cam_cfg, dict):
        base = _normalize_camera_config(cam_cfg)
    else:
        base = _normalize_camera_config(
            {
                "name": str(cam_cfg),
                "mode": str(cam_cfg),
                "manufacturer": manufacturer,
                "width": 640 if w is None else w,
                "height": 480 if h is None else h,
                "color_fps": 30,
            }
        )
    if not raw_msgs:
        return base
    _, raw = raw_msgs[0]
    msg: CameraInfo = deserialize_message(bytes(raw), CameraInfo)
    return {
        "manufacturer": base["manufacturer"],
        "mode": base["mode"],
        "SN": base["SN"],
        "width": msg.width,
        "height": msg.height,
        "fps": base["fps"],
        "intrinsic": {
            "fx":  msg.k[0], "fy": msg.k[4],
            "ppx": msg.k[2], "ppy": msg.k[5],
            "distortion_model": msg.distortion_model,
            "k1": msg.d[0] if len(msg.d) > 0 else 0.0,
            "k2": msg.d[1] if len(msg.d) > 1 else 0.0,
            "k3": msg.d[4] if len(msg.d) > 4 else 0.0,
            "p1": msg.d[2] if len(msg.d) > 2 else 0.0,
            "p2": msg.d[3] if len(msg.d) > 3 else 0.0,
        },
    }


def decode_compressed(raw_list: list) -> tuple[list, list]:
    """Return (timestamps_ns[], jpeg_bytes[]) for CompressedImage messages."""
    ts_out, frames = [], []
    for ts, raw in raw_list:
        msg: CompressedImage = deserialize_message(bytes(raw), CompressedImage)
        frames.append(np.frombuffer(bytes(msg.data), dtype=np.uint8))
        ts_out.append(ts)
    return ts_out, frames


def decode_depth(raw_list: list) -> tuple[list, list]:
    """Return (timestamps_ns[], uint16_raw_bytes[]) for depth Image messages."""
    ts_out, frames = [], []
    for ts, raw in raw_list:
        msg: Image = deserialize_message(bytes(raw), Image)
        depth_u16 = np.frombuffer(bytes(msg.data), dtype=np.uint16)
        frames.append(depth_u16)
        ts_out.append(ts)
    return ts_out, frames


def decode_pvt(raw_list: list):
    """Return (timestamps, state_arm, action_arm, state_eff, action_eff) numpy arrays."""
    ts_out = []
    s_arm, a_arm = [], []
    s_eff, a_eff = [], []
    s_vel, s_tau = [], []

    for ts, raw in raw_list:
        msg: DriverPVT = deserialize_message(bytes(raw), DriverPVT)
        if len(msg.limbs) <= ARM_LIMB:
            continue
        arm_limb = msg.limbs[ARM_LIMB]
        n = len(arm_limb.joints)
        s_arm.append([j.q     for j in arm_limb.joints])
        a_arm.append([j.q_exp for j in arm_limb.joints])
        s_vel.append([j.qd    for j in arm_limb.joints])
        s_tau.append([j.tau   for j in arm_limb.joints])

        if len(msg.limbs) > GRIPPER_LIMB and msg.limbs[GRIPPER_LIMB].joints:
            gj = msg.limbs[GRIPPER_LIMB].joints[0]
            # stored as 0/0.001 due to ×0.001 conversion; map back to 0/1
            s_eff.append([round(gj.q     / 0.001) if gj.q     > 0 else 0.0])
            a_eff.append([round(gj.q_exp / 0.001) if gj.q_exp > 0 else 0.0])
        else:
            s_eff.append([0.0])
            a_eff.append([0.0])

        ts_out.append(ts)

    return (np.array(ts_out, dtype=np.int64),
            np.array(s_arm,  dtype=np.float32),
            np.array(a_arm,  dtype=np.float32),
            np.array(s_eff,  dtype=np.float32),
            np.array(a_eff,  dtype=np.float32),
            np.array(s_vel,  dtype=np.float32),
            np.array(s_tau,  dtype=np.float32))


def decode_end_pos(raw_list: list):
    """Return (timestamps, state_pos, state_ori, action_pos, action_ori)."""
    ts_out = []
    s_pos, s_ori = [], []
    a_pos, a_ori = [], []

    for ts, raw in raw_list:
        msg: EndPos = deserialize_message(bytes(raw), EndPos)
        # ee_pose_l = [x, y, z, w, qx, qy, qz]  (xyz in m)
        xyz_s  = list(msg.ee_pose_l[:3])
        wxyz_s = list(msg.ee_pose_l[3:7])
        xyz_a  = list(msg.ee_pose_l_exp[:3])
        wxyz_a = list(msg.ee_pose_l_exp[3:7])
        s_pos.append(xyz_s);  s_ori.append(wxyz_s)
        a_pos.append(xyz_a);  a_ori.append(wxyz_a)
        ts_out.append(ts)

    return (np.array(ts_out, dtype=np.int64),
            np.array(s_pos, dtype=np.float32),
            np.array(s_ori, dtype=np.float32),
            np.array(a_pos, dtype=np.float32),
            np.array(a_ori, dtype=np.float32))


def store_camera(hf: h5py.File, group: str, ts_list: list, frame_list: list,
                 time_origin_ns: int | None = None):
    """Store camera frames as variable-length byte arrays."""
    vlen = h5py.special_dtype(vlen=np.uint8)
    n = len(frame_list)
    if n == 0:
        return
    grp = hf.require_group(group)
    ds = grp.create_dataset("data", shape=(n,), dtype=vlen)
    for i, frame in enumerate(frame_list):
        ds[i] = frame
    t0 = ts_list[0] if time_origin_ns is None else time_origin_ns
    grp.create_dataset("timestamp", data=np.array(ts_list, dtype=np.int64) - t0)
    print(f"    {group}: {n} frames")


def nn_indices(src_ts: np.ndarray, grid_ts: np.ndarray):
    """For each grid timestamp, return the index of the nearest src frame."""
    if len(src_ts) == 0:
        return None
    idx  = np.clip(np.searchsorted(src_ts, grid_ts), 0, len(src_ts) - 1)
    left = np.clip(idx - 1, 0, len(src_ts) - 1)
    take_left = np.abs(grid_ts - src_ts[left]) <= np.abs(grid_ts - src_ts[idx])
    return np.where(take_left, left, idx)


def decode_everything(bag_path: Path):
    """Read + decode the whole bag into a streams dict (absolute ns timestamps)."""
    raw = read_all(bag_path)

    camera_cfgs = load_camera_config_metadata()
    head_param  = intrinsics_dict(raw[T_HEAD_INFO],  camera_cfgs["head"])
    left_param  = intrinsics_dict(raw[T_LEFT_INFO],  camera_cfgs["left"])
    right_param = intrinsics_dict(raw[T_RIGHT_INFO], camera_cfgs["right"])

    hc_ts, hc = decode_compressed(raw[T_HEAD_COLOR])
    hd_ts, hd = decode_depth(raw[T_HEAD_DEPTH])
    lc_ts, lc = decode_compressed(raw[T_LEFT_COLOR])
    ld_ts, ld = decode_depth(raw[T_LEFT_DEPTH])
    rc_ts, rc = decode_compressed(raw[T_RIGHT_COLOR])
    rd_ts, rd = decode_depth(raw[T_RIGHT_DEPTH])

    pvt_ts, s_arm, a_arm, s_eff, a_eff, s_vel, s_tau = decode_pvt(raw[T_PVT])
    end_ts, s_pos, s_ori, a_pos, a_ori               = decode_end_pos(raw[T_END])

    return {
        "params": {"head": head_param, "left": left_param, "right": right_param},
        "cameras": {
            "head/color":  (np.array(hc_ts, np.int64), hc),
            "head/depth":  (np.array(hd_ts, np.int64), hd),
            "left/color":  (np.array(lc_ts, np.int64), lc),
            "left/depth":  (np.array(ld_ts, np.int64), ld),
            "right/color": (np.array(rc_ts, np.int64), rc),
            "right/depth": (np.array(rd_ts, np.int64), rd),
        },
        "pvt": dict(ts=pvt_ts, s_arm=s_arm, a_arm=a_arm, s_eff=s_eff,
                    a_eff=a_eff, s_vel=s_vel, s_tau=s_tau),
        "end": dict(ts=end_ts, s_pos=s_pos, s_ori=s_ori, a_pos=a_pos, a_ori=a_ori),
    }


def _rotz(th):
    c, s = np.cos(th), np.sin(th)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]], dtype=np.float64)


def _rotx(th):
    c, s = np.cos(th), np.sin(th)
    return np.array([[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]], dtype=np.float64)


def _roty(th):
    c, s = np.cos(th), np.sin(th)
    return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]], dtype=np.float64)


def _urdf_rpy_rotation(roll, pitch, yaw):
    return _rotz(yaw) @ _roty(pitch) @ _rotx(roll)


def _matrix_to_wxyz(r):
    """Convert a rotation matrix to a normalized quaternion in wxyz order."""
    tr = float(np.trace(r))
    if tr > 0.0:
        s = np.sqrt(tr + 1.0) * 2.0
        w = 0.25 * s
        x = (r[2, 1] - r[1, 2]) / s
        y = (r[0, 2] - r[2, 0]) / s
        z = (r[1, 0] - r[0, 1]) / s
    elif r[0, 0] > r[1, 1] and r[0, 0] > r[2, 2]:
        s = np.sqrt(1.0 + r[0, 0] - r[1, 1] - r[2, 2]) * 2.0
        w = (r[2, 1] - r[1, 2]) / s
        x = 0.25 * s
        y = (r[0, 1] + r[1, 0]) / s
        z = (r[0, 2] + r[2, 0]) / s
    elif r[1, 1] > r[2, 2]:
        s = np.sqrt(1.0 + r[1, 1] - r[0, 0] - r[2, 2]) * 2.0
        w = (r[0, 2] - r[2, 0]) / s
        x = (r[0, 1] + r[1, 0]) / s
        y = 0.25 * s
        z = (r[1, 2] + r[2, 1]) / s
    else:
        s = np.sqrt(1.0 + r[2, 2] - r[0, 0] - r[1, 1]) * 2.0
        w = (r[1, 0] - r[0, 1]) / s
        x = (r[0, 2] + r[2, 0]) / s
        y = (r[1, 2] + r[2, 1]) / s
        z = 0.25 * s
    q = np.array([w, x, y, z], dtype=np.float64)
    norm = np.linalg.norm(q)
    return q / norm if norm > 0.0 else np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float64)


def _fk_virtual_left_user_no_mount(q):
    """Python port of vfa7_fk_virtual(q, false) without mount rotation."""
    geom_d1, geom_d3, geom_d5 = 174.5, 314.0, 272.0
    geom_a4, geom_a5 = 10.0, -10.0
    pi = np.pi
    xyz = [
        np.array([0.0, 0.0, geom_d1], dtype=np.float64),
        np.array([0.0, 0.0, 0.0], dtype=np.float64),
        np.array([0.0, 0.0, geom_d3], dtype=np.float64),
        np.array([0.0, 0.0, 0.0], dtype=np.float64),
        np.array([0.0, 0.0, geom_d5], dtype=np.float64),
        np.array([0.0, 0.0, 0.0], dtype=np.float64),
        np.array([0.0, 0.0, 0.0], dtype=np.float64),
    ]
    xyz_a = [
        np.array([0.0, 0.0, 0.0], dtype=np.float64),
        np.array([0.0, 0.0, 0.0], dtype=np.float64),
        np.array([0.0, 0.0, 0.0], dtype=np.float64),
        np.array([geom_a4, 0.0, 0.0], dtype=np.float64),
        np.array([geom_a5, 0.0, 0.0], dtype=np.float64),
        np.array([0.0, 0.0, 0.0], dtype=np.float64),
        np.array([0.0, 0.0, 0.0], dtype=np.float64),
    ]
    theta_offset = np.array([0.0, 0.0, 0.0, 0.0, 0.0, -pi / 2.0, pi / 2.0], dtype=np.float64)
    origin_rot = [
        np.eye(3, dtype=np.float64),
        _urdf_rpy_rotation(-pi / 2.0, 0.0, 0.0),
        _urdf_rpy_rotation(pi / 2.0, 0.0, 0.0),
        _urdf_rpy_rotation(-pi / 2.0, 0.0, 0.0),
        _urdf_rpy_rotation(pi / 2.0, 0.0, 0.0),
        _urdf_rpy_rotation(-pi / 2.0, 0.0, 0.0),
        _urdf_rpy_rotation(-pi / 2.0, 0.0, 0.0),
    ]

    r = np.eye(3, dtype=np.float64)
    p = np.zeros(3, dtype=np.float64)
    for i in range(7):
        r = r @ origin_rot[i]
        p += r @ xyz_a[i]
        r = r @ _rotz(float(q[i]) + theta_offset[i])
        p += r @ xyz[i]

    t = np.eye(4, dtype=np.float64)
    t[:3, :3] = r
    t[:3, 3] = p
    return t


def _virtual_to_tool():
    """Python port of vfa7_virtual_to_tool(); translation is in mm."""
    r = _rotx(np.pi / 2.0) @ _rotz(np.pi / 2.0)
    p = r @ np.array([0.0, 0.0, 97.0], dtype=np.float64)
    t = np.eye(4, dtype=np.float64)
    t[:3, :3] = r
    t[:3, 3] = p
    return t


def fk_tool_pose_from_joints(q_batch):
    """Return FK tool pose from left-arm joint positions.

    Input shape is (N, 7), radians. Output is (position_m, orientation_wxyz).
    This mirrors system/src/motion/rokae_kinematic_solver.cpp:vfa7_fk_tool(q, false).
    """
    q_batch = np.asarray(q_batch, dtype=np.float64)
    if q_batch.size == 0:
        return (
            np.empty((0, 3), dtype=np.float32),
            np.empty((0, 4), dtype=np.float32),
        )
    if q_batch.ndim != 2 or q_batch.shape[1] < 7:
        raise ValueError(f"expected joint array with shape (N, >=7), got {q_batch.shape}")

    t_tool = _virtual_to_tool()
    pos, ori = [], []
    for q in q_batch[:, :7]:
        t = _fk_virtual_left_user_no_mount(q) @ t_tool
        pos.append(t[:3, 3] * 0.001)  # C++ FK is mm; H5 end position is meters.
        ori.append(_matrix_to_wxyz(t[:3, :3]))
    return np.asarray(pos, dtype=np.float32), np.asarray(ori, dtype=np.float32)


def _write_actions_arm(hf, a_arm_cmd, a_eff_cmd):
    """Write the command recorded in DriverPVT (`q_exp`) without relabelling.

    `sampler_driver_state` maps q_exp from SystemInfo's dc.armIn snapshot, while
    q maps dc.armOut.  Action and state therefore share the same timestamp and
    no temporal shift is applied here.
    """
    arm_action = np.asarray(a_arm_cmd)
    eff_action = np.asarray(a_eff_cmd)
    hf.create_dataset("joints/action/arm/position",      data=arm_action)
    hf.create_dataset("joints/action/effector/position", data=eff_action)
    return arm_action, eff_action


def _write_terminal_reward(hf, n_frames: int):
    """Write sparse episode reward on this H5 view's primary timeline."""
    reward = np.zeros((max(0, int(n_frames)),), dtype=np.float32)
    if len(reward):
        reward[-1] = 1.0
    hf.create_dataset("reward", data=reward)
    return reward


def _pose_valid_rows(position, orientation):
    position = np.asarray(position)
    orientation = np.asarray(orientation)
    if len(position) == 0 or len(orientation) == 0:
        return np.zeros((0,), dtype=bool)
    return (
        np.all(np.isfinite(position), axis=1)
        & np.all(np.isfinite(orientation), axis=1)
        & (np.linalg.norm(orientation, axis=1) > 0.5)
    )


def _select_recorded_pose(recorded_pos, recorded_ori, fallback_pos, fallback_ori):
    valid = _pose_valid_rows(recorded_pos, recorded_ori)
    if len(valid) == 0 or not np.any(valid):
        return fallback_pos, fallback_ori, "joint_fk_tool_fallback"
    if np.all(valid):
        return recorded_pos, recorded_ori, "sampler_end_pos"

    position = np.asarray(fallback_pos).copy()
    orientation = np.asarray(fallback_ori).copy()
    position[valid] = np.asarray(recorded_pos)[valid]
    orientation[valid] = np.asarray(recorded_ori)[valid]
    return position, orientation, "sampler_end_pos_with_joint_fk_fallback"


def _write_end_from_feedback_or_fk(hf, state_arm, action_arm, end, target_ts):
    """Write state/action TCP on target_ts without changing their semantics.

    State prefers the measured dc.armOut pose recorded on /sampler/end_pos.
    Cartesian action prefers the recorded dc.armIn pose.  Joint-mode records
    intentionally mark that Cartesian command invalid, so action/end falls
    back to FK of the true recorded joint action.
    """
    state_fk_pos, state_fk_ori = fk_tool_pose_from_joints(state_arm)
    action_fk_pos, action_fk_ori = fk_tool_pose_from_joints(action_arm)
    end_idx = nn_indices(end["ts"], np.asarray(target_ts, dtype=np.int64))
    if end_idx is None:
        state_pos, state_ori = state_fk_pos, state_fk_ori
        action_pos, action_ori = action_fk_pos, action_fk_ori
        state_source = "joint_fk_tool_fallback"
        action_source = "joint_fk_tool_fallback"
    else:
        state_pos, state_ori, state_source = _select_recorded_pose(
            end["s_pos"][end_idx], end["s_ori"][end_idx],
            state_fk_pos, state_fk_ori,
        )
        action_pos, action_ori, action_source = _select_recorded_pose(
            end["a_pos"][end_idx], end["a_ori"][end_idx],
            action_fk_pos, action_fk_ori,
        )

    hf.create_dataset("joints/state/end/position", data=state_pos)
    hf.create_dataset("joints/state/end/orientation", data=state_ori)
    hf.create_dataset("joints/action/end/position", data=action_pos)
    hf.create_dataset("joints/action/end/orientation", data=action_ori)
    return state_source, action_source


def write_normalize(hf, S, bag_path):
    """Keep native counts/timestamps using one shared Bag-relative origin."""
    stream_timestamps = [ts for ts, _ in S["cameras"].values() if len(ts)]
    stream_timestamps += [S["pvt"]["ts"], S["end"]["ts"]]
    stream_timestamps = [ts for ts in stream_timestamps if len(ts)]
    if not stream_timestamps:
        raise RuntimeError("No timestamped streams found in bag.")
    time_origin_ns = min(int(ts[0]) for ts in stream_timestamps)

    for key, (ts, frames) in S["cameras"].items():
        store_camera(
            hf, f"cameras/{key}", list(ts), frames,
            time_origin_ns=time_origin_ns,
        )

    p   = S["pvt"]
    e   = S["end"]
    n   = len(p["ts"])
    if n == 0:
        # No robot state recorded (sampler_driver_state / control stack wasn't running).
        # Still write the camera streams; just skip the joints group with a clear warning.
        print("    [warn] no /sampler/driver_pvt in bag — joints group skipped (cameras only)")
        return 0, "normalize"
    hf.create_dataset(
        "joints/timestamp", data=p["ts"][:n] - time_origin_ns
    )
    hf.create_dataset("joints/state/arm/position",      data=p["s_arm"][:n])
    hf.create_dataset("joints/state/arm/velocity",      data=p["s_vel"][:n])
    hf.create_dataset("joints/state/arm/torque",        data=p["s_tau"][:n])
    hf.create_dataset("joints/state/effector/position", data=p["s_eff"][:n])
    action_arm, _ = _write_actions_arm(
        hf, p["a_arm"][:n], p["a_eff"][:n]
    )
    state_end_source, action_end_source = _write_end_from_feedback_or_fk(
        hf, p["s_arm"][:n], action_arm, e, p["ts"][:n]
    )
    return int(n), (
        f"normalize_state-{state_end_source}_action-{action_end_source}"
    )


def build_master_grid(S, master: str):
    """Return the complete real timestamp grid of the selected master stream."""
    if master == "camera":
        cams = {k: ts for k, (ts, fr) in S["cameras"].items() if "color" in k and len(ts)}
        if not cams:
            raise RuntimeError("camera alignment needs at least one non-empty color stream.")
        master = min(cams, key=lambda k: len(cams[k]))      # slowest cam -> no upsampling of any cam
        grid = cams[master].astype(np.int64, copy=True)
        eff  = (len(grid) - 1) / ((grid[-1] - grid[0]) / 1e9) if len(grid) > 1 else 0.0
        print(f"  align grid: {len(grid)} REAL frames from '{master}' "
              f"(~{eff:.1f} Hz, {(grid[-1]-grid[0])/1e9:.2f}s) — no RGB duplication")
        return grid, f"aligned_to_camera[{master}]_{eff:.1f}fps", eff
    if master == "joint":
        mts = S["pvt"]["ts"]
        if len(mts) == 0:
            raise RuntimeError("joint alignment needs a non-empty /sampler/driver_pvt stream.")
        grid = mts.astype(np.int64, copy=True)
        eff = (len(grid) - 1) / ((grid[-1] - grid[0]) / 1e9) if len(grid) > 1 else 0.0
        print(f"  align grid: {len(grid)} REAL joint frames "
              f"(~{eff:.1f} Hz, {(grid[-1]-grid[0])/1e9:.2f}s) — RGB repetition expected")
        return grid, f"aligned_to_joint_{eff:.1f}fps", eff
    raise ValueError(f"unsupported alignment master: {master!r}")


def write_aligned(hf, S, master: str):
    """Nearest-neighbor every stream onto a real camera or joint timeline."""
    grid, algo, meta_fps = build_master_grid(S, master)
    n_grid = len(grid)
    relative_grid = grid - grid[0]

    # ── cameras ──
    vlen = h5py.special_dtype(vlen=np.uint8)
    for key, (ts, frames) in S["cameras"].items():
        if len(frames) == 0:
            continue
        idx = nn_indices(ts, grid)
        grp = hf.require_group(f"cameras/{key}")
        ds  = grp.create_dataset("data", shape=(n_grid,), dtype=vlen)
        for i, si in enumerate(idx):
            ds[i] = frames[si]
        grp.create_dataset("timestamp", data=relative_grid)
        grp.create_dataset("source_timestamp", data=ts[idx] - grid[0])
        print(f"    cameras/{key}: {len(frames)} → {n_grid}")

    # ── joints (pvt) ── nn_indices returns None for an empty stream → skip (cameras-only bag)
    p = S["pvt"]
    pidx = nn_indices(p["ts"], grid)
    if pidx is not None:
        state_arm = p["s_arm"][pidx]
        hf.create_dataset("joints/state/arm/position",      data=state_arm)
        hf.create_dataset("joints/state/arm/velocity",      data=p["s_vel"][pidx])
        hf.create_dataset("joints/state/arm/torque",        data=p["s_tau"][pidx])
        hf.create_dataset("joints/state/effector/position", data=p["s_eff"][pidx])
        action_arm, _ = _write_actions_arm(
            hf, p["a_arm"][pidx], p["a_eff"][pidx]
        )
        _write_end_from_feedback_or_fk(hf, state_arm, action_arm, S["end"], grid)
        hf.create_dataset("joints/timestamp", data=relative_grid)
        hf.create_dataset("joints/source_timestamp", data=p["ts"][pidx] - grid[0])

    e = S["end"]
    eidx = nn_indices(e["ts"], grid)

    if pidx is None:
        print("    [warn] no /sampler/driver_pvt in bag — joints group skipped (cameras only)")
    elif eidx is None:
        print("    [info] no /sampler/end_pos in bag — state/end uses joint FK fallback")

    # ── shared timeline ──
    hf.create_dataset("timestamp", data=relative_grid)
    print(f"    joints (pvt {len(p['ts'])}, end {len(e['ts'])}) → {n_grid}")
    return n_grid, algo, meta_fps


def load_control_profile_metadata(bag_path: Path | str) -> dict | None:
    """Load the recorder-owned profile snapshot without requiring it for old Bags."""
    path = Path(bag_path)
    candidates = [path / "control_profile.json", path.parent / "control_profile.json"]
    for candidate in candidates:
        if not candidate.is_file():
            continue
        try:
            value = json.loads(candidate.read_text(encoding="utf-8"))
        except (OSError, json.JSONDecodeError) as exc:
            print(f"    [warn] invalid {candidate}: {exc}")
            return None
        if not isinstance(value, dict) or value.get("schema_version") != 1:
            print(f"    [warn] unsupported control profile snapshot: {candidate}")
            return None
        return value
    return None


def write_params_meta(hf, S, bag_path, mode, algo, n_frames, fps):
    """Write the camera-parameter + metadata datasets shared by both h5 flavors."""
    for cam in ("head", "left", "right"):
        hf.create_dataset(f"parameters/camera/{cam}.json", data=json.dumps(S["params"][cam]))

    cart_action_valid = _pose_valid_rows(
        S["end"]["a_pos"], S["end"]["a_ori"]
    )
    cart_action_valid_ratio = (
        float(np.mean(cart_action_valid)) if len(cart_action_valid) else 0.0
    )
    control_profile = load_control_profile_metadata(bag_path)
    exact_action_space = None
    if (
        control_profile is not None
        and control_profile.get("profiles_match") is True
        and control_profile.get("profile_consistent") is True
    ):
        exact_action_space = action_space_for_profile(
            control_profile.get("profile")
        )
    primary_action_space = exact_action_space or (
        "cartesian" if cart_action_valid_ratio > 0.5 else "joint"
    )
    meta = {
        "ver": "1.0.0",
        "robot": "RokaeSingleArm-AR5",
        "arm_dof": int(S["pvt"]["s_arm"].shape[1]) if len(S["pvt"]["s_arm"]) else 7,
        "bag_path": str(bag_path),
        "time_align_info": {
            "mode": mode,
            "aligned": mode != "normalize",
            "algorithm": algo,
            "fps": fps if mode != "normalize" else None,
            "frame_count": n_frames,
        },
        "notes": {
            "bag_semantics": "immutable source recording; H5 conversion never modifies the bag",
            "gripper": "0=closed 1=open (binary)",
            "arm_units": "rad",
            "end_pos_units": "m + wxyz quaternion",
            "state_arm_source": "DriverPVT.q from dc.armOut",
            "action_arm_source": "DriverPVT.q_exp from dc.armIn",
            "action_time_shift_frames": 0,
            "primary_action_space": primary_action_space,
            "recorded_cartesian_action_valid_ratio": cart_action_valid_ratio,
            "state_end_source": "recorded dc.armOut TCP, with joint FK fallback",
            "action_end_source": "recorded Cartesian dc.armIn TCP when valid; otherwise action-joint FK",
            "reward_semantics": "sparse terminal reward: final frame=1, all earlier frames=0",
            "reward_timeline": (
                "joints/timestamp" if mode == "normalize" else "timestamp"
            ),
        },
    }
    if control_profile is not None:
        meta["control_profile"] = control_profile
    hf.create_dataset("metadata.json", data=json.dumps(meta, indent=2))


def write_one(out_path: Path, S, bag_path, mode: str):
    """Write one normalize, align_camera, or align_joint H5."""
    out_path.parent.mkdir(parents=True, exist_ok=True)
    with h5py.File(out_path, "w") as hf:
        if mode == "normalize":
            n_frames, algo = write_normalize(hf, S, bag_path)
            meta_fps = None
        elif mode == "align_camera":
            n_frames, algo, meta_fps = write_aligned(hf, S, "camera")
        elif mode == "align_joint":
            n_frames, algo, meta_fps = write_aligned(hf, S, "joint")
        else:
            raise ValueError(f"unsupported H5 output mode: {mode!r}")
        _write_terminal_reward(hf, n_frames)
        write_params_meta(hf, S, bag_path, mode, algo, n_frames, meta_fps)
    size_mb = out_path.stat().st_size / 1024 / 1024
    print(f"    → {out_path.name}  ({size_mb:.1f} MB, {n_frames} frames)")
    return n_frames


def resolve_bag_dir(bag_path: Path) -> Path:
    """Accept either a recording dir (containing bag/) or the bag/ dir itself."""
    bag_path = Path(bag_path)
    if (bag_path / "bag" / "bag_0.db3").exists():
        return bag_path / "bag"
    return bag_path


def convert_all(bag_path, out_dir=None, name: str = None) -> dict:
    """Decode once and write normalize, camera-aligned, and joint-aligned H5s."""
    bag_dir = resolve_bag_dir(bag_path)
    rec_dir = bag_dir.parent
    out_dir = Path(out_dir) if out_dir else rec_dir
    name    = name or rec_dir.name

    print(f"\n=== bag → h5 (normalize + align_camera + align_joint) ===\n  bag : {bag_dir}")
    t0 = time.time()
    S = decode_everything(bag_dir)            # read + decode a single time

    out = {}
    for mode in ("normalize", "align_camera", "align_joint"):
        out[mode] = out_dir / f"{name}_{mode}.h5"
        write_one(out[mode], S, bag_dir, mode=mode)
    print(f"  done in {time.time()-t0:.1f}s")
    return out


def convert_both(bag_path, out_dir=None, fps: float = 30.0, name: str = None,
                 on_camera: bool = False) -> dict:
    """Backward-compatible entry point; now returns all three explicit modes."""
    del fps, on_camera
    return convert_all(bag_path, out_dir=out_dir, name=name)


def convert(bag_path: Path, out_path: Path, mode: str):
    print(f"\n=== bag → h5 ({mode}) ===")
    print(f"  bag : {bag_path}")
    print(f"  out : {out_path}")
    t0 = time.time()

    print("\n[1/3] Reading + decoding bag…")
    S = decode_everything(bag_path)

    print("\n[2/3] Writing h5…")
    n_frames = write_one(out_path, S, bag_path, mode=mode)
    print(f"\n[3/3] Done in {time.time()-t0:.1f}s  →  {out_path} ({n_frames} frames)")


def main():
    import argparse
    ap = argparse.ArgumentParser(description="Convert rokae bag to HDF5")
    ap.add_argument("bag", help="recording dir or bag/ dir")
    ap.add_argument("out", nargs="?", help="output .h5 (single mode only)")
    ap.add_argument(
        "--mode",
        choices=["all", "normalize", "align-camera", "align-joint"],
        default="all",
        help="H5 view to generate (default: all three)",
    )
    args = ap.parse_args()

    bag_path = Path(args.bag).expanduser().resolve()
    if (bag_path / "bag" / "bag_0.db3").exists():
        bag_path = bag_path / "bag"
    elif not (bag_path / "bag_0.db3").exists():
        print(f"ERROR: bag not found at {bag_path}\n\nAvailable recordings:")
        for p in sorted(Path("/home/zj/rokae_single/record_data").rglob("bag_0.db3")):
            print(f"  {p.parent}")
        sys.exit(1)

    if args.mode == "all":
        if args.out:
            ap.error("positional out is only valid with a single --mode")
        convert_all(bag_path)
        return

    mode = args.mode.replace("-", "_")
    if args.out:
        out_path = Path(args.out).expanduser().resolve()
    else:
        rec_dir = bag_path.parent
        out_path = rec_dir / f"{rec_dir.name}_{mode}.h5"
    convert(bag_path, out_path, mode=mode)


if __name__ == "__main__":
    import rclpy
    rclpy.init()
    main()
    rclpy.shutdown()
