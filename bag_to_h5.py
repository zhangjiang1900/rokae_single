#!/usr/bin/env python
"""
Convert a rokae_single bag recording to HDF5 (similar structure to align.h5).

Usage:
    python bag_to_h5.py <bag_dir> [output.h5]

    bag_dir  : directory containing bag_0.db3 + metadata.yaml
    output   : default  <bag_dir>/../../<date>_<time>.h5

Structure written:
    cameras/head/color/{data, timestamp}          JPEG bytes, ns  (D405)
    cameras/left/color/{data, timestamp}          JPEG bytes, ns  (D435)
    cameras/right/color/{data, timestamp}         JPEG bytes, ns  (Orbbec)
    cameras/{head,left,right}/depth/{...}         uint16 raw bytes, ns (only if depth recorded)
    joints/timestamp                              ns  (joint/end_pos rate)
    joints/state/arm/position          (N, 7) rad  actual
    joints/state/arm/velocity          (N, 7) rad/s
    joints/state/arm/torque            (N, 7) Nm
    joints/action/arm/position         (N, 7) rad  commanded
    joints/state/effector/position     (N, 1)  0=closed 1=open
    joints/action/effector/position    (N, 1)
    joints/state/end/position          (N, 3) m  xyz
    joints/state/end/orientation       (N, 4) wxyz
    joints/action/end/position         (N, 3)
    joints/action/end/orientation      (N, 4)
    parameters/camera/{head,left,right}.json
    metadata.json
"""

import json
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


def intrinsics_dict(raw_msgs: list, cam_name: str, w: int, h: int,
                    manufacturer: str = "RealSense") -> dict:
    """Build camera parameter dict from the first CameraInfo message."""
    if not raw_msgs:
        return {"manufacturer": manufacturer, "mode": cam_name, "width": w, "height": h}
    _, raw = raw_msgs[0]
    msg: CameraInfo = deserialize_message(bytes(raw), CameraInfo)
    return {
        "manufacturer": manufacturer,
        "mode": cam_name,
        "SN": "",
        "width": msg.width,
        "height": msg.height,
        "fps": 15,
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


def store_camera(hf: h5py.File, group: str, ts_list: list, frame_list: list):
    """Store camera frames as variable-length byte arrays."""
    vlen = h5py.special_dtype(vlen=np.uint8)
    n = len(frame_list)
    if n == 0:
        return
    grp = hf.require_group(group)
    ds = grp.create_dataset("data", shape=(n,), dtype=vlen)
    for i, frame in enumerate(frame_list):
        ds[i] = frame
    t0 = ts_list[0]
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

    head_param  = intrinsics_dict(raw[T_HEAD_INFO],  "D405",   640, 480, "RealSense")
    left_param  = intrinsics_dict(raw[T_LEFT_INFO],  "D435",   640, 480, "RealSense")
    right_param = intrinsics_dict(raw[T_RIGHT_INFO], "Gemini", 640, 480, "Orbbec")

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


def write_normalize(hf, S, bag_path):
    """Each stream keeps its native count + own timestamp (normalize.h5 style)."""
    for key, (ts, frames) in S["cameras"].items():
        store_camera(hf, f"cameras/{key}", list(ts), frames)

    p   = S["pvt"]
    e   = S["end"]
    n   = min(len(p["ts"]), len(e["ts"]))
    if n == 0:
        # No robot state recorded (sampler_driver_state / control stack wasn't running).
        # Still write the camera streams; just skip the joints group with a clear warning.
        print("    [warn] no /sampler/driver_pvt or /sampler/end_pos in bag — "
              "joints group skipped (cameras only)")
        return 0, "normalize"
    t0  = p["ts"][0]
    hf.create_dataset("joints/timestamp",               data=p["ts"][:n] - t0)
    hf.create_dataset("joints/state/arm/position",      data=p["s_arm"][:n])
    hf.create_dataset("joints/state/arm/velocity",      data=p["s_vel"][:n])
    hf.create_dataset("joints/state/arm/torque",        data=p["s_tau"][:n])
    hf.create_dataset("joints/action/arm/position",     data=p["a_arm"][:n])
    hf.create_dataset("joints/state/effector/position", data=p["s_eff"][:n])
    hf.create_dataset("joints/action/effector/position",data=p["a_eff"][:n])
    hf.create_dataset("joints/state/end/position",      data=e["s_pos"][:n])
    hf.create_dataset("joints/state/end/orientation",   data=e["s_ori"][:n])
    hf.create_dataset("joints/action/end/position",     data=e["a_pos"][:n])
    hf.create_dataset("joints/action/end/orientation",  data=e["a_ori"][:n])
    return int(n), "normalize"


def _align_window(S):
    """Common overlapping time window (t_start, t_end) across all non-empty streams."""
    all_ts = [ts for ts, fr in S["cameras"].values() if len(ts)]
    all_ts += [S["pvt"]["ts"], S["end"]["ts"]]
    all_ts = [t for t in all_ts if len(t)]
    t_start = max(t[0]  for t in all_ts)
    t_end   = min(t[-1] for t in all_ts)
    if t_end <= t_start:
        raise RuntimeError("No overlapping time window across streams.")
    return t_start, t_end


def build_grid(S, fps: float, on_camera: bool):
    """Return (grid_ns, algo_label, meta_fps).

    on_camera=False (legacy): synthetic uniform `fps` grid. If real RGB rate < fps the low-rate
        camera frames get DUPLICATED across grid rows ("video frozen while joints move").
    on_camera=True: use the SLOWEST color camera's REAL frame timestamps as the grid, so no camera
        is ever upsampled -> zero RGB duplication; joints/end are nearest-neighbor'd onto each real
        frame. meta_fps = effective N/duration (you can still label it 30 for training)."""
    t_start, t_end = _align_window(S)
    if on_camera:
        cams = {k: ts for k, (ts, fr) in S["cameras"].items() if "color" in k and len(ts)}
        if not cams:
            raise RuntimeError("on_camera align needs at least one non-empty color stream.")
        master = min(cams, key=lambda k: len(cams[k]))      # slowest cam -> no upsampling of any cam
        mts  = cams[master]
        grid = mts[(mts >= t_start) & (mts <= t_end)].astype(np.int64)
        eff  = (len(grid) - 1) / ((grid[-1] - grid[0]) / 1e9) if len(grid) > 1 else fps
        print(f"  align grid: {len(grid)} REAL frames from '{master}' "
              f"(~{eff:.1f} Hz, {(grid[-1]-grid[0])/1e9:.2f}s) — no RGB duplication")
        return grid, f"aligned_to_camera[{master}]_{eff:.1f}fps", eff
    n_grid = int((t_end - t_start) / 1e9 * fps) + 1
    grid   = t_start + (np.arange(n_grid) / fps * 1e9).astype(np.int64)
    print(f"  align grid: {n_grid} frames @ {fps:.0f} Hz ({(t_end - t_start)/1e9:.2f}s)")
    return grid, f"aligned_to_{fps:.0f}_fps", fps


def write_align(hf, S, fps: float, on_camera: bool = False):
    """Resample every stream onto the align grid (synthetic fps, or real camera timeline)."""
    grid, algo, meta_fps = build_grid(S, fps, on_camera)
    n_grid = len(grid)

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
        print(f"    cameras/{key}: {len(frames)} → {n_grid}")

    # ── joints (pvt) ── nn_indices returns None for an empty stream → skip (cameras-only bag)
    p = S["pvt"]
    pidx = nn_indices(p["ts"], grid)
    if pidx is not None:
        hf.create_dataset("joints/state/arm/position",      data=p["s_arm"][pidx])
        hf.create_dataset("joints/state/arm/velocity",      data=p["s_vel"][pidx])
        hf.create_dataset("joints/state/arm/torque",        data=p["s_tau"][pidx])
        hf.create_dataset("joints/action/arm/position",     data=p["a_arm"][pidx])
        hf.create_dataset("joints/state/effector/position", data=p["s_eff"][pidx])
        hf.create_dataset("joints/action/effector/position",data=p["a_eff"][pidx])

    # ── end pose ──
    e = S["end"]
    eidx = nn_indices(e["ts"], grid)
    if eidx is not None:
        hf.create_dataset("joints/state/end/position",     data=e["s_pos"][eidx])
        hf.create_dataset("joints/state/end/orientation",  data=e["s_ori"][eidx])
        hf.create_dataset("joints/action/end/position",    data=e["a_pos"][eidx])
        hf.create_dataset("joints/action/end/orientation", data=e["a_ori"][eidx])

    if pidx is None or eidx is None:
        print("    [warn] no /sampler/driver_pvt or /sampler/end_pos in bag — "
              "joints group skipped (cameras only)")

    # ── shared timeline ──
    hf.create_dataset("timestamp", data=grid - grid[0])
    print(f"    joints (pvt {len(p['ts'])}, end {len(e['ts'])}) → {n_grid}")
    return n_grid, algo, meta_fps


def write_params_meta(hf, S, bag_path, align, algo, n_frames, fps):
    """Write the camera-parameter + metadata datasets shared by both h5 flavors."""
    for cam in ("head", "left", "right"):
        hf.create_dataset(f"parameters/camera/{cam}.json", data=json.dumps(S["params"][cam]))

    meta = {
        "ver": "1.0.0",
        "robot": "RokaeSingleArm-AR5",
        "arm_dof": int(S["pvt"]["s_arm"].shape[1]) if len(S["pvt"]["s_arm"]) else 7,
        "bag_path": str(bag_path),
        "time_align_info": {"aligned": align, "algorithm": algo,
                            "fps": fps if align else None, "frame_count": n_frames},
        "notes": {
            "gripper": "0=closed 1=open (binary)",
            "arm_units": "rad",
            "end_pos_units": "m + wxyz quaternion",
        },
    }
    hf.create_dataset("metadata.json", data=json.dumps(meta, indent=2))


def write_one(out_path: Path, S, bag_path, align: bool, fps: float, on_camera: bool = False):
    """Write a single h5 (align or normalize) from already-decoded streams S."""
    out_path.parent.mkdir(parents=True, exist_ok=True)
    with h5py.File(out_path, "w") as hf:
        if align:
            n_frames, algo, meta_fps = write_align(hf, S, fps, on_camera)
        else:
            n_frames, algo = write_normalize(hf, S, bag_path)
            meta_fps = None
        write_params_meta(hf, S, bag_path, align, algo, n_frames, meta_fps)
    size_mb = out_path.stat().st_size / 1024 / 1024
    print(f"    → {out_path.name}  ({size_mb:.1f} MB, {n_frames} frames)")
    return n_frames


def resolve_bag_dir(bag_path: Path) -> Path:
    """Accept either a recording dir (containing bag/) or the bag/ dir itself."""
    bag_path = Path(bag_path)
    if (bag_path / "bag" / "bag_0.db3").exists():
        return bag_path / "bag"
    return bag_path


def convert_both(bag_path, out_dir=None, fps: float = 30.0, name: str = None,
                 on_camera: bool = False) -> dict:
    """Decode the bag ONCE and write both <name>_normalize.h5 and <name>_align.h5.

    Used by record.py to auto-generate both flavors when a recording stops.
    on_camera=True aligns onto the real RGB timeline (no duplication). Returns {"normalize","align"}.
    """
    bag_dir = resolve_bag_dir(bag_path)
    rec_dir = bag_dir.parent
    out_dir = Path(out_dir) if out_dir else rec_dir
    name    = name or rec_dir.name

    print(f"\n=== bag → h5 (normalize + align) ===\n  bag : {bag_dir}")
    t0 = time.time()
    S = decode_everything(bag_dir)            # read + decode a single time

    out = {}
    for align, suffix in ((False, "normalize"), (True, "align")):
        out[suffix] = out_dir / f"{name}_{suffix}.h5"
        write_one(out[suffix], S, bag_dir, align=align, fps=fps, on_camera=on_camera)
    print(f"  done in {time.time()-t0:.1f}s")
    return out


def convert(bag_path: Path, out_path: Path, align: bool, fps: float, on_camera: bool = False):
    print(f"\n=== bag → h5 ({'ALIGN' if align else 'normalize'}) ===")
    print(f"  bag : {bag_path}")
    print(f"  out : {out_path}")
    t0 = time.time()

    print("\n[1/3] Reading + decoding bag…")
    S = decode_everything(bag_path)

    print("\n[2/3] Writing h5…")
    n_frames = write_one(out_path, S, bag_path, align=align, fps=fps, on_camera=on_camera)
    print(f"\n[3/3] Done in {time.time()-t0:.1f}s  →  {out_path} ({n_frames} frames)")


def main():
    import argparse
    ap = argparse.ArgumentParser(description="Convert rokae bag to HDF5")
    ap.add_argument("bag", help="recording dir or bag/ dir")
    ap.add_argument("out", nargs="?", help="output .h5 (default: <rec>/<name>[_align].h5)")
    ap.add_argument("--raw", action="store_true",
                    help="produce normalize.h5 (native rates) instead of aligned")
    ap.add_argument("--fps", type=float, default=30.0,
                    help="align target fps for the synthetic grid (default 30, ignored with --raw or --align-on camera)")
    ap.add_argument("--align-on", choices=["grid", "camera"], default="grid",
                    help="grid=synthetic uniform fps (may duplicate low-rate RGB); "
                         "camera=real RGB timeline (no duplication, recommended)")
    args = ap.parse_args()

    bag_path = Path(args.bag).expanduser().resolve()
    if (bag_path / "bag" / "bag_0.db3").exists():
        bag_path = bag_path / "bag"
    elif not (bag_path / "bag_0.db3").exists():
        print(f"ERROR: bag not found at {bag_path}\n\nAvailable recordings:")
        for p in sorted(Path("/home/zj/rokae_single/record_data").rglob("bag_0.db3")):
            print(f"  {p.parent}")
        sys.exit(1)

    align = not args.raw
    if args.out:
        out_path = Path(args.out).expanduser().resolve()
    else:
        rec_dir  = bag_path.parent
        suffix   = "_align" if align else "_normalize"
        out_path = rec_dir / f"{rec_dir.name}{suffix}.h5"

    convert(bag_path, out_path, align=align, fps=args.fps, on_camera=(args.align_on == "camera"))


if __name__ == "__main__":
    import rclpy
    rclpy.init()
    main()
    rclpy.shutdown()
