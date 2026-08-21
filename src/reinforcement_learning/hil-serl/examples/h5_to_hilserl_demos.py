#!/usr/bin/env python
"""
Convert record.py episodes (<name>_align.h5) into a HIL-SERL demo pkl for the `rokae_grasp` experiment.

Each align.h5 = ONE successful grasp trajectory: 3 cameras (head/left/right) aligned to the RGB
timeline (~30fps) + absolute joint angles (state = actual q, action = commanded q) + end-effector pose.

We turn that into transitions byte-identical to what examples/record_demos.py produces, so
run_learner.sh / run_actor.sh consume it unchanged:

  - resample each trajectory to the env control rate (EnvConfig.HZ; rokae_grasp uses 30Hz);
  - obs = the EXACT training-env obs: SERLObsWrapper flatten (Gymnasium Dict order:
    state = [gripper_pose, joint_pos...]) + ChunkingWrapper(obs_horizon=1) leading dim.
    We reuse the wrappers' own pure helpers
    (flatten_observations / post_stack_obs) so there is zero drift vs. the online env;
  - action[:6] = normalized base-frame xyz + spatial rotation-vector delta for
    cartesian_delta tasks;
    legacy joint modes keep action[:7] as joint targets/deltas;
    action[-1] = +1 if gripper commanded OPEN else -1                        (policy convention);
  - reward: sparse — the final transition of each (successful) demo gets reward=1, done=True, succeed=True.
    Use --reward heuristic to instead label success by RokaeEnv's rule (gripper closed + ee lifted).

Run (hilserl conda + ROS sourced; GPU NOT needed):
    source ../env_hilserl.sh          # from examples/ ; or src/.../hil-serl/env_hilserl.sh
    cd examples
    JAX_PLATFORMS=cpu python h5_to_hilserl_demos.py \
        --data_dir /mnt/data/rokae_data/grasp_read_bottle --exp_name rokae_grasp --hz 30
    # -> ./demo_data/rokae_grasp_<N>_demos_<stamp>.pkl   (run_*.sh auto-globs this)
"""
import argparse
import copy
import datetime
import glob
import os
import pickle
import sys

import cv2
import gymnasium as gym
import h5py
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)  # make `experiments.*` importable like record_demos.py does

from experiments.rokae_grasp.config import EnvConfig, TrainConfig   # noqa: E402
from rokae_env import RokaeEnv, crop_resize_image                    # noqa: E402
from rokae_env.rokae_rotation import (                               # noqa: E402
    clip_vector_norm,
    spatial_rotation_delta_from_quaternion_wxyz,
)
from serl_launcher.wrappers.serl_obs_wrappers import flatten_observations  # noqa: E402
from serl_launcher.wrappers.chunking import post_stack_obs                 # noqa: E402

ARM_DOF = 7
XYZ_DOF = 3
CARTESIAN_DOF = 6
GRIPPER_CLOSE_THR = 0.5   # h5/Rokae gripper is 0=open, 1=close; >=thr => close


def gripper_cmd_to_policy_action(gripper_cmd):
    """Policy convention stays +1=open, -1=close while h5 stores 0=open, 1=close."""
    return 1.0 if float(gripper_cmd) < GRIPPER_CLOSE_THR else -1.0


def gripper_state_is_closed(gripper_state):
    return float(gripper_state) >= GRIPPER_CLOSE_THR


def joint_range_rad_from_config(cfg):
    return arm_vector_from_config(cfg, "JOINT_RANGE_RAD", 1.0)


def delta_scale_rad_from_config(cfg):
    return arm_vector_from_config(cfg, "DELTA_SCALE_RAD", getattr(cfg, "JOINT_SCALE", 1.0))


def ee_delta_scale_m_from_config(cfg):
    value = np.asarray(getattr(cfg, "EE_DELTA_SCALE_M", 0.02), dtype=np.float64)
    if value.ndim == 0:
        return np.full(XYZ_DOF, float(value), dtype=np.float64)
    value = value.reshape(-1)
    if value.shape != (XYZ_DOF,):
        raise ValueError(f"EE_DELTA_SCALE_M must be scalar or length {XYZ_DOF}, got shape {value.shape}")
    return value


def ee_rotation_delta_scale_rad_from_config(cfg):
    value = float(getattr(cfg, "EE_ROT_DELTA_SCALE_RAD", 0.1))
    if not np.isfinite(value) or value <= 0.0:
        raise ValueError(f"EE_ROT_DELTA_SCALE_RAD must be positive, got {value}")
    return value


def ee_max_rotation_step_rad_from_config(cfg):
    value = float(
        getattr(cfg, "EE_MAX_ROT_STEP_RAD", ee_rotation_delta_scale_rad_from_config(cfg))
    )
    if not np.isfinite(value) or value <= 0.0:
        raise ValueError(f"EE_MAX_ROT_STEP_RAD must be positive, got {value}")
    return value


def arm_vector_from_config(cfg, name, default):
    value = np.asarray(getattr(cfg, name, default), dtype=np.float64)
    if value.ndim == 0:
        return np.full(ARM_DOF, float(value), dtype=np.float64)
    value = value.reshape(-1)
    if value.shape != (ARM_DOF,):
        raise ValueError(f"{name} must be scalar or length {ARM_DOF}, got shape {value.shape}")
    return value


def arm_joints_to_policy_action(current_arm_q, next_arm_q, cfg):
    """Map recorded joints to the policy action convention used by RokaeEnv.step()."""
    action_mode = str(getattr(cfg, "ACTION_MODE", "delta")).lower()
    if action_mode == "absolute":
        home = np.radians(np.asarray(cfg.HOME_JOINTS_DEG, dtype=np.float64))
        joint_range = joint_range_rad_from_config(cfg)
        return np.clip((np.asarray(next_arm_q, dtype=np.float64) - home) / joint_range,
                       -1.0, 1.0).astype(np.float32)
    if action_mode == "delta":
        jscale = float(cfg.JOINT_SCALE)
        dq = (np.asarray(next_arm_q, dtype=np.float64) - np.asarray(current_arm_q, dtype=np.float64)) / jscale
        return np.clip(dq, -1.0, 1.0).astype(np.float32)
    if action_mode == "delta_quantile":
        delta_scale = delta_scale_rad_from_config(cfg)
        dq = (np.asarray(next_arm_q, dtype=np.float64) - np.asarray(current_arm_q, dtype=np.float64)) / delta_scale
        return np.clip(dq, -1.0, 1.0).astype(np.float32)
    raise ValueError(
        "ACTION_MODE must be 'delta', 'delta_quantile', 'absolute', or 'cartesian_delta', "
        f"got {getattr(cfg, 'ACTION_MODE', None)!r}"
    )


def end_effector_delta_to_policy_action(current_pos_m, next_pos_m, cfg):
    """Map recorded end-effector xyz positions to normalized policy action."""
    delta = np.asarray(next_pos_m, dtype=np.float64).reshape(XYZ_DOF) - np.asarray(
        current_pos_m, dtype=np.float64
    ).reshape(XYZ_DOF)
    scale = ee_delta_scale_m_from_config(cfg)
    return np.clip(delta / scale, -1.0, 1.0).astype(np.float32)


def end_effector_pose_delta_to_policy_action(
    current_pos_m,
    current_orientation_wxyz,
    next_pos_m,
    next_orientation_wxyz,
    cfg,
):
    """Map recorded Cartesian state deltas to the online 6D action convention."""
    action = np.zeros(CARTESIAN_DOF, dtype=np.float32)
    action[:XYZ_DOF] = end_effector_delta_to_policy_action(
        current_pos_m, next_pos_m, cfg
    )
    rotation_delta = spatial_rotation_delta_from_quaternion_wxyz(
        current_orientation_wxyz, next_orientation_wxyz
    )
    rotation_delta, _ = clip_vector_norm(
        rotation_delta, ee_max_rotation_step_rad_from_config(cfg)
    )
    action[XYZ_DOF:CARTESIAN_DOF] = np.clip(
        rotation_delta / ee_rotation_delta_scale_rad_from_config(cfg),
        -1.0,
        1.0,
    )
    return action


def resample_indices(ts_ns, hz):
    """Nearest-frame indices to a fixed `hz` grid spanning the trajectory (dedup, increasing)."""
    t0, tN = int(ts_ns[0]), int(ts_ns[-1])
    period = 1e9 / hz
    targets = np.arange(t0, tN + 1, period)
    out = []
    for tg in targets:
        i = int(np.searchsorted(ts_ns, tg))
        if i >= len(ts_ns):
            i = len(ts_ns) - 1
        if i > 0 and abs(ts_ns[i - 1] - tg) <= abs(ts_ns[i] - tg):
            i -= 1
        if not out or i != out[-1]:
            out.append(i)
    return out


def resolve_conversion_hz(cfg, hz_override):
    """Use an explicit conversion Hz when provided; otherwise mirror the online env config."""
    hz = cfg.HZ if hz_override is None else hz_override
    hz = int(hz)
    if hz <= 0:
        raise ValueError(f"conversion hz must be positive, got {hz}")
    return hz


def build_output_path(out_dir, exp_name, n_demos, stamp, hz, shard_idx=None):
    name = f"{exp_name}_{n_demos}_demos_{int(hz)}hz_{stamp}"
    if shard_idx is not None:
        name += f"_shard{int(shard_idx):03d}"
    return os.path.join(out_dir, f"{name}.pkl")


def decode_crop_resize(buf, size_wh, crop_fn=None):
    img = cv2.imdecode(np.frombuffer(bytes(buf), np.uint8), cv2.IMREAD_COLOR)  # BGR (same as env)
    if img is None:
        return None
    return crop_resize_image(img, size_wh, crop_fn)  # cv2 size = (w, h); env uses the same


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--data_dir", required=True, help="dir holding <episode>/<name>_align.h5")
    ap.add_argument("--glob", default="*/*_align.h5")
    ap.add_argument("--exp_name", default="rokae_grasp")
    ap.add_argument("--out_dir", default=os.path.join(HERE, "demo_data"))
    ap.add_argument("--hz", type=int, default=None,
                    help="resampling/control frequency. Defaults to EnvConfig.HZ.")
    ap.add_argument("--shard_episodes", type=int, default=0,
                    help="write one pkl per N successful episodes (0=single pkl).")
    ap.add_argument("--reward", choices=["last", "heuristic"], default="last")
    ap.add_argument("--limit", type=int, default=0, help="only convert the first N episodes (0=all)")
    ap.add_argument("--max_episode_steps", type=int, default=0,
                    help="maximum transitions per kept episode (0=keep all).")
    ap.add_argument("--drop_long_episodes", action="store_true",
                    help="drop complete episodes longer than --max_episode_steps.")
    args = ap.parse_args()

    cfg, tcfg = EnvConfig(), TrainConfig()
    size = tuple(cfg.IMAGE_SIZE)                 # (w, h) = (128, 128)
    cam_keys = list(cfg.CAMERAS.keys())          # ["head", "left", "right"]
    image_crop = getattr(cfg, "IMAGE_CROP", {}) or {}
    proprio_keys = list(tcfg.proprio_keys)       # ["joint_pos", "gripper_pose"]
    hz = resolve_conversion_hz(cfg, args.hz)
    lift_mm = float(cfg.LIFT_REWARD_Z_MM)
    print(f"conversion hz: {hz} (EnvConfig.HZ={cfg.HZ})")
    print(f"action mode: {getattr(cfg, 'ACTION_MODE', 'delta')}")
    if str(getattr(cfg, "ACTION_MODE", "delta")).lower() == "delta_quantile":
        print(f"delta quantile: {getattr(cfg, 'DELTA_QUANTILE', None)}")
        print(f"delta scale rad: {np.array2string(delta_scale_rad_from_config(cfg), precision=6)}")
    if str(getattr(cfg, "ACTION_MODE", "delta")).lower() == "cartesian_delta":
        print(f"ee delta scale m: {np.array2string(ee_delta_scale_m_from_config(cfg), precision=6)}")
        print(f"ee rotation delta scale rad: {ee_rotation_delta_scale_rad_from_config(cfg):.9f}")

    # proprio_space EXACTLY as SERLObsWrapper derives it (from RokaeEnv's obs space, no hardware)
    base = RokaeEnv(config=cfg, fake_env=True)
    proprio_space = gym.spaces.Dict({k: base.observation_space["state"][k] for k in proprio_keys})

    def to_train_obs(arm_q, grip_state, imgs):
        raw = {
            "state": {
                "joint_pos": arm_q.astype(np.float32),
                "gripper_pose": np.array([float(grip_state)], np.float32),
            },
            "images": {k: imgs[k].astype(np.uint8) for k in cam_keys},
        }
        flat = flatten_observations(raw, proprio_space, proprio_keys)  # {"state":(8,), <cam>:(h,w,3)}
        return post_stack_obs(flat, obs_horizon=1)                     # -> (1,8) / (1,h,w,3)

    files = sorted(glob.glob(os.path.join(args.data_dir, args.glob)))
    if args.limit:
        files = files[: args.limit]
    print(f"found {len(files)} align.h5 under {args.data_dir} (glob={args.glob})")

    if args.shard_episodes < 0:
        raise ValueError("--shard_episodes must be >= 0")

    os.makedirs(args.out_dir, exist_ok=True)
    stamp = datetime.datetime.now().strftime("%Y-%m-%d_%H-%M-%S")

    transitions, n_ok, n_skip = [], 0, 0
    n_drop_long = 0
    total_transitions, total_success = 0, 0
    shard_idx, shard_demo_count = 0, 0
    saved_paths = []
    sample_transition = None

    def flush_shard():
        nonlocal transitions, shard_idx, shard_demo_count
        if not transitions:
            return
        shard_idx += 1
        out = build_output_path(args.out_dir, args.exp_name, shard_demo_count, stamp, hz, shard_idx)
        with open(out, "wb") as fp:
            pickle.dump(transitions, fp)
        saved_paths.append(out)
        print(f"  saved shard {shard_idx}: {out} ({shard_demo_count} demos, {len(transitions)} transitions)")
        transitions = []
        shard_demo_count = 0

    for f in files:
        try:
            with h5py.File(f, "r") as h:
                ts = h["timestamp"][:]
                arm = h["joints/state/arm/position"][:]             # (T,7) actual rad
                grip_cmd = h["joints/action/effector/position"][:, 0]   # (T,) commanded 0=open/1=close
                grip_state = h["joints/state/effector/position"][:, 0]  # (T,) actual 0=open/1=close
                end_pos = h["joints/state/end/position"][:]         # (T,3) meters
                end_orientation = h["joints/state/end/orientation"][:]  # (T,4) wxyz
                endz = end_pos[:, 2]
                cams = {k: h[f"cameras/{k}/color/data"][:] for k in cam_keys}
        except Exception as e:  # noqa: BLE001
            print(f"  ERROR reading {f}: {e}")
            n_skip += 1
            continue

        idxs = resample_indices(ts, hz)
        if len(idxs) < 2:
            print(f"  skip {os.path.basename(f)}: <2 resampled frames")
            n_skip += 1
            continue

        # decode all sampled frames once
        obs_seq, bad = [], False
        for i in idxs:
            imgs = {}
            for k in cam_keys:
                im = decode_crop_resize(cams[k][i], size, image_crop.get(k))
                if im is None:
                    bad = True
                    break
                imgs[k] = im
            if bad:
                break
            obs_seq.append(to_train_obs(arm[i], grip_state[i], imgs))
        if bad or len(obs_seq) != len(idxs):
            print(f"  skip {os.path.basename(f)}: image decode failed")
            n_skip += 1
            continue

        home_z = float(endz[idxs[0]])
        ntr = len(idxs) - 1
        episode_transitions = []
        for j in range(ntr):
            i, inext = idxs[j], idxs[j + 1]
            action_mode = str(getattr(cfg, "ACTION_MODE", "delta")).lower()
            if action_mode == "cartesian_delta":
                a = np.zeros(CARTESIAN_DOF + 1, np.float32)
                a[:CARTESIAN_DOF] = end_effector_pose_delta_to_policy_action(
                    end_pos[i],
                    end_orientation[i],
                    end_pos[inext],
                    end_orientation[inext],
                    cfg,
                )
            else:
                a = np.zeros(ARM_DOF + 1, np.float32)
                a[:ARM_DOF] = arm_joints_to_policy_action(arm[i], arm[inext], cfg)
            a[-1] = gripper_cmd_to_policy_action(grip_cmd[i])

            if args.reward == "heuristic":
                closed = gripper_state_is_closed(grip_state[inext])
                lifted = float(endz[inext]) > home_z + lift_mm
                succ = bool(closed and lifted)
            else:  # "last": trust the demo, success at the final transition
                succ = (j == ntr - 1)
            done = succ or (j == ntr - 1)
            episode_transitions.append(copy.deepcopy(dict(
                observations=obs_seq[j],
                actions=a,
                next_observations=obs_seq[j + 1],
                rewards=float(1.0 if succ else 0.0),
                masks=float(1.0 - (1.0 if succ else 0.0)),  # bootstrap unless this is a success state
                dones=bool(done),
                grasp_penalty=0.0,
                infos={
                    "succeed": bool(succ),
                    "conversion_hz": hz,
                    "action_mode": str(getattr(cfg, "ACTION_MODE", "delta")).lower(),
                    "delta_quantile": getattr(cfg, "DELTA_QUANTILE", None),
                    "delta_scale_rad": delta_scale_rad_from_config(cfg).astype(np.float32),
                    "ee_delta_scale_m": ee_delta_scale_m_from_config(cfg).astype(np.float32),
                    "ee_rotation_delta_scale_rad": ee_rotation_delta_scale_rad_from_config(cfg),
                    "rotation_frame": "spatial_base",
                },
            )))
        if args.max_episode_steps and len(episode_transitions) > args.max_episode_steps:
            if args.drop_long_episodes:
                n_drop_long += 1
                print(f"  drop {os.path.basename(f)}: {len(episode_transitions)} transitions "
                      f"> --max_episode_steps={args.max_episode_steps}")
                continue
            raise ValueError(
                f"{f} has {len(episode_transitions)} transitions > --max_episode_steps="
                f"{args.max_episode_steps}. Use --drop_long_episodes to prune full episodes."
            )
        n_ok += 1
        shard_demo_count += 1
        transitions.extend(episode_transitions)
        total_transitions += len(episode_transitions)
        total_success += sum(1 for x in episode_transitions if x["infos"]["succeed"])
        if sample_transition is None and episode_transitions:
            sample_transition = copy.deepcopy(episode_transitions[0])
        if args.shard_episodes and shard_demo_count >= args.shard_episodes:
            flush_shard()

    if args.shard_episodes:
        flush_shard()
    else:
        out = build_output_path(args.out_dir, args.exp_name, n_ok, stamp, hz)
        with open(out, "wb") as fp:
            pickle.dump(transitions, fp)
        saved_paths.append(out)

    print(f"\nconverted {n_ok} demos ({n_skip} skipped, {n_drop_long} dropped long) "
          f"-> {total_transitions} transitions")
    for out in saved_paths:
        print(f"saved: {out}")
    if sample_transition is not None:
        t = sample_transition
        print("sample transition format (must match training env):")
        for k, v in t["observations"].items():
            v = np.asarray(v)
            print(f"  obs[{k:5s}] shape={str(v.shape):16s} dtype={v.dtype}")
        a = t["actions"]
        print(f"  action shape={a.shape} dtype={a.dtype} range=[{a.min():.2f},{a.max():.2f}]")
        print(f"  rewards={t['rewards']} masks={t['masks']} dones={t['dones']} infos={t['infos']}")
        print(f"  success transitions: {total_success} / {total_transitions}")


if __name__ == "__main__":
    main()
