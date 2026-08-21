"""
HIL-SERL experiment config: Rokae AR5 single-arm, Cartesian end-effector delta control,
task = grasp one object.

Differs from the Franka examples:
  - env = RokaeEnv (shm/ROS, normalized end-effector xyz deltas written to left_arm_cart for
    the RL-only SDK ServoL path), not FrankaEnv/Flask.
  - human intervention = keyboard (env owns shmArmIn) by default; `intervention_source="vr"`
    reuses the existing VR teleop while Python observes passively.
  - NO RelativeFrame / Quat2EulerWrapper; RokaeEnv owns the base-frame xyz +
    spatial-rotation-vector delta -> ServoL target locally.
  - proprio = [gripper_pose(1), tcp_pose(6)] from dc.armOut; images = head + left + right; the classifier view
    comes from the shared crop JSON when ROKAE_RL_CROP_CONFIG is set (legacy default: head).
  - reward: trained image classifier if classifier_ckpt/ exists, else falls back to RokaeEnv's
    placeholder heuristic (gripper-closed + lifted) — so demo collection works before training one.
"""
import json
import math
import os
from pathlib import Path

import jax
import jax.numpy as jnp

from rokae_env import (
    RokaeEnv, RokaeEnvConfig,
    HumanInterventionWrapper, KeyboardInterventionSource, VRInterventionSource,
    VRHILInterventionSource,
    MultiCameraBinaryRewardClassifierWrapper,
)
from serl_launcher.wrappers.serl_obs_wrappers import SERLObsWrapper
from serl_launcher.wrappers.chunking import ChunkingWrapper
from serl_launcher.networks.reward_classifier import load_classifier_func
from rokae_env.rokae_operator_log import operator_log

from experiments.config import DefaultTrainingConfig


_CAMERAS = ("head", "left", "right")
_DEFAULT_CLASSIFIER_CAMERA = "head"
_DEFAULT_IMAGE_CROP = {
    "head": lambda img: img[0:480, 80:560],
    "left": lambda img: img[0:480, 160:640],
    "right": lambda img: img[0:480, 0:480],
}


def _make_crop_fn(camera, top, left, height, width, source_height, source_width):
    def crop_image(image):
        actual_height, actual_width = image.shape[:2]
        if (actual_height, actual_width) != (source_height, source_width):
            raise ValueError(
                f"{camera} image is {actual_width}x{actual_height}, but "
                f"ROKAE_RL_CROP_CONFIG expects {source_width}x{source_height}"
            )
        return image[top : top + height, left : left + width]

    return crop_image


def _load_shared_crop_config():
    """Load the offline-reviewed crop only when explicitly selected."""
    configured_path = os.environ.get("ROKAE_RL_CROP_CONFIG")
    if not configured_path:
        return _DEFAULT_IMAGE_CROP, _DEFAULT_CLASSIFIER_CAMERA

    path = Path(configured_path).expanduser().resolve()
    try:
        with path.open("r", encoding="utf-8") as stream:
            config = json.load(stream)
    except (OSError, json.JSONDecodeError) as exc:
        raise ValueError(f"invalid ROKAE_RL_CROP_CONFIG {path}: {exc}") from exc
    if not isinstance(config, dict):
        raise ValueError(f"ROKAE_RL_CROP_CONFIG root must be an object: {path}")
    if config.get("schema") != "rokae_rl_crop_config":
        raise ValueError(f"unsupported crop schema in {path}: {config.get('schema')!r}")
    if config.get("schema_version") != 1:
        raise ValueError(
            f"unsupported crop schema_version in {path}: "
            f"{config.get('schema_version')!r}"
        )
    if config.get("frame_index_base") != 1:
        raise ValueError(f"crop frame_index_base in {path} must be 1")
    source = config.get("source")
    if not isinstance(source, dict):
        raise ValueError(f"crop source must be an object: {path}")
    episode = source.get("episode")
    h5_file = source.get("h5_file")
    frame = source.get("frame")
    frame_count = source.get("frame_count")
    if (
        not isinstance(episode, str)
        or not episode
        or Path(episode).name != episode
        or source.get("alignment") not in ("align_camera", "align_joint")
        or not isinstance(h5_file, str)
        or not h5_file
        or Path(h5_file).name != h5_file
        or isinstance(frame, bool)
        or not isinstance(frame, int)
        or isinstance(frame_count, bool)
        or not isinstance(frame_count, int)
        or not 1 <= frame <= frame_count
    ):
        raise ValueError(f"invalid crop source provenance in {path}")
    output = config.get("output")
    if not isinstance(output, dict) or (
        output.get("width"), output.get("height"), output.get("color_order")
    ) != (128, 128, "BGR"):
        raise ValueError(f"crop output in {path} must be 128x128 BGR")
    classifier_camera = config.get("classifier_camera")
    if classifier_camera not in _CAMERAS:
        raise ValueError(
            f"classifier_camera in {path} must be one of {_CAMERAS}, "
            f"got {classifier_camera!r}"
        )
    values = config.get("cameras")
    if not isinstance(values, dict):
        raise ValueError(f"crop cameras must be an object: {path}")

    image_crop = {}
    fields = ("top", "left", "height", "width", "source_height", "source_width")
    for camera in _CAMERAS:
        value = values.get(camera)
        if not isinstance(value, dict):
            raise ValueError(f"missing {camera} crop in {path}")
        if any(
            isinstance(value.get(field), bool) or not isinstance(value.get(field), int)
            for field in fields
        ):
            raise ValueError(f"{camera} crop fields in {path} must be integers")
        top, left, height, width, source_height, source_width = (
            value[field] for field in fields
        )
        if (
            source_height <= 0
            or source_width <= 0
            or height <= 0
            or width <= 0
            or top < 0
            or left < 0
            or top + height > source_height
            or left + width > source_width
        ):
            raise ValueError(f"{camera} crop rectangle is out of bounds in {path}")
        is_full = (top, left, height, width) == (
            0, 0, source_height, source_width
        )
        expected_mode = "full_frame" if is_full else "roi"
        if value.get("mode") != expected_mode:
            raise ValueError(f"{camera} crop mode does not match its rectangle in {path}")
        image_crop[camera] = _make_crop_fn(
            camera, top, left, height, width, source_height, source_width
        )
    print(
        f"[rokae_grasp] loaded shared crop config {path}; "
        f"classifier_camera={classifier_camera}"
    )
    return image_crop, classifier_camera


_IMAGE_CROP, _CLASSIFIER_CAMERA = _load_shared_crop_config()


def _evaluate_reward_classifier_success(
    score,
    threshold,
    gripper_state,
    gripper_state_threshold,
    *,
    require_gripper_open=False,
    require_gripper_closed=False,
):
    """Combine visual success with an optional deterministic gripper gate."""
    if require_gripper_open and require_gripper_closed:
        raise ValueError("reward cannot require the gripper to be both open and closed")

    visual_success = bool(float(score) > float(threshold))
    gate_name = "none"
    gate_ok = True
    if require_gripper_open:
        gate_name = "open"
        gate_ok = bool(
            math.isfinite(float(gripper_state))
            and float(gripper_state) < float(gripper_state_threshold)
        )
    elif require_gripper_closed:
        gate_name = "closed"
        gate_ok = bool(
            math.isfinite(float(gripper_state))
            and float(gripper_state) >= float(gripper_state_threshold)
        )
    return bool(visual_success and gate_ok), visual_success, gate_ok, gate_name


class EnvConfig(RokaeEnvConfig):
    CAMERAS = {
        "head":  "/head/color/image_raw/compressed",   # D405, eye-in-hand
        "left":  "/left/color/image_raw/compressed",    # D435, scene/3rd-person
        "right": "/right/color/image_raw/compressed",  # Orbbec, scene/3rd-person
    }
    # Set ROKAE_RL_CROP_CONFIG to the date-level rl_crop.json used for offline
    # conversion. If unset, legacy defaults remain available for older datasets.
    IMAGE_CROP = _IMAGE_CROP
    # User-validated exact SetJoint Home for current Cartesian VR/RL operation.
    HOME_JOINTS_DEG = [0.0, 22.0, 0.0, 97.0, 0.0, 0.0, 0.0]
    ACTION_MODE = "cartesian_delta"
    # Official-style end-effector action: normalized xyz, spatial rotation
    # vector, and gripper. RokaeEnv accumulates each delta from current dc.armIn,
    # composes R_next=Exp(drot)@R_command, then writes [x,y,z mm, rx,ry,rz deg]
    # to shmArmIn for /arm/switch_servo_rl. Translation is component-wise
    # +/-20 mm/step with no additional vector-norm/speed limiter.
    EE_DELTA_SCALE_M = [0.02, 0.02, 0.02]
    EE_MAX_STEP_M = None
    # Match the checked-in Cartesian filter's effective 25 deg/s angular
    # budget at 30 Hz. Norm limiting prevents diagonal actions exceeding it.
    EE_ROT_DELTA_SCALE_RAD = math.radians(25.0 / 30.0)
    EE_MAX_ROT_STEP_RAD = EE_ROT_DELTA_SCALE_RAD
    IK_MAX_JOINT_STEP_RAD = 0.12
    # Legacy joint-delta parameters kept for old checkpoints/data and debugging only.
    JOINT_SCALE = 0.1
    MAX_STEP_RAD = 0.15
    # 0.995 quantile of abs(q[t+1] - q[t]) from /mnt/data/rokae_data/grasp_read_bottle
    # align.h5 demos, per joint, in radians. This keeps action targets local and avoids the large
    # error amplification seen with direct absolute-joint BC.
    DELTA_QUANTILE = 0.995
    DELTA_SCALE_RAD = [0.017181, 0.026739, 0.014032, 0.041295, 0.029240, 0.041108, 0.028330]
    # Kept only for debugging old absolute checkpoints/data.
    JOINT_RANGE_RAD = [0.45, 0.90, 0.35, 1.75, 0.85, 1.45, 0.95]
    ACTION_TARGET_REFERENCE = "commanded"
    HZ = 30
    MAX_EPISODE_LENGTH = 300
    HUMAN_RESET_PROMPT = True   # pause each reset so you can re-place the object
    RESET_WITH_SET_JOINT = True
    RESET_WITH_SET_JOINT_FIRST_RESET_ONLY = False
    LIFT_REWARD_Z_MM = 50.0


class TrainConfig(DefaultTrainingConfig):
    env_config_cls = EnvConfig
    image_keys = ["head", "left", "right"]
    classifier_keys = [_CLASSIFIER_CAMERA]
    # Bootstrap classifier data is demo-derived, so start conservatively. False negatives are safer
    # than false positives during real RL because false positives terminate episodes too early.
    reward_classifier_threshold = 0.95
    # Shared grasp behavior remains visual-only.  Task subclasses may enable
    # exactly one deterministic gripper gate; recorded/online ROKAE state uses
    # 0=open and 1=closed with the boundary at 0.5.
    reward_requires_gripper_open = False
    reward_requires_gripper_closed = False
    gripper_closed_state_threshold = 0.5
    # Keep gripper first because the reward gate reads flattened state[0].
    proprio_keys = ["gripper_pose", "tcp_pose"]
    checkpoint_period = 2000
    cta_ratio = 2
    random_steps = 0
    discount = 0.97
    buffer_period = 1000
    encoder_type = "resnet-pretrained"
    setup_mode = "single-arm-learned-gripper"

    def get_environment(
        self,
        fake_env=False,
        save_video=False,
        classifier=False,
        intervention_source="keyboard",
    ):
        env = RokaeEnv(
            config=self.env_config_cls(),
            fake_env=fake_env,
            save_video=save_video,
        )
        if not fake_env:
            if intervention_source == "keyboard":
                source = KeyboardInterventionSource()
            elif intervention_source == "vr":
                source = VRInterventionSource(env)
            elif intervention_source == "vr_hil":
                source = VRHILInterventionSource(env)
            else:
                raise ValueError(f"unknown intervention_source={intervention_source!r}")
            env = HumanInterventionWrapper(env, source)
        env = SERLObsWrapper(env, proprio_keys=self.proprio_keys)
        env = ChunkingWrapper(env, obs_horizon=1, act_exec_horizon=None)
        if classifier:
            ckpt = os.path.abspath(
                os.path.expanduser(
                    os.environ.get("ROKAE_REWARD_CLASSIFIER_CKPT", "classifier_ckpt/")
                )
            )
            if os.path.isdir(ckpt) and os.listdir(ckpt):
                clf = load_classifier_func(
                    key=jax.random.PRNGKey(0),
                    sample=env.observation_space.sample(),
                    image_keys=self.classifier_keys,
                    checkpoint_path=ckpt,
                )
                reward_eval_count = 0

                def reward_func(obs):
                    nonlocal reward_eval_count
                    sigmoid = lambda x: 1 / (1 + jnp.exp(-x))  # noqa: E731
                    score = float(jnp.ravel(sigmoid(clf(obs)))[0])
                    reward_eval_count += 1
                    gripper_state = float(obs["state"][0, 0])
                    success, visual_success, gripper_ok, gate_name = (
                        _evaluate_reward_classifier_success(
                            score,
                            self.reward_classifier_threshold,
                            gripper_state,
                            self.gripper_closed_state_threshold,
                            require_gripper_open=self.reward_requires_gripper_open,
                            require_gripper_closed=self.reward_requires_gripper_closed,
                        )
                    )
                    if (
                        reward_eval_count == 1
                        or reward_eval_count % 30 == 0
                        or visual_success
                        or success
                    ):
                        operator_log(
                            "ACTOR",
                            "REWARD",
                            f"camera={self.classifier_keys[0]}\n"
                            f"score={score:.4f} "
                            f"threshold={self.reward_classifier_threshold:.4f}\n"
                            f"visual_success={visual_success} "
                            f"gripper={gripper_state:.4f}\n"
                            f"gripper_requirement={gate_name} "
                            f"gripper_ok={gripper_ok}\n"
                            f"success={success}",
                        )
                    return int(success)

                env = MultiCameraBinaryRewardClassifierWrapper(env, reward_func)
            else:
                print("[rokae_grasp] no classifier_ckpt/ — using RokaeEnv heuristic reward "
                      "(gripper-closed + lifted). Train a classifier for real RL.")
        return env

    def process_demos(self, demo):
        return demo
