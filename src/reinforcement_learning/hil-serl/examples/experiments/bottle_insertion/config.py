"""ROKAE bottle pick-and-place task configuration.

The initial bottle task deliberately reuses the validated ``rokae_grasp``
hardware, observation, crop, reward, and 7D Cartesian-delta-plus-gripper
contract.  The previous file was copied from Franka RAM insertion and depended
on Franka poses, impedance control, SpaceMouse, and a fixed-gripper 6D action;
those interfaces are not compatible with the converted ROKAE demonstrations.

Task-specific ROKAE reset poses or workspace limits must be calibrated before
being added here.  Do not copy Franka TARGET_POSE/GRASP_POSE values.
"""

import os
import re

import gymnasium as gym

from experiments.rokae_grasp.config import EnvConfig as RokaeEnvConfig
from experiments.rokae_grasp.config import TrainConfig as RokaeTrainConfig
from experiments.bottle_insertion.action_contract import (
    ACTION_CONTRACT_VERSION as BOTTLE_ACTION_CONTRACT_VERSION,
    CARTESIAN_ACTION_NORMALIZATION as BOTTLE_ACTION_NORMALIZATION,
    CARTESIAN_ACTION_FRAME as BOTTLE_CARTESIAN_ACTION_FRAME,
    CONTROL_HZ as BOTTLE_CONTROL_HZ,
    CONTROL_PERIOD_S as BOTTLE_CONTROL_PERIOD_S,
    EE_ROTATION_MAX_NORM_RAD as BOTTLE_EE_ROTATION_MAX_NORM_RAD,
    EE_TRANSLATION_MAX_NORM_M as BOTTLE_EE_TRANSLATION_MAX_NORM_M,
    PERIOD_CONFIG_FINGERPRINT as BOTTLE_PERIOD_CONFIG_FINGERPRINT,
    PERIOD_CONFIG_REVISION as BOTTLE_PERIOD_CONFIG_REVISION,
    PERIOD_CONFIG_SOURCE as BOTTLE_PERIOD_CONFIG_SOURCE,
    PERIOD_CONFIG_SUMMARY as BOTTLE_PERIOD_CONFIG_SUMMARY,
    POLICY_MAX_COMMAND_FEEDBACK_TRANSLATION_GAP_M as BOTTLE_MAX_COMMAND_GAP_M,
)


# Edit this one ordered tuple to choose the camera views encoded by the Policy.
# Physical acquisition remains three-camera because the reward classifier may
# independently use any one of the three cameras.
POLICY_CAMERA_KEYS = ("left", "right")


def validate_policy_camera_keys(camera_keys):
    """Return a validated, ordered tuple of Bottle Policy camera names."""
    if isinstance(camera_keys, (str, bytes)):
        raise ValueError(
            "POLICY_CAMERA_KEYS must be a non-empty sequence, not a string"
        )
    camera_keys = tuple(camera_keys)
    available = tuple(RokaeEnvConfig.CAMERAS)
    if not camera_keys:
        raise ValueError("POLICY_CAMERA_KEYS must contain at least one camera")
    if len(set(camera_keys)) != len(camera_keys):
        raise ValueError(
            f"POLICY_CAMERA_KEYS contains duplicates: {camera_keys!r}"
        )
    unknown = tuple(key for key in camera_keys if key not in available)
    if unknown:
        raise ValueError(
            f"unknown Bottle Policy cameras {unknown!r}; "
            f"available cameras are {available!r}"
        )
    return camera_keys


_VALIDATED_POLICY_CAMERA_KEYS = validate_policy_camera_keys(
    POLICY_CAMERA_KEYS
)


def _demo_warmup_steps_from_env():
    value = os.environ.get("ROKAE_SAC_DEMO_WARMUP_STEPS")
    if value is None:
        return 20_000
    if re.fullmatch(r"(?:0|[1-9][0-9]*)", value) is None:
        raise ValueError(
            "ROKAE_SAC_DEMO_WARMUP_STEPS must be an exact nonnegative integer"
        )
    return int(value)


def reward_gripper_requirements(state):
    """Map -1=visual-only, 0=open, and 1=closed to wrapper gate flags."""
    if state not in (-1, 0, 1):
        raise ValueError("reward_gripper_state must be -1, 0, or 1")
    return state == 0, state == 1


class EnvConfig(RokaeEnvConfig):
    """ROKAE bottle task using a 10 Hz RL / 30 Hz ServoL contract."""

    # These values are also consumed by rl_data_reward_classifer.py.  Keep the
    # dependency-free source in action_contract.py so offline conversion does
    # not need to import ROS/JAX or initialize the robot environment.
    HZ = BOTTLE_CONTROL_HZ
    CONTROL_PERIOD_S = BOTTLE_CONTROL_PERIOD_S
    PERIOD_CONFIG_SOURCE = BOTTLE_PERIOD_CONFIG_SOURCE
    PERIOD_CONFIG_REVISION = BOTTLE_PERIOD_CONFIG_REVISION
    PERIOD_CONFIG_FINGERPRINT = BOTTLE_PERIOD_CONFIG_FINGERPRINT
    PERIOD_CONFIG_SUMMARY = BOTTLE_PERIOD_CONFIG_SUMMARY
    ACTION_CONTRACT_VERSION = BOTTLE_ACTION_CONTRACT_VERSION
    CARTESIAN_ACTION_FRAME = BOTTLE_CARTESIAN_ACTION_FRAME
    CARTESIAN_ACTION_NORMALIZATION = BOTTLE_ACTION_NORMALIZATION
    EE_TRANSLATION_MAX_NORM_M = BOTTLE_EE_TRANSLATION_MAX_NORM_M
    EE_ROTATION_MAX_NORM_RAD = BOTTLE_EE_ROTATION_MAX_NORM_RAD
    # At 10 Hz, 20 deg/s is exactly the v8 2 degree rotation-vector ball.
    POLICY_MAX_ROTATION_SPEED_DEG_S = 20.0
    EE_MAX_ROT_STEP_RAD = EE_ROTATION_MAX_NORM_RAD

    # Bound outstanding online translation relative to live dc.armOut.
    POLICY_MAX_COMMAND_FEEDBACK_TRANSLATION_GAP_M = BOTTLE_MAX_COMMAND_GAP_M

    # Preserve the former 10 second wall-clock episode at the new 10 Hz RL
    # transition cadence. Learner preflight verifies every selected Demo fits.
    MAX_EPISODE_DURATION_S = 30.0
    MAX_EPISODE_LENGTH = int(round(MAX_EPISODE_DURATION_S * HZ))

    # The speed cap equals the v8 30 mm translation ball at the 10 Hz Policy
    # cadence, so every in-contract action has one finite physical meaning.
    POLICY_MAX_LINEAR_SPEED_M_S = 0.30
    POLICY_ACTION_LOG_PERIOD = HZ
    # Always expose the first few Cartesian writes after every exact-joint
    # Home, then return to the bounded 30-step cadence.
    POLICY_ACTION_LOG_FIRST_STEPS_AFTER_RESET = 5

    # Online transitions use the latest atomic three-view snapshot available at
    # each 100 ms RL deadline. The timeout includes the deadline plus a 50 ms
    # freshness grace; image age remains bounded to 100 ms.
    CAMERA_ANCHOR = "left"
    CAMERA_NEW_FRAME_TIMEOUT_SEC = 0.15
    CAMERA_MAX_AGE_SEC = 0.10


class TrainConfig(RokaeTrainConfig):
    """Use the ROKAE learned-gripper RLPD contract under a bottle task name."""

    env_config_cls = EnvConfig
    image_keys = list(_VALIDATED_POLICY_CAMERA_KEYS)
    actor_updates_per_online_row = 4
    critic_updates_per_online_row = 8
    cta_ratio = 2
    policy_init_final = 0.05

    def __init__(self):
        self.demo_warmup_steps = _demo_warmup_steps_from_env()
        if self.batch_size % 2 != 0:
            raise ValueError("Bottle RLPD requires an even batch_size")
        if self.cta_ratio != 2:
            raise ValueError("Bottle RLPD fixed update contract requires cta_ratio=2")
    # Discount is applied once per 0.1 second transition.
    discount = 0.97
    # Keep these aligned with rl_mark.STAGES and the converter's selected
    # --reward-action.  Learner preflight rejects a mismatched Demo manifest.
    annotation_reward_action = "action1"
    annotation_reward_stage = "grasp"

    # One task-level setting controls the existing wrapper's two gate flags:
    #   -1 = visual classifier only, 0 = require open, 1 = require closed.
    # The current terminal event is a completed grasp, so require closed.
    reward_gripper_state = 1
    (
        reward_requires_gripper_open,
        reward_requires_gripper_closed,
    ) = reward_gripper_requirements(reward_gripper_state)

    def get_environment(
        self,
        fake_env=False,
        save_video=False,
        classifier=False,
        intervention_source="vr_hil",
    ):
        """Use held-LB takeover and expose only configured Policy cameras."""
        acquisition_camera_keys = tuple(self.env_config_cls.CAMERAS)
        required_camera_keys = tuple(
            dict.fromkeys((*self.image_keys, *self.classifier_keys))
        )
        missing = tuple(
            key
            for key in required_camera_keys
            if key not in acquisition_camera_keys
        )
        if missing:
            raise ValueError(
                f"Policy/classifier cameras {missing!r} are not acquired; "
                f"EnvConfig.CAMERAS={acquisition_camera_keys!r}"
            )

        env = super().get_environment(
            fake_env=fake_env,
            save_video=save_video,
            classifier=classifier,
            intervention_source=intervention_source,
        )
        # The inner reward wrapper must see the complete acquired observation
        # first. This outer filter makes the Agent, online trajectories, and
        # replay buffers share the smaller state + Policy-camera schema.
        filter_keys = ("state", *self.image_keys)
        missing_observations = tuple(
            key
            for key in filter_keys
            if key not in env.observation_space.spaces
        )
        if missing_observations:
            raise ValueError(
                f"environment is missing Policy observations "
                f"{missing_observations!r}"
            )
        return gym.wrappers.FilterObservation(
            env,
            filter_keys=filter_keys,
        )
