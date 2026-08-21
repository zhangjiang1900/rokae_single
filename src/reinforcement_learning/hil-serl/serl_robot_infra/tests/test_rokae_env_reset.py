import pathlib
import sys
import tempfile
import threading
import time
import unittest
from datetime import datetime
import json
import pickle

import numpy as np
import gymnasium as gym

EXAMPLES_DIR = pathlib.Path(__file__).resolve().parents[2] / "examples"
if str(EXAMPLES_DIR) not in sys.path:
    sys.path.insert(0, str(EXAMPLES_DIR))

from h5_to_hilserl_demos import (
    arm_joints_to_policy_action,
    build_output_path,
    end_effector_delta_to_policy_action,
    end_effector_pose_delta_to_policy_action,
    gripper_cmd_to_policy_action,
    resolve_conversion_hz,
)
from record_success_fail import (
    RewardLabelController,
    VRButtonEventSource,
    engage_servo_for_collection,
    episode_reset_reason,
    resolve_initial_servo_on,
    resolve_manual_reset_after_label,
    resolve_skip_initial_reset,
    set_reward_collection_reset_options,
    start_collection,
)
from record_success_fail import attach_raw_observations, get_raw_camera_images
from reward_data_utils import (
    RewardSampleWriter,
    discover_classifier_paths,
    make_reward_session_dir,
)
from experiments.rokae_grasp.config import (
    EnvConfig as RokaeGraspEnvConfig,
    _evaluate_reward_classifier_success,
)
from experiments.bottle_insertion.config import (
    EnvConfig as BottleEnvConfig,
    POLICY_CAMERA_KEYS as BOTTLE_POLICY_CAMERA_KEYS,
    TrainConfig as BottleTrainConfig,
    validate_policy_camera_keys,
)
from rokae_env.rokae_intervention import (
    HumanInterventionWrapper,
    KeyboardInterventionSource,
    PolicyResampleRequired,
    VRHILInterventionSource,
)
from rokae_env.rokae_env import (
    GRIPPER_CLOSE,
    GRIPPER_OPEN,
    RokaeEnv,
    RokaeEnvConfig,
    _RokaeRosNode,
)
from rokae_env.rokae_wrappers import MultiCameraBinaryRewardClassifierWrapper
from rokae_env.rokae_rotation import (
    base_translation_delta_to_eef,
    compose_eef_pose_delta_mm_deg,
    compose_eef_rotation_delta_rpy_deg,
    compose_spatial_rotation_delta_rpy_deg,
    eef_pose_delta_from_mm_deg,
    eef_rotation_delta_from_rpy_deg,
    eef_translation_delta_to_base,
    rpy_xyz_to_matrix,
    rotation_vector_to_matrix,
    spatial_rotation_delta_from_rpy_deg,
)
from rokae_env.rokae_shm import ArmStruct, GripperStruct
from rokae_env.rokae_kinematics import fk_tool_pose_from_joints, solve_ik_tool_position
from rokae_env.rokae_operator_log import format_operator_log
from rokae_env.rokae_action_normalization import (
    CUBE_TO_BALL_V1,
    LINEAR_SCALE_CLIP_V1,
    SIGNED_RATIONAL_V1,
    decode_action as decode_cartesian_action,
    encode_delta as encode_cartesian_delta,
)


class SetJointResetConfig(RokaeEnvConfig):
    RESET_WITH_SET_JOINT = True
    RESET_WITH_SET_JOINT_FIRST_RESET_ONLY = False
    RESET_SETTLE_SEC = 0.0
    HUMAN_RESET_PROMPT = False


class FirstSetJointThenRampResetConfig(SetJointResetConfig):
    RESET_WITH_SET_JOINT_FIRST_RESET_ONLY = True


class CommandedTargetConfig(SetJointResetConfig):
    ACTION_TARGET_REFERENCE = "commanded"
    JOINT_SCALE = 0.1
    MAX_STEP_RAD = 0.1


class ActualTargetConfig(SetJointResetConfig):
    ACTION_TARGET_REFERENCE = "actual"
    JOINT_SCALE = 0.1
    MAX_STEP_RAD = 0.1


class AbsoluteTargetConfig(SetJointResetConfig):
    ACTION_MODE = "absolute"
    HOME_JOINTS_DEG = [0.0, 0.0, 10.0, 0.0, 20.0, 0.0, 30.0]
    JOINT_RANGE_RAD = [1.0, 0.5, 1.5, 0.25, 2.0, 0.75, 1.25]


class DeltaQuantileTargetConfig(SetJointResetConfig):
    ACTION_MODE = "delta_quantile"
    ACTION_TARGET_REFERENCE = "actual"
    DELTA_SCALE_RAD = [0.10, 0.20, 0.05, 0.15, 0.25, 0.30, 0.12]
    MAX_STEP_RAD = 0.50


class CartesianDeltaTargetConfig(SetJointResetConfig):
    ACTION_MODE = "cartesian_delta"
    CARTESIAN_ACTION_NORMALIZATION = LINEAR_SCALE_CLIP_V1
    EE_DELTA_SCALE_M = [0.02, 0.02, 0.02]
    EE_MAX_STEP_M = None
    EE_ROT_DELTA_SCALE_RAD = np.deg2rad(25.0 / 30.0)
    EE_MAX_ROT_STEP_RAD = EE_ROT_DELTA_SCALE_RAD


class PolicyLimitedCartesianConfig(CartesianDeltaTargetConfig):
    HZ = 30
    POLICY_MAX_LINEAR_SPEED_M_S = None
    POLICY_MAX_COMMAND_FEEDBACK_TRANSLATION_GAP_M = 0.04
    POLICY_ACTION_LOG_PERIOD = 0


class EefPolicyLimitedCartesianConfig(PolicyLimitedCartesianConfig):
    ACTION_CONTRACT_VERSION = 6
    CARTESIAN_ACTION_FRAME = "eef_body"
    CARTESIAN_ACTION_NORMALIZATION = SIGNED_RATIONAL_V1
    EE_ROT_DELTA_SCALE_RAD = np.deg2rad(3.0)
    EE_MAX_ROT_STEP_RAD = np.deg2rad(20.0 / 30.0)
    POLICY_MAX_LINEAR_SPEED_M_S = 0.06


class BottleV8CartesianConfig(EefPolicyLimitedCartesianConfig):
    ACTION_CONTRACT_VERSION = 8
    CARTESIAN_ACTION_NORMALIZATION = CUBE_TO_BALL_V1
    EE_TRANSLATION_MAX_NORM_M = 0.03
    EE_ROTATION_MAX_NORM_RAD = np.deg2rad(2.0)
    EE_MAX_ROT_STEP_RAD = EE_ROTATION_MAX_NORM_RAD
    HZ = 10
    POLICY_MAX_LINEAR_SPEED_M_S = 0.30


class FakeResetEnv(RokaeEnv):
    def __init__(self):
        self.config = SetJointResetConfig()
        self.home_rad = np.radians(np.asarray(self.config.HOME_JOINTS_DEG, dtype=np.float64))
        self.curr_path_length = -1
        self._home_z_mm = None
        self.events = []
        self.node = self

    def _write_gripper(self, value):
        self.events.append(("gripper", value))

    def _cur_joints(self):
        return self.home_rad.copy()

    def _home_with_set_joint(self):
        self.events.append(("set_joint_home", None))
        return True

    def _ramp_to(self, goal):
        self.events.append(("ramp_home", tuple(goal)))
        return True

    def _wait_images(self, timeout=10.0):
        self.events.append(("wait_images", timeout))
        return True

    def _get_obs(self):
        self.events.append(("get_obs", None))
        return {"state": {}, "images": {}}

    def get_ee_z_mm(self):
        self.events.append(("get_ee_z_mm", None))
        return 123.0


class SequencedSetJointResetEnv(RokaeEnv):
    def __init__(self):
        self.config = SetJointResetConfig()
        self.config.SERVO_ENGAGE_SEC = 0.0
        self.home_rad = np.radians(np.asarray(self.config.HOME_JOINTS_DEG, dtype=np.float64))
        self.events = []
        self._actual = np.full(7, 0.25, dtype=np.float64)
        self._published = np.full(7, -0.5, dtype=np.float64)
        self.node = type("Node", (), {"set_joint_cli": object()})()

    def _cur_joints(self):
        self.events.append(("read_actual", tuple(np.round(self._actual, 6))))
        return self._actual.copy()

    def _write_joint_target(self, target):
        target = np.asarray(target, dtype=np.float64).copy()
        self.events.append(("write_target", tuple(np.round(target, 6))))
        self._published = target

    def _read_joint_target(self):
        self.events.append(("read_published_target", tuple(np.round(self._published, 6))))
        return self._published.copy()

    def _switch_servo(self, on):
        self.events.append(("switch_servo", bool(on)))
        return True

    def _call_service(self, cli, req, name: str, *, wait_timeout=10.0, timeout=10.0):
        self.events.append(("set_joint_call", tuple(np.round(req.joints_left, 6))))
        self._actual = self.home_rad.copy()
        return type("Response", (), {"success": True, "message": ""})()


class FailingSetJointResetEnv(FakeResetEnv):
    def _home_with_set_joint(self):
        self.events.append(("set_joint_home", None))
        return False


class FirstSetJointThenRampResetEnv(FakeResetEnv):
    def __init__(self):
        super().__init__()
        self.config = FirstSetJointThenRampResetConfig()


class FakeStepEnv(RokaeEnv):
    def __init__(self):
        self.config = SetJointResetConfig()
        self.action_space = gym.spaces.Box(-1.0, 1.0, shape=(8,), dtype=np.float32)
        self.hz = 1000
        self.curr_path_length = 0
        self.max_episode_length = 10
        self.home_rad = np.zeros(7)
        self.joint_low = -np.ones(7)
        self.joint_high = np.ones(7)
        self.gripper_writes = []
        self.joint_writes = []
        self.cart_writes = []
        self.grip_out = FakeGripperChannel(GRIPPER_CLOSE)
        self._grip_cmd = GRIPPER_OPEN
        self.gripper_sleep = 0.6
        self.last_gripper_act = 0.0
        self._last_joint_target = None
        self._actual = np.zeros(7, dtype=np.float64)
        self._actual_cart = np.array([380.0, 0.0, 630.0, 10.0, -20.0, 30.0], dtype=np.float64)
        self._command_cart = self._actual_cart.copy()

    def _cur_joints(self):
        return self._actual.copy()

    def _write_joint_target(self, target):
        self.joint_writes.append(np.asarray(target, dtype=np.float64).copy())

    def _cur_cart_pose_mm_deg(self):
        return self._actual_cart.copy()

    def _read_cart_feedback(self):
        return self._actual_cart.copy()

    def _read_cart_target(self):
        return self._command_cart.copy()

    def _write_cart_target(self, target):
        self._command_cart = np.asarray(target, dtype=np.float64).copy()
        self.cart_writes.append(self._command_cart.copy())

    def _write_gripper(self, value):
        self.gripper_writes.append(value)
        self.grip_out.data.gripper[0] = float(value)

    def _get_obs(self):
        return {"state": {}, "images": {}}

    def compute_reward(self, obs):
        return 0.0


class FakeCommandedTargetStepEnv(FakeStepEnv):
    def __init__(self):
        super().__init__()
        self.config = CommandedTargetConfig()


class FakeActualTargetStepEnv(FakeStepEnv):
    def __init__(self):
        super().__init__()
        self.config = ActualTargetConfig()


class FakeAbsoluteTargetStepEnv(FakeStepEnv):
    def __init__(self):
        super().__init__()
        self.config = AbsoluteTargetConfig()
        self.home_rad = np.radians(np.asarray(self.config.HOME_JOINTS_DEG, dtype=np.float64))
        self.joint_range_rad = np.asarray(self.config.JOINT_RANGE_RAD, dtype=np.float64)
        self.joint_low = self.home_rad - self.joint_range_rad
        self.joint_high = self.home_rad + self.joint_range_rad


class FakeDeltaQuantileTargetStepEnv(FakeStepEnv):
    def __init__(self):
        super().__init__()
        self.config = DeltaQuantileTargetConfig()
        self.delta_scale_rad = np.asarray(self.config.DELTA_SCALE_RAD, dtype=np.float64)


class FakeCartesianDeltaTargetStepEnv(FakeStepEnv):
    def __init__(self):
        super().__init__()
        self.config = CartesianDeltaTargetConfig()
        self.cartesian_action_frame = "spatial_base"
        self.action_contract_version = 4
        self.cartesian_action_normalization = (
            self.config.CARTESIAN_ACTION_NORMALIZATION
        )
        self.ee_delta_scale_m = np.asarray(self.config.EE_DELTA_SCALE_M, dtype=np.float64)
        self.ee_rot_delta_scale_rad = float(self.config.EE_ROT_DELTA_SCALE_RAD)
        self.ee_max_rot_step_rad = float(self.config.EE_MAX_ROT_STEP_RAD)
        self.action_space = gym.spaces.Box(-1.0, 1.0, shape=(7,), dtype=np.float32)
        self.joint_low = np.full(7, -3.0, dtype=np.float64)
        self.joint_high = np.full(7, 3.0, dtype=np.float64)
        self._actual = np.radians(np.array([0.0, 11.729, 0.0, 47.249, 0.0, 31.022, 0.0]))
        self._actual_cart = np.array([412.0, -18.0, 544.0, 5.0, -3.0, 90.0], dtype=np.float64)
        self._command_cart = self._actual_cart.copy()


class FakePolicyLimitedCartesianStepEnv(FakeCartesianDeltaTargetStepEnv):
    def __init__(self):
        super().__init__()
        self.config = PolicyLimitedCartesianConfig()
        self.hz = self.config.HZ
        self.policy_max_command_feedback_translation_gap_m = (
            self.config.POLICY_MAX_COMMAND_FEEDBACK_TRANSLATION_GAP_M
        )
        self.policy_max_linear_speed_m_s = getattr(
            self.config, "POLICY_MAX_LINEAR_SPEED_M_S", None
        )


class FakeEefPolicyLimitedCartesianStepEnv(
    FakePolicyLimitedCartesianStepEnv
):
    def __init__(self):
        super().__init__()
        self.config = EefPolicyLimitedCartesianConfig()
        self.cartesian_action_frame = self.config.CARTESIAN_ACTION_FRAME
        self.action_contract_version = self.config.ACTION_CONTRACT_VERSION
        self.cartesian_action_normalization = (
            self.config.CARTESIAN_ACTION_NORMALIZATION
        )
        self.ee_delta_scale_m = np.asarray(
            self.config.EE_DELTA_SCALE_M, dtype=np.float64
        )
        self.ee_rot_delta_scale_rad = float(
            self.config.EE_ROT_DELTA_SCALE_RAD
        )
        self.ee_max_rot_step_rad = float(
            self.config.EE_MAX_ROT_STEP_RAD
        )
        self.hz = self.config.HZ
        self.policy_max_command_feedback_translation_gap_m = (
            self.config.POLICY_MAX_COMMAND_FEEDBACK_TRANSLATION_GAP_M
        )
        self.policy_max_linear_speed_m_s = getattr(
            self.config, "POLICY_MAX_LINEAR_SPEED_M_S", None
        )


class FakeBottleV8CartesianStepEnv(FakeEefPolicyLimitedCartesianStepEnv):
    def __init__(self):
        super().__init__()
        self.config = BottleV8CartesianConfig()
        self.action_contract_version = self.config.ACTION_CONTRACT_VERSION
        self.cartesian_action_normalization = (
            self.config.CARTESIAN_ACTION_NORMALIZATION
        )
        self.ee_translation_max_norm_m = float(
            self.config.EE_TRANSLATION_MAX_NORM_M
        )
        self.ee_rotation_max_norm_rad = float(
            self.config.EE_ROTATION_MAX_NORM_RAD
        )
        self.ee_max_rot_step_rad = float(self.config.EE_MAX_ROT_STEP_RAD)
        self.hz = self.config.HZ
        self.policy_max_linear_speed_m_s = (
            self.config.POLICY_MAX_LINEAR_SPEED_M_S
        )


class FakeArmChannel:
    def __init__(self):
        self.data = ArmStruct()

    def read(self):
        snapshot = ArmStruct()
        for i in range(7):
            snapshot.left_arm_joints[i] = self.data.left_arm_joints[i]
            snapshot.right_arm_joints[i] = self.data.right_arm_joints[i]
        for i in range(6):
            snapshot.left_arm_cart[i] = self.data.left_arm_cart[i]
            snapshot.right_arm_cart[i] = self.data.right_arm_cart[i]
        return snapshot

    def set(self, data):
        self.data = data


class FakeGripperChannel:
    def __init__(self, value=0.0):
        self.data = GripperStruct()
        self.data.gripper[0] = float(value)

    def read(self):
        snapshot = GripperStruct()
        snapshot.gripper[0] = self.data.gripper[0]
        snapshot.gripper[1] = self.data.gripper[1]
        return snapshot


class FakeImageNode:
    def __init__(self, cameras):
        self.cameras = tuple(cameras)

    def get_images_resized(self, size):
        width, height = size
        return {
            name: np.zeros((height, width, 3), dtype=np.uint8)
            for name in self.cameras
        }


class StaleCameraNode:
    def __init__(self, cameras):
        self.cameras = tuple(cameras)
        self.counter = 7

    def get_camera_counter(self, camera):
        if camera not in self.cameras:
            raise KeyError(camera)
        return self.counter

    def get_image_snapshot(self, size, **kwargs):
        now_ns = time.monotonic_ns()
        return None, {
            "anchor": kwargs.get("anchor"),
            "anchor_after_counter": kwargs.get("after_counter"),
            "anchor_frame_counter": self.counter,
            "anchor_advanced": False,
            "snapshot_monotonic_ns": now_ns,
            "wait_started_monotonic_ns": now_ns,
            "wait_duration_s": 0.1,
            "receive_skew_s": None,
            "ros_stamp_skew_s": None,
            "max_age_s": 0.1,
            "missing_cameras": [],
            "stale_cameras": [],
            "timed_out": True,
            "fresh": False,
            "cameras": {},
        }


class FakeCameraStaleCartesianStepEnv(FakeCartesianDeltaTargetStepEnv):
    def __init__(self):
        super().__init__()
        self.camera_anchor = "left"
        self.camera_new_frame_timeout_sec = 0.1
        self.camera_max_age_sec = 0.1
        self.node = StaleCameraNode(("head", "left", "right"))
        self._last_camera_timing = None
        self._last_observation = {"state": {}, "images": {}}


class FakePassiveCartesianEnv(FakeCartesianDeltaTargetStepEnv):
    def __init__(self):
        super().__init__()
        self.arm_in = FakeArmChannel()
        self.grip_in = FakeGripperChannel(GRIPPER_CLOSE)
        self.external_rotation_delta = np.array(
            [0.002, -0.004, 0.006], dtype=np.float64
        )
        self._command_cart = self._actual_cart + np.array(
            [30.0, -10.0, 15.0, 2.0, -1.0, 4.0], dtype=np.float64
        )
        command = self._command_cart.copy()
        command[:3] += np.array([10.0, -20.0, 5.0], dtype=np.float64)
        command[3:] = compose_spatial_rotation_delta_rpy_deg(
            self._command_cart[3:], self.external_rotation_delta
        )
        for index, value in enumerate(command):
            self.arm_in.data.left_arm_cart[index] = value


class FakeEefPassiveCartesianEnv(
    FakeEefPolicyLimitedCartesianStepEnv
):
    def __init__(
        self,
        *,
        translation_delta_eef_m=(0.01, 0.0, 0.0),
        rotation_delta_eef_rad=(0.002, -0.004, 0.006),
    ):
        super().__init__()
        self.arm_in = FakeArmChannel()
        self.grip_in = FakeGripperChannel(GRIPPER_CLOSE)
        self.external_translation_delta_eef_m = np.asarray(
            translation_delta_eef_m, dtype=np.float64
        )
        self.external_rotation_delta = np.asarray(
            rotation_delta_eef_rad, dtype=np.float64
        )
        self._command_cart = np.array(
            [412.0, -18.0, 544.0, 5.0, -3.0, 90.0],
            dtype=np.float64,
        )
        command = self._command_cart.copy()
        command[:3] += (
            eef_translation_delta_to_base(
                self._command_cart[3:],
                self.external_translation_delta_eef_m,
            )
            * 1000.0
        )
        command[3:] = compose_eef_rotation_delta_rpy_deg(
            self._command_cart[3:], self.external_rotation_delta
        )
        for index, value in enumerate(command):
            self.arm_in.data.left_arm_cart[index] = value


class PassiveStepEnv(gym.Env):
    def __init__(self):
        self.action_space = gym.spaces.Box(low=-1.0, high=1.0, shape=(8,), dtype=np.float32)
        self.observation_space = gym.spaces.Dict({})
        self.step_calls = []
        self.passive_calls = 0
        self.hold_calls = 0
        self.boundary_observe_calls = 0
        self.writer_release_waiter = None

    def step(self, action):
        self.step_calls.append(np.asarray(action).copy())
        return {}, 0.0, False, False, {}

    def step_passive(self):
        self.passive_calls += 1
        return {}, 0.0, False, False, {
            "recovered_action": np.linspace(-1.0, 1.0, 8, dtype=np.float32)
        }

    def step_hold_current(self):
        self.hold_calls += 1
        return {}, 0.0, False, True, {"hold_command_space": "cartesian"}

    def observe_episode_boundary(self):
        self.boundary_observe_calls += 1
        return {}, {"episode_boundary_read_only": True}

    def set_episode_stop_writer_release_waiter(self, waiter):
        self.writer_release_waiter = waiter

    def reset(self, **kwargs):
        return {}, {}


class ResetCountingEnv(PassiveStepEnv):
    def __init__(self):
        super().__init__()
        self.reset_calls = 0

    def reset(self, **kwargs):
        self.reset_calls += 1
        return {"from": "reset"}, {}


class ServoStartupEnv(ResetCountingEnv):
    def __init__(self):
        super().__init__()
        self.servo_events = []

    def _sync_joint_target_to_actual(self, reason, *, samples=1, sample_dt=0.0):
        self.servo_events.append(("sync", reason, samples, sample_dt))
        return np.zeros(7)

    def _switch_servo(self, on):
        self.servo_events.append(("switch_servo", bool(on)))
        return True


class PassiveInterventionSource:
    always_passive = True
    env_is_writer = False

    def __init__(self, active=False):
        self.active = active

    def get_action(self, env):
        return None, self.active


class ConditionalExternalInterventionSource:
    env_is_writer = False

    def __init__(self, active=False):
        self.active = active
        self.wait_calls = 0

    def get_action(self, env):
        return None, self.active

    def wait_until_released(self):
        self.wait_calls += 1


class BootstrapGatedExternalInterventionSource(ConditionalExternalInterventionSource):
    requires_policy_ready_gate = True


class ManualResetExternalInterventionSource(ConditionalExternalInterventionSource):
    def __init__(self, active=False):
        super().__init__(active=active)
        self.reset_requested = False
        self.wait_reset_calls = 0
        self.clear_reset_calls = 0

    def consume_reset_request(self):
        requested = self.reset_requested
        self.reset_requested = False
        return requested

    def wait_for_reset_request(self):
        self.wait_reset_calls += 1

    def clear_reset_request(self):
        self.clear_reset_calls += 1
        self.reset_requested = False


class EpisodeDecisionExternalInterventionSource(ConditionalExternalInterventionSource):
    def __init__(self, *, success=False, cancel=False, active=False):
        super().__init__(active=active)
        self.success_requested = success
        self.cancel_requested = cancel

    def consume_manual_success_request(self):
        requested = self.success_requested
        self.success_requested = False
        return requested

    def consume_episode_cancel_request(self):
        requested = self.cancel_requested
        self.cancel_requested = False
        return requested


class ResetHookExternalInterventionSource(ConditionalExternalInterventionSource):
    def __init__(self):
        super().__init__(active=False)
        self.events = []

    def begin_reset(self):
        self.events.append("begin_reset")

    def end_reset(self):
        self.events.append("end_reset")


class RawImageWrapper:
    def __init__(self, env):
        self.env = env


class FakePoller:
    def __init__(self):
        self.enable_calls = 0
        self.disable_calls = 0

    def enable(self):
        self.enable_calls += 1

    def disable(self):
        self.disable_calls += 1


class ResetOptionsEnv:
    def __init__(self):
        self.config = type("Config", (), {
            "HUMAN_RESET_PROMPT": True,
            "RESET_SETTLE_SEC": 0.0,
        })()


class RawImageEnv:
    def __init__(self):
        self.raw = {
            "head": np.zeros((480, 640, 3), dtype=np.uint8),
            "left": np.ones((720, 1280, 3), dtype=np.uint8),
        }

    def get_raw_images(self):
        return self.raw


class FakeVpControl:
    def __init__(
        self, *, online=True, button_a=False, button_b=False, button_x=False
    ):
        self.online = online
        self.button_a = button_a
        self.button_b = button_b
        self.button_x = button_x


class RokaeEnvResetTest(unittest.TestCase):
    def test_signed_rational_action_round_trip_preserves_large_finite_deltas(self):
        delta = np.array(
            [0.1339, -0.031, np.deg2rad(55.8)],
            dtype=np.float64,
        )
        scale = np.array(
            [0.02, 0.02, np.deg2rad(3.0)],
            dtype=np.float64,
        )

        action = encode_cartesian_delta(
            delta, scale, SIGNED_RATIONAL_V1
        )
        reconstructed = decode_cartesian_action(
            action.astype(np.float32),
            scale,
            SIGNED_RATIONAL_V1,
        )

        self.assertTrue(np.all(np.abs(action) < 1.0))
        np.testing.assert_allclose(
            reconstructed,
            delta,
            rtol=2e-6,
            atol=2e-7,
        )

    def test_operator_log_has_clear_role_and_event_labels(self):
        self.assertEqual(
            format_operator_log("actor", "reward", "success=True"),
            "[ACTOR][REWARD]\n  success=True",
        )

    def test_rokae_grasp_uses_official_30hz_control_budget(self):
        cfg = RokaeGraspEnvConfig()

        self.assertEqual(cfg.HZ, 30)
        self.assertEqual(cfg.MAX_EPISODE_LENGTH, 300)
        self.assertTrue(cfg.RESET_WITH_SET_JOINT)
        self.assertFalse(cfg.RESET_WITH_SET_JOINT_FIRST_RESET_ONLY)

    def test_rokae_grasp_uses_absolute_joint_target_action_mode(self):
        cfg = RokaeGraspEnvConfig()

        self.assertEqual(cfg.ACTION_MODE, "cartesian_delta")
        self.assertEqual(
            cfg.HOME_JOINTS_DEG,
            [0.0, 22.0, 0.0, 97.0, 0.0, 0.0, 0.0],
        )
        np.testing.assert_allclose(cfg.EE_DELTA_SCALE_M, [0.02, 0.02, 0.02])
        self.assertIsNone(cfg.EE_MAX_STEP_M)
        self.assertAlmostEqual(cfg.EE_ROT_DELTA_SCALE_RAD, np.deg2rad(25.0 / 30.0))
        self.assertEqual(cfg.EE_MAX_ROT_STEP_RAD, cfg.EE_ROT_DELTA_SCALE_RAD)

    def test_rokae_grasp_action_space_is_cartesian_pose_delta_plus_gripper(self):
        cfg = RokaeGraspEnvConfig()
        env = RokaeEnv(config=cfg, fake_env=True)

        self.assertEqual(env.action_space.shape, (7,))
        self.assertEqual(env.observation_space["state"]["tcp_pose"].shape, (6,))
        self.assertNotIn("joint_pos", env.observation_space["state"])

    def test_cartesian_observation_reads_direct_armout_pose_not_joints(self):
        env = object.__new__(RokaeEnv)
        env.config = RokaeGraspEnvConfig()
        env.arm_out = FakeArmChannel()
        env.grip_out = FakeGripperChannel(0.25)
        env.node = FakeImageNode(env.config.CAMERAS)
        cart_mm_deg = np.array(
            [412.0, -18.0, 544.0, 10.0, -20.0, 170.0], dtype=np.float64
        )
        for index, value in enumerate(cart_mm_deg):
            env.arm_out.data.left_arm_cart[index] = value
        for index in range(7):
            env.arm_out.data.left_arm_joints[index] = 99.0 + index

        obs = env._get_obs()

        np.testing.assert_allclose(obs["state"]["gripper_pose"], [0.25])
        np.testing.assert_allclose(
            obs["state"]["tcp_pose"],
            np.concatenate((cart_mm_deg[:3] / 1000.0, np.radians(cart_mm_deg[3:]))),
            atol=1e-7,
        )
        self.assertNotIn("joint_pos", obs["state"])

    def test_bottle_v8_uses_10_hz_scalar_ball_contract(self):
        cfg = BottleEnvConfig()
        train_cfg = BottleTrainConfig()

        self.assertEqual(cfg.HZ, 10)
        self.assertEqual(cfg.MAX_EPISODE_LENGTH, 100)
        self.assertEqual(cfg.ACTION_CONTRACT_VERSION, 8)
        self.assertEqual(cfg.CARTESIAN_ACTION_FRAME, "eef_body")
        self.assertEqual(
            cfg.CARTESIAN_ACTION_NORMALIZATION,
            CUBE_TO_BALL_V1,
        )
        self.assertAlmostEqual(cfg.POLICY_MAX_LINEAR_SPEED_M_S, 0.30)
        self.assertAlmostEqual(
            cfg.POLICY_MAX_LINEAR_SPEED_M_S / cfg.HZ,
            0.03,
        )
        self.assertAlmostEqual(
            cfg.EE_TRANSLATION_MAX_NORM_M,
            0.03,
        )
        self.assertAlmostEqual(
            np.degrees(cfg.EE_ROTATION_MAX_NORM_RAD),
            2.0,
        )
        self.assertAlmostEqual(
            np.degrees(cfg.EE_MAX_ROT_STEP_RAD) * cfg.HZ,
            20.0,
        )
        self.assertEqual(cfg.POLICY_ACTION_LOG_PERIOD, 10)
        self.assertEqual(cfg.POLICY_ACTION_LOG_FIRST_STEPS_AFTER_RESET, 5)
        self.assertEqual(
            cfg.POLICY_MAX_COMMAND_FEEDBACK_TRANSLATION_GAP_M,
            0.04,
        )
        self.assertEqual(cfg.CAMERA_ANCHOR, "left")
        self.assertEqual(cfg.CAMERA_NEW_FRAME_TIMEOUT_SEC, 0.15)
        self.assertEqual(cfg.CAMERA_MAX_AGE_SEC, 0.10)
        self.assertFalse(train_cfg.reward_requires_gripper_open)
        self.assertTrue(train_cfg.reward_requires_gripper_closed)
        self.assertAlmostEqual(train_cfg.discount, 0.97)

    def test_bottle_v8_cube_ball_corner_round_trips_with_scalar_norms(self):
        env = FakeBottleV8CartesianStepEnv()
        translation = np.array(
            [env.ee_translation_max_norm_m, 0.0, 0.0]
        )
        rotation = np.array(
            [0.0, 0.0, env.ee_rotation_max_norm_rad]
        )

        action = env.ee_delta_to_action(
            translation,
            rotation_delta_rad=rotation,
            gripper_action=1.0,
        )

        self.assertEqual(
            np.asarray(env._translation_action_parameter()).shape, ()
        )
        self.assertEqual(
            np.asarray(env._rotation_action_parameter()).shape, ()
        )
        self.assertAlmostEqual(
            env._translation_action_parameter(), 0.03
        )
        self.assertAlmostEqual(
            env._rotation_action_parameter(), np.deg2rad(2.0)
        )
        decoded_translation_corner = decode_cartesian_action(
            np.ones(3, dtype=np.float32),
            env._translation_action_parameter(),
            env.cartesian_action_normalization,
        )
        decoded_rotation_corner = decode_cartesian_action(
            np.ones(3, dtype=np.float32),
            env._rotation_action_parameter(),
            env.cartesian_action_normalization,
        )
        np.testing.assert_allclose(
            decoded_translation_corner,
            np.full(3, 0.03 / np.sqrt(3.0)),
            atol=1e-12,
        )
        np.testing.assert_allclose(
            decoded_rotation_corner,
            np.full(3, np.deg2rad(2.0) / np.sqrt(3.0)),
            atol=1e-12,
        )
        self.assertAlmostEqual(
            float(np.linalg.norm(decoded_translation_corner)), 0.03
        )
        self.assertAlmostEqual(
            float(np.linalg.norm(decoded_rotation_corner)), np.deg2rad(2.0)
        )
        np.testing.assert_allclose(
            decode_cartesian_action(
                action[:3],
                env._translation_action_parameter(),
                env.cartesian_action_normalization,
            ),
            translation,
            atol=1e-9,
        )
        np.testing.assert_allclose(
            decode_cartesian_action(
                action[3:6],
                env._rotation_action_parameter(),
                env.cartesian_action_normalization,
            ),
            rotation,
            atol=1e-9,
        )

    def test_bottle_policy_uses_only_configured_camera_subset(self):
        train_cfg = BottleTrainConfig()
        env = train_cfg.get_environment(
            fake_env=True,
            save_video=False,
            classifier=False,
        )

        self.assertEqual(
            tuple(train_cfg.image_keys),
            BOTTLE_POLICY_CAMERA_KEYS,
        )
        self.assertEqual(
            set(env.observation_space.spaces),
            {"state", *BOTTLE_POLICY_CAMERA_KEYS},
        )
        self.assertEqual(
            tuple(env.unwrapped.config.CAMERAS),
            ("head", "left", "right"),
        )
        for camera in env.unwrapped.config.CAMERAS:
            self.assertEqual(
                camera in env.observation_space.spaces,
                camera in BOTTLE_POLICY_CAMERA_KEYS,
            )
        self.assertTrue(
            set(train_cfg.classifier_keys).issubset(
                env.unwrapped.config.CAMERAS
            )
        )
        env.close()

    def test_bottle_policy_camera_selection_is_validated(self):
        self.assertEqual(
            validate_policy_camera_keys(("left", "head")),
            ("left", "head"),
        )
        with self.assertRaisesRegex(ValueError, "at least one"):
            validate_policy_camera_keys(())
        with self.assertRaisesRegex(ValueError, "duplicates"):
            validate_policy_camera_keys(("left", "left"))
        with self.assertRaisesRegex(ValueError, "unknown"):
            validate_policy_camera_keys(("left", "wrist"))

    def test_bottle_policy_can_use_all_three_acquired_cameras(self):
        train_cfg = BottleTrainConfig()
        train_cfg.image_keys = list(
            validate_policy_camera_keys(("head", "left", "right"))
        )
        env = train_cfg.get_environment(
            fake_env=True,
            save_video=False,
            classifier=False,
        )

        self.assertEqual(
            set(env.observation_space.spaces),
            {"state", "head", "left", "right"},
        )
        env.close()

    def test_camera_snapshot_waits_for_strictly_new_left_frame(self):
        node = object.__new__(_RokaeRosNode)
        node.cfg = type("Config", (), {"IMAGE_CROP": {}})()
        node._lock = threading.Lock()
        node._camera_condition = threading.Condition(node._lock)
        now_ns = time.monotonic_ns()
        node._imgs = {
            name: np.full((2, 2, 3), index, dtype=np.uint8)
            for index, name in enumerate(("head", "left", "right"))
        }
        node._camera_timing = {
            name: {
                "frame_counter": 1,
                "ros_stamp_ns": 100 + index,
                "receive_monotonic_ns": now_ns,
            }
            for index, name in enumerate(("head", "left", "right"))
        }

        def publish_new_left():
            time.sleep(0.01)
            with node._camera_condition:
                node._imgs["left"] = np.full(
                    (2, 2, 3), 9, dtype=np.uint8
                )
                node._camera_timing["left"].update(
                    {
                        "frame_counter": 2,
                        "ros_stamp_ns": 200,
                        "receive_monotonic_ns": time.monotonic_ns(),
                    }
                )
                node._camera_condition.notify_all()

        producer = threading.Thread(target=publish_new_left)
        producer.start()
        images, timing = node.get_image_snapshot(
            (2, 2),
            anchor="left",
            after_counter=1,
            timeout_sec=0.1,
            max_age_sec=0.1,
        )
        producer.join()

        self.assertIsNotNone(images)
        self.assertTrue(timing["fresh"])
        self.assertTrue(timing["anchor_advanced"])
        self.assertEqual(timing["anchor_after_counter"], 1)
        self.assertEqual(timing["anchor_frame_counter"], 2)
        self.assertEqual(timing["cameras"]["left"]["frame_counter"], 2)
        np.testing.assert_array_equal(
            images["left"], np.full((2, 2, 3), 9, dtype=np.uint8)
        )

    def test_camera_snapshot_uses_latest_frame_at_absolute_deadline(self):
        node = object.__new__(_RokaeRosNode)
        node.cfg = type("Config", (), {"IMAGE_CROP": {}})()
        node._lock = threading.Lock()
        node._camera_condition = threading.Condition(node._lock)
        started_ns = time.monotonic_ns()
        node._imgs = {
            name: np.full((2, 2, 3), 1, dtype=np.uint8)
            for name in ("head", "left", "right")
        }
        node._camera_timing = {
            name: {
                "frame_counter": 1,
                "ros_stamp_ns": 100,
                "receive_monotonic_ns": started_ns,
            }
            for name in ("head", "left", "right")
        }
        not_before_ns = started_ns + 50_000_000

        def publish_two_left_frames():
            for delay_s, counter, value in (
                (0.01, 2, 7),
                (0.02, 3, 8),
            ):
                time.sleep(delay_s)
                with node._camera_condition:
                    node._imgs["left"] = np.full(
                        (2, 2, 3), value, dtype=np.uint8
                    )
                    node._camera_timing["left"].update(
                        {
                            "frame_counter": counter,
                            "ros_stamp_ns": 100 + counter,
                            "receive_monotonic_ns": time.monotonic_ns(),
                        }
                    )
                    node._camera_condition.notify_all()

        producer = threading.Thread(target=publish_two_left_frames)
        producer.start()
        images, timing = node.get_image_snapshot(
            (2, 2),
            anchor="left",
            after_counter=1,
            not_before_monotonic_ns=not_before_ns,
            timeout_sec=0.2,
            max_age_sec=1.0,
        )
        producer.join()

        self.assertIsNotNone(images)
        self.assertGreaterEqual(
            timing["snapshot_monotonic_ns"], not_before_ns
        )
        self.assertTrue(timing["deadline_reached"])
        self.assertEqual(timing["anchor_frame_counter"], 3)
        np.testing.assert_array_equal(
            images["left"], np.full((2, 2, 3), 8, dtype=np.uint8)
        )

    def test_camera_snapshot_timeout_reports_stale_anchor(self):
        node = object.__new__(_RokaeRosNode)
        node.cfg = type("Config", (), {"IMAGE_CROP": {}})()
        node._lock = threading.Lock()
        node._camera_condition = threading.Condition(node._lock)
        now_ns = time.monotonic_ns()
        node._imgs = {
            name: np.zeros((2, 2, 3), dtype=np.uint8)
            for name in ("head", "left", "right")
        }
        node._camera_timing = {
            name: {
                "frame_counter": 3,
                "ros_stamp_ns": 100,
                "receive_monotonic_ns": now_ns,
            }
            for name in ("head", "left", "right")
        }

        images, timing = node.get_image_snapshot(
            (2, 2),
            anchor="left",
            after_counter=3,
            timeout_sec=0.005,
            max_age_sec=1.0,
        )

        self.assertIsNone(images)
        self.assertTrue(timing["timed_out"])
        self.assertFalse(timing["fresh"])
        self.assertFalse(timing["anchor_advanced"])

    def test_stale_camera_step_is_terminal_and_discarded_from_replay(self):
        env = FakeCameraStaleCartesianStepEnv()

        _, reward, done, truncated, info = env.step(
            np.zeros(7, dtype=np.float32)
        )

        self.assertEqual(reward, 0.0)
        self.assertFalse(done)
        self.assertTrue(truncated)
        self.assertTrue(info["camera_stale"])
        self.assertTrue(info["skip_replay_transition"])
        self.assertTrue(info["discard_episode"])
        self.assertFalse(info["succeed"])
        self.assertTrue(info["camera_timing"]["timed_out"])

    def test_reward_classifier_is_not_called_for_stale_camera_frame(self):
        env = FakeCameraStaleCartesianStepEnv()
        classifier_calls = []
        wrapped = MultiCameraBinaryRewardClassifierWrapper(
            env, lambda obs: classifier_calls.append(obs) or 1
        )

        _, reward, done, truncated, info = wrapped.step(
            np.zeros(7, dtype=np.float32)
        )

        self.assertEqual(classifier_calls, [])
        self.assertEqual(reward, 0.0)
        self.assertFalse(done)
        self.assertTrue(truncated)
        self.assertTrue(info["discard_episode"])

    def test_bottle_reward_requires_visual_success_and_open_gripper(self):
        closed = _evaluate_reward_classifier_success(
            0.99, 0.95, 1.0, 0.5, require_gripper_open=True
        )
        open_success = _evaluate_reward_classifier_success(
            0.99, 0.95, 0.0, 0.5, require_gripper_open=True
        )
        open_visual_failure = _evaluate_reward_classifier_success(
            0.20, 0.95, 0.0, 0.5, require_gripper_open=True
        )

        self.assertEqual(closed, (False, True, False, "open"))
        self.assertEqual(open_success, (True, True, True, "open"))
        self.assertEqual(open_visual_failure, (False, False, True, "open"))

    def test_reward_rejects_conflicting_gripper_requirements(self):
        with self.assertRaisesRegex(ValueError, "both open and closed"):
            _evaluate_reward_classifier_success(
                0.99,
                0.95,
                0.0,
                0.5,
                require_gripper_open=True,
                require_gripper_closed=True,
            )

    def test_rokae_kinematics_solves_small_xyz_delta_from_home(self):
        current_q = np.radians(np.array([0.0, 11.729, 0.0, 47.249, 0.0, 31.022, 0.0]))
        current_pos, current_quat = fk_tool_pose_from_joints(current_q)
        target_pos = current_pos + np.array([0.005, -0.003, 0.004], dtype=np.float64)

        solved_q, success, err = solve_ik_tool_position(target_pos, current_q)
        solved_pos, solved_quat = fk_tool_pose_from_joints(solved_q)

        self.assertTrue(success)
        self.assertLess(err, 5e-4)
        np.testing.assert_allclose(solved_pos, target_pos, atol=5e-4)
        np.testing.assert_allclose(solved_quat, current_quat, atol=5e-2)

    def test_demo_converter_cartesian_action_targets_next_ee_position(self):
        cfg = CartesianDeltaTargetConfig()
        current_pos = np.array([0.38, 0.0, 0.63], dtype=np.float64)
        next_pos = current_pos + np.array([0.01, -0.004, 0.002], dtype=np.float64)

        action = end_effector_delta_to_policy_action(current_pos, next_pos, cfg)

        expected = (next_pos - current_pos) / np.asarray(cfg.EE_DELTA_SCALE_M)
        np.testing.assert_allclose(
            action,
            np.clip(expected, -1.0, 1.0).astype(np.float32),
        )

    def test_demo_converter_cartesian_action_includes_spatial_rotation(self):
        cfg = CartesianDeltaTargetConfig()
        current_pos = np.array([0.38, 0.0, 0.63], dtype=np.float64)
        next_pos = current_pos + np.array([0.01, -0.004, 0.002], dtype=np.float64)
        angle = 0.005
        current_orientation = np.array([1.0, 0.0, 0.0, 0.0])
        next_orientation = np.array(
            [np.cos(angle / 2.0), 0.0, 0.0, np.sin(angle / 2.0)]
        )

        action = end_effector_pose_delta_to_policy_action(
            current_pos,
            current_orientation,
            next_pos,
            next_orientation,
            cfg,
        )

        self.assertEqual(action.shape, (6,))
        np.testing.assert_allclose(
            action[:3],
            (next_pos - current_pos) / np.asarray(cfg.EE_DELTA_SCALE_M),
        )
        np.testing.assert_allclose(
            action[3:],
            [0.0, 0.0, angle / cfg.EE_ROT_DELTA_SCALE_RAD],
            atol=1e-8,
        )

    def test_cartesian_delta_step_writes_cartesian_target_not_joint_target(self):
        env = FakeCartesianDeltaTargetStepEnv()
        env._command_cart = env._actual_cart + np.array(
            [12.0, -7.0, 9.0, 1.0, -2.0, 3.0], dtype=np.float64
        )
        current_cart = env._read_cart_target()
        action = np.array([0.25, -0.1, 0.2, 0.2, -0.1, 0.3, 1.0], dtype=np.float32)

        env.step(action)

        expected_cart = current_cart.copy()
        expected_cart[:3] += action[:3] * env.ee_delta_scale_m * 1000.0
        expected_rotation_delta = action[3:6] * env.ee_rot_delta_scale_rad
        expected_cart[3:] = compose_spatial_rotation_delta_rpy_deg(
            current_cart[3:], expected_rotation_delta
        )
        self.assertEqual(env.joint_writes, [])
        np.testing.assert_allclose(env.cart_writes[0], expected_cart, atol=1e-6)
        self.assertEqual(env._last_step_debug["mode"], "cartesian_delta")
        self.assertEqual(env._last_step_debug["command_space"], "cartesian")
        self.assertEqual(
            env._last_step_debug["cartesian_action_reference"], "armIn_command"
        )
        self.assertIsNone(env._last_step_debug["ik_success"])
        np.testing.assert_allclose(env._last_step_debug["before_cart_pose_mm_deg"], current_cart)
        np.testing.assert_allclose(env._last_step_debug["target_cart_pose_mm_deg"], expected_cart)
        np.testing.assert_allclose(
            env._last_step_debug["rotation_delta_rotvec_rad"],
            expected_rotation_delta,
        )

    def test_policy_eef_translation_follows_current_command_tool_axis(self):
        env = FakeEefPolicyLimitedCartesianStepEnv()
        env._actual_cart = np.array(
            [412.0, -18.0, 544.0, 0.0, 0.0, 90.0],
            dtype=np.float64,
        )
        env._command_cart = env._actual_cart.copy()
        before = env._command_cart.copy()
        desired_eef_delta_m = np.array([0.001, 0.0, 0.0])
        action = np.zeros(7, dtype=np.float32)
        action[:3] = encode_cartesian_delta(
            desired_eef_delta_m,
            env.ee_delta_scale_m,
            env.cartesian_action_normalization,
        )
        action[-1] = 1.0

        _, _, _, _, info = env.step(action)

        np.testing.assert_allclose(
            env.cart_writes[0][:3],
            before[:3] + np.array([0.0, 1.0, 0.0]),
            atol=1e-8,
        )
        np.testing.assert_allclose(
            info["executed_action"][:3], action[:3],
            atol=1e-7,
        )
        np.testing.assert_allclose(
            env._last_cartesian_transition_command_mm_deg,
            env.cart_writes[0],
            atol=1e-8,
        )
        self.assertEqual(
            env._last_step_debug["cartesian_action_frame"], "eef_body"
        )

    def test_policy_eef_rotation_uses_right_multiplication(self):
        env = FakeEefPolicyLimitedCartesianStepEnv()
        env._actual_cart[3:] = np.array([37.0, -24.0, 81.0])
        env._command_cart = env._actual_cart.copy()
        before = env._command_cart.copy()
        expected_delta = np.radians(
            np.array([0.20, -0.10, 0.15], dtype=np.float64)
        )
        action = np.zeros(7, dtype=np.float32)
        action[3:6] = encode_cartesian_delta(
            expected_delta,
            env.ee_rot_delta_scale_rad,
            env.cartesian_action_normalization,
        )
        action[-1] = 1.0

        env.step(action)

        expected_rpy = compose_eef_rotation_delta_rpy_deg(
            before[3:], expected_delta
        )
        np.testing.assert_allclose(
            env.cart_writes[0][3:], expected_rpy, atol=1e-8
        )
        expected_matrix = (
            rpy_xyz_to_matrix(np.radians(before[3:]))
            @ rotation_vector_to_matrix(expected_delta)
        )
        np.testing.assert_allclose(
            rpy_xyz_to_matrix(np.radians(env.cart_writes[0][3:])),
            expected_matrix,
            atol=1e-10,
        )

    def test_policy_base_gap_limit_reencodes_actual_eef_action(self):
        env = FakeEefPolicyLimitedCartesianStepEnv()
        env.policy_max_linear_speed_m_s = None
        env._actual_cart = np.array(
            [412.0, -18.0, 544.0, 0.0, 0.0, 90.0],
            dtype=np.float64,
        )
        env._command_cart = env._actual_cart.copy()
        env._command_cart[1] += 30.0
        before = env._command_cart.copy()
        action = np.zeros(7, dtype=np.float32)
        action[:3] = encode_cartesian_delta(
            np.array([0.02, 0.0, 0.0]),
            env.ee_delta_scale_m,
            env.cartesian_action_normalization,
        )
        action[-1] = 1.0

        _, _, _, _, info = env.step(action)

        np.testing.assert_allclose(
            env.cart_writes[0][:3],
            before[:3] + np.array([0.0, 10.0, 0.0]),
            atol=1e-8,
        )
        np.testing.assert_allclose(
            info["executed_action"][:3],
            encode_cartesian_delta(
                np.array([0.01, 0.0, 0.0]),
                env.ee_delta_scale_m,
                env.cartesian_action_normalization,
            ),
            atol=1e-7,
        )
        self.assertTrue(
            env._last_step_debug[
                "translation_command_feedback_gap_limited"
            ]
        )
        np.testing.assert_allclose(
            env._last_step_debug[
                "applied_translation_action_frame_m"
            ],
            [0.01, 0.0, 0.0],
            atol=1e-10,
        )

    def test_policy_eef_linear_speed_cap_is_independent_of_action_scale(self):
        env = FakeEefPolicyLimitedCartesianStepEnv()
        env._actual_cart = np.array(
            [412.0, -18.0, 544.0, 0.0, 0.0, 90.0],
            dtype=np.float64,
        )
        env._command_cart = env._actual_cart.copy()
        env.policy_max_linear_speed_m_s = 0.30
        before = env._command_cart.copy()
        action = np.zeros(7, dtype=np.float32)
        action[:3] = encode_cartesian_delta(
            np.array([0.02, 0.02, 0.0]),
            env.ee_delta_scale_m,
            env.cartesian_action_normalization,
        )
        action[-1] = 1.0

        _, _, _, _, info = env.step(action)

        applied_base_m = (
            env.cart_writes[0][:3] - before[:3]
        ) / 1000.0
        self.assertAlmostEqual(
            float(np.linalg.norm(applied_base_m)), 0.01, places=9
        )
        expected_component = encode_cartesian_delta(
            np.array([0.01 / np.sqrt(2.0)]),
            np.array([0.02]),
            env.cartesian_action_normalization,
        )[0]
        np.testing.assert_allclose(
            info["executed_action"][:3],
            [expected_component, expected_component, 0.0],
            atol=1e-7,
        )
        self.assertTrue(
            env._last_step_debug["translation_speed_limited"]
        )
        self.assertAlmostEqual(
            env._last_step_debug["translation_speed_step_max_m"],
            0.01,
        )

    def test_policy_speed_rewrite_is_analysis_only(self):
        info = RokaeEnv._runtime_action_rewrite_metadata(
            translation_speed_limited=True,
            rotation_delta_clipped=False,
            translation_command_feedback_gap_limited=False,
        )

        self.assertTrue(info["skip_replay_transition"])
        self.assertTrue(info["record_skipped_transition"])
        self.assertEqual(info["skip_replay_reason"], "runtime_action_rewrite")
        self.assertEqual(
            info["runtime_action_rewrite_reasons"],
            ["translation_speed_limited"],
        )

    def test_policy_rotation_rewrite_is_analysis_only(self):
        info = RokaeEnv._runtime_action_rewrite_metadata(
            translation_speed_limited=False,
            rotation_delta_clipped=True,
            translation_command_feedback_gap_limited=False,
        )

        self.assertTrue(info["skip_replay_transition"])
        self.assertTrue(info["record_skipped_transition"])
        self.assertEqual(info["skip_replay_reason"], "runtime_action_rewrite")
        self.assertEqual(
            info["runtime_action_rewrite_reasons"],
            ["rotation_delta_clipped"],
        )

    def test_policy_command_feedback_gap_rewrite_is_analysis_only(self):
        info = RokaeEnv._runtime_action_rewrite_metadata(
            translation_speed_limited=False,
            rotation_delta_clipped=False,
            translation_command_feedback_gap_limited=True,
        )

        self.assertTrue(info["skip_replay_transition"])
        self.assertTrue(info["record_skipped_transition"])
        self.assertEqual(info["skip_replay_reason"], "runtime_action_rewrite")
        self.assertEqual(
            info["runtime_action_rewrite_reasons"],
            ["translation_command_feedback_gap_limited"],
        )

    def test_policy_without_runtime_rewrite_remains_replay_eligible(self):
        info = RokaeEnv._runtime_action_rewrite_metadata(
            translation_speed_limited=False,
            rotation_delta_clipped=False,
            translation_command_feedback_gap_limited=False,
        )

        self.assertEqual(info, {"runtime_action_rewrite_reasons": []})

    def test_policy_translation_has_no_additional_vector_norm_limit(self):
        env = FakePolicyLimitedCartesianStepEnv()
        current_cart = env._read_cart_target()
        action = np.array([1.0, 1.0, 1.0, 0.2, -0.1, 0.3, 0.2], dtype=np.float32)

        _, _, _, _, info = env.step(action)

        delta_mm = env.cart_writes[0][:3] - current_cart[:3]
        np.testing.assert_allclose(delta_mm, [20.0, 20.0, 20.0], atol=1e-7)
        expected_executed = action.copy()
        expected_executed[:3] = delta_mm / (
            env.ee_delta_scale_m * 1000.0
        )
        # Franka-compatible ternary gripper semantics: 0.2 is hold.
        expected_executed[-1] = 0.0
        np.testing.assert_allclose(info["executed_action"], expected_executed)
        self.assertFalse(env._last_step_debug["translation_delta_clipped"])

    def test_policy_translation_stops_at_command_feedback_gap_boundary(self):
        env = FakePolicyLimitedCartesianStepEnv()
        env._command_cart = env._actual_cart.copy()
        env._command_cart[0] += 30.0
        before_command = env._command_cart.copy()
        action = np.array([1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0], dtype=np.float32)

        _, _, _, _, info = env.step(action)

        np.testing.assert_allclose(
            env.cart_writes[0][:3],
            before_command[:3] + np.array([10.0, 0.0, 0.0]),
            atol=1e-7,
        )
        np.testing.assert_allclose(info["executed_action"][:3], [0.5, 0.0, 0.0])
        self.assertTrue(env._last_step_debug["translation_delta_clipped"])
        self.assertTrue(
            env._last_step_debug["translation_command_feedback_gap_limited"]
        )
        self.assertAlmostEqual(
            env._last_step_debug["translation_command_feedback_gap_applied_m"],
            0.04,
        )

    def test_policy_holds_existing_command_when_gap_is_already_over_limit(self):
        env = FakePolicyLimitedCartesianStepEnv()
        env._command_cart = env._actual_cart.copy()
        env._command_cart[0] += 50.0
        before_command = env._command_cart.copy()
        # Even a policy delta toward feedback must not snap the active command
        # backward. Holding lets live feedback catch up first.
        action = np.array([-1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0], dtype=np.float32)

        _, _, _, _, info = env.step(action)

        np.testing.assert_allclose(env.cart_writes[0][:3], before_command[:3])
        np.testing.assert_allclose(info["executed_action"][:3], [0.0, 0.0, 0.0])
        self.assertTrue(
            env._last_step_debug["translation_command_feedback_gap_limited"]
        )
        self.assertAlmostEqual(
            env._last_step_debug["translation_command_feedback_gap_before_m"],
            0.05,
        )
        self.assertAlmostEqual(
            env._last_step_debug["translation_command_feedback_gap_applied_m"],
            0.05,
        )

    def test_cartesian_debug_reports_requested_rotation_and_joint_feedback_delta(self):
        env = FakePolicyLimitedCartesianStepEnv()
        action = np.array(
            [0.1, -0.2, 0.3, 1.0, 1.0, 1.0, -1.0], dtype=np.float32
        )

        env.step(action)

        debug = env._last_step_debug
        expected_requested = action[3:6] * env.ee_rot_delta_scale_rad
        np.testing.assert_allclose(
            debug["requested_rotation_delta_rad"], expected_requested
        )
        self.assertTrue(debug["rotation_delta_clipped"])
        np.testing.assert_allclose(debug["before_joints"], debug["after_joints"])
        self.assertEqual(debug["before_cart_command_mm_deg"].shape, (6,))
        self.assertEqual(debug["after_cart_command_mm_deg"].shape, (6,))
        self.assertEqual(debug["before_cart_feedback_mm_deg"].shape, (6,))
        self.assertEqual(debug["after_cart_feedback_mm_deg"].shape, (6,))

    def test_cartesian_rotation_unwrap_avoids_equivalent_358_degree_jump(self):
        current = np.array([0.0, 0.0, 179.0])
        delta = np.array([0.0, 0.0, np.deg2rad(2.0)])

        target = compose_spatial_rotation_delta_rpy_deg(current, delta)

        np.testing.assert_allclose(target, [0.0, 0.0, 181.0], atol=1e-8)
        np.testing.assert_allclose(
            spatial_rotation_delta_from_rpy_deg(current, target),
            delta,
            atol=1e-8,
        )

    def test_cartesian_rotation_matches_official_left_multiplication(self):
        current = np.array([90.0, 0.0, 0.0])
        delta = np.array([0.0, 0.0, np.deg2rad(5.0)])

        target = compose_spatial_rotation_delta_rpy_deg(current, delta)
        actual_matrix = rpy_xyz_to_matrix(np.radians(target))
        expected_matrix = (
            rotation_vector_to_matrix(delta)
            @ rpy_xyz_to_matrix(np.radians(current))
        )

        np.testing.assert_allclose(actual_matrix, expected_matrix, atol=1e-10)

    def test_eef_translation_follows_current_tool_axis(self):
        current_rpy_deg = np.array([0.0, 0.0, 90.0])
        delta_eef_m = np.array([0.01, 0.0, 0.0])

        delta_base_m = eef_translation_delta_to_base(
            current_rpy_deg, delta_eef_m
        )

        np.testing.assert_allclose(
            delta_base_m, [0.0, 0.01, 0.0], atol=1e-12
        )
        np.testing.assert_allclose(
            base_translation_delta_to_eef(
                current_rpy_deg, delta_base_m
            ),
            delta_eef_m,
            atol=1e-12,
        )

    def test_eef_rotation_uses_right_multiplication_and_round_trips(self):
        current = np.array([37.0, -24.0, 81.0])
        delta = np.radians(np.array([0.3, -0.5, 0.7]))

        target = compose_eef_rotation_delta_rpy_deg(current, delta)
        actual_matrix = rpy_xyz_to_matrix(np.radians(target))
        expected_matrix = (
            rpy_xyz_to_matrix(np.radians(current))
            @ rotation_vector_to_matrix(delta)
        )

        np.testing.assert_allclose(actual_matrix, expected_matrix, atol=1e-10)
        np.testing.assert_allclose(
            eef_rotation_delta_from_rpy_deg(current, target),
            delta,
            atol=1e-10,
        )

    def test_eef_pose_delta_round_trip_preserves_absolute_command(self):
        current = np.array(
            [455.0, -12.0, 292.0, 179.0, 61.0, -178.0]
        )
        delta_translation = np.array([0.004, -0.003, 0.002])
        delta_rotation = np.radians(np.array([0.4, -0.6, 0.2]))

        target = compose_eef_pose_delta_mm_deg(
            current, delta_translation, delta_rotation
        )
        recovered_translation, recovered_rotation = (
            eef_pose_delta_from_mm_deg(current, target)
        )
        reconstructed = compose_eef_pose_delta_mm_deg(
            current, recovered_translation, recovered_rotation
        )

        np.testing.assert_allclose(
            recovered_translation, delta_translation, atol=1e-12
        )
        np.testing.assert_allclose(
            recovered_rotation, delta_rotation, atol=1e-10
        )
        np.testing.assert_allclose(target, reconstructed, atol=1e-9)

    def test_cartesian_step_rejects_stale_four_dimensional_action(self):
        env = FakeCartesianDeltaTargetStepEnv()

        with self.assertRaisesRegex(ValueError, "action shape"):
            env.step(np.zeros(4, dtype=np.float32))

    def test_joint_and_cartesian_writers_preserve_the_other_command_space(self):
        env = object.__new__(RokaeEnv)
        env.arm_in = FakeArmChannel()
        for i, value in enumerate(np.linspace(0.1, 0.7, 7)):
            env.arm_in.data.left_arm_joints[i] = value
        for i, value in enumerate([100.0, 200.0, 300.0, 10.0, 20.0, 30.0]):
            env.arm_in.data.left_arm_cart[i] = value

        env._write_joint_target(np.ones(7))
        after_joint = env.arm_in.read()
        np.testing.assert_allclose(after_joint.left_arm_joints[:], np.ones(7))
        np.testing.assert_allclose(after_joint.left_arm_cart[:], [100.0, 200.0, 300.0, 10.0, 20.0, 30.0])

        env._write_cart_target(np.array([400.0, 500.0, 600.0, -10.0, -20.0, -30.0]))
        after_cart = env.arm_in.read()
        np.testing.assert_allclose(after_cart.left_arm_joints[:], np.ones(7))
        np.testing.assert_allclose(after_cart.left_arm_cart[:], [400.0, 500.0, 600.0, -10.0, -20.0, -30.0])

    def test_demo_converter_defaults_to_env_hz_but_allows_explicit_override(self):
        cfg = RokaeGraspEnvConfig()

        self.assertEqual(resolve_conversion_hz(cfg, None), 30)
        self.assertEqual(resolve_conversion_hz(cfg, 20), 20)

    def test_demo_converter_output_names_include_hz_and_optional_shard(self):
        path = build_output_path("/tmp/demo_data", "rokae_grasp", 50, "STAMP", 30)
        shard_path = build_output_path("/tmp/demo_data", "rokae_grasp", 10, "STAMP", 30, shard_idx=2)

        self.assertEqual(path, "/tmp/demo_data/rokae_grasp_50_demos_30hz_STAMP.pkl")
        self.assertEqual(shard_path, "/tmp/demo_data/rokae_grasp_10_demos_30hz_STAMP_shard002.pkl")

    def test_gripper_shared_memory_convention_is_zero_open_one_close(self):
        self.assertEqual(GRIPPER_OPEN, 0.0)
        self.assertEqual(GRIPPER_CLOSE, 1.0)

    def test_policy_gripper_action_maps_to_correct_shared_memory_command(self):
        env = FakeStepEnv()

        env.step(np.array([0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0]))
        env.step(np.array([0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, -1.0]))

        self.assertEqual(env.gripper_writes, [GRIPPER_OPEN, GRIPPER_CLOSE])

    def test_h5_gripper_command_maps_to_policy_action(self):
        self.assertEqual(gripper_cmd_to_policy_action(0.0), 1.0)
        self.assertEqual(gripper_cmd_to_policy_action(1.0), -1.0)

    def test_commanded_target_reference_accumulates_model_joint_deltas(self):
        env = FakeCommandedTargetStepEnv()
        action = np.array([0.5, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0])

        env.step(action)
        env.step(action)

        self.assertAlmostEqual(env.joint_writes[0][0], 0.05)
        self.assertAlmostEqual(env.joint_writes[1][0], 0.10)

    def test_actual_target_reference_does_not_accumulate_when_robot_does_not_move(self):
        env = FakeActualTargetStepEnv()
        action = np.array([0.5, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0])

        env.step(action)
        env.step(action)

        self.assertAlmostEqual(env.joint_writes[0][0], 0.05)
        self.assertAlmostEqual(env.joint_writes[1][0], 0.05)

    def test_absolute_target_action_writes_decoded_absolute_joint_target(self):
        env = FakeAbsoluteTargetStepEnv()
        action = np.array([0.5, -1.0, 0.0, 1.0, -0.25, 0.25, 0.75, 1.0])

        env.step(action)

        expected = env.home_rad + action[:7] * env.joint_range_rad
        np.testing.assert_allclose(env.joint_writes[0], expected)
        np.testing.assert_allclose(env._last_step_debug["target_joints"], expected)
        np.testing.assert_allclose(env._last_step_debug["before_joints"], np.zeros(7))
        np.testing.assert_allclose(env._last_step_debug["after_joints"], np.zeros(7))

    def test_absolute_hold_action_keeps_current_joint_position(self):
        env = FakeAbsoluteTargetStepEnv()
        env._actual = np.array([0.2, -0.1, 0.3, 0.05, -0.25, 0.1, 0.4], dtype=np.float64)

        action = env.hold_action(gripper_action=-1.0)
        env.step(action)

        np.testing.assert_allclose(env.joint_writes[0], env._actual)
        self.assertEqual(float(action[-1]), -1.0)

    def test_keyboard_intervention_uses_small_current_relative_target_in_absolute_mode(self):
        env = FakeAbsoluteTargetStepEnv()
        env.config.JOINT_SCALE = 0.1
        env._actual = np.array([0.2, 0.0, 0.3, 0.05, -0.25, 0.1, 0.4], dtype=np.float64)
        source = object.__new__(KeyboardInterventionSource)
        source._pressed = {"q": time.time()}
        source._grip = 1.0

        action, active = source.get_action(env)
        env.step(action)

        expected = env._actual.copy()
        expected[0] += env.config.JOINT_SCALE
        np.testing.assert_allclose(env.joint_writes[0], expected)
        self.assertTrue(active)

    def test_demo_converter_absolute_action_targets_next_joint_position(self):
        cfg = AbsoluteTargetConfig()
        current = np.radians(np.array([0.0, 0.0, 10.0, 0.0, 20.0, 0.0, 30.0]))
        target = np.radians(np.array([10.0, -5.0, 20.0, 2.0, 30.0, -3.0, 20.0]))

        action = arm_joints_to_policy_action(current, target, cfg)

        expected = (target - np.radians(np.asarray(cfg.HOME_JOINTS_DEG))) / np.asarray(cfg.JOINT_RANGE_RAD)
        np.testing.assert_allclose(action, np.clip(expected, -1.0, 1.0).astype(np.float32))

    def test_delta_quantile_action_writes_current_plus_scaled_delta_target(self):
        env = FakeDeltaQuantileTargetStepEnv()
        env._actual = np.array([0.2, -0.1, 0.3, 0.05, -0.25, 0.1, 0.4], dtype=np.float64)
        action = np.array([0.5, -1.0, 0.0, 1.0, -0.25, 0.25, 0.75, 1.0])

        env.step(action)

        expected = env._actual + action[:7] * env.delta_scale_rad
        np.testing.assert_allclose(env.joint_writes[0], expected)
        np.testing.assert_allclose(env._last_step_debug["target_joints"], expected)
        self.assertEqual(env._last_step_debug["mode"], "delta_quantile")

    def test_demo_converter_delta_quantile_action_targets_next_joint_delta(self):
        cfg = DeltaQuantileTargetConfig()
        current = np.array([0.2, -0.1, 0.3, 0.05, -0.25, 0.1, 0.4], dtype=np.float64)
        target = current + np.array([0.05, -0.1, 0.0, 0.15, -0.05, 0.15, 0.06], dtype=np.float64)

        action = arm_joints_to_policy_action(current, target, cfg)

        expected = (target - current) / np.asarray(cfg.DELTA_SCALE_RAD)
        np.testing.assert_allclose(action, np.clip(expected, -1.0, 1.0).astype(np.float32))

    def test_keyboard_intervention_uses_quantile_delta_step_in_delta_quantile_mode(self):
        env = FakeDeltaQuantileTargetStepEnv()
        env._actual = np.array([0.2, 0.0, 0.3, 0.05, -0.25, 0.1, 0.4], dtype=np.float64)
        source = object.__new__(KeyboardInterventionSource)
        source._pressed = {"q": time.time()}
        source._grip = 1.0

        action, active = source.get_action(env)
        env.step(action)

        expected = env._actual.copy()
        expected[0] += env.delta_scale_rad[0]
        np.testing.assert_allclose(env.joint_writes[0], expected)
        self.assertTrue(active)

    def test_keyboard_intervention_uses_xyz_step_in_cartesian_delta_mode(self):
        env = FakeCartesianDeltaTargetStepEnv()
        source = object.__new__(KeyboardInterventionSource)
        source._pressed = {"q": time.time(), "s": time.time(), "e": time.time()}
        source._grip = -1.0

        action, active = source.get_action(env)

        np.testing.assert_allclose(
            action,
            np.array([1.0, -1.0, 1.0, 0.0, 0.0, 0.0, -1.0], dtype=np.float32),
        )
        self.assertTrue(active)

    def test_keyboard_intervention_uses_scalar_ball_without_vector_assumption(self):
        env = FakeBottleV8CartesianStepEnv()
        source = object.__new__(KeyboardInterventionSource)
        source._pressed = {
            "q": time.time(),
            "s": time.time(),
            "e": time.time(),
        }
        source._grip = -1.0

        action, active = source.get_action(env)

        decoded = decode_cartesian_action(
            action[:3],
            env._translation_action_parameter(),
            env.cartesian_action_normalization,
        )
        self.assertAlmostEqual(float(np.linalg.norm(decoded)), 0.03)
        np.testing.assert_allclose(
            decoded,
            np.array([1.0, -1.0, 1.0]) * 0.03 / np.sqrt(3.0),
            atol=1e-8,
        )
        self.assertTrue(active)

    def test_reset_uses_set_joint_home_when_enabled(self):
        env = FakeResetEnv()

        obs, info = env.reset()

        self.assertEqual(obs, {"state": {}, "images": {}})
        self.assertEqual(info, {})
        self.assertIn(("gripper", GRIPPER_OPEN), env.events)
        self.assertIn(("set_joint_home", None), env.events)
        self.assertNotIn("ramp_home", [event[0] for event in env.events])
        self.assertEqual(env.curr_path_length, 0)
        self.assertEqual(env._home_z_mm, 123.0)

    def test_controller_waiter_replaces_blocking_enter_reset_prompt(self):
        env = FakeResetEnv()
        env.config.HUMAN_RESET_PROMPT = True
        calls = []
        env.set_human_reset_ready_waiter(lambda: calls.append("right_a"))

        env.reset()

        self.assertEqual(calls, ["right_a"])

    def test_reset_aborts_when_set_joint_home_fails(self):
        env = FailingSetJointResetEnv()

        with self.assertRaisesRegex(RuntimeError, "set_joint home"):
            env.reset()

        self.assertIn(("gripper", GRIPPER_OPEN), env.events)
        self.assertIn(("set_joint_home", None), env.events)
        self.assertNotIn("wait_images", [event[0] for event in env.events])
        self.assertEqual(env.curr_path_length, -1)

    def test_reset_can_use_set_joint_only_once_then_servo_ramp_home(self):
        env = FirstSetJointThenRampResetEnv()

        env.reset()
        env.reset()

        event_names = [event[0] for event in env.events]
        self.assertEqual(event_names.count("set_joint_home"), 1)
        self.assertEqual(event_names.count("ramp_home"), 1)
        self.assertFalse(env.config.RESET_WITH_SET_JOINT)

    def test_set_joint_home_reads_back_published_target_before_servo_on(self):
        env = SequencedSetJointResetEnv()

        self.assertTrue(env._home_with_set_joint())

        event_names = [event[0] for event in env.events]
        switch_off_idx = env.events.index(("switch_servo", False))
        set_joint_idx = event_names.index("set_joint_call")
        switch_on_idx = env.events.index(("switch_servo", True))
        readback_idx = event_names.index("read_published_target")

        self.assertLess(switch_off_idx, set_joint_idx)
        self.assertLess(set_joint_idx, readback_idx)
        self.assertLess(readback_idx, switch_on_idx)
        np.testing.assert_allclose(env._published, env.home_rad)

    def test_always_passive_intervention_source_never_writes_policy_action(self):
        env = PassiveStepEnv()
        wrapped = HumanInterventionWrapper(env, PassiveInterventionSource(active=False))

        _, _, _, _, info = wrapped.step(np.ones(8, dtype=np.float32))

        self.assertEqual(env.passive_calls, 1)
        self.assertEqual(env.step_calls, [])
        self.assertFalse(info["left"])

    def test_conditional_external_source_runs_policy_when_lb_is_released(self):
        env = PassiveStepEnv()
        source = ConditionalExternalInterventionSource(active=False)
        wrapped = HumanInterventionWrapper(env, source)
        policy_action = np.ones(8, dtype=np.float32)

        _, _, _, _, info = wrapped.step(policy_action)

        self.assertEqual(env.passive_calls, 0)
        self.assertEqual(len(env.step_calls), 1)
        np.testing.assert_allclose(env.step_calls[0], policy_action)
        self.assertNotIn("intervene_action", info)
        self.assertFalse(info["left"])

    def test_conditional_external_source_is_passive_while_lb_is_held(self):
        env = PassiveStepEnv()
        source = ConditionalExternalInterventionSource(active=True)
        wrapped = HumanInterventionWrapper(env, source)

        _, _, _, _, info = wrapped.step(np.ones(8, dtype=np.float32))

        self.assertEqual(env.passive_calls, 1)
        self.assertEqual(env.step_calls, [])
        np.testing.assert_allclose(
            info["intervene_action"],
            np.linspace(-1.0, 1.0, 8, dtype=np.float32),
        )
        self.assertTrue(info["left"])

    def test_human_source_fact_without_valid_label_has_no_intervene_action(self):
        info = {
            "action_label_valid": False,
            "intervention_action_out_of_contract": True,
        }

        HumanInterventionWrapper._annotate_intervention(
            info,
            intervention=True,
            action=None,
        )

        self.assertIs(info["intervention"], True)
        self.assertNotIn("intervene_action", info)

    def test_lb_and_operator_boundaries_win_before_policy_freshness(self):
        calls = []

        def reject_if_called(_generation):
            calls.append("validated")
            return "stale"

        for boundary_request, intervention in (
            (None, True),
            ("manual_success", False),
            ("manual_failure", False),
            ("manual_reset", False),
        ):
            with self.subTest(
                boundary_request=boundary_request,
                intervention=intervention,
            ):
                HumanInterventionWrapper._enforce_policy_freshness(
                    intervention=intervention,
                    boundary_request=boundary_request,
                    proposal_generation=0,
                    validator=reject_if_called,
                )

        self.assertEqual(calls, [])

    def test_stale_policy_proposal_raises_dedicated_resample_signal(self):
        with self.assertRaises(PolicyResampleRequired):
            HumanInterventionWrapper._enforce_policy_freshness(
                intervention=False,
                boundary_request=None,
                proposal_generation=3,
                validator=lambda _generation: "pending",
            )

    def test_finite_in_contract_human_label_is_available_for_replay_replacement(self):
        info = {
            "action_label_valid": True,
            "intervention_action_out_of_contract": False,
        }
        recovered = np.linspace(-1.0, 1.0, 7, dtype=np.float32)

        HumanInterventionWrapper._annotate_intervention(
            info,
            intervention=True,
            action=recovered,
        )

        self.assertIs(info["intervention"], True)
        np.testing.assert_allclose(info["intervene_action"], recovered)

    def test_fresh_policy_gate_is_read_only_until_network_arrives(self):
        env = PassiveStepEnv()
        source = BootstrapGatedExternalInterventionSource(active=False)
        wrapped = HumanInterventionWrapper(env, source)
        ready = threading.Event()
        wrapped.set_policy_ready_event(ready)
        result = []

        worker = threading.Thread(
            target=lambda: result.append(
                wrapped.step(np.ones(8, dtype=np.float32))
            )
        )
        worker.start()
        time.sleep(0.05)
        self.assertTrue(worker.is_alive())
        self.assertEqual(env.step_calls, [])
        self.assertEqual(env.passive_calls, 0)

        ready.set()
        worker.join(timeout=1.0)
        self.assertFalse(worker.is_alive())
        self.assertEqual(len(result), 1)
        self.assertEqual(len(env.step_calls), 1)

    def test_fresh_policy_gate_allows_lb_held_passive_bootstrap(self):
        env = PassiveStepEnv()
        source = BootstrapGatedExternalInterventionSource(active=True)
        wrapped = HumanInterventionWrapper(env, source)
        wrapped.set_policy_ready_event(threading.Event())

        _, _, _, _, info = wrapped.step(np.ones(8, dtype=np.float32))

        self.assertEqual(env.step_calls, [])
        self.assertEqual(env.passive_calls, 1)
        self.assertIn("intervene_action", info)

    def test_hil_wrapper_waits_for_lb_release_before_reset(self):
        env = ResetCountingEnv()
        source = ConditionalExternalInterventionSource(active=False)
        wrapped = HumanInterventionWrapper(env, source)

        wrapped.reset()

        self.assertEqual(source.wait_calls, 1)
        self.assertEqual(env.reset_calls, 1)

    def test_hil_wrapper_brackets_complete_environment_reset(self):
        env = ResetCountingEnv()
        source = ResetHookExternalInterventionSource()
        wrapped = HumanInterventionWrapper(env, source)

        wrapped.reset()

        self.assertEqual(source.events, ["begin_reset", "end_reset"])
        self.assertEqual(env.reset_calls, 1)

    def test_hil_initial_reset_is_automatic_then_later_reset_waits_for_x(self):
        env = ResetCountingEnv()
        source = ManualResetExternalInterventionSource(active=False)
        wrapped = HumanInterventionWrapper(env, source)

        wrapped.reset()
        wrapped.reset()

        self.assertEqual(source.wait_calls, 2)
        self.assertEqual(source.clear_reset_calls, 1)
        self.assertEqual(source.wait_reset_calls, 1)
        self.assertEqual(env.reset_calls, 2)

    def test_hil_x_during_policy_control_uses_read_only_boundary(self):
        env = PassiveStepEnv()
        source = ManualResetExternalInterventionSource(active=False)
        source.reset_requested = True
        wrapped = HumanInterventionWrapper(env, source)

        _, reward, done, truncated, info = wrapped.step(
            np.ones(8, dtype=np.float32)
        )

        self.assertEqual(env.boundary_observe_calls, 1)
        self.assertEqual(env.hold_calls, 0)
        self.assertEqual(env.passive_calls, 0)
        self.assertEqual(env.step_calls, [])
        self.assertEqual(reward, 0.0)
        self.assertFalse(done)
        self.assertTrue(truncated)
        self.assertTrue(info["manual_reset_requested"])
        self.assertTrue(info["skip_replay_transition"])
        self.assertTrue(info["episode_boundary_read_only"])

    def test_hil_x_while_lb_held_uses_read_only_boundary(self):
        env = PassiveStepEnv()
        source = ManualResetExternalInterventionSource(active=True)
        source.reset_requested = True
        wrapped = HumanInterventionWrapper(env, source)

        _, _, _, truncated, info = wrapped.step(np.ones(8, dtype=np.float32))

        self.assertEqual(env.boundary_observe_calls, 1)
        self.assertEqual(env.passive_calls, 0)
        self.assertEqual(env.hold_calls, 0)
        self.assertEqual(env.step_calls, [])
        self.assertTrue(truncated)
        self.assertTrue(info["skip_replay_transition"])
        self.assertTrue(info["episode_boundary_read_only"])
        self.assertTrue(info["left"])

    def test_hil_installs_lb_release_waiter_into_episode_stop_barrier(self):
        env = PassiveStepEnv()
        source = ConditionalExternalInterventionSource(active=False)

        HumanInterventionWrapper(env, source)

        self.assertIsNotNone(env.writer_release_waiter)
        env.writer_release_waiter()
        self.assertEqual(source.wait_calls, 1)

    def test_right_b_marks_reward_zero_failure_but_still_requires_x(self):
        env = PassiveStepEnv()
        source = EpisodeDecisionExternalInterventionSource(cancel=True)
        intervention = HumanInterventionWrapper(env, source)
        wrapped = MultiCameraBinaryRewardClassifierWrapper(
            intervention, lambda obs: 1
        )

        _, reward, done, truncated, info = wrapped.step(
            np.ones(8, dtype=np.float32)
        )

        self.assertEqual(env.boundary_observe_calls, 1)
        self.assertEqual(env.hold_calls, 0)
        self.assertEqual(reward, 0.0)
        self.assertFalse(done)
        self.assertTrue(truncated)
        self.assertTrue(info["manual_failure_requested"])
        self.assertNotIn("discard_episode", info)
        self.assertTrue(info["skip_replay_transition"])
        self.assertFalse(info["succeed"])
        self.assertFalse(intervention._manual_reset_authorized)

    def test_right_a_manual_success_survives_classifier_wrapper(self):
        env = PassiveStepEnv()
        env.hold_action = lambda: np.zeros(8, dtype=np.float32)
        source = EpisodeDecisionExternalInterventionSource(success=True)
        wrapped = HumanInterventionWrapper(env, source)
        wrapped = MultiCameraBinaryRewardClassifierWrapper(
            wrapped, lambda obs: 0
        )

        _, reward, done, truncated, info = wrapped.step(
            np.ones(8, dtype=np.float32)
        )

        self.assertEqual(env.boundary_observe_calls, 1)
        self.assertEqual(env.hold_calls, 0)
        self.assertEqual(reward, 1.0)
        self.assertTrue(done)
        self.assertFalse(truncated)
        self.assertTrue(info["manual_success_requested"])
        self.assertTrue(info["succeed"])
        np.testing.assert_array_equal(
            info["executed_action"], np.zeros(8, dtype=np.float32)
        )

    def test_cartesian_manual_reset_hold_copies_live_pose_without_gripper_write(self):
        env = FakeCartesianDeltaTargetStepEnv()
        current = env._read_cart_feedback()

        _, reward, done, truncated, info = env.step_hold_current()

        self.assertEqual(len(env.cart_writes), 1)
        np.testing.assert_allclose(env.cart_writes[0], current)
        self.assertEqual(env.gripper_writes, [])
        self.assertEqual(reward, 0.0)
        self.assertFalse(done)
        self.assertTrue(truncated)
        self.assertEqual(info["hold_command_space"], "cartesian")

    def test_cartesian_a_b_boundary_observation_preserves_command_and_writes_nothing(self):
        env = FakeCartesianDeltaTargetStepEnv()
        command_before = env._read_cart_target().copy()

        _, info = env.observe_episode_boundary()

        self.assertEqual(env.cart_writes, [])
        self.assertEqual(env.gripper_writes, [])
        np.testing.assert_allclose(env._read_cart_target(), command_before)
        np.testing.assert_allclose(info["preserved_command"], command_before)
        np.testing.assert_allclose(info["live_feedback"], env._actual_cart)
        self.assertTrue(info["episode_boundary_read_only"])

    def test_episode_stop_disables_servo_then_syncs_armin_from_direct_armout(self):
        env = FakeCartesianDeltaTargetStepEnv()
        env._command_cart = env._actual_cart + np.array(
            [120.0, -80.0, 60.0, 35.0, -20.0, 55.0], dtype=np.float64
        )
        events = []
        original_write = env._write_cart_target

        def switch_servo(on):
            events.append(("switch_servo", bool(on)))
            env._rl_servo_enabled = bool(on)
            return True

        def write_cart(target):
            events.append(("write_cart", np.asarray(target).copy()))
            original_write(target)

        def writer_release():
            events.append(("writer_release", None))

        def wait_stopped():
            events.append(("armout_settle", None))
            return {
                "settled": True,
                "elapsed_sec": 0.25,
                "sample_count": 5,
                "consecutive_stable_samples": 5,
                "required_stable_samples": 5,
                "last_max_joint_speed_rad_s": 0.0,
                "max_observed_joint_speed_rad_s": 0.0,
                "speed_threshold_rad_s": 0.02,
            }

        env._switch_servo = switch_servo
        env._write_cart_target = write_cart
        env._episode_stop_writer_release_waiter = writer_release
        env._wait_for_armout_stopped = wait_stopped

        stopped = env.stop_episode_motion(reason="manual_success")

        self.assertTrue(stopped)
        self.assertEqual(events[0], ("switch_servo", False))
        self.assertEqual(events[1], ("writer_release", None))
        self.assertEqual(events[2], ("armout_settle", None))
        self.assertEqual(events[3][0], "write_cart")
        np.testing.assert_allclose(events[3][1], env._actual_cart)
        np.testing.assert_allclose(env._command_cart, env._actual_cart)
        self.assertFalse(env._rl_servo_enabled)

    def test_episode_stop_settle_timeout_refuses_armin_sync_and_home(self):
        env = FakeCartesianDeltaTargetStepEnv()
        events = []

        def switch_servo(on):
            events.append(("switch_servo", bool(on)))
            return True

        def wait_stopped():
            events.append(("armout_settle", None))
            return {
                "settled": False,
                "elapsed_sec": 2.0,
                "sample_count": 40,
                "consecutive_stable_samples": 0,
                "required_stable_samples": 5,
                "last_max_joint_speed_rad_s": 0.1,
                "max_observed_joint_speed_rad_s": 0.2,
                "speed_threshold_rad_s": 0.02,
            }

        env._switch_servo = switch_servo
        env._wait_for_armout_stopped = wait_stopped
        env._episode_stop_writer_release_waiter = (
            lambda: events.append(("writer_release", None))
        )

        with self.assertRaisesRegex(RuntimeError, "refusing SetJoint Home"):
            env.stop_episode_motion(reason="manual_reset")

        self.assertEqual(
            events,
            [
                ("switch_servo", False),
                ("writer_release", None),
                ("armout_settle", None),
            ],
        )
        self.assertEqual(env.cart_writes, [])

    def test_armout_settle_requires_consecutive_low_speed_samples(self):
        env = FakeCartesianDeltaTargetStepEnv()
        env.config.EPISODE_STOP_SETTLE_TIMEOUT_SEC = 0.05
        env.config.EPISODE_STOP_SETTLE_SAMPLE_SEC = 0.001
        env.config.EPISODE_STOP_SETTLE_REQUIRED_SAMPLES = 3
        env.config.EPISODE_STOP_MAX_JOINT_SPEED_RAD_S = 0.02
        env._actual = np.zeros(7, dtype=np.float64)

        settled = env._wait_for_armout_stopped()

        self.assertTrue(settled["settled"])
        self.assertGreaterEqual(settled["consecutive_stable_samples"], 3)
        self.assertLessEqual(
            settled["last_max_joint_speed_rad_s"], 0.02
        )

    def test_armout_settle_times_out_while_feedback_keeps_moving(self):
        env = FakeCartesianDeltaTargetStepEnv()
        env.config.EPISODE_STOP_SETTLE_TIMEOUT_SEC = 0.008
        env.config.EPISODE_STOP_SETTLE_SAMPLE_SEC = 0.001
        env.config.EPISODE_STOP_SETTLE_REQUIRED_SAMPLES = 3
        env.config.EPISODE_STOP_MAX_JOINT_SPEED_RAD_S = 0.02
        sample_index = 0

        def moving_joints():
            nonlocal sample_index
            sample_index += 1
            return np.full(7, sample_index * 0.01, dtype=np.float64)

        env._cur_joints = moving_joints

        settled = env._wait_for_armout_stopped()

        self.assertFalse(settled["settled"])
        self.assertEqual(settled["consecutive_stable_samples"], 0)
        self.assertGreater(
            settled["last_max_joint_speed_rad_s"], 0.02
        )

    def test_cartesian_passive_recovery_reads_cart_command_not_joint_command(self):
        env = FakePassiveCartesianEnv()

        _, _, _, _, info = env.step_passive()

        np.testing.assert_allclose(
            info["recovered_action"],
            np.concatenate(
                (
                    np.array([0.5, -1.0, 0.25], dtype=np.float32),
                    (env.external_rotation_delta / env.ee_rot_delta_scale_rad).astype(
                        np.float32
                    ),
                    np.array([-1.0], dtype=np.float32),
                )
            ),
            atol=1e-6,
        )
        np.testing.assert_allclose(
            info["external_rotation_delta_rotvec_rad"],
            env.external_rotation_delta.astype(np.float32),
            atol=1e-6,
        )
        np.testing.assert_allclose(
            info["external_cartesian_command_before_mm_deg"],
            env._command_cart.astype(np.float32),
        )
        self.assertFalse(info["translation_component_clipped"])
        self.assertFalse(info["translation_vector_norm_limiter"])
        self.assertFalse(info["rotation_delta_clipped"])
        self.assertEqual(info["rotation_frame"], "spatial_base")

    def test_passive_eef_intervention_recovers_exact_action(self):
        rotation_delta = np.array(
            [0.0, 0.0, np.deg2rad(0.75)], dtype=np.float64
        )
        env = FakeEefPassiveCartesianEnv(
            translation_delta_eef_m=(0.01, 0.0, 0.0),
            rotation_delta_eef_rad=rotation_delta,
        )

        _, _, _, _, info = env.step_passive()

        expected = np.concatenate(
            (
                encode_cartesian_delta(
                    np.array([0.01, 0.0, 0.0]),
                    env.ee_delta_scale_m,
                    env.cartesian_action_normalization,
                ).astype(np.float32),
                encode_cartesian_delta(
                    rotation_delta,
                    env.ee_rot_delta_scale_rad,
                    env.cartesian_action_normalization,
                ).astype(np.float32),
                np.array([-1.0], dtype=np.float32),
            )
        )
        np.testing.assert_allclose(
            info["recovered_action"], expected, atol=1e-6
        )
        np.testing.assert_allclose(
            info["intervention_action_unclipped"], expected, atol=1e-6
        )
        self.assertGreater(
            float(np.linalg.norm(rotation_delta)),
            env.ee_max_rot_step_rad,
        )
        self.assertLess(
            float(np.linalg.norm(rotation_delta)),
            env.ee_rot_delta_scale_rad,
        )
        self.assertFalse(info["rotation_delta_clipped"])
        self.assertFalse(info["intervention_action_out_of_contract"])
        self.assertNotIn("skip_replay_transition", info)
        self.assertEqual(info["rotation_frame"], "eef_body")

    def test_v8_intervention_exact_physical_bounds_have_a_label(self):
        env = FakeBottleV8CartesianStepEnv()
        translation = np.array([0.03, 0.0, 0.0])
        rotation = np.array([0.0, 0.0, np.deg2rad(2.0)])

        info = env._cartesian_intervention_label_metadata(
            translation,
            rotation,
            gripper_action=-1.0,
        )

        self.assertTrue(info["action_label_valid"])
        self.assertFalse(info["intervention_action_out_of_contract"])
        self.assertNotIn("skip_replay_transition", info)
        self.assertIn("recovered_action", info)
        np.testing.assert_allclose(
            decode_cartesian_action(
                info["recovered_action"][:3],
                env._translation_action_parameter(),
                env.cartesian_action_normalization,
            ),
            translation,
            atol=1e-9,
        )
        np.testing.assert_allclose(
            decode_cartesian_action(
                info["recovered_action"][3:6],
                env._rotation_action_parameter(),
                env.cartesian_action_normalization,
            ),
            rotation,
            atol=1e-9,
        )

    def test_v8_intervention_translation_over_bound_is_physical_telemetry_only(self):
        env = FakeBottleV8CartesianStepEnv()
        translation = np.array([0.030001, 0.0, 0.0])
        rotation = np.array([0.0, 0.0, np.deg2rad(1.0)])

        info = env._cartesian_intervention_label_metadata(
            translation,
            rotation,
            gripper_action=-1.0,
        )

        self.assertFalse(info["action_label_valid"])
        self.assertTrue(info["intervention_action_out_of_contract"])
        self.assertTrue(info["skip_replay_transition"])
        self.assertTrue(info["record_skipped_transition"])
        self.assertEqual(
            info["skip_replay_reason"],
            "intervention_action_out_of_contract",
        )
        self.assertNotIn("recovered_action", info)
        self.assertNotIn("intervention_action_unclipped", info)
        np.testing.assert_allclose(
            info["external_translation_delta_action_frame_m"], translation
        )
        np.testing.assert_allclose(
            info["external_rotation_delta_rotvec_rad"], rotation
        )

    def test_v8_intervention_rotation_over_bound_is_physical_telemetry_only(self):
        env = FakeBottleV8CartesianStepEnv()
        translation = np.array([0.015, 0.0, 0.0])
        rotation = np.array([0.0, 0.0, np.deg2rad(2.0001)])

        info = env._cartesian_intervention_label_metadata(
            translation,
            rotation,
            gripper_action=1.0,
        )

        self.assertFalse(info["action_label_valid"])
        self.assertTrue(info["intervention_action_out_of_contract"])
        self.assertTrue(info["skip_replay_transition"])
        self.assertTrue(info["record_skipped_transition"])
        self.assertNotIn("recovered_action", info)
        self.assertNotIn("intervention_action_unclipped", info)
        np.testing.assert_allclose(
            info["external_translation_delta_action_frame_m"], translation
        )
        np.testing.assert_allclose(
            info["external_rotation_delta_rotvec_rad"], rotation
        )

    def test_passive_eef_intervention_includes_writes_between_actor_steps(self):
        env = FakeEefPassiveCartesianEnv(
            translation_delta_eef_m=(0.01, 0.0, 0.0),
            rotation_delta_eef_rad=(0.0, 0.0, 0.0),
        )
        step_entry = env._command_cart.copy()
        previous_sample = step_entry.copy()
        previous_sample[:3] -= (
            eef_translation_delta_to_base(
                previous_sample[3:],
                np.array([0.005, 0.0, 0.0]),
            )
            * 1000.0
        )
        env._last_cartesian_transition_command_mm_deg = (
            previous_sample.copy()
        )

        _, _, _, _, info = env.step_passive()

        # The external writer moved +5 mm between Python calls and +10 mm
        # during this passive step.  The recorded 30 Hz action must cover all
        # +15 mm from the previous camera-aligned endpoint.
        np.testing.assert_allclose(
            info["recovered_action"][:3],
            encode_cartesian_delta(
                np.array([0.015, 0.0, 0.0]),
                env.ee_delta_scale_m,
                env.cartesian_action_normalization,
            ),
            atol=1e-6,
        )
        np.testing.assert_allclose(
            info["external_cartesian_command_before_mm_deg"],
            previous_sample,
            atol=1e-6,
        )
        np.testing.assert_allclose(
            info["external_cartesian_command_step_entry_mm_deg"],
            step_entry,
            atol=1e-6,
        )
        np.testing.assert_allclose(
            info[
                "inter_step_external_translation_delta_action_frame_m"
            ],
            [0.005, 0.0, 0.0],
            atol=1e-8,
        )
        self.assertEqual(
            info["transition_command_reference_source"],
            "previous_sampled_armIn",
        )
        np.testing.assert_allclose(
            info["action_trace"]["cartesian_command_before_mm_deg"],
            previous_sample,
            atol=1e-6,
        )
        np.testing.assert_allclose(
            env._last_cartesian_transition_command_mm_deg,
            info["external_cartesian_command_mm_deg"],
            atol=1e-6,
        )

    def test_passive_eef_large_finite_delta_remains_lossless_and_eligible(self):
        env = FakeEefPassiveCartesianEnv(
            translation_delta_eef_m=(0.03, 0.0, 0.0)
        )

        _, _, _, _, info = env.step_passive()

        self.assertFalse(info["translation_component_clipped"])
        self.assertFalse(info["intervention_action_out_of_contract"])
        self.assertNotIn("skip_replay_transition", info)
        expected = encode_cartesian_delta(
            np.array([0.03, 0.0, 0.0]),
            env.ee_delta_scale_m,
            env.cartesian_action_normalization,
        )
        np.testing.assert_allclose(
            info["recovered_action"][:3], expected,
            atol=1e-6,
        )
        np.testing.assert_allclose(
            info["intervention_action_unclipped"][:3],
            expected,
            atol=1e-6,
        )
        decoded = decode_cartesian_action(
            info["recovered_action"][:3],
            env.ee_delta_scale_m,
            env.cartesian_action_normalization,
        )
        np.testing.assert_allclose(decoded, [0.03, 0.0, 0.0], atol=1e-8)
        np.testing.assert_allclose(
            info["action_trace"][
                "external_translation_delta_action_frame_m"
            ],
            [0.03, 0.0, 0.0],
            atol=1e-8,
        )

    def test_vr_hil_source_rejects_non_hil_system_mode(self):
        source = object.__new__(VRHILInterventionSource)
        source._teleop_status_received = True
        source._system_status_received = True
        source._ctrl_mode = 5

        with self.assertRaisesRegex(RuntimeError, "ctrl_mode=6"):
            source.get_action(None)

    def test_vr_hil_source_uses_x_rising_edges_for_reset_requests(self):
        source = object.__new__(VRHILInterventionSource)
        source._x_pressed = False
        source._reset_requested = False
        source._reset_in_progress = False

        source._on_vr_state(FakeVpControl(button_x=True))
        source._on_vr_state(FakeVpControl(button_x=True))

        self.assertTrue(source.consume_reset_request())
        self.assertFalse(source.consume_reset_request())

        # Consuming X latches reset-in-progress.  No further X edge is valid
        # until Home/placement has completed and the physical button is
        # released, so a held X cannot recursively reset the new episode.
        source._on_vr_state(FakeVpControl(button_x=False))
        source._on_vr_state(FakeVpControl(button_x=True))
        self.assertFalse(source.consume_reset_request())

        source.end_reset()
        source._on_vr_state(FakeVpControl(button_x=False))
        source._on_vr_state(FakeVpControl(button_x=True))
        self.assertTrue(source.consume_reset_request())

    def test_vr_hil_source_ignores_x_edges_during_reset_until_release(self):
        source = object.__new__(VRHILInterventionSource)
        source._x_pressed = False
        source._reset_requested = False
        source._reset_in_progress = False

        source.begin_reset()
        source._on_vr_state(FakeVpControl(button_x=True))
        source._on_vr_state(FakeVpControl(button_x=False))
        source._on_vr_state(FakeVpControl(button_x=True))
        self.assertFalse(source.consume_reset_request())

        source.end_reset()
        source._on_vr_state(FakeVpControl(button_x=True))
        self.assertFalse(source.consume_reset_request())
        source._on_vr_state(FakeVpControl(button_x=False))
        source._on_vr_state(FakeVpControl(button_x=True))
        self.assertTrue(source.consume_reset_request())

    def test_vr_hil_routes_right_a_by_reset_context_and_right_b_to_cancel(self):
        source = object.__new__(VRHILInterventionSource)
        source._x_pressed = False
        source._a_pressed = False
        source._b_pressed = False
        source._reset_requested = False
        source._manual_success_requested = False
        source._episode_cancel_requested = False
        source._episode_ready_requested = False
        source._waiting_for_episode_ready = True
        source._reset_in_progress = True

        source._on_vr_state(FakeVpControl(button_a=True))

        self.assertTrue(source._episode_ready_requested)
        self.assertFalse(source.consume_manual_success_request())

        source._on_vr_state(FakeVpControl(button_a=False))
        source.end_reset()
        source._on_vr_state(FakeVpControl(button_a=True))
        self.assertTrue(source.consume_manual_success_request())

        source._on_vr_state(FakeVpControl(button_a=False, button_b=True))
        self.assertTrue(source.consume_episode_cancel_request())

    def test_classifier_collection_resets_only_on_human_success_by_default(self):
        self.assertIsNone(episode_reset_reason(False, False, False))
        self.assertIsNone(episode_reset_reason(True, False, False))
        self.assertIsNone(episode_reset_reason(False, True, False))
        self.assertEqual(episode_reset_reason(False, False, True), "human_success")

    def test_classifier_collection_can_opt_into_env_or_truncation_reset(self):
        self.assertEqual(
            episode_reset_reason(True, False, False, reset_on_env_done=True),
            "env_done",
        )
        self.assertEqual(
            episode_reset_reason(False, True, False, reset_on_truncation=True),
            "truncated",
        )

    def test_vr_button_labels_default_to_manual_reset_after_label(self):
        self.assertTrue(resolve_manual_reset_after_label("vr", "vr_buttons", "auto"))
        self.assertFalse(resolve_manual_reset_after_label("keyboard", "keyboard", "auto"))
        self.assertTrue(resolve_manual_reset_after_label("keyboard", "keyboard", "true"))
        self.assertFalse(resolve_manual_reset_after_label("vr", "vr_buttons", "false"))

    def test_vr_button_manual_reset_defaults_to_skip_initial_reset(self):
        self.assertTrue(resolve_skip_initial_reset("vr", "vr_buttons", True, "auto"))
        self.assertFalse(resolve_skip_initial_reset("vr", "vr_buttons", False, "auto"))
        self.assertFalse(resolve_skip_initial_reset("keyboard", "keyboard", True, "auto"))
        self.assertTrue(resolve_skip_initial_reset("keyboard", "keyboard", False, "true"))
        self.assertFalse(resolve_skip_initial_reset("vr", "vr_buttons", True, "false"))

    def test_vr_skip_initial_reset_defaults_to_initial_servo_on(self):
        self.assertTrue(resolve_initial_servo_on("vr", "vr_buttons", True, "auto"))
        self.assertFalse(resolve_initial_servo_on("vr", "vr_buttons", False, "auto"))
        self.assertFalse(resolve_initial_servo_on("keyboard", "keyboard", True, "auto"))
        self.assertTrue(resolve_initial_servo_on("keyboard", "keyboard", False, "true"))
        self.assertFalse(resolve_initial_servo_on("vr", "vr_buttons", True, "false"))

    def test_start_collection_skip_reset_can_enable_servo_without_set_joint(self):
        env = ServoStartupEnv()
        poller = FakePoller()
        label_controller = RewardLabelController("vr_buttons")

        start_collection(
            env,
            poller,
            PassiveInterventionSource(),
            label_controller,
            enable_terminal=False,
            skip_initial_reset=True,
            initial_servo_on=True,
            control_source="vr",
        )

        self.assertEqual(env.reset_calls, 0)
        self.assertEqual(
            env.servo_events,
            [
                ("sync", "manual-reset reward collection before enabling RL servo", 2, 0.03),
                ("switch_servo", True),
                ("sync", "manual-reset reward collection after enabling RL servo", 1, 0.0),
            ],
        )
        self.assertEqual(len(env.step_calls), 1)

    def test_start_collection_can_skip_initial_env_reset(self):
        env = ResetCountingEnv()
        poller = FakePoller()
        label_controller = RewardLabelController("vr_buttons")

        obs, _ = start_collection(
            env,
            poller,
            PassiveInterventionSource(),
            label_controller,
            enable_terminal=True,
            skip_initial_reset=True,
            initial_servo_on=False,
            control_source="vr",
        )

        self.assertEqual(env.reset_calls, 0)
        self.assertEqual(len(env.step_calls), 1)
        self.assertEqual(obs, {})
        self.assertEqual(poller.disable_calls, 1)
        self.assertEqual(poller.enable_calls, 1)
        self.assertFalse(label_controller.trial_active)

    def test_manual_reset_after_label_suppresses_human_success_reset_reason(self):
        self.assertIsNone(
            episode_reset_reason(
                False,
                False,
                True,
                manual_reset_after_label=True,
            )
        )
        self.assertEqual(
            episode_reset_reason(
                False,
                False,
                True,
                manual_reset_after_label=False,
            ),
            "human_success",
        )

    def test_vr_button_event_source_edges_a_and_b(self):
        source = VRButtonEventSource()

        source._on_vr(FakeVpControl(button_a=True))
        source._on_vr(FakeVpControl(button_a=True))
        source._on_vr(FakeVpControl(button_a=False))
        source._on_vr(FakeVpControl(button_b=True))
        source._on_vr(FakeVpControl(online=False, button_a=True, button_b=True))

        self.assertEqual(source.poll(), ["A", "B"])

    def test_reward_label_controller_uses_a_to_start_then_success(self):
        controller = RewardLabelController("vr_buttons")

        first = controller.apply_events(["A"])
        second = controller.apply_events(["A"])

        self.assertTrue(first.started)
        self.assertFalse(first.success)
        self.assertTrue(second.success)
        self.assertFalse(controller.trial_active)

    def test_reward_label_controller_uses_b_to_cancel_active_trial(self):
        controller = RewardLabelController("vr_buttons")

        ignored = controller.apply_events(["B"])
        started = controller.apply_events(["A"])
        cancelled = controller.apply_events(["B"])

        self.assertFalse(ignored.cancel)
        self.assertTrue(started.started)
        self.assertTrue(cancelled.cancel)

    def test_reward_collection_reset_options_disable_prompt_and_add_settle(self):
        env = RawImageWrapper(RawImageWrapper(ResetOptionsEnv()))

        set_reward_collection_reset_options(
            env,
            human_reset_prompt=False,
            reset_settle_sec=3.0,
        )

        inner = env.env.env
        self.assertFalse(inner.config.HUMAN_RESET_PROMPT)
        self.assertEqual(inner.config.RESET_SETTLE_SEC, 3.0)

    def test_reward_session_dir_uses_month_day_and_hour_minute(self):
        with tempfile.TemporaryDirectory() as tmp:
            session_dir = make_reward_session_dir(
                output_dir=None,
                output_root=tmp,
                now=datetime(2026, 7, 3, 10, 45),
            )
            explicit_dir = make_reward_session_dir(
                output_dir="/tmp/my_reward_session",
                output_root=tmp,
                now=datetime(2026, 7, 3, 10, 45),
            )

        self.assertEqual(str(session_dir).replace("\\", "/").split("/")[-3:], ["reward", "07_03", "10_45"])
        self.assertEqual(str(explicit_dir), "/tmp/my_reward_session")

    def test_reward_writer_saves_one_pkl_per_sample_and_summary(self):
        transition = {
            "observations": {"state": np.zeros((1, 7), dtype=np.float32)},
            "next_observations": {"state": np.ones((1, 7), dtype=np.float32)},
            "actions": np.zeros(8, dtype=np.float32),
            "infos": {"human_classifier_label": "success"},
        }
        with tempfile.TemporaryDirectory() as tmp:
            writer = RewardSampleWriter(pathlib.Path(tmp) / "reward" / "07_03" / "10_45", "rokae_grasp")

            success_path = writer.save("success", transition)
            failure_path = writer.save("failure", transition)
            summary_path = writer.write_summary(complete=False, reason="interrupted")

            with open(success_path, "rb") as f:
                success_data = pickle.load(f)
            with open(failure_path, "rb") as f:
                failure_data = pickle.load(f)
            manifest_lines = (pathlib.Path(tmp) / "reward" / "07_03" / "10_45" / "manifest.jsonl").read_text().splitlines()
            summary = json.loads(summary_path.read_text())

        self.assertEqual(success_path.name, "000001_success.pkl")
        self.assertEqual(failure_path.name, "000001_failure.pkl")
        self.assertEqual(len(success_data), 1)
        self.assertEqual(len(failure_data), 1)
        self.assertEqual(len(manifest_lines), 2)
        self.assertEqual(summary["success_count"], 1)
        self.assertEqual(summary["failure_count"], 1)
        self.assertEqual(summary["complete"], False)

    def test_reward_writer_can_cancel_current_trial(self):
        transition = {
            "observations": {"state": np.zeros((1, 7), dtype=np.float32)},
            "next_observations": {"state": np.ones((1, 7), dtype=np.float32)},
            "actions": np.zeros(8, dtype=np.float32),
            "infos": {"human_classifier_label": "failure"},
        }
        with tempfile.TemporaryDirectory() as tmp:
            writer = RewardSampleWriter(pathlib.Path(tmp) / "reward" / "07_03" / "10_45", "rokae_grasp")
            writer.begin_trial()
            failure_path = writer.save("failure", transition)

            removed = writer.cancel_trial(reason="operator_cancel")
            summary_path = writer.write_summary(complete=False, reason="interrupted")
            manifest_text = writer.manifest_path.read_text()
            summary = json.loads(summary_path.read_text())

        self.assertEqual(removed, [failure_path])
        self.assertFalse(failure_path.exists())
        self.assertEqual(writer.failure_count, 0)
        self.assertIn('"event": "cancel_trial"', manifest_text)
        self.assertEqual(summary["cancel_count"], 1)

    def test_attach_raw_observations_preserves_full_resolution_images(self):
        transition = {
            "observations": {"head": np.zeros((1, 128, 128, 3), dtype=np.uint8)},
            "next_observations": {"head": np.ones((1, 128, 128, 3), dtype=np.uint8)},
        }
        wrapped = RawImageWrapper(RawImageEnv())

        attach_raw_observations(transition, wrapped)

        self.assertIn("raw_observations", transition)
        self.assertEqual(transition["raw_observations"]["head"].shape, (480, 640, 3))
        self.assertEqual(transition["raw_observations"]["left"].shape, (720, 1280, 3))
        self.assertEqual(transition["observations"]["head"].shape, (1, 128, 128, 3))

    def test_get_raw_camera_images_traverses_wrappers(self):
        wrapped = RawImageWrapper(RawImageWrapper(RawImageEnv()))

        raw = get_raw_camera_images(wrapped)

        self.assertEqual(raw["head"].shape, (480, 640, 3))

    def test_classifier_path_discovery_is_recursive_and_legacy_compatible(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = pathlib.Path(tmp)
            legacy_success = root / "legacy_success.pkl"
            legacy_failure = root / "legacy_failure.pkl"
            new_success = root / "07_03" / "10_45" / "success" / "000001_success.pkl"
            new_failure = root / "07_03" / "10_45" / "failure" / "000001_failure.pkl"
            for path in (legacy_success, legacy_failure, new_success, new_failure):
                path.parent.mkdir(parents=True, exist_ok=True)
                path.write_bytes(b"placeholder")

            success_paths = discover_classifier_paths(root, "success")
            failure_paths = discover_classifier_paths(root, "failure")

        self.assertEqual(success_paths, [legacy_success, new_success])
        self.assertEqual(failure_paths, [legacy_failure, new_failure])


if __name__ == "__main__":
    unittest.main()
