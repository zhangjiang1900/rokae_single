"""
Gym env for the Rokae AR5 single arm (HIL-SERL), joint and Cartesian-target control.

Replaces serl_robot_infra/franka_env (Franka + Flask + impedance). Here the env talks DIRECTLY to
the running ROS stack:
  - arm command/state via shared memory (shmArmIn/Out, shmGripperIn/Out) — reuses the verified
    write path from src/vla/openpi-client/execute_openpi_rokae.py (see rokae_shm.py).
  - cameras via ROS topics (/head, /scene compressed), subscribed with rclpy inside the env.
  - end-effector height for the placeholder reward via /arm/get_info (arm_common/ArmInfo.pose_left).

Action ([-1,1]):
  - cartesian_delta mode: [dx,dy,dz,drot_x,drot_y,drot_z,gripper]; translation is
    decoded using CARTESIAN_ACTION_NORMALIZATION and EE_DELTA_SCALE_M. Tasks
    choose either legacy base/spatial or EEF/body command increments through
    CARTESIAN_ACTION_FRAME. Online execution writes shmArmIn.left_arm_cart
    [x,y,z mm, rx,ry,rz deg] for SDK ServoL.
  - delta mode: [dj1..dj7 scaled by JOINT_SCALE and clamped by MAX_STEP_RAD, gripper];
  - absolute mode: [normalized absolute joint targets around HOME_JOINTS_DEG, gripper].
  - gripper is a discrete command in every mode: -1=close, 0=hold, +1=open.
Cartesian observation:  {"state": {"tcp_pose":(6,), "gripper_pose":(1,)},
                          "images": {<cam>: (128,128,3) uint8}}
where tcp_pose is direct dc.armOut [x,y,z meters, static-XYZ RPY radians].
NO force/torque (Rokae position servo has none).

PREREQUISITES (other terminals, rokae conda env):
  - arm driver up + enabled; effector(gripper) up; camera node up (rs_camera_node -> /head,/scene).
  - reset() moves home with /arm/set_joint, then switches /arm/switch_servo_rl_cart on for model control.
This env drives shmArmIn at HZ after reset hands control to the RL servo.

reward here is a PLACEHOLDER heuristic (gripper-closed + lifted) so a trajectory can be dry-run.
For real training, wrap with the image binary-reward classifier (HIL-SERL MultiCamera...Wrapper).
"""

import threading
import time
from collections import OrderedDict
from typing import Dict

import numpy as np
import gymnasium as gym

import cv2
import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage, Image

try:
    from arm_common.srv import SwitchServo
    _HAS_SWITCH_SERVO = True
except Exception:  # noqa: BLE001
    SwitchServo = None
    _HAS_SWITCH_SERVO = False
try:
    from arm_common.srv import SetJoints
    _HAS_SET_JOINT = True
except Exception:  # noqa: BLE001
    SetJoints = None
    _HAS_SET_JOINT = False
try:
    from arm_common.msg import ArmInfo
    _HAS_ARMINFO = True
except Exception:  # noqa: BLE001
    _HAS_ARMINFO = False

from rokae_env.rokae_shm import (
    ShmChannel, ArmStruct, GripperStruct,
    MARK_ARM_IN, MARK_ARM_OUT, MARK_GRIPPER_IN, MARK_GRIPPER_OUT,
)
from rokae_env.rokae_kinematics import fk_tool_matrix_mm, fk_tool_pose_from_joints
from rokae_env.rokae_rotation import (
    base_translation_delta_to_eef,
    clip_vector_norm,
    compose_eef_rotation_delta_rpy_deg,
    compose_spatial_rotation_delta_rpy_deg,
    eef_rotation_delta_from_rpy_deg,
    eef_translation_delta_to_base,
    quaternion_wxyz_to_matrix,
    spatial_rotation_delta_from_rpy_deg,
)
from rokae_env.rokae_action_normalization import (
    CUBE_TO_BALL_V1,
    LINEAR_SCALE_CLIP_V1,
    SIGNED_RATIONAL_V1,
    SUPPORTED_NORMALIZATIONS,
    decode_action as decode_cartesian_action,
    encode_delta as encode_cartesian_delta,
)
from rokae_env.rokae_operator_log import operator_log

ARM_DOF = 7
XYZ_DOF = 3
CARTESIAN_DOF = 6
GRIPPER_THRESHOLD = 0.5
GRIPPER_OPEN = 0.0      # shmGripperIn: 0=open, 1=close (verified on the Rokae gripper)
GRIPPER_CLOSE = 1.0


def crop_resize_image(img, size, crop_fn=None):
    """Apply the task crop, then resize to the policy image size."""
    if crop_fn is not None:
        img = crop_fn(img)
    if img is None or img.size == 0:
        raise ValueError("camera crop produced an empty image")
    return cv2.resize(img, size)


def trans_matrix_to_rpy(matrix):
    """Return static XYZ rpy from a row-major homogeneous transform, matching Rokae Utils."""
    matrix = np.asarray(matrix, dtype=np.float64).reshape(4, 4)
    r00, r10, r20 = matrix[0, 0], matrix[1, 0], matrix[2, 0]
    r01, r11 = matrix[0, 1], matrix[1, 1]
    r21, r22 = matrix[2, 1], matrix[2, 2]
    pitch = np.arctan2(-r20, np.sqrt(r00 ** 2 + r10 ** 2))
    if abs(pitch) > (np.pi / 2.0 - 1e-12):
        yaw = np.arctan2(-r01, r11)
        roll = 0.0
    else:
        roll = np.arctan2(r21, r22)
        yaw = np.arctan2(r10, r00)
    return np.array([roll, pitch, yaw], dtype=np.float64)


class RokaeEnvConfig:
    """Per-task config. Subclass/override in examples/experiments/rokae_grasp/config.py."""
    CAMERAS: Dict[str, str] = {
        "head": "/head/color/image_raw/compressed",     # D405, base_0 view
        "scene": "/scene/color/image_raw/compressed",   # wrist/scene view
    }
    IMAGE_SIZE = (128, 128)                              # (w,h) fed to the policy
    IMAGE_CROP: dict[str, callable] = {}
    HOME_JOINTS_DEG = [0.0, 11.729, 0.0, 47.249, 0.0, 31.022, 0.0]  # teleop home (system init_joint_[0])
    ACTION_MODE = "delta"        # "delta", "delta_quantile", "absolute", or "cartesian_delta"
    CARTESIAN_ACTION_FRAME = "spatial_base"  # or "eef_body"
    CARTESIAN_ACTION_NORMALIZATION = LINEAR_SCALE_CLIP_V1
    ACTION_CONTRACT_VERSION = 4
    JOINT_SCALE = 0.04          # action[-1,1] -> rad/step (max ~2.3deg/step @10Hz)
    DELTA_SCALE_RAD = 0.04      # per-joint action scale for delta_quantile mode
    MAX_STEP_RAD = 0.06         # hard per-step joint clamp (safety)
    ACTION_TARGET_REFERENCE = "commanded"  # "commanded": last target + delta; "actual": current joints + delta
    EE_DELTA_SCALE_M = 0.02     # cartesian_delta action scale for x/y/z meters
    EE_MAX_STEP_M = None        # legacy; Cartesian policy has no extra vector-norm limit
    POLICY_MAX_LINEAR_SPEED_M_S = None  # legacy; no speed-derived translation limit
    # Optional online-only bound on outstanding armIn translation relative to
    # live armOut. None preserves the historical unbounded accumulation.
    POLICY_MAX_COMMAND_FEEDBACK_TRANSLATION_GAP_M = None
    POLICY_ACTION_LOG_PERIOD = 0        # 0 disables bounded policy command telemetry
    # Official Franka-style spatial rotation-vector scale. Task configs should
    # set this from their control frequency and validated angular-speed budget.
    EE_ROT_DELTA_SCALE_RAD = 0.1
    EE_MAX_ROT_STEP_RAD = 0.1
    IK_MAX_JOINT_STEP_RAD = 0.12
    # per-joint absolute limits (rad). Default = home +/- this many rad. TIGHTEN for your workspace.
    JOINT_RANGE_RAD = 1.0
    MAX_EPISODE_LENGTH = 100
    HZ = 10
    RESET_SETTLE_SEC = 2.0      # wait after reaching home before an episode starts
    RESET_EPS_RAD = 0.03        # consider "at home" when max |joint-home| < this
    RESET_TIMEOUT_SEC = 10.0    # max time for the home ramp (far start needs more)
    # home-return filter (velocity+accel stateful — like VR's lowpass.update(home,actual), NOT an EMA):
    # target is the FIXED home angle; the filter generates a smooth trapezoidal approach (no crawl).
    RESET_HOME_VEL_RAD_S = 0.8    # cruise speed toward home (rad/s)
    RESET_HOME_ACC_RAD_S2 = 2.0   # acceleration limit (rad/s^2) -> smooth start/stop (vmax/amax=ramp-up time)
    RESET_RAMP_HZ = 50            # filter update rate (Hz)
    RESET_WITH_SET_JOINT = True   # planned home via /arm/set_joint, then RL servo handoff
    RESET_WITH_SET_JOINT_FIRST_RESET_ONLY = False
    RESET_SET_JOINT_TIMEOUT_SEC = 30.0
    SERVO_ENGAGE_SEC = 2.0
    # Episode-stop barrier used before any X/A/B/reward reset can reach
    # SetJoint. Shared memory exposes positions but no joint velocities, so
    # stopped state is estimated from consecutive time-separated armOut
    # samples after ServoL-off.
    EPISODE_STOP_SETTLE_TIMEOUT_SEC = 2.0
    EPISODE_STOP_SETTLE_SAMPLE_SEC = 0.05
    EPISODE_STOP_SETTLE_REQUIRED_SAMPLES = 5
    EPISODE_STOP_MAX_JOINT_SPEED_RAD_S = 0.02
    # Match Franka's binary gripper cooldown. Unlike Franka's HTTP path, the
    # ROKAE control loop remains non-blocking while commands are suppressed.
    GRIPPER_SLEEP = 0.6
    AUTO_SWITCH_SERVO = False     # keep servo ownership outside RL by default
    SWITCH_SERVO_OFF_ON_CLOSE = False
    HUMAN_RESET_PROMPT = False  # if True, input() each reset so you can re-place the object
    DISPLAY_IMAGE = False
    # Optional task-level camera-driven transition timing.  When enabled, a
    # real transition waits for a frame newer than the selected anchor frame
    # instead of sleeping a fixed period inside step().  Other ROKAE tasks keep
    # the historical HZ pacing unless they opt in explicitly.
    CAMERA_ANCHOR = None
    CAMERA_NEW_FRAME_TIMEOUT_SEC = None
    CAMERA_MAX_AGE_SEC = None
    # placeholder reward (grasp): success if gripper CLOSED and ee lifted above home_z + this (mm)
    LIFT_REWARD_Z_MM = 50.0


class _RokaeRosNode(Node):
    """Holds camera + /arm/get_info subscriptions and the switch_servo client; spun in a thread."""

    def __init__(self, config: RokaeEnvConfig):
        super().__init__("rokae_rl_env")
        self.cfg = config
        self._lock = threading.Lock()
        self._camera_condition = threading.Condition(self._lock)
        self._imgs: Dict[str, np.ndarray] = {k: None for k in config.CAMERAS}
        self._camera_timing = {
            k: {
                "frame_counter": 0,
                "ros_stamp_ns": 0,
                "receive_monotonic_ns": 0,
            }
            for k in config.CAMERAS
        }
        self._ee_z_mm = None
        self._ee_pose_mm_deg = None

        qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                         history=HistoryPolicy.KEEP_LAST, depth=2)
        for name, topic in config.CAMERAS.items():
            compressed = topic.endswith("/compressed")
            mtype = CompressedImage if compressed else Image
            self.create_subscription(
                mtype, topic,
                (lambda m, n=name, c=compressed: self._on_img(n, m, c)), qos)

        if _HAS_ARMINFO:
            self.create_subscription(ArmInfo, "/arm/get_info", self._on_arm_info, 10)

        # Planned home and RL-only servo path. /arm/switch_servo_rl_cart is isolated for debugging,
        # independent of /arm/switch_servo and /arm/switch_servo_vla.
        self.set_joint_cli = None
        if _HAS_SET_JOINT:
            self.set_joint_cli = self.create_client(SetJoints, "/arm/set_joint")
        self.switch_servo_cli = None
        if _HAS_SWITCH_SERVO:
            self.switch_servo_cli = self.create_client(SwitchServo, "/arm/switch_servo_rl_cart")

    def _on_img(self, name, msg, compressed):
        receive_monotonic_ns = time.monotonic_ns()
        if compressed:
            img = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)
        else:
            img = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, -1)[:, :, :3]
        if img is None:
            return
        header = getattr(msg, "header", None)
        stamp = getattr(header, "stamp", None)
        ros_stamp_ns = 0
        if stamp is not None:
            ros_stamp_ns = (
                int(getattr(stamp, "sec", 0)) * 1_000_000_000
                + int(getattr(stamp, "nanosec", 0))
            )
        with self._camera_condition:
            self._imgs[name] = img
            timing = self._camera_timing[name]
            timing["frame_counter"] += 1
            timing["ros_stamp_ns"] = ros_stamp_ns
            timing["receive_monotonic_ns"] = receive_monotonic_ns
            self._camera_condition.notify_all()

    def _on_arm_info(self, msg):
        if len(msg.pose_left) >= 3:
            with self._lock:
                self._ee_z_mm = float(msg.pose_left[2])  # z in mm
                if len(msg.pose_left) >= 6:
                    self._ee_pose_mm_deg = np.asarray(msg.pose_left[:6], dtype=np.float64).copy()

    def get_camera_counter(self, camera):
        with self._lock:
            timing = self._camera_timing.get(camera)
            return 0 if timing is None else int(timing["frame_counter"])

    def _camera_snapshot_metadata(
        self,
        *,
        snapshot_monotonic_ns,
        wait_started_monotonic_ns,
        not_before_monotonic_ns,
        anchor,
        after_counter,
        timed_out,
        max_age_ns,
    ):
        cameras = OrderedDict()
        receive_values = []
        ros_values = []
        missing_cameras = []
        stale_cameras = []
        for name, timing in self._camera_timing.items():
            receive_ns = int(timing["receive_monotonic_ns"])
            ros_stamp_ns = int(timing["ros_stamp_ns"])
            if receive_ns > 0:
                receive_values.append(receive_ns)
                age_s = max(
                    0.0,
                    (snapshot_monotonic_ns - receive_ns) / 1_000_000_000.0,
                )
            else:
                age_s = None
                missing_cameras.append(name)
            if (
                max_age_ns is not None
                and receive_ns > 0
                and snapshot_monotonic_ns - receive_ns > max_age_ns
            ):
                stale_cameras.append(name)
            if ros_stamp_ns > 0:
                ros_values.append(ros_stamp_ns)
            cameras[name] = {
                "frame_counter": int(timing["frame_counter"]),
                "ros_stamp_ns": ros_stamp_ns,
                "receive_monotonic_ns": receive_ns,
                "age_s": age_s,
            }

        receive_skew_s = (
            (max(receive_values) - min(receive_values)) / 1_000_000_000.0
            if len(receive_values) == len(cameras) and receive_values
            else None
        )
        ros_stamp_skew_s = (
            (max(ros_values) - min(ros_values)) / 1_000_000_000.0
            if len(ros_values) == len(cameras) and ros_values
            else None
        )
        anchor_counter = (
            None
            if anchor is None or anchor not in cameras
            else cameras[anchor]["frame_counter"]
        )
        anchor_advanced = bool(
            anchor is None
            or after_counter is None
            or (
                anchor_counter is not None
                and anchor_counter > int(after_counter)
            )
        )
        deadline_lateness_s = (
            None
            if not_before_monotonic_ns is None
            else (
                snapshot_monotonic_ns - not_before_monotonic_ns
            )
            / 1_000_000_000.0
        )
        return {
            "anchor": anchor,
            "anchor_after_counter": (
                None if after_counter is None else int(after_counter)
            ),
            "anchor_frame_counter": anchor_counter,
            "anchor_advanced": anchor_advanced,
            "snapshot_monotonic_ns": int(snapshot_monotonic_ns),
            "wait_started_monotonic_ns": int(wait_started_monotonic_ns),
            "not_before_monotonic_ns": (
                None
                if not_before_monotonic_ns is None
                else int(not_before_monotonic_ns)
            ),
            "deadline_reached": bool(
                not_before_monotonic_ns is None
                or snapshot_monotonic_ns >= not_before_monotonic_ns
            ),
            "deadline_lateness_s": deadline_lateness_s,
            "wait_started_after_deadline_s": (
                None
                if not_before_monotonic_ns is None
                else max(
                    0.0,
                    (
                        wait_started_monotonic_ns
                        - not_before_monotonic_ns
                    )
                    / 1_000_000_000.0,
                )
            ),
            "wait_duration_s": (
                snapshot_monotonic_ns - wait_started_monotonic_ns
            )
            / 1_000_000_000.0,
            "receive_skew_s": receive_skew_s,
            "ros_stamp_skew_s": ros_stamp_skew_s,
            "max_age_s": (
                None
                if max_age_ns is None
                else max_age_ns / 1_000_000_000.0
            ),
            "missing_cameras": missing_cameras,
            "stale_cameras": stale_cameras,
            "timed_out": bool(timed_out),
            "fresh": not bool(timed_out),
            "cameras": cameras,
        }

    def get_image_snapshot(
        self,
        size,
        *,
        anchor=None,
        after_counter=None,
        not_before_monotonic_ns=None,
        timeout_sec=0.0,
        max_age_sec=None,
    ):
        """Return one atomic three-camera snapshot plus timing provenance.

        When ``not_before_monotonic_ns`` is provided, camera callbacks continue
        replacing the buffered images until that absolute transition deadline;
        the latest atomic three-camera snapshot is copied only at or after the
        deadline. When ``anchor`` and ``after_counter`` are provided, the
        anchor must have advanced since the preceding observation. All cameras
        must also be newer than ``max_age_sec`` when enabled. A timeout returns
        ``(None, metadata)`` so callers never train on a stale transition.
        """
        wait_started_ns = time.monotonic_ns()
        timeout_sec = max(0.0, float(timeout_sec or 0.0))
        deadline_ns = wait_started_ns + int(timeout_sec * 1_000_000_000)
        not_before_ns = (
            None
            if not_before_monotonic_ns is None
            else int(not_before_monotonic_ns)
        )
        max_age_ns = (
            None
            if max_age_sec is None
            else int(float(max_age_sec) * 1_000_000_000)
        )

        raw_images = None
        metadata = None
        with self._camera_condition:
            while True:
                now_ns = time.monotonic_ns()
                all_present = all(
                    image is not None for image in self._imgs.values()
                )
                anchor_ready = True
                if anchor is not None and after_counter is not None:
                    anchor_ready = (
                        anchor in self._camera_timing
                        and self._camera_timing[anchor]["frame_counter"]
                        > int(after_counter)
                    )
                ages_ready = True
                if max_age_ns is not None:
                    ages_ready = all(
                        int(timing["receive_monotonic_ns"]) > 0
                        and now_ns - int(timing["receive_monotonic_ns"])
                        <= max_age_ns
                        for timing in self._camera_timing.values()
                    )
                transition_deadline_ready = bool(
                    not_before_ns is None or now_ns >= not_before_ns
                )

                if (
                    all_present
                    and anchor_ready
                    and ages_ready
                    and transition_deadline_ready
                ):
                    raw_images = OrderedDict(
                        (name, image.copy())
                        for name, image in self._imgs.items()
                    )
                    metadata = self._camera_snapshot_metadata(
                        snapshot_monotonic_ns=now_ns,
                        wait_started_monotonic_ns=wait_started_ns,
                        not_before_monotonic_ns=not_before_ns,
                        anchor=anchor,
                        after_counter=after_counter,
                        timed_out=False,
                        max_age_ns=max_age_ns,
                    )
                    break

                if timeout_sec <= 0.0 or now_ns >= deadline_ns:
                    metadata = self._camera_snapshot_metadata(
                        snapshot_monotonic_ns=now_ns,
                        wait_started_monotonic_ns=wait_started_ns,
                        not_before_monotonic_ns=not_before_ns,
                        anchor=anchor,
                        after_counter=after_counter,
                        timed_out=True,
                        max_age_ns=max_age_ns,
                    )
                    break

                next_wakeup_ns = deadline_ns
                if not_before_ns is not None and now_ns < not_before_ns:
                    next_wakeup_ns = min(next_wakeup_ns, not_before_ns)
                remaining_sec = max(
                    0.0, (next_wakeup_ns - now_ns) / 1_000_000_000.0
                )
                self._camera_condition.wait(timeout=remaining_sec)

        if raw_images is None:
            return None, metadata

        image_crop = getattr(self.cfg, "IMAGE_CROP", {}) or {}
        resized = OrderedDict(
            (
                name,
                crop_resize_image(
                    image, size, image_crop.get(name)
                ),
            )
            for name, image in raw_images.items()
        )
        return resized, metadata

    def get_images_resized(self, size):
        images, _ = self.get_image_snapshot(size)
        return images

    def get_raw_images(self):
        with self._lock:
            if any(img is None for img in self._imgs.values()):
                return None
            return OrderedDict((k, img.copy()) for k, img in self._imgs.items())

    def get_ee_z_mm(self):
        with self._lock:
            return self._ee_z_mm

    def get_ee_pose_mm_deg(self):
        with self._lock:
            if self._ee_pose_mm_deg is None:
                return None
            return self._ee_pose_mm_deg.copy()


class RokaeEnv(gym.Env):
    def __init__(self, config: RokaeEnvConfig = None, fake_env=False, save_video=False):
        self.config = config or RokaeEnvConfig()
        c = self.config
        self.hz = c.HZ
        self.max_episode_length = c.MAX_EPISODE_LENGTH
        self.curr_path_length = 0

        self.home_rad = np.radians(np.asarray(c.HOME_JOINTS_DEG, dtype=np.float64))
        self.joint_range_rad = self._coerce_joint_range_rad(c.JOINT_RANGE_RAD)
        self.delta_scale_rad = self._coerce_arm_vector(
            getattr(c, "DELTA_SCALE_RAD", c.JOINT_SCALE),
            "DELTA_SCALE_RAD",
        )
        self.ee_delta_scale_m = self._coerce_xyz_vector(
            getattr(c, "EE_DELTA_SCALE_M", 0.02),
            "EE_DELTA_SCALE_M",
        )
        self.ee_rot_delta_scale_rad = self._coerce_positive_scalar(
            getattr(c, "EE_ROT_DELTA_SCALE_RAD", 0.1),
            "EE_ROT_DELTA_SCALE_RAD",
        )
        self.ee_max_rot_step_rad = self._coerce_positive_scalar(
            getattr(c, "EE_MAX_ROT_STEP_RAD", self.ee_rot_delta_scale_rad),
            "EE_MAX_ROT_STEP_RAD",
        )
        self.cartesian_action_frame = str(
            getattr(c, "CARTESIAN_ACTION_FRAME", "spatial_base")
        ).strip().lower()
        if self.cartesian_action_frame not in ("spatial_base", "eef_body"):
            raise ValueError(
                "CARTESIAN_ACTION_FRAME must be 'spatial_base' or 'eef_body', "
                f"got {self.cartesian_action_frame!r}"
            )
        self.cartesian_action_normalization = str(
            getattr(
                c,
                "CARTESIAN_ACTION_NORMALIZATION",
                LINEAR_SCALE_CLIP_V1,
            )
        ).strip().lower()
        if (
            self.cartesian_action_normalization
            not in SUPPORTED_NORMALIZATIONS
        ):
            raise ValueError(
                "unsupported CARTESIAN_ACTION_NORMALIZATION "
                f"{self.cartesian_action_normalization!r}; expected one of "
                f"{sorted(SUPPORTED_NORMALIZATIONS)}"
            )
        self.action_contract_version = int(
            getattr(c, "ACTION_CONTRACT_VERSION", 4)
        )
        self.ee_translation_max_norm_m = self._coerce_optional_positive_scalar(
            getattr(c, "EE_TRANSLATION_MAX_NORM_M", None),
            "EE_TRANSLATION_MAX_NORM_M",
        )
        self.ee_rotation_max_norm_rad = self._coerce_optional_positive_scalar(
            getattr(c, "EE_ROTATION_MAX_NORM_RAD", None),
            "EE_ROTATION_MAX_NORM_RAD",
        )
        self.gripper_sleep = self._coerce_positive_scalar(
            getattr(c, "GRIPPER_SLEEP", 0.6),
            "GRIPPER_SLEEP",
        )
        self.policy_max_command_feedback_translation_gap_m = (
            self._coerce_optional_positive_scalar(
                getattr(
                    c,
                    "POLICY_MAX_COMMAND_FEEDBACK_TRANSLATION_GAP_M",
                    None,
                ),
                "POLICY_MAX_COMMAND_FEEDBACK_TRANSLATION_GAP_M",
            )
        )
        self.policy_max_linear_speed_m_s = (
            self._coerce_optional_positive_scalar(
                getattr(c, "POLICY_MAX_LINEAR_SPEED_M_S", None),
                "POLICY_MAX_LINEAR_SPEED_M_S",
            )
        )
        self.camera_anchor = getattr(c, "CAMERA_ANCHOR", None)
        if self.camera_anchor is not None:
            self.camera_anchor = str(self.camera_anchor)
            if self.camera_anchor not in c.CAMERAS:
                raise ValueError(
                    f"CAMERA_ANCHOR={self.camera_anchor!r} is not present in "
                    f"CAMERAS={tuple(c.CAMERAS)}"
                )
        self.camera_new_frame_timeout_sec = self._coerce_optional_positive_scalar(
            getattr(c, "CAMERA_NEW_FRAME_TIMEOUT_SEC", None),
            "CAMERA_NEW_FRAME_TIMEOUT_SEC",
        )
        self.camera_max_age_sec = self._coerce_optional_positive_scalar(
            getattr(c, "CAMERA_MAX_AGE_SEC", None),
            "CAMERA_MAX_AGE_SEC",
        )
        if (
            self.camera_anchor is not None
            and self.camera_new_frame_timeout_sec is None
        ):
            raise ValueError(
                "CAMERA_NEW_FRAME_TIMEOUT_SEC must be set when CAMERA_ANCHOR "
                "is enabled"
            )
        self.joint_low = self.home_rad - self.joint_range_rad
        self.joint_high = self.home_rad + self.joint_range_rad

        action_dim = CARTESIAN_DOF + 1 if self._action_mode() == "cartesian_delta" else ARM_DOF + 1
        self.action_space = gym.spaces.Box(-1.0, 1.0, shape=(action_dim,), dtype=np.float32)
        state_space = {
            "gripper_pose": gym.spaces.Box(-1.0, 1.0, shape=(1,)),
        }
        if self._action_mode() == "cartesian_delta":
            state_space["tcp_pose"] = gym.spaces.Box(
                -np.inf, np.inf, shape=(CARTESIAN_DOF,)
            )
        else:
            state_space["joint_pos"] = gym.spaces.Box(
                -np.inf, np.inf, shape=(ARM_DOF,)
            )
        self.observation_space = gym.spaces.Dict({
            "state": gym.spaces.Dict(state_space),
            "images": gym.spaces.Dict({
                k: gym.spaces.Box(0, 255, shape=(c.IMAGE_SIZE[1], c.IMAGE_SIZE[0], 3), dtype=np.uint8)
                for k in c.CAMERAS
            }),
        })

        self._grip_cmd = GRIPPER_OPEN
        self.last_gripper_act = float("-inf")
        self._home_z_mm = None
        self._last_joint_target = None
        # Cartesian transition endpoint sampled beside the previous camera
        # anchor.  Held-LB RemoteHil may keep writing armIn while Python is
        # between step_passive() calls, so the next human action must start
        # here instead of from a new armIn read at function entry.
        self._last_cartesian_transition_command_mm_deg = None
        self._last_step_debug = None
        self._policy_step_count = 0
        self._episode_policy_step_count = 0
        self._human_reset_ready_waiter = None
        self._episode_stop_writer_release_waiter = None
        # None means this process has not yet confirmed the controller state.
        self._rl_servo_enabled = None
        self._last_camera_timing = None
        self._last_observation = None

        if fake_env:
            self.arm_in = self.arm_out = self.grip_in = self.grip_out = None
            self.node = None
            return

        # shm channels
        self.arm_in = ShmChannel(MARK_ARM_IN, ArmStruct)
        self.arm_out = ShmChannel(MARK_ARM_OUT, ArmStruct)
        self.grip_in = ShmChannel(MARK_GRIPPER_IN, GripperStruct)
        self.grip_out = ShmChannel(MARK_GRIPPER_OUT, GripperStruct)

        if not rclpy.ok():
            rclpy.init()
        self.node = _RokaeRosNode(self.config)
        self._spin = threading.Thread(target=rclpy.spin, args=(self.node,), daemon=True)
        self._spin.start()

        if bool(getattr(c, "AUTO_SWITCH_SERVO", False)):
            self._engage_servo()
        else:
            self._write_joint_target(self._cur_joints())
            if bool(getattr(c, "RESET_WITH_SET_JOINT", True)):
                print("[RokaeEnv] reset-controlled servo mode: constructor leaves RL servo off; "
                      "reset() will call /arm/set_joint then /arm/switch_servo_rl_cart before inference.")
            else:
                print("[RokaeEnv] manual servo mode: not calling /arm/switch_servo_rl_cart. "
                      "Switch servo manually before step/reset.")
        print(f"[RokaeEnv] ready (action_mode={getattr(c, 'ACTION_MODE', 'delta')}).")

    # ───────── helpers ─────────
    @staticmethod
    def _coerce_joint_range_rad(value):
        return RokaeEnv._coerce_arm_vector(value, "JOINT_RANGE_RAD")

    @staticmethod
    def _coerce_arm_vector(value, name):
        arr = np.asarray(value, dtype=np.float64)
        if arr.ndim == 0:
            return np.full(ARM_DOF, float(arr), dtype=np.float64)
        arr = arr.reshape(-1)
        if arr.shape != (ARM_DOF,):
            raise ValueError(f"{name} must be scalar or length {ARM_DOF}, got shape {arr.shape}")
        return arr

    @staticmethod
    def _coerce_xyz_vector(value, name):
        arr = np.asarray(value, dtype=np.float64)
        if arr.ndim == 0:
            return np.full(XYZ_DOF, float(arr), dtype=np.float64)
        arr = arr.reshape(-1)
        if arr.shape != (XYZ_DOF,):
            raise ValueError(f"{name} must be scalar or length {XYZ_DOF}, got shape {arr.shape}")
        return arr

    @staticmethod
    def _coerce_positive_scalar(value, name):
        scalar = float(value)
        if not np.isfinite(scalar) or scalar <= 0.0:
            raise ValueError(f"{name} must be finite and positive, got {value!r}")
        return scalar

    @staticmethod
    def _coerce_optional_positive_scalar(value, name):
        if value is None:
            return None
        return RokaeEnv._coerce_positive_scalar(value, name)

    @staticmethod
    def _limit_translation_command_feedback_gap(
        command_position_m,
        feedback_position_m,
        requested_delta_m,
        max_gap_m,
    ):
        """Limit new command lead without snapping an existing command backward.

        The returned delta is always the requested delta multiplied by an
        alpha in [0, 1]. If the existing command is already at/outside the
        limit, it is held until feedback catches up.
        """
        command_position_m = np.asarray(command_position_m, dtype=np.float64).reshape(
            XYZ_DOF
        )
        feedback_position_m = np.asarray(
            feedback_position_m, dtype=np.float64
        ).reshape(XYZ_DOF)
        requested_delta_m = np.asarray(requested_delta_m, dtype=np.float64).reshape(
            XYZ_DOF
        )
        lead_before = command_position_m - feedback_position_m
        gap_before_m = float(np.linalg.norm(lead_before))
        gap_proposed_m = float(np.linalg.norm(lead_before + requested_delta_m))
        if max_gap_m is None:
            return requested_delta_m.copy(), False, gap_before_m, gap_proposed_m, gap_proposed_m

        max_gap_m = RokaeEnv._coerce_positive_scalar(max_gap_m, "max_gap_m")
        tolerance = max(1e-12, max_gap_m * 1e-12)
        delta_norm_sq = float(np.dot(requested_delta_m, requested_delta_m))
        if delta_norm_sq <= np.finfo(np.float64).eps:
            return requested_delta_m.copy(), False, gap_before_m, gap_proposed_m, gap_before_m

        if gap_before_m >= max_gap_m - tolerance:
            return (
                np.zeros(XYZ_DOF, dtype=np.float64),
                True,
                gap_before_m,
                gap_proposed_m,
                gap_before_m,
            )
        if gap_proposed_m <= max_gap_m + tolerance:
            return requested_delta_m.copy(), False, gap_before_m, gap_proposed_m, gap_proposed_m

        # Solve ||lead_before + alpha * requested_delta|| = max_gap for
        # alpha, then keep the largest root on this forward command segment.
        linear = 2.0 * float(np.dot(lead_before, requested_delta_m))
        constant = float(np.dot(lead_before, lead_before) - max_gap_m**2)
        discriminant = max(0.0, linear**2 - 4.0 * delta_norm_sq * constant)
        sqrt_discriminant = float(np.sqrt(discriminant))
        roots = (
            (-linear - sqrt_discriminant) / (2.0 * delta_norm_sq),
            (-linear + sqrt_discriminant) / (2.0 * delta_norm_sq),
        )
        valid_roots = [root for root in roots if -tolerance <= root <= 1.0 + tolerance]
        alpha = float(np.clip(max(valid_roots, default=0.0), 0.0, 1.0))
        applied_delta_m = requested_delta_m * alpha
        gap_applied_m = float(np.linalg.norm(lead_before + applied_delta_m))
        return applied_delta_m, True, gap_before_m, gap_proposed_m, gap_applied_m

    @staticmethod
    def _runtime_action_rewrite_metadata(
        *,
        translation_speed_limited,
        rotation_delta_clipped,
        translation_command_feedback_gap_limited,
    ):
        reasons = []
        if translation_speed_limited:
            reasons.append("translation_speed_limited")
        if rotation_delta_clipped:
            reasons.append("rotation_delta_clipped")
        if translation_command_feedback_gap_limited:
            reasons.append("translation_command_feedback_gap_limited")
        metadata = {"runtime_action_rewrite_reasons": reasons}
        if reasons:
            metadata.update(
                {
                    "skip_replay_transition": True,
                    "record_skipped_transition": True,
                    "skip_replay_reason": "runtime_action_rewrite",
                }
            )
        return metadata

    def _action_mode(self):
        mode = str(getattr(self.config, "ACTION_MODE", "delta")).lower()
        if mode not in ("delta", "delta_quantile", "absolute", "cartesian_delta"):
            raise ValueError(
                "ACTION_MODE must be 'delta', 'delta_quantile', 'absolute', or 'cartesian_delta', "
                f"got {self.config.ACTION_MODE!r}"
            )
        return mode

    def _gripper_action_index(self, mode=None):
        return CARTESIAN_DOF if (mode or self._action_mode()) == "cartesian_delta" else ARM_DOF

    def _delta_action_scale(self, mode=None):
        mode = mode or self._action_mode()
        if mode == "delta_quantile":
            return self.delta_scale_rad
        return np.full(ARM_DOF, float(self.config.JOINT_SCALE), dtype=np.float64)

    def _translation_action_parameter(self):
        if self.cartesian_action_normalization == CUBE_TO_BALL_V1:
            value = getattr(
                self,
                "ee_translation_max_norm_m",
                getattr(self.config, "EE_TRANSLATION_MAX_NORM_M", None),
            )
            if value is None:
                raise ValueError(
                    "cube-to-ball translation requires "
                    "EE_TRANSLATION_MAX_NORM_M"
                )
            return self._coerce_positive_scalar(
                value, "EE_TRANSLATION_MAX_NORM_M"
            )
        return self.ee_delta_scale_m

    def _rotation_action_parameter(self):
        if self.cartesian_action_normalization == CUBE_TO_BALL_V1:
            value = getattr(
                self,
                "ee_rotation_max_norm_rad",
                getattr(self.config, "EE_ROTATION_MAX_NORM_RAD", None),
            )
            if value is None:
                raise ValueError(
                    "cube-to-ball rotation requires EE_ROTATION_MAX_NORM_RAD"
                )
            return self._coerce_positive_scalar(
                value, "EE_ROTATION_MAX_NORM_RAD"
            )
        return self.ee_rot_delta_scale_rad

    def _cartesian_intervention_label_metadata(
        self,
        translation_delta_m,
        rotation_delta_rad,
        *,
        gripper_action,
    ):
        translation_delta_m = np.asarray(
            translation_delta_m, dtype=np.float64
        ).reshape(XYZ_DOF)
        rotation_delta_rad = np.asarray(
            rotation_delta_rad, dtype=np.float64
        ).reshape(XYZ_DOF)
        if not np.all(np.isfinite(translation_delta_m)) or not np.all(
            np.isfinite(rotation_delta_rad)
        ):
            raise ValueError("Cartesian intervention delta must be finite")

        translation_norm_m = float(np.linalg.norm(translation_delta_m))
        rotation_norm_rad = float(np.linalg.norm(rotation_delta_rad))
        metadata = {
            "external_translation_delta_action_frame_m": (
                translation_delta_m.astype(np.float32)
            ),
            "external_rotation_delta_rotvec_rad": (
                rotation_delta_rad.astype(np.float32)
            ),
            "external_translation_delta_norm_m": translation_norm_m,
            "external_rotation_delta_norm_rad": rotation_norm_rad,
        }

        if self.cartesian_action_normalization == CUBE_TO_BALL_V1:
            translation_max = self._translation_action_parameter()
            rotation_max = self._rotation_action_parameter()
            translation_valid = translation_norm_m <= translation_max
            rotation_valid = rotation_norm_rad <= rotation_max
            action_label_valid = bool(translation_valid and rotation_valid)
            metadata.update(
                {
                    "action_label_valid": action_label_valid,
                    "intervention_action_out_of_contract": (
                        not action_label_valid
                    ),
                }
            )
            if not action_label_valid:
                metadata.update(
                    {
                        "skip_replay_transition": True,
                        "record_skipped_transition": True,
                        "skip_replay_reason": (
                            "intervention_action_out_of_contract"
                        ),
                    }
                )
                return metadata

            recovered_action = np.concatenate(
                (
                    encode_cartesian_delta(
                        translation_delta_m,
                        translation_max,
                        self.cartesian_action_normalization,
                    ),
                    encode_cartesian_delta(
                        rotation_delta_rad,
                        rotation_max,
                        self.cartesian_action_normalization,
                    ),
                    [float(gripper_action)],
                )
            ).astype(np.float32)
            metadata["recovered_action"] = recovered_action
            metadata["intervention_action_unclipped"] = (
                recovered_action.copy()
            )
            return metadata

        translation = encode_cartesian_delta(
            translation_delta_m,
            self._translation_action_parameter(),
            self.cartesian_action_normalization,
        )
        rotation = encode_cartesian_delta(
            rotation_delta_rad,
            self._rotation_action_parameter(),
            self.cartesian_action_normalization,
        )
        recovered_action = np.concatenate(
            (translation, rotation, [float(gripper_action)])
        ).astype(np.float32)
        metadata.update(
            {
                "action_label_valid": True,
                "intervention_action_out_of_contract": False,
                "recovered_action": recovered_action,
                "intervention_action_unclipped": recovered_action.copy(),
            }
        )
        return metadata

    def _cur_joints(self):
        return np.asarray(self.arm_out.read().left_arm_joints[:ARM_DOF], dtype=np.float64)

    def set_human_reset_ready_waiter(self, waiter):
        """Install a controller-backed replacement for the blocking Enter prompt."""
        if waiter is not None and not callable(waiter):
            raise TypeError("human reset ready waiter must be callable or None")
        self._human_reset_ready_waiter = waiter

    def set_episode_stop_writer_release_waiter(self, waiter):
        """Wait for an external armIn writer only after ServoL is disabled."""
        if waiter is not None and not callable(waiter):
            raise TypeError(
                "episode stop writer release waiter must be callable or None"
            )
        self._episode_stop_writer_release_waiter = waiter

    def joint_target_to_action(self, target, *, gripper_action=None):
        """Encode an absolute joint target using this env's current action convention."""
        target = np.asarray(target, dtype=np.float64).reshape(ARM_DOF)
        mode = self._action_mode()
        action_shape = getattr(getattr(self, "action_space", None), "shape", None)
        if action_shape is None:
            action_shape = (CARTESIAN_DOF + 1,) if mode == "cartesian_delta" else (ARM_DOF + 1,)
        a = np.zeros(action_shape, dtype=np.float32)
        if mode == "cartesian_delta":
            cur_pos, cur_quat = fk_tool_pose_from_joints(
                self._cur_joints()
            )
            target_pos, _ = fk_tool_pose_from_joints(target)
            delta_m = target_pos - cur_pos
            if self.cartesian_action_frame == "eef_body":
                delta_m = quaternion_wxyz_to_matrix(cur_quat).T @ delta_m
            a[:XYZ_DOF] = np.clip(
                encode_cartesian_delta(
                    delta_m,
                    self._translation_action_parameter(),
                    self.cartesian_action_normalization,
                ),
                -1.0,
                1.0,
            )
        elif mode == "absolute":
            target = np.clip(target, self.joint_low, self.joint_high)
            a[:ARM_DOF] = np.clip((target - self.home_rad) / self.joint_range_rad, -1.0, 1.0)
        else:
            cur = self._cur_joints()
            a[:ARM_DOF] = np.clip((target - cur) / self._delta_action_scale(), -1.0, 1.0)
        if gripper_action is None:
            grip_cmd = float(getattr(self, "_grip_cmd", GRIPPER_OPEN))
            gripper_action = 1.0 if grip_cmd < GRIPPER_THRESHOLD else -1.0
        a[self._gripper_action_index(mode)] = np.float32(np.clip(float(gripper_action), -1.0, 1.0))
        return a

    def ee_delta_to_action(self, delta_m, *, rotation_delta_rad=None, gripper_action=None):
        """Encode xyz+rotvec in this task's active Cartesian action frame."""
        delta_m = np.asarray(delta_m, dtype=np.float64).reshape(XYZ_DOF)
        action_shape = getattr(getattr(self, "action_space", None), "shape", None)
        if action_shape is None:
            action_shape = (CARTESIAN_DOF + 1,)
        a = np.zeros(action_shape, dtype=np.float32)
        a[:XYZ_DOF] = np.clip(
            encode_cartesian_delta(
                delta_m,
                self._translation_action_parameter(),
                self.cartesian_action_normalization,
            ),
            -1.0,
            1.0,
        )
        if rotation_delta_rad is not None:
            rotation_delta, _ = clip_vector_norm(
                rotation_delta_rad, self.ee_max_rot_step_rad
            )
            a[XYZ_DOF:CARTESIAN_DOF] = np.clip(
                encode_cartesian_delta(
                    rotation_delta,
                    self._rotation_action_parameter(),
                    self.cartesian_action_normalization,
                ),
                -1.0,
                1.0,
            )
        if gripper_action is None:
            grip_cmd = float(getattr(self, "_grip_cmd", GRIPPER_OPEN))
            gripper_action = 1.0 if grip_cmd < GRIPPER_THRESHOLD else -1.0
        a[CARTESIAN_DOF] = np.float32(np.clip(float(gripper_action), -1.0, 1.0))
        return a

    def joint_delta_to_action(self, delta, *, gripper_action=None):
        """Encode a small target delta from the measured current joints."""
        delta = np.asarray(delta, dtype=np.float64).reshape(ARM_DOF)
        target = self._cur_joints() + delta
        return self.joint_target_to_action(target, gripper_action=gripper_action)

    def hold_action(self, *, gripper_action=None):
        """Return an action that keeps the measured current joints in the active action mode."""
        if self._action_mode() == "cartesian_delta":
            return self.ee_delta_to_action(np.zeros(XYZ_DOF, dtype=np.float64), gripper_action=gripper_action)
        return self.joint_target_to_action(self._cur_joints(), gripper_action=gripper_action)

    def _write_joint_target(self, target):
        try:
            cmd = self.arm_in.read()
        except Exception:  # noqa: BLE001
            cmd = ArmStruct()
        for i in range(ARM_DOF):
            cmd.left_arm_joints[i] = float(target[i])
        self.arm_in.set(cmd)

    def _read_joint_target(self):
        return np.asarray(self.arm_in.read().left_arm_joints[:ARM_DOF], dtype=np.float64)

    def _read_cart_target(self):
        try:
            return np.asarray(
                self.arm_in.read().left_arm_cart[:CARTESIAN_DOF],
                dtype=np.float64,
            )
        except (AttributeError, OSError):
            return np.full(CARTESIAN_DOF, np.nan, dtype=np.float64)

    def _read_cart_feedback(self):
        try:
            return np.asarray(
                self.arm_out.read().left_arm_cart[:CARTESIAN_DOF],
                dtype=np.float64,
            )
        except (AttributeError, OSError):
            return np.full(CARTESIAN_DOF, np.nan, dtype=np.float64)

    def _cur_cart_pose_mm_deg(self):
        if self.node is not None and hasattr(self.node, "get_ee_pose_mm_deg"):
            pose = self.node.get_ee_pose_mm_deg()
            if pose is not None:
                return np.asarray(pose, dtype=np.float64).reshape(6)
        tf_mm = fk_tool_matrix_mm(self._cur_joints())
        return np.concatenate([tf_mm[:3, 3], np.degrees(trans_matrix_to_rpy(tf_mm))]).astype(np.float64)

    def _write_cart_target(self, target):
        target = np.asarray(target, dtype=np.float64).reshape(6)
        try:
            cmd = self.arm_in.read()
        except Exception:  # noqa: BLE001
            cmd = ArmStruct()
        for i in range(6):
            cmd.left_arm_cart[i] = float(target[i])
        self.arm_in.set(cmd)

    def _sync_joint_target_to_actual(self, reason: str, *, samples=1, sample_dt=0.02):
        """Publish the current measured joints to shmArmIn and read back the published target.

        This prevents the RL servo from consuming an old shm target when it takes ownership after a
        planned /arm/set_joint home move.
        """
        samples = max(1, int(samples))
        published = None
        actual = None
        for i in range(samples):
            actual = self._cur_joints()
            self._write_joint_target(actual)
            published = self._read_joint_target()
            self._last_joint_target = published.copy()
            if sample_dt > 0 and i + 1 < samples:
                time.sleep(sample_dt)
        err = float(np.max(np.abs(published - actual))) if published is not None else float("nan")
        print(f"[RokaeEnv] synced shmArmIn from current joints ({reason}); "
              f"readback max_err={err:.6f} rad")
        return published

    def _write_gripper(self, value):
        g = GripperStruct()
        g.gripper[0] = float(value)
        g.gripper[1] = 0.0
        self.grip_in.set(g)
        self._grip_cmd = float(value)
        self.last_gripper_act = time.monotonic()

    def _apply_gripper_action(self, action):
        """Apply Franka-style ternary gripper semantics to ROKAE shared memory.

        Policy -1 requests close, +1 requests open, and values between the
        +/-0.5 thresholds hold the current command.  A request is written only
        when live gripperOut differs from the requested binary state and the
        non-blocking cooldown has elapsed.
        """
        action = float(action)
        if action <= -GRIPPER_THRESHOLD:
            desired_command = GRIPPER_CLOSE
            normalized_action = -1.0
        elif action >= GRIPPER_THRESHOLD:
            desired_command = GRIPPER_OPEN
            normalized_action = 1.0
        else:
            return np.float32(0.0)

        feedback = float(self.grip_out.read().gripper[0])
        if not np.isfinite(feedback):
            raise RuntimeError("non-finite gripperOut feedback")
        feedback_is_closed = feedback >= GRIPPER_THRESHOLD
        desired_is_closed = desired_command >= GRIPPER_THRESHOLD
        if feedback_is_closed == desired_is_closed:
            return np.float32(normalized_action)

        if time.monotonic() - self.last_gripper_act < self.gripper_sleep:
            return np.float32(normalized_action)

        self._write_gripper(desired_command)
        return np.float32(normalized_action)

    def _call_service(self, cli, req, name: str, *, wait_timeout=10.0, timeout=10.0):
        if cli is None:
            print(f"[RokaeEnv][WARN] {name} client unavailable."); return None
        if not cli.wait_for_service(timeout_sec=wait_timeout):
            print(f"[RokaeEnv][WARN] {name} not available."); return None
        fut = cli.call_async(req)
        t0 = time.time()
        while not fut.done() and time.time() - t0 < timeout:
            time.sleep(0.02)
        if not fut.done():
            print(f"[RokaeEnv][WARN] {name} call timed out."); return None
        try:
            return fut.result()
        except Exception as exc:  # noqa: BLE001
            print(f"[RokaeEnv][WARN] {name} call failed: {exc}"); return None

    def _switch_servo(self, on: bool) -> bool:
        """Call /arm/switch_servo_rl_cart and return the real success flag."""
        cli = getattr(self.node, "switch_servo_cli", None)
        if cli is None:
            print("[RokaeEnv][WARN] arm_common.srv not importable — engage servo manually."); return False
        req = SwitchServo.Request(); req.servo_mode = on
        res = self._call_service(cli, req, "/arm/switch_servo_rl_cart", timeout=10.0)
        if res is None:
            return False
        ok = bool(getattr(res, "success", False))
        if ok:
            self._rl_servo_enabled = bool(on)
        print(f"[RokaeEnv] switch_servo_rl_cart(servo_mode={on}) -> success={ok} "
              f"msg='{getattr(res, 'message', '')}'")
        return ok

    def _engage_servo(self):
        # hold current pose in shmArmIn BEFORE switching so the servo doesn't yank to a stale value
        self._write_joint_target(self._cur_joints())
        self._switch_servo(False)               # clean-reset any stale servo/RtCommand mode first
        time.sleep(0.3)
        if not self._switch_servo(True):        # engage the RL servo, checking the result
            print("[RokaeEnv][WARN] servo engage FAILED — arm will NOT follow shmArmIn. "
                  "Check the arm driver terminal (setRtNetworkTolerance / motion control mode error).")
        time.sleep(self.config.SERVO_ENGAGE_SEC)
        self._write_joint_target(self._cur_joints())

    def _home_with_set_joint(self) -> bool:
        """Move home with /arm/set_joint, then hand shmArmIn ownership to the RL servo.

        This mirrors the safer VLA startup: planned joint move first, then servo/inference.
        If any critical step fails, return False so reset() can abort before model actions run.
        """
        home_deg = list(getattr(self.config, "HOME_JOINTS_DEG", []))
        if len(home_deg) != ARM_DOF:
            print(f"[RokaeEnv][WARN] HOME_JOINTS_DEG must have {ARM_DOF} values, got {len(home_deg)}.")
            return False

        before_joints_deg = np.degrees(self._cur_joints())
        before_cart_feedback = self._read_cart_feedback()
        before_cart_command = self._read_cart_target()
        operator_log(
            "ACTOR",
            "HOME",
            "phase=before_servo_off\n"
            f"actual_joints_deg={np.array2string(before_joints_deg, precision=3)}\n"
            f"home_joint_target_deg={np.array2string(np.asarray(home_deg), precision=3)}\n"
            f"armOut_cart_feedback_mm_deg={np.array2string(before_cart_feedback, precision=2)}\n"
            f"armIn_servoL_command_mm_deg={np.array2string(before_cart_command, precision=2)}",
        )

        # Always execute the complete Home ownership sequence, even when the
        # episode-boundary safety barrier already disabled ServoL.  Repeating
        # the idempotent off request makes X explicitly own off -> SetJoint ->
        # on and prevents assumptions about controller state.
        if not self._switch_servo(False):
            print("[RokaeEnv][WARN] refusing set_joint home because RL servo did not switch off.")
            return False

        cli = getattr(self.node, "set_joint_cli", None)
        if cli is None:
            print("[RokaeEnv][WARN] arm_common.srv.SetJoints not importable — cannot use /arm/set_joint.")
            return False
        req = SetJoints.Request()
        req.key = 0
        req.start = True
        # /arm/set_joint expects degrees; the arm driver converts to radians internally.
        req.joints_left = [float(d) for d in home_deg]
        req.joints_right = [0.0] * ARM_DOF
        req.zone = 0.0
        print(f"[RokaeEnv] homing to {req.joints_left} deg via /arm/set_joint ...")
        res = self._call_service(
            cli,
            req,
            "/arm/set_joint",
            wait_timeout=10.0,
            timeout=float(getattr(self.config, "RESET_SET_JOINT_TIMEOUT_SEC", 30.0)),
        )
        if res is None:
            return False
        ok = bool(getattr(res, "success", False))
        print(f"[RokaeEnv] set_joint home -> success={ok} msg='{getattr(res, 'message', '')}'")
        if not ok:
            return False

        after_set_joint_joints_deg = np.degrees(self._cur_joints())
        after_set_joint_cart_feedback = self._read_cart_feedback()
        operator_log(
            "ACTOR",
            "HOME",
            "phase=after_set_joint_before_servo_on\n"
            f"actual_joints_deg={np.array2string(after_set_joint_joints_deg, precision=3)}\n"
            f"joint_error_to_home_deg={np.array2string(after_set_joint_joints_deg - np.asarray(home_deg), precision=3)}\n"
            f"armOut_cart_feedback_mm_deg={np.array2string(after_set_joint_cart_feedback, precision=2)}\n"
            f"armIn_servoL_command_mm_deg={np.array2string(self._read_cart_target(), precision=2)}",
        )

        self._sync_joint_target_to_actual(
            "after /arm/set_joint before enabling RL servo",
            samples=2,
            sample_dt=0.03,
        )
        if not self._switch_servo(True):
            print("[RokaeEnv][WARN] refusing to start model control because RL servo did not switch on.")
            return False
        self._sync_joint_target_to_actual(
            "immediately after enabling RL servo",
            samples=1,
            sample_dt=0.0,
        )
        time.sleep(self.config.SERVO_ENGAGE_SEC)
        self._sync_joint_target_to_actual(
            "after RL servo engage settle",
            samples=1,
            sample_dt=0.0,
        )
        final_joints_deg = np.degrees(self._cur_joints())
        operator_log(
            "ACTOR",
            "HOME",
            "phase=servo_on_ready_for_policy\n"
            f"actual_joints_deg={np.array2string(final_joints_deg, precision=3)}\n"
            f"joint_error_to_home_deg={np.array2string(final_joints_deg - np.asarray(home_deg), precision=3)}\n"
            f"armOut_cart_feedback_mm_deg={np.array2string(self._read_cart_feedback(), precision=2)}\n"
            f"armIn_servoL_command_mm_deg={np.array2string(self._read_cart_target(), precision=2)}\n"
            "next Cartesian write will be labeled post_home_policy_step=1",
        )
        return True

    def _wait_images(self, timeout=10.0):
        t0 = time.time()
        while time.time() - t0 < timeout:
            if self.node.get_images_resized(self.config.IMAGE_SIZE) is not None:
                return True
            time.sleep(0.05)
        return False

    def _build_obs(self, imgs):
        gout = self.grip_out.read().gripper[0]
        state = {
            "gripper_pose": np.array([float(gout)], dtype=np.float32),
        }
        if self._action_mode() == "cartesian_delta":
            cart_mm_deg = self._read_cart_feedback()
            if not np.all(np.isfinite(cart_mm_deg)):
                raise RuntimeError("non-finite dc.armOut Cartesian observation")
            state["tcp_pose"] = np.concatenate(
                (
                    cart_mm_deg[:XYZ_DOF] / 1000.0,
                    np.radians(cart_mm_deg[XYZ_DOF:CARTESIAN_DOF]),
                )
            ).astype(np.float32)
        else:
            state["joint_pos"] = self._cur_joints().astype(np.float32)
        return {
            "state": state,
            "images": {k: v.astype(np.uint8) for k, v in imgs.items()},
        }

    @staticmethod
    def _copy_observation(obs):
        return {
            "state": {
                key: np.asarray(value).copy()
                for key, value in obs["state"].items()
            },
            "images": {
                key: np.asarray(value).copy()
                for key, value in obs["images"].items()
            },
        }

    def _zero_images(self):
        return OrderedDict(
            (
                name,
                np.zeros(
                    (
                        self.config.IMAGE_SIZE[1],
                        self.config.IMAGE_SIZE[0],
                        3,
                    ),
                    dtype=np.uint8,
                ),
            )
            for name in self.config.CAMERAS
        )

    def _camera_timing_enabled(self):
        return bool(
            getattr(self, "camera_anchor", None) is not None
            and self.node is not None
            and hasattr(self.node, "get_image_snapshot")
            and hasattr(self.node, "get_camera_counter")
        )

    def _capture_camera_observation(self, *, wait_for_new_anchor):
        """Capture one observation and its camera provenance.

        A Policy or passive-VR transition is bounded by an absolute deadline
        one control period after the preceding observation snapshot. Camera
        callbacks keep updating until then, and the latest three-view snapshot
        is selected. A timeout reuses the last valid observation only to
        preserve Gym shape; the caller must mark the step stale and exclude the
        entire episode from replay.
        """
        if not self._camera_timing_enabled():
            obs = self._get_obs()
            return obs, None, False

        previous_camera_timing = getattr(self, "_last_camera_timing", None)
        after_counter = None
        not_before_monotonic_ns = None
        if wait_for_new_anchor:
            if previous_camera_timing is not None:
                after_counter = previous_camera_timing.get(
                    "anchor_frame_counter"
                )
                previous_snapshot_ns = previous_camera_timing.get(
                    "snapshot_monotonic_ns"
                )
                if previous_snapshot_ns is not None:
                    transition_period_s = float(
                        getattr(
                            self.config,
                            "CONTROL_PERIOD_S",
                            1.0 / float(self.hz),
                        )
                    )
                    not_before_monotonic_ns = int(previous_snapshot_ns) + int(
                        round(transition_period_s * 1_000_000_000)
                    )
            if after_counter is None:
                after_counter = self.node.get_camera_counter(
                    self.camera_anchor
                )
        images, camera_timing = self.node.get_image_snapshot(
            self.config.IMAGE_SIZE,
            anchor=self.camera_anchor,
            after_counter=after_counter,
            not_before_monotonic_ns=not_before_monotonic_ns,
            timeout_sec=self.camera_new_frame_timeout_sec,
            max_age_sec=self.camera_max_age_sec,
        )
        if images is None:
            operator_log(
                "ACTOR",
                "CAMERA_STALE",
                f"anchor={self.camera_anchor} "
                f"after_counter={camera_timing.get('anchor_after_counter')}\n"
                f"latest_counter={camera_timing.get('anchor_frame_counter')} "
                f"wait_s={camera_timing.get('wait_duration_s', 0.0):.6f}\n"
                f"missing={camera_timing.get('missing_cameras', [])} "
                f"stale={camera_timing.get('stale_cameras', [])}\n"
                "reward/classifier/replay are disabled for this observation",
            )
            if self._last_observation is not None:
                obs = self._copy_observation(self._last_observation)
            else:
                obs = self._build_obs(self._zero_images())
            return obs, camera_timing, True

        obs = self._build_obs(images)
        self._last_camera_timing = camera_timing
        self._last_observation = self._copy_observation(obs)
        return obs, camera_timing, False

    def _get_obs(self):
        imgs = self.node.get_images_resized(self.config.IMAGE_SIZE)
        if imgs is None:
            imgs = self._zero_images()
        obs = self._build_obs(imgs)
        self._last_observation = self._copy_observation(obs)
        return obs

    def get_raw_images(self):
        if self.node is None:
            return None
        return self.node.get_raw_images()

    def compute_reward(self, obs) -> float:
        """PLACEHOLDER grasp heuristic — replace with the image classifier wrapper for real training.
        success = gripper commanded CLOSED and end-effector lifted above home_z + LIFT_REWARD_Z_MM."""
        grip_closed = self._grip_cmd >= GRIPPER_THRESHOLD
        z = self.node.get_ee_z_mm()
        lifted = (z is not None and self._home_z_mm is not None
                  and z > self._home_z_mm + self.config.LIFT_REWARD_Z_MM)
        return 1.0 if (grip_closed and lifted) else 0.0

    def _ramp_to(self, goal) -> bool:
        """VR-style home: target is the FIXED `goal` (home), smoothed by a velocity+accel-stateful
        filter (NOT an EMA, so no crawl; accel-limited, so smooth start/stop). Equivalent to VR's
        lowpass.update(home, actual): cruise at vmax, decelerate near the goal. Closed-loop on actual
        (carrot = actual + vel*dt) so it never outruns the arm. True if reached within eps, else False."""
        dt = 1.0 / self.config.RESET_RAMP_HZ
        vmax = self.config.RESET_HOME_VEL_RAD_S
        amax = self.config.RESET_HOME_ACC_RAD_S2
        vel = np.zeros(ARM_DOF)
        t0 = time.time()
        while time.time() - t0 < self.config.RESET_TIMEOUT_SEC:
            actual = self._cur_joints()
            err = goal - actual                                  # direct home target
            if np.max(np.abs(err)) < self.config.RESET_EPS_RAD:
                self._write_joint_target(goal)                   # settle exactly on goal
                return True
            desired_vel = np.clip(err / dt, -vmax, vmax)         # vmax cruise far, proportional near goal
            vel += np.clip(desired_vel - vel, -amax * dt, amax * dt)   # accel limit -> smooth start/stop
            self._write_joint_target(actual + vel * dt)          # carrot ahead of actual (won't outrun arm)
            time.sleep(dt)
        return False

    # ───────── gym API (gymnasium 5-tuple) ─────────
    def reset(self, seed=None, options=None, **kwargs):
        super().reset(seed=seed)
        self._write_gripper(GRIPPER_OPEN)
        if bool(getattr(self.config, "RESET_WITH_SET_JOINT", True)):
            if not self._home_with_set_joint():
                raise RuntimeError("failed to complete set_joint home; aborting before model inference")
            if bool(getattr(self.config, "RESET_WITH_SET_JOINT_FIRST_RESET_ONLY", False)):
                self.config.RESET_WITH_SET_JOINT = False
                print("[RokaeEnv] future resets will keep RL servo on and ramp home via shmArmIn.")
        else:
            # velocity-stateful constant-speed ramp home (NOT a one-shot write -> no big jump / crawl)
            print("[RokaeEnv] homing via servo ramp without switching servo mode ...")
            if not self._ramp_to(self.home_rad):
                print("[RokaeEnv][WARN] home ramp timed out — arm not following shmArmIn "
                      "(servo really engaged? check the /arm/switch_servo result).")
        time.sleep(self.config.RESET_SETTLE_SEC)
        self._home_z_mm = self.node.get_ee_z_mm()
        if self.config.HUMAN_RESET_PROMPT:
            if self._human_reset_ready_waiter is not None:
                self._human_reset_ready_waiter()
            else:
                input("[RokaeEnv] place/reset the object, then press Enter…")
        if not self._wait_images():
            raise RuntimeError(
                "camera images were unavailable during reset; refusing model inference"
            )
        self.curr_path_length = 0
        self._last_joint_target = self._cur_joints().copy()
        self._episode_policy_step_count = 0
        obs, camera_timing, camera_stale = self._capture_camera_observation(
            wait_for_new_anchor=False
        )
        if camera_stale:
            raise RuntimeError(
                f"camera snapshot remained stale for "
                f"{self.camera_new_frame_timeout_sec:.3f}s during reset; "
                "refusing model inference"
            )
        if self._action_mode() == "cartesian_delta":
            transition_command = self._read_cart_target()
            if not np.all(np.isfinite(transition_command)):
                raise RuntimeError(
                    "non-finite dc.armIn command at reset observation"
                )
            self._last_cartesian_transition_command_mm_deg = (
                transition_command.copy()
            )
        else:
            self._last_cartesian_transition_command_mm_deg = None
        info = {}
        if camera_timing is not None:
            info["camera_timing"] = camera_timing
        return obs, info

    def step(self, action):
        start = time.time()
        before_gripper_command_raw = float(
            getattr(self, "_grip_cmd", GRIPPER_OPEN)
        )
        raw_action = np.asarray(action, dtype=np.float64)
        action = raw_action.copy()
        if action.shape != self.action_space.shape:
            raise ValueError(
                f"action shape {action.shape} does not match {self.action_space.shape}"
            )
        if not np.all(np.isfinite(action)):
            raise ValueError("action contains non-finite values")
        action = np.clip(action, -1.0, 1.0)
        cur = self._cur_joints()
        action_mode = self._action_mode()
        ik_success = None
        ik_err_m = None
        target_ee_pos_m = None
        target_cart_pose_mm_deg = None
        before_cart_pose_mm_deg = None
        before_cart_feedback_mm_deg = None
        before_cart_command_mm_deg = None
        rotation_delta_rotvec_rad = None
        requested_rotation_delta_rad = None
        rotation_delta_clipped = False
        translation_delta_clipped = False
        translation_command_feedback_gap_limited = False
        translation_command_feedback_gap_before_m = None
        translation_command_feedback_gap_proposed_m = None
        translation_command_feedback_gap_applied_m = None
        translation_command_feedback_gap_max_m = None
        translation_speed_limited = False
        translation_speed_step_max_m = None
        requested_delta_m = None
        requested_translation_action_frame_m = None
        applied_translation_action_frame_m = None
        executed_action = np.clip(action, -1.0, 1.0).astype(np.float32)
        target = cur.copy()
        command_space = "joint"
        if action_mode == "cartesian_delta":
            before_cart_feedback_mm_deg = self._read_cart_feedback()
            before_cart_command_mm_deg = self._read_cart_target()
            if not np.all(np.isfinite(before_cart_command_mm_deg)):
                raise RuntimeError(
                    "non-finite dc.armIn Cartesian command; refusing policy accumulation"
                )
            if not np.all(np.isfinite(before_cart_feedback_mm_deg)):
                raise RuntimeError("non-finite dc.armOut Cartesian feedback")
            # The learned action is an adjacent absolute-command increment. It
            # must therefore accumulate from current dc.armIn, not lagging
            # dc.armOut. Contract v6 decodes its signed-rational normalized
            # action before applying independent physical execution caps.
            before_cart_pose_mm_deg = before_cart_command_mm_deg.copy()
            requested_translation_action_frame_m = decode_cartesian_action(
                raw_action[:XYZ_DOF],
                self._translation_action_parameter(),
                self.cartesian_action_normalization,
            )
            applied_translation_action_frame_m = decode_cartesian_action(
                action[:XYZ_DOF],
                self._translation_action_parameter(),
                self.cartesian_action_normalization,
            )
            if self.cartesian_action_frame == "eef_body":
                requested_delta_m = eef_translation_delta_to_base(
                    before_cart_command_mm_deg[
                        XYZ_DOF:CARTESIAN_DOF
                    ],
                    requested_translation_action_frame_m,
                )
                delta_m = eef_translation_delta_to_base(
                    before_cart_command_mm_deg[
                        XYZ_DOF:CARTESIAN_DOF
                    ],
                    applied_translation_action_frame_m,
                )
            else:
                requested_delta_m = (
                    requested_translation_action_frame_m.copy()
                )
                delta_m = applied_translation_action_frame_m.copy()
            translation_delta_clipped = bool(
                np.any(
                    np.abs(raw_action[:XYZ_DOF] - action[:XYZ_DOF])
                    > np.finfo(np.float32).eps
                )
            )
            policy_max_linear_speed_m_s = getattr(
                self, "policy_max_linear_speed_m_s", None
            )
            if policy_max_linear_speed_m_s is not None:
                translation_speed_step_max_m = (
                    policy_max_linear_speed_m_s / float(self.hz)
                )
                delta_m, translation_speed_limited = clip_vector_norm(
                    delta_m,
                    translation_speed_step_max_m,
                )
                translation_delta_clipped = bool(
                    translation_delta_clipped
                    or translation_speed_limited
                )
            translation_command_feedback_gap_max_m = getattr(
                self,
                "policy_max_command_feedback_translation_gap_m",
                None,
            )
            (
                delta_m,
                translation_command_feedback_gap_limited,
                translation_command_feedback_gap_before_m,
                translation_command_feedback_gap_proposed_m,
                translation_command_feedback_gap_applied_m,
            ) = self._limit_translation_command_feedback_gap(
                before_cart_command_mm_deg[:XYZ_DOF] / 1000.0,
                before_cart_feedback_mm_deg[:XYZ_DOF] / 1000.0,
                delta_m,
                translation_command_feedback_gap_max_m,
            )
            translation_delta_clipped = bool(
                translation_delta_clipped
                or translation_command_feedback_gap_limited
            )
            if self.cartesian_action_frame == "eef_body":
                applied_translation_action_frame_m = (
                    base_translation_delta_to_eef(
                        before_cart_command_mm_deg[
                            XYZ_DOF:CARTESIAN_DOF
                        ],
                        delta_m,
                    )
                )
            else:
                applied_translation_action_frame_m = delta_m.copy()
            requested_rotation_delta_rad = decode_cartesian_action(
                action[XYZ_DOF:CARTESIAN_DOF],
                self._rotation_action_parameter(),
                self.cartesian_action_normalization,
            )
            rotation_delta_rotvec_rad, rotation_delta_clipped = clip_vector_norm(
                requested_rotation_delta_rad,
                self.ee_max_rot_step_rad,
            )
            target_cart_pose_mm_deg = before_cart_command_mm_deg.copy()
            target_cart_pose_mm_deg[:XYZ_DOF] += delta_m * 1000.0
            if self.cartesian_action_frame == "eef_body":
                target_cart_pose_mm_deg[
                    XYZ_DOF:CARTESIAN_DOF
                ] = compose_eef_rotation_delta_rpy_deg(
                    before_cart_command_mm_deg[XYZ_DOF:CARTESIAN_DOF],
                    rotation_delta_rotvec_rad,
                )
            else:
                target_cart_pose_mm_deg[
                    XYZ_DOF:CARTESIAN_DOF
                ] = compose_spatial_rotation_delta_rpy_deg(
                    before_cart_command_mm_deg[XYZ_DOF:CARTESIAN_DOF],
                    rotation_delta_rotvec_rad,
                )
            for i in range(6):
                if not np.isfinite(target_cart_pose_mm_deg[i]):
                    target_cart_pose_mm_deg[i] = before_cart_command_mm_deg[i]
            target_ee_pos_m = target_cart_pose_mm_deg[:XYZ_DOF] / 1000.0
            executed_action[:XYZ_DOF] = np.asarray(
                encode_cartesian_delta(
                    applied_translation_action_frame_m,
                    self._translation_action_parameter(),
                    self.cartesian_action_normalization,
                ),
                dtype=np.float32,
            )
            executed_action[XYZ_DOF:CARTESIAN_DOF] = np.asarray(
                encode_cartesian_delta(
                    rotation_delta_rotvec_rad,
                    self._rotation_action_parameter(),
                    self.cartesian_action_normalization,
                ),
                dtype=np.float32,
            )
            self._write_cart_target(target_cart_pose_mm_deg)
            self._last_joint_target = cur.copy()
            command_space = "cartesian"
        elif action_mode == "absolute":
            target = self.home_rad + action[:ARM_DOF] * self.joint_range_rad
        elif action_mode in ("delta", "delta_quantile"):
            delta = np.clip(action[:ARM_DOF] * self._delta_action_scale(action_mode),
                            -self.config.MAX_STEP_RAD, self.config.MAX_STEP_RAD)
            reference = str(getattr(self.config, "ACTION_TARGET_REFERENCE", "commanded")).lower()
            if reference == "actual" or self._last_joint_target is None:
                base = cur
            elif reference == "commanded":
                base = self._last_joint_target
            else:
                raise ValueError(
                    "ACTION_TARGET_REFERENCE must be 'commanded' or 'actual', "
                    f"got {self.config.ACTION_TARGET_REFERENCE!r}"
                )
            target = base + delta
        if action_mode != "cartesian_delta":
            target = np.clip(target, self.joint_low, self.joint_high)
            for i in range(ARM_DOF):
                if not np.isfinite(target[i]):
                    target[i] = cur[i]
            self._write_joint_target(target)
            self._last_joint_target = target.copy()
        gripper_idx = self._gripper_action_index(action_mode)
        executed_action[gripper_idx] = self._apply_gripper_action(
            action[gripper_idx]
        )

        if self._camera_timing_enabled():
            obs, camera_timing, camera_stale = (
                self._capture_camera_observation(wait_for_new_anchor=True)
            )
        else:
            # Preserve historical pacing for ROKAE tasks that have not opted
            # into a camera anchor.
            time.sleep(max(0.0, (1.0 / self.hz) - (time.time() - start)))
            obs = self._get_obs()
            camera_timing = None
            camera_stale = False

        after_joints = self._cur_joints()
        after_cart_feedback_mm_deg = (
            self._read_cart_feedback() if action_mode == "cartesian_delta" else None
        )
        after_cart_command_mm_deg = (
            self._read_cart_target() if action_mode == "cartesian_delta" else None
        )
        if after_cart_command_mm_deg is not None:
            if not np.all(np.isfinite(after_cart_command_mm_deg)):
                raise RuntimeError(
                    "non-finite dc.armIn command at Policy transition endpoint"
                )
            self._last_cartesian_transition_command_mm_deg = (
                after_cart_command_mm_deg.copy()
            )
        after_cart_pose_mm_deg = (
            None
            if after_cart_command_mm_deg is None
            else after_cart_command_mm_deg.copy()
        )
        self._last_step_debug = {
            "mode": action_mode,
            "before_joints": cur.copy(),
            "target_joints": target.copy(),
            "after_joints": after_joints.copy(),
            "before_cart_pose_mm_deg": (
                None if before_cart_pose_mm_deg is None else before_cart_pose_mm_deg.copy()
            ),
            "before_cart_feedback_mm_deg": (
                None
                if before_cart_feedback_mm_deg is None
                else before_cart_feedback_mm_deg.copy()
            ),
            "before_cart_command_mm_deg": (
                None
                if before_cart_command_mm_deg is None
                else before_cart_command_mm_deg.copy()
            ),
            "target_ee_pos_m": None if target_ee_pos_m is None else target_ee_pos_m.copy(),
            "target_cart_pose_mm_deg": (
                None if target_cart_pose_mm_deg is None else target_cart_pose_mm_deg.copy()
            ),
            "rotation_delta_rotvec_rad": (
                None if rotation_delta_rotvec_rad is None else rotation_delta_rotvec_rad.copy()
            ),
            "requested_rotation_delta_rad": (
                None
                if requested_rotation_delta_rad is None
                else requested_rotation_delta_rad.copy()
            ),
            "rotation_delta_clipped": bool(rotation_delta_clipped),
            "requested_delta_m": (
                None if requested_delta_m is None else requested_delta_m.copy()
            ),
            "requested_translation_action_frame_m": (
                None
                if requested_translation_action_frame_m is None
                else requested_translation_action_frame_m.copy()
            ),
            "applied_translation_action_frame_m": (
                None
                if applied_translation_action_frame_m is None
                else applied_translation_action_frame_m.copy()
            ),
            "translation_delta_clipped": bool(translation_delta_clipped),
            "translation_speed_limited": bool(
                translation_speed_limited
            ),
            "translation_speed_step_max_m": (
                translation_speed_step_max_m
            ),
            "translation_command_feedback_gap_limited": bool(
                translation_command_feedback_gap_limited
            ),
            "translation_command_feedback_gap_before_m": (
                translation_command_feedback_gap_before_m
            ),
            "translation_command_feedback_gap_proposed_m": (
                translation_command_feedback_gap_proposed_m
            ),
            "translation_command_feedback_gap_applied_m": (
                translation_command_feedback_gap_applied_m
            ),
            "translation_command_feedback_gap_max_m": (
                translation_command_feedback_gap_max_m
            ),
            "executed_action": executed_action.copy(),
            "after_cart_pose_mm_deg": (
                None if after_cart_pose_mm_deg is None else after_cart_pose_mm_deg.copy()
            ),
            "after_cart_feedback_mm_deg": (
                None
                if after_cart_feedback_mm_deg is None
                else after_cart_feedback_mm_deg.copy()
            ),
            "after_cart_command_mm_deg": (
                None
                if after_cart_command_mm_deg is None
                else after_cart_command_mm_deg.copy()
            ),
            "command_space": command_space,
            "cartesian_action_reference": (
                "armIn_command" if action_mode == "cartesian_delta" else None
            ),
            "cartesian_action_frame": (
                self.cartesian_action_frame
                if action_mode == "cartesian_delta"
                else None
            ),
            "cartesian_action_normalization": (
                self.cartesian_action_normalization
                if action_mode == "cartesian_delta"
                else None
            ),
            "ik_success": ik_success,
            "ik_err_m": ik_err_m,
        }
        self._policy_step_count = getattr(self, "_policy_step_count", 0) + 1
        self._episode_policy_step_count = (
            getattr(self, "_episode_policy_step_count", 0) + 1
        )
        log_period = int(getattr(self.config, "POLICY_ACTION_LOG_PERIOD", 0))
        first_steps = int(
            getattr(self.config, "POLICY_ACTION_LOG_FIRST_STEPS_AFTER_RESET", 1)
        )
        if action_mode == "cartesian_delta" and log_period > 0 and (
            self._episode_policy_step_count <= max(1, first_steps)
            or self._policy_step_count % log_period == 0
        ):
            before_joints_deg = np.degrees(cur)
            after_joints_deg = np.degrees(after_joints)
            operator_log(
                "ACTOR",
                "POLICY",
                f"global_policy_step={self._policy_step_count} "
                f"post_home_policy_step={self._episode_policy_step_count}\n"
                f"normalized_raw={np.array2string(raw_action, precision=3)}\n"
                f"normalized_applied={np.array2string(executed_action, precision=3)}\n"
                f"cartesian_action_frame={self.cartesian_action_frame}\n"
                f"cartesian_action_normalization="
                f"{self.cartesian_action_normalization}\n"
                f"requested_translation_action_frame_mm="
                f"{np.array2string(requested_translation_action_frame_m * 1000.0, precision=3)}\n"
                f"applied_translation_action_frame_mm="
                f"{np.array2string(applied_translation_action_frame_m * 1000.0, precision=3)}\n"
                f"requested_translation_base_mm="
                f"{np.array2string(requested_delta_m * 1000.0, precision=3)}\n"
                f"applied_translation_base_mm="
                f"{np.array2string(delta_m * 1000.0, precision=3)} "
                f"clipped_xyz={translation_delta_clipped} "
                f"speed_limited={translation_speed_limited} "
                f"clipped_rot={rotation_delta_clipped}\n"
                f"translation_execution_step_cap_mm="
                f"{('disabled' if translation_speed_step_max_m is None else f'{translation_speed_step_max_m * 1000.0:.3f}')}\n"
                f"command_feedback_translation_gap_mm="
                f"before={translation_command_feedback_gap_before_m * 1000.0:.3f} "
                f"proposed={translation_command_feedback_gap_proposed_m * 1000.0:.3f} "
                f"applied={translation_command_feedback_gap_applied_m * 1000.0:.3f} "
                f"max="
                f"{('disabled' if translation_command_feedback_gap_max_m is None else f'{translation_command_feedback_gap_max_m * 1000.0:.3f}')} "
                f"limited={translation_command_feedback_gap_limited}\n"
                f"requested_action_frame_rotvec_deg={np.array2string(np.degrees(requested_rotation_delta_rad), precision=3)}\n"
                f"applied_action_frame_rotvec_deg={np.array2string(np.degrees(rotation_delta_rotvec_rad), precision=3)}\n"
                f"armIn_cart_before_mm_deg={np.array2string(before_cart_command_mm_deg, precision=2)}\n"
                f"armIn_servoL_target_mm_deg={np.array2string(after_cart_command_mm_deg, precision=2)}\n"
                f"command_accumulation_reference=dc.armIn\n"
                f"control_reference_cart_before_mm_deg={np.array2string(before_cart_pose_mm_deg, precision=2)}\n"
                f"control_reference_cart_after_mm_deg={np.array2string(after_cart_pose_mm_deg, precision=2)}\n"
                f"armOut_shm_cart_before_mm_deg={np.array2string(before_cart_feedback_mm_deg, precision=2)}\n"
                f"armOut_shm_cart_after_mm_deg={np.array2string(after_cart_feedback_mm_deg, precision=2)}\n"
                f"reference_minus_armOut_before={np.array2string(before_cart_pose_mm_deg - before_cart_feedback_mm_deg, precision=3)}\n"
                f"actual_joints_before_deg={np.array2string(before_joints_deg, precision=3)}\n"
                f"actual_joints_after_deg={np.array2string(after_joints_deg, precision=3)}\n"
                f"actual_joint_delta_deg={np.array2string(after_joints_deg - before_joints_deg, precision=4)}",
            )
        reward = 0.0 if camera_stale else self.compute_reward(obs)
        self.curr_path_length += 1
        terminated = bool(reward > 0.0 and not camera_stale)
        truncated = bool(
            camera_stale
            or self.curr_path_length >= self.max_episode_length
        )
        action_trace = {
            "command_space": command_space,
            "cartesian_action_frame": (
                self.cartesian_action_frame
                if action_mode == "cartesian_delta"
                else None
            ),
            "cartesian_action_normalization": (
                self.cartesian_action_normalization
                if action_mode == "cartesian_delta"
                else None
            ),
            "cartesian_command_before_mm_deg": (
                None
                if before_cart_command_mm_deg is None
                else before_cart_command_mm_deg.astype(np.float32)
            ),
            "cartesian_command_after_mm_deg": (
                None
                if after_cart_command_mm_deg is None
                else after_cart_command_mm_deg.astype(np.float32)
            ),
            "cartesian_feedback_before_mm_deg": (
                None
                if before_cart_feedback_mm_deg is None
                else before_cart_feedback_mm_deg.astype(np.float32)
            ),
            "cartesian_feedback_after_mm_deg": (
                None
                if after_cart_feedback_mm_deg is None
                else after_cart_feedback_mm_deg.astype(np.float32)
            ),
            "gripper_command_before_raw": np.float32(
                before_gripper_command_raw
            ),
            "gripper_command_after_raw": np.float32(
                getattr(
                    self,
                    "_grip_cmd",
                    GRIPPER_OPEN
                    if action[gripper_idx] >= 0.0
                    else GRIPPER_CLOSE,
                )
            ),
            "translation_component_clipped": bool(
                translation_delta_clipped
            ),
            "translation_speed_limited": bool(
                translation_speed_limited
            ),
            "translation_speed_step_max_m": (
                None
                if translation_speed_step_max_m is None
                else np.float32(translation_speed_step_max_m)
            ),
            "translation_command_feedback_gap_limited": bool(
                translation_command_feedback_gap_limited
            ),
            "rotation_delta_clipped": bool(rotation_delta_clipped),
            "requested_translation_action_frame_m": (
                None
                if requested_translation_action_frame_m is None
                else requested_translation_action_frame_m.astype(
                    np.float32
                )
            ),
            "applied_translation_action_frame_m": (
                None
                if applied_translation_action_frame_m is None
                else applied_translation_action_frame_m.astype(
                    np.float32
                )
            ),
            "applied_translation_base_m": (
                None
                if action_mode != "cartesian_delta"
                else delta_m.astype(np.float32)
            ),
        }
        info = {
            "succeed": terminated,
            "executed_action": executed_action,
            # Record-only telemetry. train_rlpd removes this before constructing
            # Learner replay rows, so the training schema remains unchanged.
            "action_trace": action_trace,
        }
        if action_mode == "cartesian_delta":
            info.update(
                self._runtime_action_rewrite_metadata(
                    translation_speed_limited=translation_speed_limited,
                    rotation_delta_clipped=rotation_delta_clipped,
                    translation_command_feedback_gap_limited=(
                        translation_command_feedback_gap_limited
                    ),
                )
            )
        if camera_timing is not None:
            info["camera_timing"] = camera_timing
        if camera_stale:
            info.update(
                {
                    "camera_stale": True,
                    "skip_replay_transition": True,
                    "discard_episode": True,
                }
            )
        return obs, reward, terminated, truncated, info

    def step_hold_current(self):
        """Copy live feedback to the active command space for a manual reset.

        This is a one-cycle ownership barrier, not a policy transition.  The
        intervention wrapper marks the sample to be excluded from replay and
        then calls reset(), which owns the exact SetJoint service sequence.
        Gripper command memory is intentionally left unchanged.
        """
        start = time.time()
        action_mode = self._action_mode()
        if action_mode == "cartesian_delta":
            current_command = self._read_cart_feedback()
            if not np.all(np.isfinite(current_command)):
                raise RuntimeError(
                    "cannot hold Cartesian episode boundary: non-finite dc.armOut"
                )
            self._write_cart_target(current_command)
            command_space = "cartesian"
        else:
            current_command = self._cur_joints()
            self._write_joint_target(current_command)
            self._last_joint_target = current_command.copy()
            command_space = "joint"

        time.sleep(max(0.0, (1.0 / self.hz) - (time.time() - start)))
        obs = self._get_obs()
        return obs, 0.0, False, True, {
            "succeed": False,
            "manual_reset_requested": True,
            "hold_command_space": command_space,
            "hold_command": np.asarray(current_command, dtype=np.float32),
        }

    def observe_episode_boundary(self):
        """Observe an A/B/X episode decision without changing robot commands.

        RemoteHil deliberately preserves the last accepted ``armIn`` target
        when LB releases because measured ``armOut`` may lag that target.  A
        right-A/right-B/X decision uses the same command-continuity rule: read
        the live state, but write neither arm nor gripper shared memory.  The
        actor's terminal path calls :meth:`stop_episode_motion` immediately
        afterwards, which owns ServoL-off and only then synchronizes ``armIn``
        from the stopped feedback.

        This is intentionally separate from :meth:`step_hold_current`; no
        boundary command is written while ServoL is still active.
        """
        action_mode = self._action_mode()
        if action_mode == "cartesian_delta":
            preserved_command = self._read_cart_target()
            live_feedback = self._read_cart_feedback()
            command_space = "cartesian"
        else:
            preserved_command = self._read_joint_target()
            live_feedback = self._cur_joints()
            command_space = "joint"

        if not np.all(np.isfinite(preserved_command)):
            raise RuntimeError(
                "cannot end episode read-only: non-finite armIn command"
            )
        if not np.all(np.isfinite(live_feedback)):
            raise RuntimeError(
                "cannot end episode read-only: non-finite armOut feedback"
            )

        gripper_command = np.float32(
            getattr(self, "_grip_cmd", GRIPPER_OPEN)
        )
        action_trace = {
            "command_space": command_space,
            "cartesian_command_before_mm_deg": (
                np.asarray(preserved_command, dtype=np.float32)
                if command_space == "cartesian"
                else None
            ),
            "cartesian_command_after_mm_deg": (
                np.asarray(preserved_command, dtype=np.float32)
                if command_space == "cartesian"
                else None
            ),
            "cartesian_feedback_before_mm_deg": (
                np.asarray(live_feedback, dtype=np.float32)
                if command_space == "cartesian"
                else None
            ),
            "cartesian_feedback_after_mm_deg": (
                np.asarray(live_feedback, dtype=np.float32)
                if command_space == "cartesian"
                else None
            ),
            "gripper_command_before_raw": gripper_command,
            "gripper_command_after_raw": gripper_command,
            "translation_component_clipped": False,
            "translation_command_feedback_gap_limited": False,
            "rotation_delta_clipped": False,
        }
        if self._camera_timing_enabled():
            obs, camera_timing, camera_stale = (
                self._capture_camera_observation(wait_for_new_anchor=False)
            )
        else:
            obs = self._get_obs()
            camera_timing = None
            camera_stale = False
        info = {
            "succeed": False,
            "episode_boundary_read_only": True,
            "boundary_command_space": command_space,
            "preserved_command": np.asarray(
                preserved_command, dtype=np.float32
            ),
            "live_feedback": np.asarray(live_feedback, dtype=np.float32),
            "action_trace": action_trace,
        }
        if camera_timing is not None:
            info["camera_timing"] = camera_timing
        if camera_stale:
            info.update(
                {
                    "camera_stale": True,
                    "skip_replay_transition": True,
                    "discard_episode": True,
                }
            )
        return obs, info

    def _wait_for_armout_stopped(self):
        """Require consecutive low-speed armOut joint samples.

        Return JSON/log-friendly diagnostics instead of silently sleeping for a
        fixed duration.  The caller owns the fail-closed timeout decision.
        """
        timeout_sec = self._coerce_positive_scalar(
            getattr(
                self.config,
                "EPISODE_STOP_SETTLE_TIMEOUT_SEC",
                2.0,
            ),
            "EPISODE_STOP_SETTLE_TIMEOUT_SEC",
        )
        sample_sec = self._coerce_positive_scalar(
            getattr(
                self.config,
                "EPISODE_STOP_SETTLE_SAMPLE_SEC",
                0.05,
            ),
            "EPISODE_STOP_SETTLE_SAMPLE_SEC",
        )
        max_speed_rad_s = self._coerce_positive_scalar(
            getattr(
                self.config,
                "EPISODE_STOP_MAX_JOINT_SPEED_RAD_S",
                0.02,
            ),
            "EPISODE_STOP_MAX_JOINT_SPEED_RAD_S",
        )
        required_samples = int(
            getattr(
                self.config,
                "EPISODE_STOP_SETTLE_REQUIRED_SAMPLES",
                5,
            )
        )
        if required_samples <= 0:
            raise ValueError(
                "EPISODE_STOP_SETTLE_REQUIRED_SAMPLES must be positive"
            )

        started = time.monotonic()
        deadline = started + timeout_sec
        previous = self._cur_joints()
        if not np.all(np.isfinite(previous)):
            raise RuntimeError(
                "cannot verify episode stop: non-finite initial armOut joints"
            )
        previous_time = started
        consecutive = 0
        sample_count = 0
        last_speed_rad_s = float("inf")
        max_observed_speed_rad_s = 0.0

        while True:
            remaining_sec = deadline - time.monotonic()
            if remaining_sec <= 0.0:
                break
            time.sleep(min(sample_sec, remaining_sec))
            sample_time = time.monotonic()
            current = self._cur_joints()
            if not np.all(np.isfinite(current)):
                raise RuntimeError(
                    "cannot verify episode stop: non-finite armOut joints"
                )
            dt = max(sample_time - previous_time, 1e-6)
            last_speed_rad_s = float(
                np.max(np.abs(current - previous)) / dt
            )
            max_observed_speed_rad_s = max(
                max_observed_speed_rad_s, last_speed_rad_s
            )
            sample_count += 1
            if last_speed_rad_s <= max_speed_rad_s:
                consecutive += 1
            else:
                consecutive = 0
            if consecutive >= required_samples:
                return {
                    "settled": True,
                    "elapsed_sec": float(sample_time - started),
                    "sample_count": sample_count,
                    "consecutive_stable_samples": consecutive,
                    "required_stable_samples": required_samples,
                    "last_max_joint_speed_rad_s": last_speed_rad_s,
                    "max_observed_joint_speed_rad_s": (
                        max_observed_speed_rad_s
                    ),
                    "speed_threshold_rad_s": max_speed_rad_s,
                }
            previous = current
            previous_time = sample_time

        return {
            "settled": False,
            "elapsed_sec": float(time.monotonic() - started),
            "sample_count": sample_count,
            "consecutive_stable_samples": consecutive,
            "required_stable_samples": required_samples,
            "last_max_joint_speed_rad_s": last_speed_rad_s,
            "max_observed_joint_speed_rad_s": max_observed_speed_rad_s,
            "speed_threshold_rad_s": max_speed_rad_s,
        }

    def stop_episode_motion(self, *, reason="episode_end"):
        """Disable RL ServoL immediately and clear stale command state.

        Gym termination does not stop the SDK real-time controller.  Waiting
        for X while ServoL remains active lets the robot continue following an
        outstanding 6D command, so every accepted episode end uses this
        hardware barrier before reset waits for operator authorization.
        """
        action_mode = self._action_mode()
        before_feedback = (
            self._read_cart_feedback()
            if action_mode == "cartesian_delta"
            else self._cur_joints()
        )
        before_command = (
            self._read_cart_target()
            if action_mode == "cartesian_delta"
            else self._read_joint_target()
        )
        operator_log(
            "ACTOR",
            "EPISODE_STOP",
            f"reason={reason}\n"
            "phase=before_servo_off\n"
            f"feedback={np.array2string(before_feedback, precision=3)}\n"
            f"command={np.array2string(before_command, precision=3)}",
        )
        if not self._switch_servo(False):
            raise RuntimeError(
                f"failed to disable RL ServoL at episode boundary {reason!r}"
            )

        writer_release_waiter = getattr(
            self, "_episode_stop_writer_release_waiter", None
        )
        if writer_release_waiter is not None:
            operator_log(
                "ACTOR",
                "EPISODE_STOP",
                f"reason={reason}\n"
                "phase=servo_off_waiting_for_external_writer_release\n"
                "physical ServoL is disabled; waiting for LB/VR armIn "
                "ownership to release",
            )
            writer_release_waiter()

        settle = self._wait_for_armout_stopped()
        if not settle["settled"]:
            operator_log(
                "ACTOR",
                "EPISODE_STOP",
                f"reason={reason}\n"
                "phase=servo_off_settle_timeout\n"
                f"elapsed_sec={settle['elapsed_sec']:.3f} "
                f"samples={settle['sample_count']}\n"
                f"last_max_joint_speed_rad_s="
                f"{settle['last_max_joint_speed_rad_s']:.6f} "
                f"threshold_rad_s={settle['speed_threshold_rad_s']:.6f}\n"
                "SetJoint Home is refused",
            )
            raise RuntimeError(
                "RL ServoL is off but armOut did not settle within "
                f"{settle['elapsed_sec']:.3f}s; refusing SetJoint Home"
            )

        if action_mode == "cartesian_delta":
            stopped_feedback = self._read_cart_feedback()
            if not np.all(np.isfinite(stopped_feedback)):
                raise RuntimeError(
                    "RL ServoL stopped but dc.armOut Cartesian feedback is non-finite"
                )
            self._write_cart_target(stopped_feedback)
        else:
            stopped_feedback = self._cur_joints()
            self._write_joint_target(stopped_feedback)
            self._last_joint_target = stopped_feedback.copy()

        operator_log(
            "ACTOR",
            "EPISODE_STOP",
            f"reason={reason}\n"
            "phase=servo_off_motion_stopped\n"
            f"settle_elapsed_sec={settle['elapsed_sec']:.3f} "
            f"stable_samples={settle['consecutive_stable_samples']}/"
            f"{settle['required_stable_samples']} "
            f"last_max_joint_speed_rad_s="
            f"{settle['last_max_joint_speed_rad_s']:.6f}\n"
            "armIn synchronized from direct dc.armOut; "
            "press X for SetJoint Home -> ServoL-on",
        )
        return True

    def step_passive(self):
        """Pace + observe WITHOUT writing shmArmIn while an external teleop owns shmArmIn.

        The returned recovered action uses the active action convention, so replay data matches the
        current policy mode. In Cartesian mode the external controller writes
        ``left_arm_cart`` and its complete 6D motion is recovered in the
        task's active Cartesian action frame before appending the gripper.
        """
        start = time.time()
        before_gripper_command_raw = float(
            getattr(self, "_grip_cmd", GRIPPER_OPEN)
        )
        before = self._cur_joints()
        step_entry_cart_command_mm_deg = (
            self._read_cart_target()
            if self._action_mode() == "cartesian_delta"
            else None
        )
        previous_transition_command = getattr(
            self,
            "_last_cartesian_transition_command_mm_deg",
            None,
        )
        if (
            self._action_mode() == "cartesian_delta"
            and previous_transition_command is not None
        ):
            before_cart_command_mm_deg = np.asarray(
                previous_transition_command, dtype=np.float64
            ).reshape(CARTESIAN_DOF).copy()
            transition_reference_source = "previous_sampled_armIn"
        else:
            before_cart_command_mm_deg = (
                None
                if step_entry_cart_command_mm_deg is None
                else step_entry_cart_command_mm_deg.copy()
            )
            transition_reference_source = "step_entry_armIn_fallback"
        before_cart_feedback_mm_deg = (
            self._read_cart_feedback()
            if self._action_mode() == "cartesian_delta"
            else None
        )
        if (
            step_entry_cart_command_mm_deg is not None
            and not np.all(np.isfinite(step_entry_cart_command_mm_deg))
        ):
            raise RuntimeError(
                "non-finite dc.armIn command at VR step entry"
            )
        if (
            before_cart_command_mm_deg is not None
            and not np.all(np.isfinite(before_cart_command_mm_deg))
        ):
            raise RuntimeError(
                "non-finite previous sampled dc.armIn command for VR transition"
            )
        if self._camera_timing_enabled():
            obs, camera_timing, camera_stale = (
                self._capture_camera_observation(wait_for_new_anchor=True)
            )
        else:
            time.sleep(max(0.0, (1.0 / self.hz) - (time.time() - start)))
            obs = None
            camera_timing = None
            camera_stale = False
        arm_command = self.arm_in.read()
        action_mode = self._action_mode()
        grip = self.grip_in.read().gripper[0]
        self._grip_cmd = float(grip)
        recovered_action = None
        cartesian_label_metadata = None
        if action_mode == "cartesian_delta":
            commanded_cart = np.asarray(
                arm_command.left_arm_cart[:6], dtype=np.float64
            )
            if not np.all(np.isfinite(commanded_cart)):
                raise RuntimeError("non-finite external Cartesian intervention command")
            inter_step_external_delta_base_m = (
                step_entry_cart_command_mm_deg[:XYZ_DOF]
                - before_cart_command_mm_deg[:XYZ_DOF]
            ) / 1000.0
            if self.cartesian_action_frame == "eef_body":
                inter_step_external_delta_action_frame_m = (
                    base_translation_delta_to_eef(
                        before_cart_command_mm_deg[
                            XYZ_DOF:CARTESIAN_DOF
                        ],
                        inter_step_external_delta_base_m,
                    )
                )
                inter_step_external_rotation_delta = (
                    eef_rotation_delta_from_rpy_deg(
                        before_cart_command_mm_deg[
                            XYZ_DOF:CARTESIAN_DOF
                        ],
                        step_entry_cart_command_mm_deg[
                            XYZ_DOF:CARTESIAN_DOF
                        ],
                    )
                )
            else:
                inter_step_external_delta_action_frame_m = (
                    inter_step_external_delta_base_m.copy()
                )
                inter_step_external_rotation_delta = (
                    spatial_rotation_delta_from_rpy_deg(
                        before_cart_command_mm_deg[
                            XYZ_DOF:CARTESIAN_DOF
                        ],
                        step_entry_cart_command_mm_deg[
                            XYZ_DOF:CARTESIAN_DOF
                        ],
                    )
                )
            delta_base_m = (
                commanded_cart[:XYZ_DOF] - before_cart_command_mm_deg[:XYZ_DOF]
            ) / 1000.0
            if self.cartesian_action_frame == "eef_body":
                delta_action_frame_m = base_translation_delta_to_eef(
                    before_cart_command_mm_deg[
                        XYZ_DOF:CARTESIAN_DOF
                    ],
                    delta_base_m,
                )
                external_rotation_delta = (
                    eef_rotation_delta_from_rpy_deg(
                        before_cart_command_mm_deg[
                            XYZ_DOF:CARTESIAN_DOF
                        ],
                        commanded_cart[XYZ_DOF:CARTESIAN_DOF],
                    )
                )
            else:
                delta_action_frame_m = delta_base_m.copy()
                external_rotation_delta = (
                    spatial_rotation_delta_from_rpy_deg(
                        before_cart_command_mm_deg[
                            XYZ_DOF:CARTESIAN_DOF
                        ],
                        commanded_cart[XYZ_DOF:CARTESIAN_DOF],
                    )
                )
            if self.cartesian_action_normalization == CUBE_TO_BALL_V1:
                cartesian_label_metadata = (
                    self._cartesian_intervention_label_metadata(
                        delta_action_frame_m,
                        external_rotation_delta,
                        gripper_action=(
                            1.0 if grip < GRIPPER_THRESHOLD else -1.0
                        ),
                    )
                )
                recovered_action = cartesian_label_metadata.get(
                    "recovered_action"
                )
                translation_component_clipped = bool(
                    np.linalg.norm(delta_action_frame_m)
                    > self._translation_action_parameter()
                )
                rotation_delta_clipped = bool(
                    np.linalg.norm(external_rotation_delta)
                    > self._rotation_action_parameter()
                )
                normalized_translation = None
                recovered = None
            else:
                normalized_translation = encode_cartesian_delta(
                    delta_action_frame_m,
                    self._translation_action_parameter(),
                    self.cartesian_action_normalization,
                )
            if (
                self.cartesian_action_normalization != CUBE_TO_BALL_V1
                and
                self.cartesian_action_normalization
                == SIGNED_RATIONAL_V1
            ):
                # Every finite external delta is representable strictly inside
                # the normalized Box. RemoteHil has already executed it, so
                # retain the complete camera-aligned action without clipping.
                translation_component_clipped = False
                recovered = normalized_translation
                normalized_rotation = encode_cartesian_delta(
                    external_rotation_delta,
                    self._rotation_action_parameter(),
                    self.cartesian_action_normalization,
                )
                rotation_delta_clipped = False
                recovered_rotation = normalized_rotation
            elif self.cartesian_action_normalization != CUBE_TO_BALL_V1:
                translation_component_clipped = bool(
                    np.any(np.abs(normalized_translation) > 1.0)
                )
                recovered = np.clip(
                    normalized_translation,
                    -1.0,
                    1.0,
                )
                if self.cartesian_action_frame == "eef_body":
                    normalized_rotation = encode_cartesian_delta(
                        external_rotation_delta,
                        self._rotation_action_parameter(),
                        self.cartesian_action_normalization,
                    )
                    rotation_delta_clipped = bool(
                        np.linalg.norm(external_rotation_delta)
                        > self._rotation_action_parameter() + 1e-12
                    )
                    recovered_rotation = np.clip(
                        normalized_rotation, -1.0, 1.0
                    )
                else:
                    # Preserve established non-Bottle spatial/base behavior.
                    clipped_rotation_delta, rotation_delta_clipped = (
                        clip_vector_norm(
                            external_rotation_delta,
                            self.ee_max_rot_step_rad,
                        )
                    )
                    recovered_rotation = np.clip(
                        encode_cartesian_delta(
                            clipped_rotation_delta,
                            self._rotation_action_parameter(),
                            self.cartesian_action_normalization,
                        ),
                        -1.0,
                        1.0,
                    )
            if self.cartesian_action_normalization != CUBE_TO_BALL_V1:
                recovered = np.concatenate((recovered, recovered_rotation))
            self._last_cartesian_transition_command_mm_deg = (
                commanded_cart.copy()
            )
        elif action_mode == "absolute":
            commanded = np.asarray(
                arm_command.left_arm_joints[:ARM_DOF], dtype=np.float64
            )
            recovered = np.clip((commanded - self.home_rad) / self.joint_range_rad, -1.0, 1.0)
        else:
            commanded = np.asarray(
                arm_command.left_arm_joints[:ARM_DOF], dtype=np.float64
            )
            recovered = np.clip((commanded - before) / self._delta_action_scale(action_mode), -1.0, 1.0)
        if recovered_action is None and not (
            action_mode == "cartesian_delta"
            and self.cartesian_action_normalization == CUBE_TO_BALL_V1
        ):
            recovered_action = np.append(
                recovered.astype(np.float32),
                np.float32(1.0 if grip < GRIPPER_THRESHOLD else -1.0),
            )
        intervention_action_unclipped = None
        intervention_action_out_of_contract = False
        if action_mode == "cartesian_delta":
            if cartesian_label_metadata is not None:
                intervention_action_unclipped = (
                    cartesian_label_metadata.get(
                        "intervention_action_unclipped"
                    )
                )
                intervention_action_out_of_contract = bool(
                    cartesian_label_metadata[
                        "intervention_action_out_of_contract"
                    ]
                )
            else:
                intervention_action_unclipped = np.append(
                    np.concatenate(
                        (
                            normalized_translation,
                            encode_cartesian_delta(
                                external_rotation_delta,
                                self._rotation_action_parameter(),
                                self.cartesian_action_normalization,
                            ),
                        )
                    ).astype(np.float32),
                    np.float32(
                        1.0 if grip < GRIPPER_THRESHOLD else -1.0
                    ),
                )
                intervention_action_out_of_contract = bool(
                    translation_component_clipped or rotation_delta_clipped
                )
        if obs is None:
            obs = self._get_obs()
        reward = 0.0 if camera_stale else self.compute_reward(obs)
        self.curr_path_length += 1
        terminated = bool(reward > 0.0 and not camera_stale)
        truncated = bool(
            camera_stale
            or self.curr_path_length >= self.max_episode_length
        )
        info = {"succeed": terminated}
        if recovered_action is not None:
            info["recovered_action"] = recovered_action
        if cartesian_label_metadata is not None:
            info.update(cartesian_label_metadata)
        if camera_timing is not None:
            info["camera_timing"] = camera_timing
        if camera_stale:
            info.update(
                {
                    "camera_stale": True,
                    "skip_replay_transition": True,
                    "discard_episode": True,
                }
            )
        if action_mode == "cartesian_delta":
            info["external_cartesian_command_before_mm_deg"] = (
                before_cart_command_mm_deg.astype(np.float32)
            )
            info["external_cartesian_command_step_entry_mm_deg"] = (
                step_entry_cart_command_mm_deg.astype(np.float32)
            )
            info["external_cartesian_command_mm_deg"] = commanded_cart.astype(np.float32)
            info["transition_command_reference_source"] = (
                transition_reference_source
            )
            info["inter_step_external_translation_delta_base_m"] = (
                inter_step_external_delta_base_m.astype(np.float32)
            )
            info[
                "inter_step_external_translation_delta_action_frame_m"
            ] = inter_step_external_delta_action_frame_m.astype(
                np.float32
            )
            info["inter_step_external_rotation_delta_rotvec_rad"] = (
                inter_step_external_rotation_delta.astype(np.float32)
            )
            info["translation_component_clipped"] = translation_component_clipped
            info["translation_vector_norm_limiter"] = False
            info["cartesian_action_frame"] = self.cartesian_action_frame
            info["cartesian_action_normalization"] = (
                self.cartesian_action_normalization
            )
            info["external_translation_delta_base_m"] = (
                delta_base_m.astype(np.float32)
            )
            info["external_translation_delta_action_frame_m"] = (
                delta_action_frame_m.astype(np.float32)
            )
            info["external_rotation_delta_rotvec_rad"] = external_rotation_delta.astype(
                np.float32
            )
            info["rotation_delta_clipped"] = bool(rotation_delta_clipped)
            info["rotation_frame"] = self.cartesian_action_frame
            if intervention_action_unclipped is not None:
                info["intervention_action_unclipped"] = (
                    intervention_action_unclipped
                )
            info["intervention_action_out_of_contract"] = bool(
                intervention_action_out_of_contract
            )
            if (
                self.cartesian_action_frame == "eef_body"
                and intervention_action_out_of_contract
            ):
                # The external VR writer has already executed the larger
                # command. Pairing its next observation with a clipped action
                # would create a false SAC transition. Preserve exact telemetry
                # in the analysis trajectory, but keep the row out of learner
                # replay.
                info["skip_replay_transition"] = True
                info["record_skipped_transition"] = True
                info["skip_replay_reason"] = (
                    "intervention_action_out_of_contract"
                )
                count = (
                    getattr(
                        self,
                        "_intervention_out_of_contract_count",
                        0,
                    )
                    + 1
                )
                self._intervention_out_of_contract_count = count
                if count == 1 or count % 30 == 0:
                    operator_log(
                        "ACTOR",
                        "VRHIL_ACTION_REJECT",
                        f"count={count} frame={self.cartesian_action_frame}\n"
                        "external VR motion is kept in the analysis "
                        "trajectory but excluded from learner replay\n"
                        f"physical_translation_m="
                        f"{np.array2string(delta_action_frame_m, precision=5)}\n"
                        f"physical_rotation_rad="
                        f"{np.array2string(external_rotation_delta, precision=5)}\n"
                        f"translation_component_clipped="
                        f"{translation_component_clipped} "
                        f"rotation_norm_clipped={rotation_delta_clipped}",
                    )
            info["action_trace"] = {
                "command_space": "cartesian",
                "cartesian_action_frame": self.cartesian_action_frame,
                "cartesian_action_normalization": (
                    self.cartesian_action_normalization
                ),
                "cartesian_command_before_mm_deg": (
                    before_cart_command_mm_deg.astype(np.float32)
                ),
                "cartesian_command_step_entry_mm_deg": (
                    step_entry_cart_command_mm_deg.astype(np.float32)
                ),
                "cartesian_command_after_mm_deg": commanded_cart.astype(
                    np.float32
                ),
                "transition_command_reference_source": (
                    transition_reference_source
                ),
                "cartesian_feedback_before_mm_deg": (
                    before_cart_feedback_mm_deg.astype(np.float32)
                ),
                "cartesian_feedback_after_mm_deg": self._read_cart_feedback().astype(
                    np.float32
                ),
                "gripper_command_before_raw": np.float32(
                    before_gripper_command_raw
                ),
                "gripper_command_after_raw": np.float32(grip),
                "translation_component_clipped": bool(
                    translation_component_clipped
                ),
                "translation_command_feedback_gap_limited": False,
                "rotation_delta_clipped": bool(rotation_delta_clipped),
                "external_translation_delta_base_m": (
                    delta_base_m.astype(np.float32)
                ),
                "external_translation_delta_action_frame_m": (
                    delta_action_frame_m.astype(np.float32)
                ),
                "external_rotation_delta_action_frame_rad": (
                    external_rotation_delta.astype(np.float32)
                ),
                "inter_step_external_translation_delta_base_m": (
                    inter_step_external_delta_base_m.astype(np.float32)
                ),
                "inter_step_external_translation_delta_action_frame_m": (
                    inter_step_external_delta_action_frame_m.astype(
                        np.float32
                    )
                ),
                "inter_step_external_rotation_delta_action_frame_rad": (
                    inter_step_external_rotation_delta.astype(
                        np.float32
                    )
                ),
                "intervention_action_out_of_contract": bool(
                    intervention_action_out_of_contract
                ),
            }
        return obs, reward, terminated, truncated, info

    def close(self):
        if (self.node is not None
                and self.node.switch_servo_cli is not None
                and bool(getattr(self.config, "SWITCH_SERVO_OFF_ON_CLOSE", False))):
            try:
                self._switch_servo(False)
            except Exception:  # noqa: BLE001
                pass
        for ch in (self.arm_in, self.arm_out, self.grip_in, self.grip_out):
            if ch is not None:
                ch.close()
        if self.node is not None:
            self.node.destroy_node()


# ───────────────────────── standalone dry-run smoke test ─────────────────────────
if __name__ == "__main__":
    import argparse
    ap = argparse.ArgumentParser()
    ap.add_argument("--steps", type=int, default=30)
    ap.add_argument("--random", action="store_true", help="random actions (else hold)")
    args = ap.parse_args()

    env = RokaeEnv()
    obs, _ = env.reset()
    print("[smoke] obs.state =", {k: np.round(v, 3) for k, v in obs["state"].items()})
    for k, v in obs["images"].items():
        print(f"[smoke] image[{k}] shape={v.shape} dtype={v.dtype}")
    tot = 0.0
    for t in range(args.steps):
        a = env.action_space.sample() * 0.3 if args.random else np.zeros(env.action_space.shape, np.float32)
        a[env._gripper_action_index()] = 1.0  # keep gripper open in the smoke test
        obs, r, term, trunc, info = env.step(a)
        tot += r
        if t % 5 == 0:
            print(f"[smoke] t={t} r={r} term={term} trunc={trunc} "
                  f"state={dict((k, np.round(v, 3)) for k, v in obs['state'].items())}")
        if term or trunc:
            break
    print(f"[smoke] done, total reward={tot}")
    env.close()
