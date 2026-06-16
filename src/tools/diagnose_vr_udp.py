#!/usr/bin/env python3

import argparse
import csv
import math
import os
import select
import socket
import time
from dataclasses import dataclass, field
from typing import Dict, Iterable, Optional

import numpy as np


REPO_ROOT = os.environ.get("ROKAE_HOME", os.path.join(os.path.expanduser("~"), "rokae"))
LOG_DIR = os.path.join(REPO_ROOT, "logs")
CSV_PATH = os.path.join(LOG_DIR, "vr_udp_diagnostic_latest.csv")
TXT_PATH = os.path.join(LOG_DIR, "vr_udp_diagnostic_latest.txt")
DATA_FLOAT_COUNT = 48 * 7
DATA_SIZE_BYTES = DATA_FLOAT_COUNT * 4

STYLE_NONE = -1
STYLE_RELEASE = 0
STYLE_SHORT = 1
STYLE_LONG = 2
STYLE_CONTINUOUS = 3

# Position mapping calibrated from the user's hand test:
# UDP raw [x, y, z] -> arm base / IK [x, y, z] = [raw_z, -raw_y, -raw_x].
POS_TO_ARM_BASE = np.array(
    [
        [0.0, 0.0, 1.0],
        [0.0, -1.0, 0.0],
        [-1.0, 0.0, 0.0],
    ],
    dtype=np.float64,
)

# C++ VRHandler's first-stage pose transform.
ROT_CHANGE = np.array(
    [
        [0.0, 0.0, 1.0],
        [-1.0, 0.0, 0.0],
        [0.0, 1.0, 0.0],
    ],
    dtype=np.float64,
)

# The C++ VRHandler first maps UDP raw [x,y,z] -> [z,-x,y]. The arm-node
# second stage then maps that intermediate vector [a,b,c] -> [a,-c,b],
# which gives the calibrated IK/base delta [z,-y,-x].
VRHANDLER_TO_ARM_BASE = np.array(
    [
        [1.0, 0.0, 0.0],
        [0.0, 0.0, -1.0],
        [0.0, 1.0, 0.0],
    ],
    dtype=np.float64,
)

T_ALIGN = np.eye(3, dtype=np.float64)

# Rotation frame change used by arm-node IK. Since VRHandler stores rot_delta
# as current.T @ anchor, the actual control path first transposes that delta
# back to the intuitive motion direction and then applies this frame change.
R_ALIGN = np.array(
    [
        [0.0, 0.0, 1.0],
        [0.0, -1.0, 0.0],
        [-1.0, 0.0, 0.0],
    ],
    dtype=np.float64,
)


def deg(rad: float) -> float:
    return float(rad) * 180.0 / math.pi


def rad_to_deg_vec(values: Iterable[float]):
    return [deg(v) for v in values]


def fmt_vec(values, precision=3):
    return "[" + ", ".join(f"{float(v):.{precision}f}" for v in values) + "]"


def normalize_quat(q):
    q = np.asarray(q, dtype=np.float64)
    norm = np.linalg.norm(q)
    if norm < 1e-12:
        return np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float64)
    return q / norm


def quat_to_rot(q):
    w, x, y, z = normalize_quat(q)
    return np.array(
        [
            [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)],
            [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)],
            [2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)],
        ],
        dtype=np.float64,
    )


def rot_to_quat(rot):
    m = np.asarray(rot, dtype=np.float64)
    trace = float(np.trace(m))
    if trace > 0.0:
        s = math.sqrt(trace + 1.0) * 2.0
        return normalize_quat(
            [
                0.25 * s,
                (m[2, 1] - m[1, 2]) / s,
                (m[0, 2] - m[2, 0]) / s,
                (m[1, 0] - m[0, 1]) / s,
            ]
        )
    if m[0, 0] > m[1, 1] and m[0, 0] > m[2, 2]:
        s = math.sqrt(max(1.0 + m[0, 0] - m[1, 1] - m[2, 2], 0.0)) * 2.0
        return normalize_quat(
            [
                (m[2, 1] - m[1, 2]) / s,
                0.25 * s,
                (m[0, 1] + m[1, 0]) / s,
                (m[0, 2] + m[2, 0]) / s,
            ]
        )
    if m[1, 1] > m[2, 2]:
        s = math.sqrt(max(1.0 + m[1, 1] - m[0, 0] - m[2, 2], 0.0)) * 2.0
        return normalize_quat(
            [
                (m[0, 2] - m[2, 0]) / s,
                (m[0, 1] + m[1, 0]) / s,
                0.25 * s,
                (m[1, 2] + m[2, 1]) / s,
            ]
        )
    s = math.sqrt(max(1.0 + m[2, 2] - m[0, 0] - m[1, 1], 0.0)) * 2.0
    return normalize_quat(
        [
            (m[1, 0] - m[0, 1]) / s,
            (m[0, 2] + m[2, 0]) / s,
            (m[1, 2] + m[2, 1]) / s,
            0.25 * s,
        ]
    )


def slerp(q0, q1, alpha):
    q0 = normalize_quat(q0)
    q1 = normalize_quat(q1)
    dot = float(np.dot(q0, q1))
    if dot < 0.0:
        q1 = -q1
        dot = -dot
    dot = max(-1.0, min(1.0, dot))
    if dot > 0.9995:
        return normalize_quat(q0 + alpha * (q1 - q0))
    theta_0 = math.acos(dot)
    theta = theta_0 * alpha
    sin_theta = math.sin(theta)
    sin_theta_0 = math.sin(theta_0)
    s0 = math.cos(theta) - dot * sin_theta / sin_theta_0
    s1 = sin_theta / sin_theta_0
    return normalize_quat((s0 * q0) + (s1 * q1))


def rot_angle_deg(rot):
    value = (float(np.trace(rot)) - 1.0) * 0.5
    value = max(-1.0, min(1.0, value))
    return deg(math.acos(value))


def rotvec_deg(rot):
    """Return axis-angle rotation vector in degrees."""
    m = np.asarray(rot, dtype=np.float64)
    angle = math.radians(rot_angle_deg(m))
    if abs(angle) < 1e-9:
        return np.zeros(3, dtype=np.float64)
    denom = 2.0 * math.sin(angle)
    if abs(denom) < 1e-9:
        q = rot_to_quat(m)
        axis = normalize_quat(q)[1:4]
        axis_norm = np.linalg.norm(axis)
        if axis_norm < 1e-12:
            return np.zeros(3, dtype=np.float64)
        return axis / axis_norm * deg(angle)
    axis = np.array(
        [
            (m[2, 1] - m[1, 2]) / denom,
            (m[0, 2] - m[2, 0]) / denom,
            (m[1, 0] - m[0, 1]) / denom,
        ],
        dtype=np.float64,
    )
    return axis * deg(angle)


def rotvec_to_rot(rotvec_rad):
    rotvec = np.asarray(rotvec_rad, dtype=np.float64)
    angle = float(np.linalg.norm(rotvec))
    if not math.isfinite(angle) or angle < 1e-12:
        return np.eye(3, dtype=np.float64)
    axis = rotvec / angle
    x, y, z = axis
    c = math.cos(angle)
    s = math.sin(angle)
    one_c = 1.0 - c
    return np.array(
        [
            [c + x * x * one_c, x * y * one_c - z * s, x * z * one_c + y * s],
            [y * x * one_c + z * s, c + y * y * one_c, y * z * one_c - x * s],
            [z * x * one_c - y * s, z * y * one_c + x * s, c + z * z * one_c],
        ],
        dtype=np.float64,
    )


def remap_final_rokae_rotation(rot):
    old_rotvec_rad = np.radians(rotvec_deg(rot))
    new_rotvec_rad = np.array(
        [old_rotvec_rad[1], -old_rotvec_rad[0], -old_rotvec_rad[2]],
        dtype=np.float64,
    )
    return rotvec_to_rot(new_rotvec_rad)


def max_abs_deg(a, b):
    if a is None or b is None:
        return 0.0
    return max(abs(deg(float(x) - float(y))) for x, y in zip(a, b))


@dataclass
class Trigger:
    value: float = 0.0
    style: int = STYLE_RELEASE
    log_time: float = field(default_factory=time.monotonic)


@dataclass
class ArmDeltaState:
    init_flag: bool = False
    action_flag: bool = False
    udp_raw_delta_m: np.ndarray = field(default_factory=lambda: np.zeros(3, dtype=np.float64))
    vrhandler_delta_m: np.ndarray = field(default_factory=lambda: np.zeros(3, dtype=np.float64))
    ctrl_raw_delta_m: np.ndarray = field(default_factory=lambda: np.zeros(3, dtype=np.float64))
    ctrl_raw_from_vrhandler_delta_m: np.ndarray = field(default_factory=lambda: np.zeros(3, dtype=np.float64))
    ctrl_filtered_delta_m: np.ndarray = field(default_factory=lambda: np.zeros(3, dtype=np.float64))
    udp_raw_rot: np.ndarray = field(default_factory=lambda: np.eye(3, dtype=np.float64))
    ctrl_raw_rot: np.ndarray = field(default_factory=lambda: np.eye(3, dtype=np.float64))
    ctrl_filtered_rot: np.ndarray = field(default_factory=lambda: np.eye(3, dtype=np.float64))
    rokae_unfiltered_rot: np.ndarray = field(default_factory=lambda: np.eye(3, dtype=np.float64))
    rokae_rot: np.ndarray = field(default_factory=lambda: np.eye(3, dtype=np.float64))
    udp_raw_motion_rotvec_deg: np.ndarray = field(default_factory=lambda: np.zeros(3, dtype=np.float64))
    ctrl_raw_motion_rotvec_deg: np.ndarray = field(default_factory=lambda: np.zeros(3, dtype=np.float64))
    udp_raw_used_rotvec_deg: np.ndarray = field(default_factory=lambda: np.zeros(3, dtype=np.float64))
    ctrl_raw_used_rotvec_deg: np.ndarray = field(default_factory=lambda: np.zeros(3, dtype=np.float64))
    ctrl_filtered_rotvec_deg: np.ndarray = field(default_factory=lambda: np.zeros(3, dtype=np.float64))
    rokae_unfiltered_rotvec_deg: np.ndarray = field(default_factory=lambda: np.zeros(3, dtype=np.float64))
    rokae_rotvec_deg: np.ndarray = field(default_factory=lambda: np.zeros(3, dtype=np.float64))
    udp_raw_rot_angle_deg: float = 0.0
    ctrl_raw_rot_angle_deg: float = 0.0
    ctrl_filtered_rot_angle_deg: float = 0.0
    rokae_rot_angle_deg: float = 0.0
    rokae_unfiltered_delta_mm: np.ndarray = field(default_factory=lambda: np.zeros(3, dtype=np.float64))
    rokae_delta_mm: np.ndarray = field(default_factory=lambda: np.zeros(3, dtype=np.float64))
    rokae_unfiltered_norm_before_mm: float = 0.0
    rokae_unfiltered_norm_after_mm: float = 0.0
    rokae_delta_norm_before_mm: float = 0.0
    rokae_delta_norm_after_mm: float = 0.0
    grab: float = 0.0
    joystick: float = 0.0
    anchor_reset: bool = False


class VrDeltaParser:
    def __init__(self, position_limit_mm: float):
        self.position_limit_mm = position_limit_mm
        self.triggers: Dict[str, Trigger] = {
            key: Trigger()
            for key in (
                "button_A",
                "button_B",
                "button_X",
                "button_Y",
                "button_LB",
                "button_RB",
                "button_LT",
                "button_RT",
                "joystick_left",
                "joystick_right",
            )
        }
        self.mapping = {
            "init_left_arm": ("button_X", "short", 1),
            "init_right_arm": ("button_A", "short", 1),
            "left_arm_action": ("button_LB", "continuous", 1),
            "right_arm_action": ("button_RB", "continuous", 1),
            "left_arm_quit": ("button_LB", "release", 0),
            "right_arm_quit": ("button_RB", "release", 0),
            "left_grab_action": ("button_LT", "continuous", -1),
            "right_grab_action": ("button_RT", "continuous", -1),
            "enable": ("button_B", "short", 1),
        }
        self.trigger_style = {
            "continuous": STYLE_CONTINUOUS,
            "long": STYLE_LONG,
            "short": STYLE_SHORT,
            "release": STYLE_RELEASE,
            "none": STYLE_NONE,
        }

        self.temp_left_pos = np.zeros(3, dtype=np.float64)
        self.temp_right_pos = np.zeros(3, dtype=np.float64)
        self.temp_left_rot = np.eye(3, dtype=np.float64)
        self.temp_right_rot = np.eye(3, dtype=np.float64)
        self.temp_left_raw_pos = np.zeros(3, dtype=np.float64)
        self.temp_right_raw_pos = np.zeros(3, dtype=np.float64)
        self.temp_left_raw_rot = np.eye(3, dtype=np.float64)
        self.temp_right_raw_rot = np.eye(3, dtype=np.float64)
        self.prev_filtered_left_pos = np.zeros(3, dtype=np.float64)
        self.prev_filtered_right_pos = np.zeros(3, dtype=np.float64)
        self.prev_filtered_left_quat = np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float64)
        self.prev_filtered_right_quat = np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float64)
        self.first_trigger_left = True
        self.first_trigger_right = True
        self.left_action_flag = False
        self.right_action_flag = False
        self.init_left_arm = False
        self.init_right_arm = False

        self.filter_alpha_pos = 0.8
        self.filter_alpha_rot = 0.7
        self.long_trigger_phase = 1.0

    def update_bool_trigger(self, key: str, raw_value: float, now: float, epsilon: float = 1e-4):
        t = self.triggers[key]
        if abs(float(raw_value) - 1.0) < epsilon:
            t.value = 1.0
            t.style = STYLE_CONTINUOUS
            return
        if t.style == STYLE_CONTINUOUS:
            press_duration = now - t.log_time
            t.value = 1.0
            t.style = STYLE_SHORT if press_duration < self.long_trigger_phase else STYLE_LONG
            return
        t.value = 0.0
        t.style = STYLE_RELEASE
        t.log_time = now

    def update_float_trigger(self, key: str, raw_value: float):
        t = self.triggers[key]
        value = float(raw_value)
        if value <= 0.0:
            t.value = 0.0
            t.style = STYLE_RELEASE
        elif value > 1.0:
            t.value = 1.0
            t.style = STYLE_CONTINUOUS
        else:
            t.value = value
            t.style = STYLE_CONTINUOUS

    def update_continuous_trigger(self, key: str, raw_value: float, epsilon: float = 1e-4):
        t = self.triggers[key]
        value = float(raw_value)
        for candidate in (1.0, 2.0, 3.0, 4.0):
            if abs(value - candidate) < epsilon:
                t.value = candidate
                t.style = STYLE_CONTINUOUS
                return
        t.value = 0.0
        t.style = STYLE_RELEASE

    def update_triggers(self, data_map, now: float):
        self.update_bool_trigger("button_A", data_map[1, 5], now)
        self.update_bool_trigger("button_B", data_map[1, 1], now)
        self.update_bool_trigger("button_X", data_map[1, 4], now)
        self.update_bool_trigger("button_Y", data_map[1, 6], now)
        self.update_bool_trigger("button_LB", data_map[1, 2], now)
        self.update_bool_trigger("button_RB", data_map[1, 3], now)
        self.update_float_trigger("button_LT", data_map[1, 0])
        self.update_float_trigger("button_RT", data_map[2, 2])
        self.update_continuous_trigger("joystick_left", data_map[2, 1])
        self.update_continuous_trigger("joystick_right", data_map[2, 0])

    def check_key(self, name: str) -> bool:
        key, style_name, expected_value = self.mapping[name]
        trigger = self.triggers[key]
        expected_style = self.trigger_style[style_name]
        if trigger.style != expected_style:
            return False
        if expected_value < 0:
            return trigger.value > 0.0
        return int(round(trigger.value)) == int(round(expected_value))

    @staticmethod
    def get_pos_rot(data_map, left: bool, raw_data_flag: bool):
        row = 0 if left else 24
        raw_pos = np.array(data_map[row, 0:3], dtype=np.float64)
        raw_quat = np.array(data_map[row, 3:7], dtype=np.float64)
        raw_quat[1:4] *= -1.0
        raw_rot = quat_to_rot(raw_quat)
        if raw_data_flag:
            return raw_pos, raw_rot
        return ROT_CHANGE @ raw_pos, ROT_CHANGE @ raw_rot @ ROT_CHANGE.T

    @staticmethod
    def grab_gamma(raw, gamma=0.6, dead=0.01):
        value = max(0.0, min(1.0, float(raw)))
        if value < dead:
            return 0.0
        if value >= 1.0 - dead * 10.0:
            return value
        return math.pow(value, gamma)

    def filter_position(self, raw_new, prev_attr: str):
        prev = getattr(self, prev_attr)
        filtered = self.filter_alpha_pos * raw_new + (1.0 - self.filter_alpha_pos) * prev
        setattr(self, prev_attr, filtered)
        return filtered

    def filter_rotation(self, raw_rot, prev_attr: str):
        prev = getattr(self, prev_attr)
        target = rot_to_quat(raw_rot)
        filtered = slerp(prev, target, self.filter_alpha_rot)
        setattr(self, prev_attr, filtered)
        return quat_to_rot(filtered)

    def rokae_delta_from_ctrl_mm(self, ctrl_delta_mm):
        t_vr = np.array(ctrl_delta_mm, dtype=np.float64)
        norm_before = float(np.linalg.norm(t_vr))
        if self.position_limit_mm > 0.0 and norm_before > self.position_limit_mm:
            t_vr = t_vr * (self.position_limit_mm / norm_before)
        rokae_delta = T_ALIGN @ t_vr
        return rokae_delta, norm_before, float(np.linalg.norm(t_vr))

    def process_side(self, left: bool, raw_pos, raw_rot, ctrl_pos, ctrl_rot) -> ArmDeltaState:
        state = ArmDeltaState()
        if left:
            state.init_flag = self.init_left_arm
            state.action_flag = self.left_action_flag
            state.joystick = self.triggers["joystick_left"].value
            state.grab = (
                self.grab_gamma(self.triggers["button_LT"].value)
                if self.check_key("left_grab_action")
                else 0.0
            )
            if not state.action_flag:
                return state
            if self.first_trigger_left:
                self.temp_left_raw_pos = raw_pos.copy()
                self.temp_left_raw_rot = raw_rot.copy()
                self.temp_left_pos = ctrl_pos.copy()
                self.temp_left_rot = ctrl_rot.copy()
                self.first_trigger_left = False
                self.prev_filtered_left_pos = np.zeros(3, dtype=np.float64)
                self.prev_filtered_left_quat = np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float64)
                state.anchor_reset = True
            state.udp_raw_delta_m = raw_pos - self.temp_left_raw_pos
            state.vrhandler_delta_m = ctrl_pos - self.temp_left_pos
            state.ctrl_raw_delta_m = POS_TO_ARM_BASE @ state.udp_raw_delta_m
            state.ctrl_raw_from_vrhandler_delta_m = (
                VRHANDLER_TO_ARM_BASE @ state.vrhandler_delta_m
            )
            udp_motion_rot = self.temp_left_raw_rot.T @ raw_rot
            ctrl_motion_rot = self.temp_left_rot.T @ ctrl_rot
            udp_raw_rot = raw_rot.T @ self.temp_left_raw_rot
            ctrl_raw_rot = ctrl_rot.T @ self.temp_left_rot
            filtered_pos = self.filter_position(state.ctrl_raw_from_vrhandler_delta_m, "prev_filtered_left_pos")
            filtered_rot = self.filter_rotation(ctrl_raw_rot, "prev_filtered_left_quat")
        else:
            state.init_flag = self.init_right_arm
            state.action_flag = self.right_action_flag
            state.joystick = self.triggers["joystick_right"].value
            state.grab = (
                self.grab_gamma(self.triggers["button_RT"].value)
                if self.check_key("right_grab_action")
                else 0.0
            )
            if not state.action_flag:
                return state
            if self.first_trigger_right:
                self.temp_right_raw_pos = raw_pos.copy()
                self.temp_right_raw_rot = raw_rot.copy()
                self.temp_right_pos = ctrl_pos.copy()
                self.temp_right_rot = ctrl_rot.copy()
                self.first_trigger_right = False
                self.prev_filtered_right_pos = np.zeros(3, dtype=np.float64)
                self.prev_filtered_right_quat = np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float64)
                state.anchor_reset = True
            state.udp_raw_delta_m = raw_pos - self.temp_right_raw_pos
            state.vrhandler_delta_m = ctrl_pos - self.temp_right_pos
            state.ctrl_raw_delta_m = POS_TO_ARM_BASE @ state.udp_raw_delta_m
            state.ctrl_raw_from_vrhandler_delta_m = (
                VRHANDLER_TO_ARM_BASE @ state.vrhandler_delta_m
            )
            udp_motion_rot = self.temp_right_raw_rot.T @ raw_rot
            ctrl_motion_rot = self.temp_right_rot.T @ ctrl_rot
            udp_raw_rot = raw_rot.T @ self.temp_right_raw_rot
            ctrl_raw_rot = ctrl_rot.T @ self.temp_right_rot
            filtered_pos = self.filter_position(state.ctrl_raw_from_vrhandler_delta_m, "prev_filtered_right_pos")
            filtered_rot = self.filter_rotation(ctrl_raw_rot, "prev_filtered_right_quat")

        state.ctrl_filtered_delta_m = filtered_pos
        state.udp_raw_rot = udp_raw_rot
        state.ctrl_raw_rot = ctrl_raw_rot
        state.ctrl_filtered_rot = filtered_rot
        state.rokae_unfiltered_rot = remap_final_rokae_rotation(
            R_ALIGN @ ctrl_raw_rot.T @ R_ALIGN.T
        )
        state.rokae_rot = remap_final_rokae_rotation(
            R_ALIGN @ filtered_rot.T @ R_ALIGN.T
        )
        state.udp_raw_motion_rotvec_deg = rotvec_deg(udp_motion_rot)
        state.ctrl_raw_motion_rotvec_deg = rotvec_deg(ctrl_motion_rot)
        state.udp_raw_used_rotvec_deg = rotvec_deg(udp_raw_rot)
        state.ctrl_raw_used_rotvec_deg = rotvec_deg(ctrl_raw_rot)
        state.ctrl_filtered_rotvec_deg = rotvec_deg(filtered_rot)
        state.rokae_unfiltered_rotvec_deg = rotvec_deg(state.rokae_unfiltered_rot)
        state.rokae_rotvec_deg = rotvec_deg(state.rokae_rot)
        state.udp_raw_rot_angle_deg = rot_angle_deg(udp_raw_rot)
        state.ctrl_raw_rot_angle_deg = rot_angle_deg(ctrl_raw_rot)
        state.ctrl_filtered_rot_angle_deg = rot_angle_deg(filtered_rot)
        state.rokae_rot_angle_deg = rot_angle_deg(state.rokae_rot)
        rokae_unfiltered, raw_norm_before, raw_norm_after = self.rokae_delta_from_ctrl_mm(
            state.ctrl_raw_delta_m * 1000.0)
        rokae_delta, norm_before, norm_after = self.rokae_delta_from_ctrl_mm(
            filtered_pos * 1000.0)
        state.rokae_unfiltered_delta_mm = rokae_unfiltered
        state.rokae_unfiltered_norm_before_mm = raw_norm_before
        state.rokae_unfiltered_norm_after_mm = raw_norm_after
        state.rokae_delta_mm = rokae_delta
        state.rokae_delta_norm_before_mm = norm_before
        state.rokae_delta_norm_after_mm = norm_after
        return state

    def process(self, raw_data, now: float):
        if len(raw_data) != DATA_FLOAT_COUNT:
            raise ValueError(f"expected {DATA_FLOAT_COUNT} floats, got {len(raw_data)}")
        data_map = np.asarray(raw_data, dtype=np.float32).reshape((48, 7))
        self.update_triggers(data_map, now)

        left_raw_pos, left_raw_rot = self.get_pos_rot(data_map, True, True)
        right_raw_pos, right_raw_rot = self.get_pos_rot(data_map, False, True)
        left_ctrl_pos, left_ctrl_rot = self.get_pos_rot(data_map, True, False)
        right_ctrl_pos, right_ctrl_rot = self.get_pos_rot(data_map, False, False)

        self.init_left_arm = self.check_key("init_left_arm")
        self.init_right_arm = self.check_key("init_right_arm")

        if self.check_key("left_arm_quit"):
            self.first_trigger_left = True
            self.left_action_flag = False
        if self.check_key("right_arm_quit"):
            self.first_trigger_right = True
            self.right_action_flag = False

        if not self.init_left_arm and self.check_key("left_arm_action"):
            self.left_action_flag = True
        else:
            self.left_action_flag = False
            self.first_trigger_left = True
            self.prev_filtered_left_pos = np.zeros(3, dtype=np.float64)
            self.prev_filtered_left_quat = np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float64)

        if not self.init_right_arm and self.check_key("right_arm_action"):
            self.right_action_flag = True
        else:
            self.right_action_flag = False
            self.first_trigger_right = True
            self.prev_filtered_right_pos = np.zeros(3, dtype=np.float64)
            self.prev_filtered_right_quat = np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float64)

        left_state = self.process_side(True, left_raw_pos, left_raw_rot, left_ctrl_pos, left_ctrl_rot)
        right_state = self.process_side(False, right_raw_pos, right_raw_rot, right_ctrl_pos, right_ctrl_rot)

        return {
            "data_map": data_map,
            "left_raw_pos": left_raw_pos,
            "right_raw_pos": right_raw_pos,
            "left_ctrl_pos": left_ctrl_pos,
            "right_ctrl_pos": right_ctrl_pos,
            "left_state": left_state,
            "right_state": right_state,
            "enable": self.check_key("enable"),
            "buttons": {
                "A": float(data_map[1, 5]),
                "B": float(data_map[1, 1]),
                "X": float(data_map[1, 4]),
                "Y": float(data_map[1, 6]),
                "LB": float(data_map[1, 2]),
                "RB": float(data_map[1, 3]),
                "LT": float(data_map[1, 0]),
                "RT": float(data_map[2, 2]),
                "JL": float(data_map[2, 1]),
                "JR": float(data_map[2, 0]),
            },
        }


class CsvLogger:
    def __init__(self, csv_path: str, txt_path: str):
        os.makedirs(os.path.dirname(csv_path), exist_ok=True)
        self.csv_fp = open(csv_path, "w", encoding="utf-8", newline="", buffering=1)
        self.txt_fp = open(txt_path, "w", encoding="utf-8", buffering=1)
        self.writer = csv.DictWriter(self.csv_fp, fieldnames=self.fieldnames())
        self.writer.writeheader()
        self.txt_fp.write(f"VR UDP diagnostic session start: {time.strftime('%F %T')}\n")
        self.txt_fp.write(f"csv={csv_path}\n")
        self.txt_fp.write(
            "units: raw/control pos=m, deltas=mm, joints=deg\n"
            "summary raw_mm is UDP raw-frame delta since LB anchor. "
            "vrhandler_mm is the C++ VRHandler intermediate [raw_z, -raw_x, raw_y]. "
            "ctrl_mm is calibrated arm-base/IK translation [raw_z, -raw_y, -raw_x]. "
            "rokae_mm is the IK translation after filtering and limit. "
            "motion_rotvec_deg is intuitive hand motion; used_rotvec_deg is the current code convention.\n\n")

    @staticmethod
    def fieldnames():
        fields = [
            "wall_time",
            "t_monotonic",
            "seq",
            "source",
            "remote_online",
            "raw_size",
        ]
        for prefix in ("raw_left_pos_m", "raw_right_pos_m", "ctrl_left_pos_m", "ctrl_right_pos_m"):
            fields.extend([f"{prefix}_{axis}" for axis in ("x", "y", "z")])
        fields.extend(
            [
                "button_A",
                "button_B",
                "button_X",
                "button_Y",
                "button_LB",
                "button_RB",
                "button_LT",
                "button_RT",
                "joystick_left",
                "joystick_right",
                "left_init",
                "left_action",
                "left_anchor_reset",
                "right_init",
                "right_action",
                "enable",
            ]
        )
        for prefix in (
            "left_udp_raw_delta_mm",
            "left_vrhandler_delta_mm",
            "left_ctrl_raw_delta_mm",
            "left_ctrl_from_vrhandler_delta_mm",
            "left_ctrl_filtered_delta_mm",
            "left_rokae_unfiltered_delta_mm",
            "left_rokae_delta_mm",
            "right_udp_raw_delta_mm",
            "right_vrhandler_delta_mm",
            "right_ctrl_raw_delta_mm",
            "right_ctrl_from_vrhandler_delta_mm",
            "right_ctrl_filtered_delta_mm",
            "right_rokae_unfiltered_delta_mm",
            "right_rokae_delta_mm",
        ):
            fields.extend([f"{prefix}_{axis}" for axis in ("x", "y", "z")])
        for prefix in (
            "left_udp_raw_rot",
            "left_ctrl_raw_rot",
            "left_ctrl_filtered_rot",
            "left_rokae_unfiltered_rot",
            "left_rokae_rot",
            "right_udp_raw_rot",
            "right_ctrl_raw_rot",
            "right_ctrl_filtered_rot",
            "right_rokae_unfiltered_rot",
            "right_rokae_rot",
        ):
            fields.extend([f"{prefix}_r{r}{c}" for r in range(3) for c in range(3)])
        for prefix in (
            "left_udp_raw_motion_rotvec_deg",
            "left_ctrl_raw_motion_rotvec_deg",
            "left_udp_raw_used_rotvec_deg",
            "left_ctrl_raw_used_rotvec_deg",
            "left_ctrl_filtered_rotvec_deg",
            "left_rokae_unfiltered_rotvec_deg",
            "left_rokae_rotvec_deg",
            "right_udp_raw_motion_rotvec_deg",
            "right_ctrl_raw_motion_rotvec_deg",
            "right_udp_raw_used_rotvec_deg",
            "right_ctrl_raw_used_rotvec_deg",
            "right_ctrl_filtered_rotvec_deg",
            "right_rokae_unfiltered_rotvec_deg",
            "right_rokae_rotvec_deg",
        ):
            fields.extend([f"{prefix}_{axis}" for axis in ("x", "y", "z")])
        fields.extend(
            [
                "left_udp_raw_norm_mm",
                "left_vrhandler_norm_mm",
                "left_ctrl_raw_norm_mm",
                "left_ctrl_from_vrhandler_norm_mm",
                "left_ctrl_filtered_norm_mm",
                "left_rokae_unfiltered_norm_before_limit_mm",
                "left_rokae_unfiltered_norm_after_limit_mm",
                "left_rokae_norm_before_limit_mm",
                "left_rokae_norm_after_limit_mm",
                "left_udp_raw_rot_deg",
                "left_ctrl_raw_rot_deg",
                "left_ctrl_filtered_rot_deg",
                "left_rokae_rot_deg",
                "right_udp_raw_norm_mm",
                "right_vrhandler_norm_mm",
                "right_ctrl_raw_norm_mm",
                "right_ctrl_from_vrhandler_norm_mm",
                "right_ctrl_filtered_norm_mm",
                "right_rokae_unfiltered_norm_before_limit_mm",
                "right_rokae_unfiltered_norm_after_limit_mm",
                "right_rokae_norm_before_limit_mm",
                "right_rokae_norm_after_limit_mm",
                "right_udp_raw_rot_deg",
                "right_ctrl_raw_rot_deg",
                "right_ctrl_filtered_rot_deg",
                "right_rokae_rot_deg",
            ]
        )
        for prefix in ("arm_cmd_deg", "arm_actual_deg"):
            fields.extend([f"{prefix}_j{i}" for i in range(1, 8)])
        fields.extend(["arm_cmd_actual_max_deg", "system_msg"])
        return fields

    @staticmethod
    def put_vec(row, prefix, values):
        for axis, value in zip(("x", "y", "z"), values):
            row[f"{prefix}_{axis}"] = float(value)

    @staticmethod
    def put_rot(row, prefix, rot):
        rot = np.asarray(rot, dtype=np.float64)
        for r in range(3):
            for c in range(3):
                row[f"{prefix}_r{r}{c}"] = float(rot[r, c])

    @staticmethod
    def put_joints(row, prefix, values):
        if values is None:
            values = [0.0] * 7
        for i, value in enumerate(values, start=1):
            row[f"{prefix}_j{i}"] = deg(float(value))

    def write_sample(
        self,
        seq: int,
        source: str,
        remote_online: bool,
        raw_size: int,
        parsed,
        arm_msg=None,
        system_msg=None,
    ):
        left = parsed["left_state"]
        right = parsed["right_state"]
        buttons = parsed["buttons"]
        row = {
            "wall_time": time.strftime("%F %T"),
            "t_monotonic": time.monotonic(),
            "seq": seq,
            "source": source,
            "remote_online": int(bool(remote_online)),
            "raw_size": raw_size,
            "button_A": buttons["A"],
            "button_B": buttons["B"],
            "button_X": buttons["X"],
            "button_Y": buttons["Y"],
            "button_LB": buttons["LB"],
            "button_RB": buttons["RB"],
            "button_LT": buttons["LT"],
            "button_RT": buttons["RT"],
            "joystick_left": buttons["JL"],
            "joystick_right": buttons["JR"],
            "left_init": int(left.init_flag),
            "left_action": int(left.action_flag),
            "left_anchor_reset": int(left.anchor_reset),
            "right_init": int(right.init_flag),
            "right_action": int(right.action_flag),
            "enable": int(parsed["enable"]),
            "left_udp_raw_norm_mm": float(np.linalg.norm(left.udp_raw_delta_m * 1000.0)),
            "left_vrhandler_norm_mm": float(np.linalg.norm(left.vrhandler_delta_m * 1000.0)),
            "left_ctrl_raw_norm_mm": float(np.linalg.norm(left.ctrl_raw_delta_m * 1000.0)),
            "left_ctrl_from_vrhandler_norm_mm": float(
                np.linalg.norm(left.ctrl_raw_from_vrhandler_delta_m * 1000.0)
            ),
            "left_ctrl_filtered_norm_mm": float(np.linalg.norm(left.ctrl_filtered_delta_m * 1000.0)),
            "left_rokae_unfiltered_norm_before_limit_mm": left.rokae_unfiltered_norm_before_mm,
            "left_rokae_unfiltered_norm_after_limit_mm": left.rokae_unfiltered_norm_after_mm,
            "left_rokae_norm_before_limit_mm": left.rokae_delta_norm_before_mm,
            "left_rokae_norm_after_limit_mm": left.rokae_delta_norm_after_mm,
            "left_udp_raw_rot_deg": left.udp_raw_rot_angle_deg,
            "left_ctrl_raw_rot_deg": left.ctrl_raw_rot_angle_deg,
            "left_ctrl_filtered_rot_deg": left.ctrl_filtered_rot_angle_deg,
            "left_rokae_rot_deg": left.rokae_rot_angle_deg,
            "right_udp_raw_norm_mm": float(np.linalg.norm(right.udp_raw_delta_m * 1000.0)),
            "right_vrhandler_norm_mm": float(np.linalg.norm(right.vrhandler_delta_m * 1000.0)),
            "right_ctrl_raw_norm_mm": float(np.linalg.norm(right.ctrl_raw_delta_m * 1000.0)),
            "right_ctrl_from_vrhandler_norm_mm": float(
                np.linalg.norm(right.ctrl_raw_from_vrhandler_delta_m * 1000.0)
            ),
            "right_ctrl_filtered_norm_mm": float(np.linalg.norm(right.ctrl_filtered_delta_m * 1000.0)),
            "right_rokae_unfiltered_norm_before_limit_mm": right.rokae_unfiltered_norm_before_mm,
            "right_rokae_unfiltered_norm_after_limit_mm": right.rokae_unfiltered_norm_after_mm,
            "right_rokae_norm_before_limit_mm": right.rokae_delta_norm_before_mm,
            "right_rokae_norm_after_limit_mm": right.rokae_delta_norm_after_mm,
            "right_udp_raw_rot_deg": right.udp_raw_rot_angle_deg,
            "right_ctrl_raw_rot_deg": right.ctrl_raw_rot_angle_deg,
            "right_ctrl_filtered_rot_deg": right.ctrl_filtered_rot_angle_deg,
            "right_rokae_rot_deg": right.rokae_rot_angle_deg,
            "system_msg": getattr(system_msg, "msg", ""),
        }
        pos_sources = {
            "raw_left_pos_m": "left_raw_pos",
            "raw_right_pos_m": "right_raw_pos",
            "ctrl_left_pos_m": "left_ctrl_pos",
            "ctrl_right_pos_m": "right_ctrl_pos",
        }
        for prefix, key in pos_sources.items():
            self.put_vec(row, prefix, parsed[key])
        self.put_vec(row, "left_udp_raw_delta_mm", left.udp_raw_delta_m * 1000.0)
        self.put_vec(row, "left_vrhandler_delta_mm", left.vrhandler_delta_m * 1000.0)
        self.put_vec(row, "left_ctrl_raw_delta_mm", left.ctrl_raw_delta_m * 1000.0)
        self.put_vec(
            row,
            "left_ctrl_from_vrhandler_delta_mm",
            left.ctrl_raw_from_vrhandler_delta_m * 1000.0,
        )
        self.put_vec(row, "left_ctrl_filtered_delta_mm", left.ctrl_filtered_delta_m * 1000.0)
        self.put_vec(row, "left_rokae_unfiltered_delta_mm", left.rokae_unfiltered_delta_mm)
        self.put_vec(row, "left_rokae_delta_mm", left.rokae_delta_mm)
        self.put_vec(row, "right_udp_raw_delta_mm", right.udp_raw_delta_m * 1000.0)
        self.put_vec(row, "right_vrhandler_delta_mm", right.vrhandler_delta_m * 1000.0)
        self.put_vec(row, "right_ctrl_raw_delta_mm", right.ctrl_raw_delta_m * 1000.0)
        self.put_vec(
            row,
            "right_ctrl_from_vrhandler_delta_mm",
            right.ctrl_raw_from_vrhandler_delta_m * 1000.0,
        )
        self.put_vec(row, "right_ctrl_filtered_delta_mm", right.ctrl_filtered_delta_m * 1000.0)
        self.put_vec(row, "right_rokae_unfiltered_delta_mm", right.rokae_unfiltered_delta_mm)
        self.put_vec(row, "right_rokae_delta_mm", right.rokae_delta_mm)
        self.put_rot(row, "left_udp_raw_rot", left.udp_raw_rot)
        self.put_rot(row, "left_ctrl_raw_rot", left.ctrl_raw_rot)
        self.put_rot(row, "left_ctrl_filtered_rot", left.ctrl_filtered_rot)
        self.put_rot(row, "left_rokae_unfiltered_rot", left.rokae_unfiltered_rot)
        self.put_rot(row, "left_rokae_rot", left.rokae_rot)
        self.put_rot(row, "right_udp_raw_rot", right.udp_raw_rot)
        self.put_rot(row, "right_ctrl_raw_rot", right.ctrl_raw_rot)
        self.put_rot(row, "right_ctrl_filtered_rot", right.ctrl_filtered_rot)
        self.put_rot(row, "right_rokae_unfiltered_rot", right.rokae_unfiltered_rot)
        self.put_rot(row, "right_rokae_rot", right.rokae_rot)
        self.put_vec(row, "left_udp_raw_motion_rotvec_deg", left.udp_raw_motion_rotvec_deg)
        self.put_vec(row, "left_ctrl_raw_motion_rotvec_deg", left.ctrl_raw_motion_rotvec_deg)
        self.put_vec(row, "left_udp_raw_used_rotvec_deg", left.udp_raw_used_rotvec_deg)
        self.put_vec(row, "left_ctrl_raw_used_rotvec_deg", left.ctrl_raw_used_rotvec_deg)
        self.put_vec(row, "left_ctrl_filtered_rotvec_deg", left.ctrl_filtered_rotvec_deg)
        self.put_vec(row, "left_rokae_unfiltered_rotvec_deg", left.rokae_unfiltered_rotvec_deg)
        self.put_vec(row, "left_rokae_rotvec_deg", left.rokae_rotvec_deg)
        self.put_vec(row, "right_udp_raw_motion_rotvec_deg", right.udp_raw_motion_rotvec_deg)
        self.put_vec(row, "right_ctrl_raw_motion_rotvec_deg", right.ctrl_raw_motion_rotvec_deg)
        self.put_vec(row, "right_udp_raw_used_rotvec_deg", right.udp_raw_used_rotvec_deg)
        self.put_vec(row, "right_ctrl_raw_used_rotvec_deg", right.ctrl_raw_used_rotvec_deg)
        self.put_vec(row, "right_ctrl_filtered_rotvec_deg", right.ctrl_filtered_rotvec_deg)
        self.put_vec(row, "right_rokae_unfiltered_rotvec_deg", right.rokae_unfiltered_rotvec_deg)
        self.put_vec(row, "right_rokae_rotvec_deg", right.rokae_rotvec_deg)

        arm_cmd = list(arm_msg.command_joints_left) if arm_msg is not None else None
        arm_actual = list(arm_msg.joints_left) if arm_msg is not None else None
        self.put_joints(row, "arm_cmd_deg", arm_cmd)
        self.put_joints(row, "arm_actual_deg", arm_actual)
        row["arm_cmd_actual_max_deg"] = max_abs_deg(arm_cmd, arm_actual)
        self.writer.writerow(row)
        return row

    def write_summary(self, row):
        self.txt_fp.write(
            f"[{row['wall_time']}] seq={row['seq']} src={row['source']} "
            f"online={row['remote_online']} LB={row['button_LB']:.0f} X={row['button_X']:.0f} "
            f"left_action={row['left_action']} left_init={row['left_init']} "
            f"raw_mm="
            f"{fmt_vec([row['left_udp_raw_delta_mm_x'], row['left_udp_raw_delta_mm_y'], row['left_udp_raw_delta_mm_z']], 2)} "
            f"vrhandler_mm="
            f"{fmt_vec([row['left_vrhandler_delta_mm_x'], row['left_vrhandler_delta_mm_y'], row['left_vrhandler_delta_mm_z']], 2)} "
            f"ctrl_mm="
            f"{fmt_vec([row['left_ctrl_raw_delta_mm_x'], row['left_ctrl_raw_delta_mm_y'], row['left_ctrl_raw_delta_mm_z']], 2)} "
            f"ctrl_filtered_mm="
            f"{fmt_vec([row['left_ctrl_filtered_delta_mm_x'], row['left_ctrl_filtered_delta_mm_y'], row['left_ctrl_filtered_delta_mm_z']], 2)} "
            f"rokae_unfiltered_mm="
            f"{fmt_vec([row['left_rokae_unfiltered_delta_mm_x'], row['left_rokae_unfiltered_delta_mm_y'], row['left_rokae_unfiltered_delta_mm_z']], 2)} "
            f"left_rokae_delta_mm="
            f"{fmt_vec([row['left_rokae_delta_mm_x'], row['left_rokae_delta_mm_y'], row['left_rokae_delta_mm_z']], 2)} "
            f"raw_motion_rotvec_deg="
            f"{fmt_vec([row['left_udp_raw_motion_rotvec_deg_x'], row['left_udp_raw_motion_rotvec_deg_y'], row['left_udp_raw_motion_rotvec_deg_z']], 1)} "
            f"ctrl_motion_rotvec_deg="
            f"{fmt_vec([row['left_ctrl_raw_motion_rotvec_deg_x'], row['left_ctrl_raw_motion_rotvec_deg_y'], row['left_ctrl_raw_motion_rotvec_deg_z']], 1)} "
            f"rokae_rotvec_deg="
            f"{fmt_vec([row['left_rokae_rotvec_deg_x'], row['left_rokae_rotvec_deg_y'], row['left_rokae_rotvec_deg_z']], 1)} "
            f"limit_norm={row['left_rokae_norm_before_limit_mm']:.1f}->{row['left_rokae_norm_after_limit_mm']:.1f} "
            f"arm_cmd_actual_max_deg={row['arm_cmd_actual_max_deg']:.2f}\n"
        )

    @staticmethod
    def terminal_block(row, seq=None, source_extra=""):
        seq_value = row["seq"] if seq is None else seq
        lines = [
            (
                f"seq={seq_value} {source_extra}LB={row['button_LB']:.0f} "
                f"X={row['button_X']:.0f} left_action={row['left_action']} "
                f"left_init={row['left_init']}"
            ),
            (
                "  trans mm: "
                f"raw={fmt_vec([row['left_udp_raw_delta_mm_x'], row['left_udp_raw_delta_mm_y'], row['left_udp_raw_delta_mm_z']], 1)} "
                f"vrhandler={fmt_vec([row['left_vrhandler_delta_mm_x'], row['left_vrhandler_delta_mm_y'], row['left_vrhandler_delta_mm_z']], 1)}"
            ),
            (
                "            "
                f"ctrl={fmt_vec([row['left_ctrl_raw_delta_mm_x'], row['left_ctrl_raw_delta_mm_y'], row['left_ctrl_raw_delta_mm_z']], 1)} "
                f"rokae={fmt_vec([row['left_rokae_delta_mm_x'], row['left_rokae_delta_mm_y'], row['left_rokae_delta_mm_z']], 1)} "
                f"limit={row['left_rokae_norm_before_limit_mm']:.1f}->{row['left_rokae_norm_after_limit_mm']:.1f}"
            ),
            (
                "  rotvec deg motion: "
                f"raw={fmt_vec([row['left_udp_raw_motion_rotvec_deg_x'], row['left_udp_raw_motion_rotvec_deg_y'], row['left_udp_raw_motion_rotvec_deg_z']], 1)} "
                f"ctrl={fmt_vec([row['left_ctrl_raw_motion_rotvec_deg_x'], row['left_ctrl_raw_motion_rotvec_deg_y'], row['left_ctrl_raw_motion_rotvec_deg_z']], 1)}"
            ),
            (
                "  rotvec deg used:   "
                f"raw={fmt_vec([row['left_udp_raw_used_rotvec_deg_x'], row['left_udp_raw_used_rotvec_deg_y'], row['left_udp_raw_used_rotvec_deg_z']], 1)} "
                f"ctrl={fmt_vec([row['left_ctrl_raw_used_rotvec_deg_x'], row['left_ctrl_raw_used_rotvec_deg_y'], row['left_ctrl_raw_used_rotvec_deg_z']], 1)} "
                f"rokae={fmt_vec([row['left_rokae_rotvec_deg_x'], row['left_rokae_rotvec_deg_y'], row['left_rokae_rotvec_deg_z']], 1)}"
            ),
            f"  arm cmd-actual max deg: {row['arm_cmd_actual_max_deg']:.2f}",
        ]
        return "\n".join(lines)

    def close(self):
        self.txt_fp.write(f"\nVR UDP diagnostic session end: {time.strftime('%F %T')}\n")
        self.txt_fp.close()
        self.csv_fp.close()


def run_topic(args):
    import rclpy
    from rclpy.node import Node
    from arm_common.msg import ArmInfo
    from bridge_common.msg import BridgeInfo
    from system_common.msg import SystemInfo

    class TopicNode(Node):
        def __init__(self):
            super().__init__("vr_udp_diagnostic")
            self.parser = VrDeltaParser(args.position_limit_mm)
            self.logger = CsvLogger(args.csv, args.txt)
            self.seq = 0
            self.last_print = 0.0
            self.arm_msg = None
            self.system_msg = None
            self.create_subscription(BridgeInfo, "/bridge/get_info", self.on_bridge, 50)
            self.create_subscription(ArmInfo, "/arm/get_info", self.on_arm, 50)
            self.create_subscription(SystemInfo, "/system_vr/get_info", self.on_system, 10)
            self.get_logger().info(f"writing CSV: {args.csv}")
            self.get_logger().info(f"writing TXT: {args.txt}")

        def on_arm(self, msg):
            self.arm_msg = msg

        def on_system(self, msg):
            self.system_msg = msg

        def on_bridge(self, msg):
            self.seq += 1
            raw_data = list(msg.remote.data)
            if len(raw_data) != DATA_FLOAT_COUNT:
                self.get_logger().warn(
                    f"bridge remote.data size mismatch: {len(raw_data)} != {DATA_FLOAT_COUNT}"
                )
                return
            parsed = self.parser.process(raw_data, time.monotonic())
            row = self.logger.write_sample(
                self.seq,
                "bridge_topic",
                msg.remote.online,
                len(raw_data),
                parsed,
                self.arm_msg,
                self.system_msg,
            )
            now = time.monotonic()
            if now - self.last_print >= args.print_period:
                self.last_print = now
                self.logger.write_summary(row)
                print(self.logger.terminal_block(row))

        def destroy_node(self):
            self.logger.close()
            super().destroy_node()

    rclpy.init()
    node = TopicNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


def run_udp(args):
    parser = VrDeltaParser(args.position_limit_mm)
    logger = CsvLogger(args.csv, args.txt)
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    if hasattr(socket, "SO_REUSEPORT"):
        try:
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEPORT, 1)
        except OSError:
            pass
    sock.bind((args.bind_ip, args.port))
    sock.setblocking(False)
    print(f"listening UDP {args.bind_ip}:{args.port}; writing {args.csv}")
    seq = 0
    last_print = 0.0
    try:
        while True:
            ready, _, _ = select.select([sock], [], [], 1.0)
            if not ready:
                continue
            data, addr = sock.recvfrom(4096)
            if len(data) != DATA_SIZE_BYTES:
                print(f"skip UDP packet from {addr}: {len(data)} bytes != {DATA_SIZE_BYTES}")
                continue
            seq += 1
            floats = np.frombuffer(data, dtype=np.float32)
            parsed = parser.process(floats, time.monotonic())
            row = logger.write_sample(seq, "udp_socket", True, len(floats), parsed)
            now = time.monotonic()
            if now - last_print >= args.print_period:
                last_print = now
                logger.write_summary(row)
                print(logger.terminal_block(row, seq=seq, source_extra=f"from={addr} "))
    except KeyboardInterrupt:
        pass
    finally:
        sock.close()
        logger.close()


def parse_args():
    ap = argparse.ArgumentParser(
        description="Record VR UDP payload and the parsed deltas used by ROKAE teleop."
    )
    ap.add_argument(
        "--source",
        choices=("topic", "udp"),
        default="topic",
        help="topic subscribes /bridge/get_info safely; udp binds the raw UDP port directly.",
    )
    ap.add_argument("--bind-ip", default="0.0.0.0")
    ap.add_argument("--port", type=int, default=5015)
    ap.add_argument("--position-limit-mm", type=float, default=120.0)
    ap.add_argument("--print-period", type=float, default=0.2)
    ap.add_argument("--csv", default=CSV_PATH)
    ap.add_argument("--txt", default=TXT_PATH)
    return ap.parse_args()


def main():
    args = parse_args()
    if args.source == "topic":
        run_topic(args)
    else:
        run_udp(args)


if __name__ == "__main__":
    main()
