#!/usr/bin/env python3
import argparse
import csv
import json
import math
import os
import shlex
import subprocess
import sys
import tempfile
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


K_ARM_DOF = 7
DEFAULT_START_DEG = [11.934, 11.825, 3.724, 30.610, -0.251, 11.078, 0.000]
DEFAULT_TARGET_DEG = [0.0, 30.0, 0.0, 60.0, 0.0, 0.0, 0.0]
DEFAULT_VMAX_DEG = [175.0, 175.0, 270.0, 270.0, 240.0, 240.0, 240.0]
DEFAULT_AMAX_DEG = [1300.0, 1000.0, 2500.0, 2500.0, 5000.0, 5000.0, 5000.0]
DEFAULT_JMAX_DEG = [13000.0, 10000.0, 20000.0, 20000.0, 40000.0, 40000.0, 40000.0]
DEFAULT_MAX_DELTA_DEG = [0.7] * K_ARM_DOF
DEFAULT_CUR_DELTA_DEG = [15.0] * K_ARM_DOF
DEFAULT_MAX_ERROR_DEG = [15.0] * K_ARM_DOF
DEFAULT_MIN_START_STEP_DEG = [math.degrees(0.004)] * K_ARM_DOF
DEFAULT_START_KICK_RATIO = 1.0
DEFAULT_STOP_POS_EPS_DEG = [math.degrees(1e-6)] * K_ARM_DOF
DEFAULT_STOP_VEL_EPS_DEG = [math.degrees(1e-4)] * K_ARM_DOF
DEFAULT_STOP_ACC_EPS_DEG = [math.degrees(1e-3)] * K_ARM_DOF

REPO_ROOT = Path(os.environ.get("ROKAE_HOME", str(Path.home() / "rokae")))
LOG_DIR = REPO_ROOT / "logs"
DEFAULT_HEADER = REPO_ROOT / "src/system/src/motion/three_filter.h"
DEFAULT_STAGE1_JSON = REPO_ROOT / "src/config/arm_config/vr_filter_stage1.json"


def deg_to_rad(values):
    return [math.radians(v) for v in values]


def rad_to_deg_array(values):
    return np.asarray(values) * 180.0 / math.pi


def parse_deg_list(text, name):
    parts = [p.strip() for p in text.split(",") if p.strip()]
    if len(parts) != K_ARM_DOF:
        raise ValueError(f"{name} must contain {K_ARM_DOF} comma-separated values")
    return [float(p) for p in parts]


def parse_deg_scalar_or_list(text, name):
    parts = [p.strip() for p in text.split(",") if p.strip()]
    if len(parts) == 1:
        value = float(parts[0])
        return [value] * K_ARM_DOF
    if len(parts) != K_ARM_DOF:
        raise ValueError(f"{name} must be one value or {K_ARM_DOF} comma-separated values")
    return [float(p) for p in parts]


def load_stage1_json_config(json_path):
    cfg = {
        "cutF_hz": 2.0,
        "ki": 0.0,
        "maxDerivate": 0.8,
        "maxAcc": 0.01,
    }

    if not json_path.exists():
        return cfg

    with json_path.open("r", encoding="utf-8") as fp:
        raw = json.load(fp)

    for key in list(cfg.keys()):
        value = raw.get(key, cfg[key])
        if isinstance(value, (int, float)) and math.isfinite(float(value)):
            cfg[key] = float(value)
    if cfg["cutF_hz"] <= 0.0 and isinstance(raw.get("tau_s"), (int, float)):
        tau_s = float(raw["tau_s"])
        if math.isfinite(tau_s) and tau_s > 0.0:
            cfg["cutF_hz"] = 1.0 / (2.0 * math.pi * tau_s)
    return cfg


def detect_filter_kind(header_path):
    name = header_path.name
    if name == "three_filter.h":
        return "three"
    if name == "three_filter_with_jerk.h":
        return "three_with_jerk"
    if name == "three_filter_ruckig.h":
        return "three_ruckig"
    if name == "three_filter_ruckig_smooth.h":
        return "three_ruckig_smooth"
    if name == "septic_scurve_filter.h":
        return "septic_scurve"
    if name == "s_curve_filter.h":
        return "three"
    if name == "lowpass_filter.h":
        return "legacy"
    if name == "lowpass_filter_rokae.h":
        return "rokae"
    if name == "lowpass_filter_green.h":
        return "green"
    if name == "five_filter.h":
        return "five"
    if name == "new_filter.h":
        return "new"
    if name == "new2.h":
        return "new2"
    if name == "new3.h":
        return "new3"
    if name == "new4.h":
        return "new4"
    if name == "new5.h":
        return "new5"
    if name == "new7.h":
        return "new7"
    if name == "new8.h":
        return "new8"
    if name == "new9.h":
        return "new9"
    if name == "new10.h":
        return "new10"
    if name == "new11.h":
        return "new11"
    if name == "arm_vel_planner.hpp":
        return "arm_vel_planner"
    if name == "algorithms.h":
        return "algorithms"
    raise ValueError(
        "unsupported filter header, currently supports: "
        "three_filter.h, three_filter_with_jerk.h, three_filter_ruckig.h, "
        "three_filter_ruckig_smooth.h, "
        "septic_scurve_filter.h, "
        "s_curve_filter.h, lowpass_filter.h, five_filter.h, new_filter.h, new2.h, new3.h, new4.h, new5.h, new7.h, new8.h, new9.h, new10.h, new11.h, "
        "arm_vel_planner.hpp, algorithms.h, "
        "lowpass_filter_rokae.h, lowpass_filter_green.h"
    )


def cpp_array(values):
    return "{ " + ", ".join(f"{v:.17g}" for v in values) + " }"


def format_deg(values):
    return "[" + ", ".join(f"{v:7.3f}" for v in values) + "]"


def build_cpp_source(kind, header_path, cfg, csv_path, secondary_kind=None, secondary_header_path=None):
    header_literal = str(header_path).replace("\\", "\\\\").replace('"', '\\"')
    csv_literal = str(csv_path).replace("\\", "\\\\").replace('"', '\\"')
    algorithms_cpp_literal = str((header_path.parent / "algorithms.cpp").resolve()).replace("\\", "\\\\").replace('"', '\\"')
    secondary_include = ""
    if secondary_header_path is not None:
        secondary_literal = str(secondary_header_path).replace("\\", "\\\\").replace('"', '\\"')
        secondary_include = f'#include "{secondary_literal}"\n'

    common_prefix = f"""#include <array>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include "{header_literal}"
{secondary_include}

namespace {{
constexpr int kArmDof = {K_ARM_DOF};
constexpr std::array<double, kArmDof> kDefaultVmaxDeg = {cpp_array(DEFAULT_VMAX_DEG)};
constexpr std::array<double, kArmDof> kDefaultAmaxDeg = {cpp_array(DEFAULT_AMAX_DEG)};
constexpr std::array<double, kArmDof> kDefaultJmaxDeg = {cpp_array(DEFAULT_JMAX_DEG)};

double max_abs_diff(const std::array<double, kArmDof>& a,
                    const std::array<double, kArmDof>& b) {{
    double diff = 0.0;
    for (int i = 0; i < kArmDof; ++i) {{
        diff = std::max(diff, std::abs(a[i] - b[i]));
    }}
    return diff;
}}

void write_row(std::ofstream& os,
               int step,
               double t,
               const std::array<double, kArmDof>& joints,
               const std::array<double, kArmDof>& velocity,
               const std::array<double, kArmDof>& acceleration) {{
    os << step << "," << std::fixed << std::setprecision(9) << t;
    for (int i = 0; i < kArmDof; ++i) {{
        os << "," << std::setprecision(15) << joints[i];
    }}
    for (int i = 0; i < kArmDof; ++i) {{
        os << "," << std::setprecision(15) << velocity[i];
    }}
    for (int i = 0; i < kArmDof; ++i) {{
        os << "," << std::setprecision(15) << acceleration[i];
    }}
    os << "\\n";
}}

void write_cascade_row(std::ofstream& os,
                       int step,
                       double t,
                       const std::array<double, kArmDof>& stage1_joints,
                       const std::array<double, kArmDof>& stage2_joints,
                       const std::array<double, kArmDof>& velocity,
                       const std::array<double, kArmDof>& acceleration) {{
    os << step << "," << std::fixed << std::setprecision(9) << t;
    for (int i = 0; i < kArmDof; ++i) {{
        os << "," << std::setprecision(15) << stage1_joints[i];
    }}
    for (int i = 0; i < kArmDof; ++i) {{
        os << "," << std::setprecision(15) << stage2_joints[i];
    }}
    for (int i = 0; i < kArmDof; ++i) {{
        os << "," << std::setprecision(15) << velocity[i];
    }}
    for (int i = 0; i < kArmDof; ++i) {{
        os << "," << std::setprecision(15) << acceleration[i];
    }}
    os << "\\n";
}}

template <typename T, typename = void>
struct has_get_velocity_snake : std::false_type {{}};

template <typename T>
struct has_get_velocity_snake<T, std::void_t<decltype(std::declval<const T&>().get_velocity())>>
    : std::true_type {{}};

template <typename T, typename = void>
struct has_get_velocity_camel : std::false_type {{}};

template <typename T>
struct has_get_velocity_camel<T, std::void_t<decltype(std::declval<const T&>().getVelocity())>>
    : std::true_type {{}};

template <typename T, typename = void>
struct has_get_acceleration_snake : std::false_type {{}};

template <typename T>
struct has_get_acceleration_snake<T, std::void_t<decltype(std::declval<const T&>().get_acceleration())>>
    : std::true_type {{}};

template <typename T, typename = void>
struct has_get_acceleration_camel : std::false_type {{}};

template <typename T>
struct has_get_acceleration_camel<T, std::void_t<decltype(std::declval<const T&>().getAcceleration())>>
    : std::true_type {{}};

template <typename T>
double maybe_get_velocity(const T& filter) {{
    if constexpr (has_get_velocity_snake<T>::value) {{
        return filter.get_velocity();
    }} else if constexpr (has_get_velocity_camel<T>::value) {{
        return filter.getVelocity();
    }} else {{
        return std::numeric_limits<double>::quiet_NaN();
    }}
}}

template <typename T>
double maybe_get_acceleration(const T& filter) {{
    if constexpr (has_get_acceleration_snake<T>::value) {{
        return filter.get_acceleration();
    }} else if constexpr (has_get_acceleration_camel<T>::value) {{
        return filter.getAcceleration();
    }} else {{
        return std::numeric_limits<double>::quiet_NaN();
    }}
}}

template <typename T>
auto maybe_set_dt_impl(int, T& filter, double dt)
    -> decltype(filter.set_dt(dt), void()) {{
    filter.set_dt(dt);
}}

template <typename T>
void maybe_set_dt_impl(long, T&, double) {{}}

template <typename T>
void maybe_set_dt(T& filter, double dt) {{
    maybe_set_dt_impl(0, filter, dt);
}}

template <typename T>
auto maybe_set_joint_index_impl(int, T& filter, int joint_index)
    -> decltype(filter.set_joint_index(joint_index), void()) {{
    filter.set_joint_index(joint_index);
}}

template <typename T>
void maybe_set_joint_index_impl(long, T&, int) {{}}

template <typename T>
void maybe_set_joint_index(T& filter, int joint_index) {{
    maybe_set_joint_index_impl(0, filter, joint_index);
}}

template <typename T>
auto maybe_set_dynamic_limits_deg_impl(
    int,
    T& filter,
    double vmax_deg,
    double amax_deg,
    double jmax_deg) -> decltype(filter.set_dynamic_limits_deg(vmax_deg, amax_deg, jmax_deg), void()) {{
    filter.set_dynamic_limits_deg(vmax_deg, amax_deg, jmax_deg);
}}

template <typename T>
void maybe_set_dynamic_limits_deg_impl(long, T&, double, double, double) {{}}

template <typename T>
void maybe_set_dynamic_limits_deg(T& filter,
                                  double vmax_deg,
                                  double amax_deg,
                                  double jmax_deg) {{
    maybe_set_dynamic_limits_deg_impl(0, filter, vmax_deg, amax_deg, jmax_deg);
}}

template <typename T>
auto maybe_set_min_duration_impl(int, T& filter, double min_duration)
    -> decltype(filter.set_min_duration(min_duration), void()) {{
    filter.set_min_duration(min_duration);
}}

template <typename T>
void maybe_set_min_duration_impl(long, T&, double) {{}}

template <typename T>
void maybe_set_min_duration(T& filter, double min_duration) {{
    maybe_set_min_duration_impl(0, filter, min_duration);
}}

template <typename T>
auto maybe_set_target_eps_impl(int, T& filter, double target_eps)
    -> decltype(filter.set_target_eps(target_eps), void()) {{
    filter.set_target_eps(target_eps);
}}

template <typename T>
void maybe_set_target_eps_impl(long, T&, double) {{}}

template <typename T>
void maybe_set_target_eps(T& filter, double target_eps) {{
    maybe_set_target_eps_impl(0, filter, target_eps);
}}

template <typename T>
auto maybe_set_duration_scale_impl(int, T& filter, double duration_scale)
    -> decltype(filter.set_duration_scale(duration_scale), void()) {{
    filter.set_duration_scale(duration_scale);
}}

template <typename T>
void maybe_set_duration_scale_impl(long, T&, double) {{}}

template <typename T>
void maybe_set_duration_scale(T& filter, double duration_scale) {{
    maybe_set_duration_scale_impl(0, filter, duration_scale);
}}

template <typename T>
auto init_filter_impl(int, T& filter, double current, int joint_index)
    -> decltype(filter.init(current, joint_index), void()) {{
    filter.init(current, joint_index);
}}

template <typename T>
void init_filter_impl(long, T& filter, double current, int) {{
    filter.init(current);
}}

template <typename T>
void init_filter(T& filter, double current, int joint_index) {{
    init_filter_impl(0, filter, current, joint_index);
}}

template <typename T>
auto maybe_apply_coordinated_limits_impl(
    int,
    T filters[kArmDof],
    const std::array<double, kArmDof>& current,
    const std::array<double, kArmDof>& target,
    const std::array<double, kArmDof>& vmax_deg,
    const std::array<double, kArmDof>& amax_deg,
    const std::array<double, kArmDof>& jmax_deg)
    -> decltype(T::apply_coordinated_limits_deg(filters, current, target, vmax_deg, amax_deg, jmax_deg), void()) {{
    T::apply_coordinated_limits_deg(filters, current, target, vmax_deg, amax_deg, jmax_deg);
}}

template <typename T>
void maybe_apply_coordinated_limits_impl(
    long,
    T[kArmDof],
    const std::array<double, kArmDof>&,
    const std::array<double, kArmDof>&,
    const std::array<double, kArmDof>&,
    const std::array<double, kArmDof>&,
    const std::array<double, kArmDof>&) {{}}

template <typename T>
void maybe_apply_coordinated_limits(
    T filters[kArmDof],
    const std::array<double, kArmDof>& current,
    const std::array<double, kArmDof>& target,
    const std::array<double, kArmDof>& vmax_deg,
    const std::array<double, kArmDof>& amax_deg,
    const std::array<double, kArmDof>& jmax_deg) {{
    maybe_apply_coordinated_limits_impl(0, filters, current, target, vmax_deg, amax_deg, jmax_deg);
}}
}}  // namespace

int main() {{
    const std::array<double, kArmDof> start = {cpp_array(cfg["start_rad"])};
    const std::array<double, kArmDof> target = {cpp_array(cfg["target_rad"])};
    const std::array<double, kArmDof> vmax = {cpp_array(cfg["vmax_rad"])};
    const std::array<double, kArmDof> amax = {cpp_array(cfg["amax_rad"])};
    const std::array<double, kArmDof> jmax = {cpp_array(cfg["jmax_rad"])};
    const std::array<double, kArmDof> vmax_deg = {cpp_array(cfg["vmax_deg"])};
    const std::array<double, kArmDof> amax_deg = {cpp_array(cfg["amax_deg"])};
    const std::array<double, kArmDof> jmax_deg = {cpp_array(cfg["jmax_deg"])};
    const std::array<double, kArmDof> max_delta = {cpp_array(cfg["max_delta_rad"])};
    const std::array<double, kArmDof> cur_delta = {cpp_array(cfg["cur_delta_rad"])};
    const std::array<double, kArmDof> max_error = {cpp_array(cfg["max_error_rad"])};
    const std::array<double, kArmDof> min_start_step = {cpp_array(cfg["min_start_step_rad"])};
    const std::array<double, kArmDof> stop_pos_eps = {cpp_array(cfg["stop_pos_eps_rad"])};
    const std::array<double, kArmDof> stop_vel_eps = {cpp_array(cfg["stop_vel_eps_rad"])};
    const std::array<double, kArmDof> stop_acc_eps = {cpp_array(cfg["stop_acc_eps_rad"])};
    const std::array<double, kArmDof> new3_max_snap = {cpp_array(cfg["new3_max_snap_rad"])};
    const std::array<double, kArmDof> new4_max_snap = {cpp_array(cfg["new4_max_snap_rad"])};
    const std::array<double, kArmDof> new5_max_snap = {cpp_array(cfg["new5_max_snap_rad"])};
    const std::array<double, kArmDof> new7_max_snap = {cpp_array(cfg["new7_max_snap_rad"])};
    const std::array<double, kArmDof> secondary_max_delta = {cpp_array(cfg["secondary_max_delta_rad"])};
    const std::array<double, kArmDof> secondary_cur_delta = {cpp_array(cfg["secondary_cur_delta_rad"])};
    const double dt = {cfg["dt"]:.17g};
    const double min_duration = {cfg["min_duration"]:.17g};
    const double target_eps = {cfg["target_eps_rad"]:.17g};
    const double duration_scale = {cfg["duration_scale"]:.17g};
    const double start_kick_velocity_ratio = {cfg["start_kick_velocity_ratio"]:.17g};
    const double new4_reversal_jerk_boost = {cfg["new4_reversal_jerk_boost"]:.17g};
    const double new4_reversal_snap_boost = {cfg["new4_reversal_snap_boost"]:.17g};
    const double new4_feedback_anchor_soft = {cfg["new4_feedback_anchor_soft"]:.17g};
    const double new4_feedback_anchor_hard = {cfg["new4_feedback_anchor_hard"]:.17g};
    const double new5_target_deadband_deg = {cfg["new5_target_deadband_deg"]:.17g};
    const double new5_target_filter_alpha = {cfg["new5_target_filter_alpha"]:.17g};
    const double new5_scale_filter_alpha = {cfg["new5_scale_filter_alpha"]:.17g};
    const double new7_target_deadband_deg = {cfg["new7_target_deadband_deg"]:.17g};
    const double new8_target_deadband_deg = {cfg["new8_target_deadband_deg"]:.17g};
    const double new9_target_deadband_deg = {cfg["new9_target_deadband_deg"]:.17g};
    const double new10_target_deadband_deg = {cfg["new10_target_deadband_deg"]:.17g};
    const double new11_target_deadband_deg = {cfg["new11_target_deadband_deg"]:.17g};
    const int max_steps = {cfg["steps"]};
    const double reach_tol = {cfg["reach_tol_rad"]:.17g};

    std::array<double, kArmDof> actual = start;
    std::array<double, kArmDof> cmd = start;
    std::array<double, kArmDof> velocity = {{}};
    std::array<double, kArmDof> acceleration = {{}};
    std::ofstream csv("{csv_literal}");
"""
    if secondary_kind is not None:
        if not (kind == "legacy" and secondary_kind == "five"):
            raise ValueError(
                "secondary filter chain currently supports only "
                "lowpass_filter.h -> five_filter.h"
            )
        filters_init = (
            "    std::array<LowPassFilter, kArmDof> stage1_filters;\n"
            "    std::array<QuinticFilter, kArmDof> stage2_filters;\n"
            "    std::array<double, kArmDof> stage1_cmd = start;\n"
            "    for (int i = 0; i < kArmDof; ++i) {\n"
            f"        stage1_filters[i].set_alpha({cfg['alpha']:.17g});\n"
            "        stage1_filters[i].set_max_delta(max_delta[i]);\n"
            "        stage1_filters[i].set_cur_delta(cur_delta[i]);\n"
            "        stage1_filters[i].init(start[i]);\n"
            f"        stage2_filters[i].set_alpha({cfg['secondary_alpha']:.17g});\n"
            "        stage2_filters[i].set_max_delta(secondary_max_delta[i]);\n"
            "        stage2_filters[i].set_cur_delta(secondary_cur_delta[i]);\n"
            "        stage2_filters[i].init(start[i]);\n"
            "    }\n"
        )
        loop_body = """
    csv << "step,t";
    for (int i = 0; i < kArmDof; ++i) {
        csv << ",stage1_j" << (i + 1);
    }
    for (int i = 0; i < kArmDof; ++i) {
        csv << ",stage2_j" << (i + 1);
    }
    for (int i = 0; i < kArmDof; ++i) {
        csv << ",v" << (i + 1);
    }
    for (int i = 0; i < kArmDof; ++i) {
        csv << ",a" << (i + 1);
    }
    csv << "\\n";
    write_cascade_row(csv, 0, 0.0, stage1_cmd, cmd, velocity, acceleration);
    for (int step = 1; step <= max_steps; ++step) {
        for (int i = 0; i < kArmDof; ++i) {
            stage1_cmd[i] = stage1_filters[i].update(target[i], actual[i]);
            cmd[i] = stage2_filters[i].update(stage1_cmd[i], actual[i]);
            velocity[i] = std::numeric_limits<double>::quiet_NaN();
            acceleration[i] = std::numeric_limits<double>::quiet_NaN();
        }
        write_cascade_row(csv, step, step * dt, stage1_cmd, cmd, velocity, acceleration);
        actual = cmd;
        if (max_abs_diff(cmd, target) <= reach_tol) {
            break;
        }
    }
    return 0;
}
"""
        return common_prefix + filters_init + loop_body

    if kind in {"three", "three_with_jerk", "three_ruckig", "three_ruckig_smooth", "septic_scurve"}:
        filters_init = "    std::array<LowPassFilter, kArmDof> filters = {\n"
        for i in range(K_ARM_DOF):
            filters_init += (
                "        LowPassFilter("
                f"{cfg['dt']:.17g}, {cfg['kp']:.17g}, {cfg['kd']:.17g}, "
                f"vmax[{i}], amax[{i}], jmax[{i}], max_error[{i}])"
            )
            filters_init += ",\n" if i + 1 != K_ARM_DOF else "\n"
        filters_init += "    };\n"
        filters_init += (
            "    for (int i = 0; i < kArmDof; ++i) {\n"
            "        maybe_set_dt(filters[i], dt);\n"
            "        maybe_set_joint_index(filters[i], i);\n"
            "        maybe_set_dynamic_limits_deg(filters[i], vmax_deg[i], amax_deg[i], jmax_deg[i]);\n"
            "        maybe_set_min_duration(filters[i], min_duration);\n"
            "        maybe_set_target_eps(filters[i], target_eps);\n"
            "        maybe_set_duration_scale(filters[i], duration_scale);\n"
            "        init_filter(filters[i], start[i], i);\n"
            "    }\n"
        )
        if kind in {"three_with_jerk", "three_ruckig_smooth", "septic_scurve"}:
            filters_init += (
                "    for (int i = 0; i < kArmDof; ++i) {\n"
                "        filters[i].set_max_delta(max_delta[i]);\n"
                "        filters[i].set_cur_delta(cur_delta[i]);\n"
                "    }\n"
            )
    elif kind in {"legacy", "green"}:
        filters_init = (
            "    std::array<LowPassFilter, kArmDof> filters;\n"
            "    for (int i = 0; i < kArmDof; ++i) {\n"
            f"        filters[i].set_alpha({cfg['alpha']:.17g});\n"
            "        filters[i].set_max_delta(max_delta[i]);\n"
            "        filters[i].set_cur_delta(cur_delta[i]);\n"
            "        filters[i].init(start[i]);\n"
            "    }\n"
        )
    elif kind == "five":
        filters_init = (
            "    std::array<QuinticFilter, kArmDof> filters;\n"
            "    for (int i = 0; i < kArmDof; ++i) {\n"
            f"        filters[i].set_alpha({cfg['alpha']:.17g});\n"
            "        filters[i].set_max_delta(max_delta[i]);\n"
            "        filters[i].set_cur_delta(cur_delta[i]);\n"
            "        filters[i].init(start[i]);\n"
            "    }\n"
        )
    elif kind == "new":
        filters_init = (
            "    std::array<LowPassFilter, kArmDof> filters = {\n"
        )
        for i in range(K_ARM_DOF):
            filters_init += (
                "        LowPassFilter("
                f"{cfg['dt']:.17g}, {cfg['kp']:.17g}, {cfg['kd']:.17g}, "
                f"vmax[{i}], amax[{i}], jmax[{i}], max_error[{i}])"
            )
            filters_init += ",\n" if i + 1 != K_ARM_DOF else "\n"
        filters_init += (
            "    };\n"
            "    for (int i = 0; i < kArmDof; ++i) {\n"
            f"        filters[i].set_alpha({cfg['alpha']:.17g});\n"
            "        filters[i].set_max_delta(max_delta[i]);\n"
            "        filters[i].set_cur_delta(cur_delta[i]);\n"
            "        filters[i].init(start[i]);\n"
            "    }\n"
        )
    elif kind == "new2":
        filters_init = (
            "    std::array<LowPassFilter, kArmDof> filters;\n"
            "    for (int i = 0; i < kArmDof; ++i) {\n"
            f"        filters[i] = LowPassFilter();\n"
            f"        filters[i].set_dt({cfg['dt']:.17g});\n"
            f"        filters[i].set_alpha({cfg['new2_alpha']:.17g});\n"
            "        filters[i].set_max_delta(max_delta[i]);\n"
            "        filters[i].set_cur_delta(cur_delta[i]);\n"
            "        filters[i].set_start_kick(min_start_step[i]);\n"
            "        filters[i].set_start_kick_velocity_ratio(start_kick_velocity_ratio);\n"
            "        filters[i].set_stop_eps(stop_pos_eps[i], stop_vel_eps[i], stop_acc_eps[i]);\n"
            "        filters[i].set_joint_index(i);\n"
            "        filters[i].set_dynamic_limits(vmax[i], amax[i], jmax[i]);\n"
            "        filters[i].init(start[i]);\n"
            "    }\n"
        )
    elif kind == "new3":
        filters_init = (
            "    std::array<LowPassFilter, kArmDof> filters;\n"
            "    for (int i = 0; i < kArmDof; ++i) {\n"
            f"        filters[i] = LowPassFilter();\n"
            f"        filters[i].set_dt({cfg['dt']:.17g});\n"
            f"        filters[i].set_alpha({cfg['new3_alpha']:.17g});\n"
            "        filters[i].set_max_delta(max_delta[i]);\n"
            "        filters[i].set_cur_delta(cur_delta[i]);\n"
            "        filters[i].set_start_kick(min_start_step[i]);\n"
            "        filters[i].set_start_kick_velocity_ratio(start_kick_velocity_ratio);\n"
            "        filters[i].set_stop_eps(stop_pos_eps[i], stop_vel_eps[i], stop_acc_eps[i]);\n"
            "        filters[i].set_joint_index(i);\n"
            "        filters[i].set_dynamic_limits(vmax[i], amax[i], jmax[i]);\n"
            "        filters[i].set_max_snap(new3_max_snap[i]);\n"
            "        filters[i].init(start[i]);\n"
            "    }\n"
        )
    elif kind == "new4":
        filters_init = (
            "    std::array<LowPassFilter, kArmDof> filters;\n"
            "    for (int i = 0; i < kArmDof; ++i) {\n"
            f"        filters[i] = LowPassFilter();\n"
            f"        filters[i].set_dt({cfg['dt']:.17g});\n"
            f"        filters[i].set_alpha({cfg['new4_alpha']:.17g});\n"
            "        filters[i].set_max_delta(max_delta[i]);\n"
            "        filters[i].set_cur_delta(cur_delta[i]);\n"
            "        filters[i].set_start_kick(min_start_step[i]);\n"
            "        filters[i].set_stop_eps(stop_pos_eps[i], stop_vel_eps[i], stop_acc_eps[i]);\n"
            "        filters[i].set_joint_index(i);\n"
            "        filters[i].set_dynamic_limits(vmax[i], amax[i], jmax[i]);\n"
            "        filters[i].set_max_snap(new4_max_snap[i]);\n"
            "        filters[i].set_reversal_boost(new4_reversal_jerk_boost, new4_reversal_snap_boost);\n"
            "        filters[i].set_feedback_anchor(new4_feedback_anchor_soft, new4_feedback_anchor_hard);\n"
            "        filters[i].init(start[i]);\n"
            "    }\n"
        )
    elif kind == "new5":
        filters_init = (
            "    std::array<LowPassFilter, kArmDof> filters;\n"
            "    for (int i = 0; i < kArmDof; ++i) {\n"
            f"        filters[i] = LowPassFilter();\n"
            f"        filters[i].set_dt({cfg['dt']:.17g});\n"
            f"        filters[i].set_alpha({cfg['new5_alpha']:.17g});\n"
            "        filters[i].set_max_delta(max_delta[i]);\n"
            "        filters[i].set_cur_delta(cur_delta[i]);\n"
            "        filters[i].set_start_kick(min_start_step[i]);\n"
            "        filters[i].set_stop_eps(stop_pos_eps[i], stop_vel_eps[i], stop_acc_eps[i]);\n"
            "        filters[i].set_joint_index(i);\n"
            "        filters[i].set_dynamic_limits(vmax[i], amax[i], jmax[i]);\n"
            "        filters[i].set_max_snap(new5_max_snap[i]);\n"
            "        filters[i].set_target_filter_deg(new5_target_deadband_deg, new5_target_filter_alpha);\n"
            "        filters[i].set_scale_filter_alpha(new5_scale_filter_alpha);\n"
            "        filters[i].init(start[i]);\n"
            "    }\n"
        )
    elif kind == "new7":
        filters_init = (
            "    std::array<LowPassFilter, kArmDof> filters;\n"
            "    for (int i = 0; i < kArmDof; ++i) {\n"
            f"        filters[i] = LowPassFilter();\n"
            f"        filters[i].set_dt({cfg['dt']:.17g});\n"
            f"        filters[i].set_alpha({cfg['new7_alpha']:.17g});\n"
            "        filters[i].set_max_delta(max_delta[i]);\n"
            "        filters[i].set_cur_delta(cur_delta[i]);\n"
            "        filters[i].set_dynamic_limits(vmax[i], amax[i], jmax[i]);\n"
            "        filters[i].set_max_snap(new7_max_snap[i]);\n"
            "        filters[i].enable_start_step(true);\n"
            "        filters[i].set_target_deadband(std::abs(new7_target_deadband_deg) * M_PI / 180.0);\n"
            "        filters[i].init(start[i]);\n"
            "    }\n"
        )
    elif kind == "new8":
        filters_init = (
            "    std::array<LowPassFilter, kArmDof> filters;\n"
            "    for (int i = 0; i < kArmDof; ++i) {\n"
            f"        filters[i] = LowPassFilter();\n"
            f"        filters[i].set_dt({cfg['dt']:.17g});\n"
            f"        filters[i].set_alpha({cfg['new8_alpha']:.17g});\n"
            "        filters[i].set_max_delta(max_delta[i]);\n"
            "        filters[i].set_cur_delta(cur_delta[i]);\n"
            "        filters[i].set_dynamic_limits(vmax[i], amax[i], jmax[i]);\n"
            "        filters[i].set_target_deadband_deg(new8_target_deadband_deg);\n"
            "        filters[i].set_stop_eps(stop_pos_eps[i], stop_vel_eps[i], stop_acc_eps[i]);\n"
            "        filters[i].init(start[i]);\n"
            "    }\n"
        )
    elif kind == "new9":
        filters_init = (
            "    std::array<LowPassFilter, kArmDof> filters;\n"
            "    for (int i = 0; i < kArmDof; ++i) {\n"
            f"        filters[i] = LowPassFilter();\n"
            f"        filters[i].set_dt({cfg['dt']:.17g});\n"
            f"        filters[i].set_alpha({cfg['new9_alpha']:.17g});\n"
            "        filters[i].set_max_delta(max_delta[i]);\n"
            "        filters[i].set_cur_delta(cur_delta[i]);\n"
            "        filters[i].set_dynamic_limits_deg(vmax_deg[i], amax_deg[i], jmax_deg[i], 120000.0);\n"
            "        filters[i].set_target_filter_deg(new9_target_deadband_deg, 1.0, 0.2);\n"
            "        filters[i].set_intent_lead_deg(0.30, 1.50, 0.10);\n"
            "        filters[i].set_trend_detection_deg(0.00001, 0.001, 2);\n"
            "        filters[i].set_stop_eps(stop_pos_eps[i], stop_vel_eps[i], stop_acc_eps[i], stop_acc_eps[i] * 10.0);\n"
            "        filters[i].init(start[i]);\n"
            "    }\n"
        )
    elif kind == "new10":
        filters_init = (
            "    std::array<LowPassFilter, kArmDof> filters;\n"
            "    for (int i = 0; i < kArmDof; ++i) {\n"
            f"        filters[i] = LowPassFilter();\n"
            f"        filters[i].set_dt({cfg['dt']:.17g});\n"
            f"        filters[i].set_alpha({cfg['new10_alpha']:.17g});\n"
            "        filters[i].set_max_delta(max_delta[i]);\n"
            "        filters[i].set_min_start_delta_deg(0.3);\n"
            "        filters[i].set_cur_delta(cur_delta[i]);\n"
            "        filters[i].set_dynamic_limits_deg(vmax_deg[i], amax_deg[i], jmax_deg[i], 120000.0);\n"
            "        filters[i].set_target_filter_deg(new10_target_deadband_deg, 1.0, 0.2);\n"
            "        filters[i].set_intent_lead_deg(0.50, 2.00, 0.10);\n"
            "        filters[i].set_trend_detection_deg(0.00001, 0.001, 2);\n"
            "        filters[i].set_stop_eps(stop_pos_eps[i], stop_vel_eps[i], stop_acc_eps[i], stop_acc_eps[i] * 10.0);\n"
            "        filters[i].init(start[i]);\n"
            "    }\n"
        )
    elif kind == "new11":
        filters_init = (
            "    std::array<LowPassFilter, kArmDof> filters;\n"
            "    for (int i = 0; i < kArmDof; ++i) {\n"
            f"        filters[i] = LowPassFilter();\n"
            f"        filters[i].set_dt({cfg['dt']:.17g});\n"
            f"        filters[i].set_alpha({cfg['new11_alpha']:.17g});\n"
            "        filters[i].set_max_delta(max_delta[i]);\n"
            "        filters[i].set_min_step_deg(0.3);\n"
            "        filters[i].set_cur_delta(cur_delta[i]);\n"
            "        filters[i].set_dynamic_limits_deg(vmax_deg[i], amax_deg[i], jmax_deg[i], 120000.0);\n"
            "        filters[i].enable_fast_start(true);\n"
            "        filters[i].set_target_filter_deg(new11_target_deadband_deg, 1.0, 0.2);\n"
            "        filters[i].set_intent_lead_deg(0.50, 2.00, 0.10);\n"
            "        filters[i].set_trend_detection_deg(0.00001, 0.001, 2);\n"
            "        filters[i].init(start[i]);\n"
            "    }\n"
        )
    elif kind == "arm_vel_planner":
        filters_init = (
            "    std::array<ArmVelPlanner, kArmDof> filters = {\n"
        )
        for i in range(K_ARM_DOF):
            filters_init += (
                "        ArmVelPlanner("
                f"{cfg['vmax_rad'][i]:.17g}, {cfg['amax_rad'][i]:.17g}, {cfg['jmax_rad'][i]:.17g}, "
                f"{cfg['tau']:.17g}, {cfg['dt']:.17g})"
            )
            filters_init += ",\n" if i + 1 != K_ARM_DOF else "\n"
        filters_init += (
            "    };\n"
            "    for (int i = 0; i < kArmDof; ++i) {\n"
            "        filters[i].reset(start[i]);\n"
            "    }\n"
        )
    elif kind == "algorithms":
        filters_init = (
            "    std::array<Alg::filterOneClass, kArmDof> filters;\n"
            f"    const double cut_f_hz = {cfg['cutF_hz']:.17g};\n"
            f"    const double ki = {cfg['ki']:.17g};\n"
            f"    const double max_derivate = {cfg['maxDerivate']:.17g};\n"
            f"    const double max_acc = {cfg['maxAcc']:.17g};\n"
            "    for (int i = 0; i < kArmDof; ++i) {\n"
            "        filters[i].init(dt, cut_f_hz, ki, start[i], max_derivate);\n"
            "        filters[i].setMaxAcc(max_acc);\n"
            "    }\n"
        )
    elif kind == "rokae":
        filters_init = (
            "    std::array<LowPassFilter, kArmDof> filters;\n"
            "    for (int i = 0; i < kArmDof; ++i) {\n"
            f"        filters[i].set_alpha({cfg['alpha']:.17g});\n"
            "        filters[i].set_max_delta(max_delta[i]);\n"
            "        filters[i].set_cur_delta(cur_delta[i]);\n"
            "        filters[i].set_dt(dt);\n"
            "        filters[i].set_dynamic_limits(vmax[i], amax[i], jmax[i]);\n"
            "        filters[i].init(start[i]);\n"
            "    }\n"
        )
    else:
        raise ValueError(f"unsupported filter kind: {kind}")

    loop_body = """
    csv << "step,t";
    for (int i = 0; i < kArmDof; ++i) {
        csv << ",j" << (i + 1);
    }
    for (int i = 0; i < kArmDof; ++i) {
        csv << ",v" << (i + 1);
    }
    for (int i = 0; i < kArmDof; ++i) {
        csv << ",a" << (i + 1);
    }
    csv << "\\n";
    write_row(csv, 0, 0.0, cmd, velocity, acceleration);
    for (int step = 1; step <= max_steps; ++step) {
        for (int i = 0; i < kArmDof; ++i) {
            cmd[i] = filters[i].update(target[i], actual[i]);
            velocity[i] = maybe_get_velocity(filters[i]);
            acceleration[i] = maybe_get_acceleration(filters[i]);
        }
        write_row(csv, step, step * dt, cmd, velocity, acceleration);
        actual = cmd;
        if (max_abs_diff(cmd, target) <= reach_tol) {
            break;
        }
    }
    return 0;
}
"""
    if kind == "algorithms":
        loop_body = """
    csv << "step,t";
    for (int i = 0; i < kArmDof; ++i) {
        csv << ",j" << (i + 1);
    }
    for (int i = 0; i < kArmDof; ++i) {
        csv << ",v" << (i + 1);
    }
    for (int i = 0; i < kArmDof; ++i) {
        csv << ",a" << (i + 1);
    }
    csv << "\\n";
    write_row(csv, 0, 0.0, cmd, velocity, acceleration);
    for (int step = 1; step <= max_steps; ++step) {
        for (int i = 0; i < kArmDof; ++i) {
            cmd[i] = filters[i].filt(target[i]);
            velocity[i] = std::numeric_limits<double>::quiet_NaN();
            acceleration[i] = std::numeric_limits<double>::quiet_NaN();
        }
        write_row(csv, step, step * dt, cmd, velocity, acceleration);
        actual = cmd;
        if (max_abs_diff(cmd, target) <= reach_tol) {
            break;
        }
    }
    return 0;
}
"""
    if kind in {"three_with_jerk", "three_ruckig", "three_ruckig_smooth", "septic_scurve"}:
        loop_body = """
    csv << "step,t";
    for (int i = 0; i < kArmDof; ++i) {
        csv << ",j" << (i + 1);
    }
    for (int i = 0; i < kArmDof; ++i) {
        csv << ",v" << (i + 1);
    }
    for (int i = 0; i < kArmDof; ++i) {
        csv << ",a" << (i + 1);
    }
    csv << "\\n";
    write_row(csv, 0, 0.0, cmd, velocity, acceleration);
    for (int step = 1; step <= max_steps; ++step) {
        maybe_apply_coordinated_limits(
            filters.data(), actual, target, vmax_deg, amax_deg, jmax_deg);
        for (int i = 0; i < kArmDof; ++i) {
            cmd[i] = filters[i].update(target[i], actual[i]);
            velocity[i] = maybe_get_velocity(filters[i]);
            acceleration[i] = maybe_get_acceleration(filters[i]);
        }
        write_row(csv, step, step * dt, cmd, velocity, acceleration);
        actual = cmd;
        if (max_abs_diff(cmd, target) <= reach_tol) {
            break;
        }
    }
    return 0;
}
"""
    return common_prefix + filters_init + loop_body


def discover_extra_include_dirs():
    include_dirs = []
    candidates = []

    ament_prefix_path = os.environ.get("AMENT_PREFIX_PATH", "")
    for prefix in ament_prefix_path.split(os.pathsep):
        if prefix:
            candidates.append(Path(prefix) / "include")

    candidates.extend(
        [
            Path("/opt/ros/humble/include"),
            Path("/opt/ros/jazzy/include"),
            Path("/opt/ros/iron/include"),
            Path("/usr/local/include"),
        ]
    )

    seen = set()
    for candidate in candidates:
        candidate = candidate.resolve()
        if candidate in seen:
            continue
        seen.add(candidate)
        if (candidate / "ruckig" / "ruckig.hpp").exists():
            include_dirs.append(str(candidate))

    return include_dirs


def discover_extra_link_args():
    link_args = []
    candidates = [
        Path("/opt/ros/humble/lib/x86_64-linux-gnu/libruckig.so"),
        Path("/opt/ros/jazzy/lib/x86_64-linux-gnu/libruckig.so"),
        Path("/opt/ros/iron/lib/x86_64-linux-gnu/libruckig.so"),
        Path("/usr/local/lib/libruckig.so"),
    ]

    for candidate in candidates:
        if candidate.exists():
            link_args.append(str(candidate))
            break

    return link_args


def discover_extra_rpath_args():
    rpath_args = []
    candidates = [
        Path("/opt/ros/humble/lib/x86_64-linux-gnu"),
        Path("/opt/ros/jazzy/lib/x86_64-linux-gnu"),
        Path("/opt/ros/iron/lib/x86_64-linux-gnu"),
        Path("/usr/local/lib"),
    ]

    for candidate in candidates:
        if (candidate / "libruckig.so").exists():
            rpath_args.extend(["-Wl,-rpath," + str(candidate)])
            break

    return rpath_args


def compile_runner(cpp_source, extra_sources=None):
    temp_dir = tempfile.TemporaryDirectory(prefix="vis_filter_")
    source_path = Path(temp_dir.name) / "runner.cpp"
    binary_path = Path(temp_dir.name) / "runner"
    source_path.write_text(cpp_source, encoding="utf-8")
    cmd = [
        "g++",
        "-std=c++17",
        "-O2",
        str(source_path),
        "-o",
        str(binary_path),
    ]
    for extra_source in extra_sources or []:
        cmd.append(str(extra_source))
    for include_dir in discover_extra_include_dirs():
        cmd.extend(["-I", include_dir])
    cmd.extend(discover_extra_link_args())
    cmd.extend(discover_extra_rpath_args())
    subprocess.run(cmd, check=True)
    return temp_dir, binary_path


def load_positions(csv_path):
    rows = []
    header = []
    with csv_path.open("r", encoding="utf-8") as fp:
        reader = csv.reader(fp)
        header = next(reader, [])
        for row in reader:
            rows.append([float(x) for x in row])
    data = np.asarray(rows, dtype=float)
    time_s = data[:, 1]
    stage1_pos_rad = None
    if len(header) >= 2 + 4 * K_ARM_DOF and any(name.startswith("stage1_j") for name in header):
        stage1_pos_rad = data[:, 2 : 2 + K_ARM_DOF]
        pos_rad = data[:, 2 + K_ARM_DOF : 2 + 2 * K_ARM_DOF]
        vel_offset = 2 + 2 * K_ARM_DOF
    else:
        pos_rad = data[:, 2 : 2 + K_ARM_DOF]
        vel_offset = 2 + K_ARM_DOF
    vel_rad = None
    acc_rad = None
    if data.shape[1] >= vel_offset + K_ARM_DOF:
        vel_rad = data[:, vel_offset : vel_offset + K_ARM_DOF]
    if data.shape[1] >= vel_offset + 2 * K_ARM_DOF:
        acc_rad = data[:, vel_offset + K_ARM_DOF : vel_offset + 2 * K_ARM_DOF]
    return time_s, pos_rad, vel_rad, acc_rad, stage1_pos_rad


def derivative(values, dt):
    if len(values) < 2:
        return np.empty((0, values.shape[1]), dtype=float)
    return np.diff(values, axis=0) / dt


def has_valid_matrix(values):
    return values is not None and values.size > 0 and np.isfinite(values).any()


def align_time(time_s, series_len):
    if series_len <= 0:
        return np.empty((0,), dtype=float)
    if series_len >= len(time_s):
        return time_s[:series_len]
    return time_s[len(time_s) - series_len :]


def safe_max_abs(values):
    if values is None or values.size == 0 or not np.isfinite(values).any():
        return np.zeros(K_ARM_DOF)
    with np.errstate(invalid="ignore"):
        result = np.nanmax(np.abs(values), axis=0)
    result = np.asarray(result, dtype=float)
    result[~np.isfinite(result)] = 0.0
    return result


def plot_scatter(
    time_s,
    pos_rad,
    dt,
    start_deg,
    target_deg,
    png_path,
    vel_rad=None,
    acc_rad=None,
    stage1_pos_rad=None,
):
    pos_deg = rad_to_deg_array(pos_rad)
    stage1_deg = rad_to_deg_array(stage1_pos_rad) if stage1_pos_rad is not None else None
    if has_valid_matrix(vel_rad):
        vel_deg = rad_to_deg_array(vel_rad)
        vel_source = "internal"
    else:
        vel_deg = rad_to_deg_array(derivative(pos_rad, dt))
        vel_source = "derived"
    if has_valid_matrix(acc_rad):
        acc_deg = rad_to_deg_array(acc_rad)
        acc_source = "internal"
    else:
        acc_deg = derivative(vel_deg, dt)
        acc_source = "derived"
    jerk_deg = derivative(acc_deg, dt)
    total_points = len(time_s)
    generated_steps = max(0, total_points - 1)

    fig, axes = plt.subplots(4, 1, figsize=(15, 16), sharex=False)
    colors = plt.cm.tab10(np.linspace(0, 1, K_ARM_DOF))

    titles = [
        ("Position", time_s, pos_deg, "deg"),
        (f"Velocity ({vel_source})", align_time(time_s, len(vel_deg)), vel_deg, "deg/s"),
        (f"Acceleration ({acc_source})", align_time(time_s, len(acc_deg)), acc_deg, "deg/s^2"),
        ("Jerk", align_time(time_s, len(jerk_deg)), jerk_deg, "deg/s^3"),
    ]

    for ax, (title, x, y, unit) in zip(axes, titles):
        for i in range(K_ARM_DOF):
            if len(x) == 0 or len(y) == 0:
                continue
            marker = "o"
            label = f"joint{i+1}"
            if ax is axes[0] and stage1_deg is not None:
                marker = "x"
            ax.scatter(x, y[:, i], s=10, color=colors[i], alpha=0.85, marker=marker, label=label)
        ax.set_title(title)
        ax.set_ylabel(unit)
        ax.grid(True, alpha=0.3)

    if stage1_deg is not None:
        for i in range(K_ARM_DOF):
            axes[0].scatter(
                time_s,
                stage1_deg[:, i],
                s=12,
                color=colors[i],
                alpha=0.55,
                marker="o",
                facecolors="none",
            )

    for i in range(K_ARM_DOF):
        axes[0].scatter(
            [time_s[0]],
            [start_deg[i]],
            s=55,
            color=colors[i],
            edgecolors="black",
            linewidths=0.5,
        )
        axes[0].scatter(
            [time_s[-1]],
            [target_deg[i]],
            s=70,
            color=colors[i],
            marker="x",
            linewidths=1.0,
        )
        axes[0].axhline(target_deg[i], color=colors[i], linestyle="--", alpha=0.12)

    axes[0].text(
        1.01,
        0.5,
        "start(deg)\n"
        + "\n".join([f"j{i+1}: {start_deg[i]:7.3f}" for i in range(K_ARM_DOF)])
        + "\n\ntarget(deg)\n"
        + "\n".join([f"j{i+1}: {target_deg[i]:7.3f}" for i in range(K_ARM_DOF)]),
        transform=axes[0].transAxes,
        va="center",
        ha="left",
        family="monospace",
        fontsize=9,
    )
    if stage1_deg is not None:
        axes[0].text(
            0.01,
            0.99,
            "o: stage1 lowpass\nx: stage2 five_filter",
            transform=axes[0].transAxes,
            va="top",
            ha="left",
            family="monospace",
            fontsize=9,
            bbox={"facecolor": "white", "alpha": 0.65, "edgecolor": "none"},
        )
    axes[0].legend(loc="upper left", ncol=4)
    axes[-1].set_xlabel("time (s)")
    fig.text(
        0.5,
        0.01,
        f"total points: {total_points}   generated steps: {generated_steps}   dt: {dt}   vel: {vel_source}   acc: {acc_source}",
        ha="center",
        va="bottom",
        family="monospace",
        fontsize=10,
    )
    fig.tight_layout()
    fig.savefig(png_path, dpi=160, bbox_inches="tight")
    plt.close(fig)

    return vel_deg, acc_deg, jerk_deg, vel_source, acc_source


def write_summary(
    summary_path,
    header_path,
    kind,
    cfg,
    time_s,
    pos_rad,
    vel_deg,
    acc_deg,
    jerk_deg,
    vel_source,
    acc_source,
    stage1_pos_rad=None,
):
    final_deg = rad_to_deg_array(pos_rad[-1])
    target_deg = np.asarray(cfg["target_deg"])
    final_error_deg = final_deg - target_deg
    stage1_final_deg = rad_to_deg_array(stage1_pos_rad[-1]) if stage1_pos_rad is not None else None
    stage1_final_error_deg = stage1_final_deg - target_deg if stage1_final_deg is not None else None

    max_vel = safe_max_abs(vel_deg)
    max_acc = safe_max_abs(acc_deg)
    max_jerk = safe_max_abs(jerk_deg)

    lines = [
        f"filter_header={header_path}",
        f"filter_kind={kind}",
        f"cascade_mode={stage1_pos_rad is not None}",
        f"secondary_filter_header={cfg['secondary_filter_header']}",
        f"secondary_filter_kind={cfg['secondary_filter_kind']}",
        f"secondary_alpha={cfg['secondary_alpha']}",
        f"dt={cfg['dt']}",
        f"min_duration={cfg['min_duration']}",
        f"target_eps_deg={math.degrees(cfg['target_eps_rad']):.6f}",
        f"duration_scale={cfg['duration_scale']}",
        f"velocity_source={vel_source}",
        f"acceleration_source={acc_source}",
        f"steps_generated={len(time_s) - 1}",
        f"duration_s={time_s[-1]:.6f}",
        f"start_deg={format_deg(cfg['start_deg'])}",
        f"target_deg={format_deg(cfg['target_deg'])}",
        f"final_deg={format_deg(final_deg.tolist())}",
        f"final_error_deg={format_deg(final_error_deg.tolist())}",
        f"max_abs_velocity_deg_s={format_deg(max_vel.tolist())}",
        f"max_abs_acc_deg_s2={format_deg(max_acc.tolist())}",
        f"max_abs_jerk_deg_s3={format_deg(max_jerk.tolist())}",
    ]
    if stage1_final_deg is not None:
        lines.extend(
            [
                f"stage1_final_deg={format_deg(stage1_final_deg.tolist())}",
                f"stage1_final_error_deg={format_deg(stage1_final_error_deg.tolist())}",
            ]
        )
    if kind == "new8":
        lines.extend(
            [
                f"new8_alpha={cfg['new8_alpha']}",
                f"new8_target_deadband_deg={cfg['new8_target_deadband_deg']}",
            ]
        )
    if kind == "new9":
        lines.extend(
            [
                f"new9_alpha={cfg['new9_alpha']}",
                f"new9_target_deadband_deg={cfg['new9_target_deadband_deg']}",
            ]
        )
    if kind == "new10":
        lines.extend(
            [
                f"new10_alpha={cfg['new10_alpha']}",
                f"new10_target_deadband_deg={cfg['new10_target_deadband_deg']}",
            ]
        )
    if kind == "new11":
        lines.extend(
            [
                f"new11_alpha={cfg['new11_alpha']}",
                f"new11_target_deadband_deg={cfg['new11_target_deadband_deg']}",
            ]
        )
    summary_path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def parse_args():
    parser = argparse.ArgumentParser(
        description="Visualize filter-generated intermediate joint points with scatter plots."
    )
    parser.add_argument(
        "--filter-header",
        default=str(DEFAULT_HEADER),
        help="Path to the filter header, for example three_filter.h, five_filter.h, new_filter.h, or lowpass_filter_rokae.h",
    )
    parser.add_argument(
        "--secondary-filter-header",
        default="",
        help="Optional second filter header for cascaded simulation, for example five_filter.h",
    )
    parser.add_argument("--dt", type=float, default=0.01, help="Simulation step in seconds")
    parser.add_argument("--steps", type=int, default=4000, help="Maximum number of steps")
    parser.add_argument(
        "--reach-tol-deg",
        type=float,
        default=0.114592,
        help="Stop when max joint error to target is below this threshold",
    )
    parser.add_argument(
        "--start-deg",
        default=",".join(str(v) for v in DEFAULT_START_DEG),
        help="7 comma-separated joint values in deg",
    )
    parser.add_argument(
        "--target-deg",
        default=",".join(str(v) for v in DEFAULT_TARGET_DEG),
        help="7 comma-separated joint values in deg",
    )
    parser.add_argument("--alpha", type=float, default=0.9, help="Alpha for lowpass filters")
    parser.add_argument("--tau", type=float, default=0.03, help="Time constant for arm_vel_planner.hpp")
    parser.add_argument(
        "--stage1-json",
        default=str(DEFAULT_STAGE1_JSON),
        help="Path to vr_filter_stage1.json, used to mirror arm-node stage1 settings for algorithms.h",
    )
    parser.add_argument(
        "--new2-alpha",
        type=float,
        default=None,
        help="Alpha for new2.h, defaults to its internal 0.55 if omitted",
    )
    parser.add_argument(
        "--new3-alpha",
        type=float,
        default=None,
        help="Alpha for new3.h, defaults to its internal 0.55 if omitted",
    )
    parser.add_argument(
        "--new3-max-snap-deg",
        default=",".join(str(v) for v in [8000.0] * K_ARM_DOF),
        help="One value or 7 comma-separated values for new3.h snap limit in deg/s^4",
    )
    parser.add_argument(
        "--new4-alpha",
        type=float,
        default=None,
        help="Alpha for new4.h, defaults to its internal 0.55 if omitted",
    )
    parser.add_argument(
        "--new4-max-snap-deg",
        default=",".join(str(v) for v in [12000.0] * K_ARM_DOF),
        help="One value or 7 comma-separated values for new4.h snap limit in deg/s^4",
    )
    parser.add_argument(
        "--new4-reversal-jerk-boost",
        type=float,
        default=3.0,
        help="Reversal jerk boost for new4.h",
    )
    parser.add_argument(
        "--new4-reversal-snap-boost",
        type=float,
        default=8.0,
        help="Reversal snap boost for new4.h",
    )
    parser.add_argument(
        "--new4-feedback-anchor-soft",
        type=float,
        default=0.50,
        help="Feedback anchor soft ratio for new4.h",
    )
    parser.add_argument(
        "--new4-feedback-anchor-hard",
        type=float,
        default=0.80,
        help="Feedback anchor hard ratio for new4.h",
    )
    parser.add_argument(
        "--new5-alpha",
        type=float,
        default=None,
        help="Alpha for new5.h, defaults to its internal 0.55 if omitted",
    )
    parser.add_argument(
        "--new5-max-snap-deg",
        default=",".join(str(v) for v in [12000.0] * K_ARM_DOF),
        help="One value or 7 comma-separated values for new5.h snap limit in deg/s^4",
    )
    parser.add_argument(
        "--new5-target-deadband-deg",
        type=float,
        default=0.05,
        help="Target deadband in deg for new5.h",
    )
    parser.add_argument(
        "--new5-target-filter-alpha",
        type=float,
        default=0.75,
        help="Target filter alpha for new5.h",
    )
    parser.add_argument(
        "--new5-scale-filter-alpha",
        type=float,
        default=0.12,
        help="Scale filter alpha for new5.h",
    )
    parser.add_argument(
        "--new7-alpha",
        type=float,
        default=None,
        help="Alpha for new7.h, defaults to its internal 0.5 if omitted",
    )
    parser.add_argument(
        "--new7-max-snap-deg",
        default=",".join(str(v) for v in [12000.0] * K_ARM_DOF),
        help="One value or 7 comma-separated values for new7.h snap limit in deg/s^4",
    )
    parser.add_argument(
        "--new7-target-deadband-deg",
        type=float,
        default=0.05,
        help="Target deadband in deg for new7.h",
    )
    parser.add_argument(
        "--new8-alpha",
        type=float,
        default=None,
        help="Alpha for new8.h, defaults to its internal 0.5 if omitted",
    )
    parser.add_argument(
        "--new8-target-deadband-deg",
        type=float,
        default=0.05,
        help="Target deadband in deg for new8.h",
    )
    parser.add_argument(
        "--new9-alpha",
        type=float,
        default=None,
        help="Alpha for new9.h, defaults to its internal 0.5 if omitted",
    )
    parser.add_argument(
        "--new9-target-deadband-deg",
        type=float,
        default=0.05,
        help="Target deadband in deg for new9.h",
    )
    parser.add_argument(
        "--new10-alpha",
        type=float,
        default=None,
        help="Alpha for new10.h, defaults to its internal 0.8 if omitted",
    )
    parser.add_argument(
        "--new10-target-deadband-deg",
        type=float,
        default=0.05,
        help="Target deadband in deg for new10.h",
    )
    parser.add_argument(
        "--new11-alpha",
        type=float,
        default=None,
        help="Alpha for new11.h, defaults to its internal 0.8 if omitted",
    )
    parser.add_argument(
        "--new11-target-deadband-deg",
        type=float,
        default=0.05,
        help="Target deadband in deg for new11.h",
    )
    parser.add_argument(
        "--secondary-alpha",
        type=float,
        default=None,
        help="Alpha for the second filter in cascaded mode, defaults to --alpha",
    )
    parser.add_argument(
        "--max-delta-deg",
        default=",".join(str(v) for v in DEFAULT_MAX_DELTA_DEG),
        help="One value or 7 comma-separated values, used by lowpass filters",
    )
    parser.add_argument(
        "--secondary-max-delta-deg",
        default="",
        help="One value or 7 comma-separated values for the second filter, defaults to --max-delta-deg",
    )
    parser.add_argument(
        "--cur-delta-deg",
        default=",".join(str(v) for v in DEFAULT_CUR_DELTA_DEG),
        help="One value or 7 comma-separated values, used by lowpass filters",
    )
    parser.add_argument(
        "--secondary-cur-delta-deg",
        default="",
        help="One value or 7 comma-separated values for the second filter, defaults to --cur-delta-deg",
    )
    parser.add_argument("--kp", type=float, default=100.0, help="kp for three_filter.h")
    parser.add_argument("--kd", type=float, default=20.0, help="kd for three_filter.h")
    parser.add_argument(
        "--min-duration",
        type=float,
        default=0.30,
        help="Minimum trajectory duration in seconds for trajectory-style filters",
    )
    parser.add_argument(
        "--target-eps-deg",
        type=float,
        default=5.0,
        help="Target change threshold in deg before a trajectory-style filter replans",
    )
    parser.add_argument(
        "--duration-scale",
        type=float,
        default=1.0,
        help="Scale applied to computed trajectory duration T",
    )
    parser.add_argument(
        "--max-vel-deg",
        default=",".join(str(v) for v in DEFAULT_VMAX_DEG),
        help="One value or 7 comma-separated values in deg/s",
    )
    parser.add_argument("--vmax-scale", type=float, default=1.0, help="Scale applied to max_vel")
    parser.add_argument(
        "--max-acc-deg",
        default=",".join(str(v) for v in DEFAULT_AMAX_DEG),
        help="One value or 7 comma-separated values in deg/s^2",
    )
    parser.add_argument("--amax-scale", type=float, default=1.0, help="Scale applied to max_acc")
    parser.add_argument(
        "--max-jerk-deg",
        default=",".join(str(v) for v in DEFAULT_JMAX_DEG),
        help="One value or 7 comma-separated values in deg/s^3",
    )
    parser.add_argument("--jmax-scale", type=float, default=1.0, help="Scale applied to max_jerk")
    parser.add_argument(
        "--max-error-deg",
        default=",".join(str(v) for v in DEFAULT_MAX_ERROR_DEG),
        help="One value or 7 comma-separated values, mainly for three_filter.h",
    )
    parser.add_argument(
        "--min-start-step-deg",
        default=",".join(str(v) for v in DEFAULT_MIN_START_STEP_DEG),
        help="One value or 7 comma-separated values, used by new2.h",
    )
    parser.add_argument(
        "--start-kick-ratio",
        type=float,
        default=DEFAULT_START_KICK_RATIO,
        help="Start-kick velocity ratio for new2.h",
    )
    parser.add_argument(
        "--stop-pos-eps-deg",
        default=",".join(str(v) for v in DEFAULT_STOP_POS_EPS_DEG),
        help="One value or 7 comma-separated values, used by new2.h",
    )
    parser.add_argument(
        "--stop-vel-eps-deg",
        default=",".join(str(v) for v in DEFAULT_STOP_VEL_EPS_DEG),
        help="One value or 7 comma-separated values, used by new2.h",
    )
    parser.add_argument(
        "--stop-acc-eps-deg",
        default=",".join(str(v) for v in DEFAULT_STOP_ACC_EPS_DEG),
        help="One value or 7 comma-separated values, used by new2.h",
    )
    parser.add_argument(
        "--csv-path",
        default=str(LOG_DIR / "vis_filter_latest.csv"),
        help="Path to save sampled joint points",
    )
    parser.add_argument(
        "--png-path",
        default=str(LOG_DIR / "vis_filter_latest.png"),
        help="Path to save scatter figure",
    )
    parser.add_argument(
        "--summary-path",
        default=str(LOG_DIR / "vis_filter_latest_summary.txt"),
        help="Path to save summary text",
    )
    return parser.parse_args()


def main():
    args = parse_args()
    header_path = Path(args.filter_header).resolve()
    if not header_path.exists():
        raise FileNotFoundError(f"filter header not found: {header_path}")

    kind = detect_filter_kind(header_path)
    secondary_header_path = None
    secondary_kind = None
    if args.secondary_filter_header:
        secondary_header_path = Path(args.secondary_filter_header).resolve()
        if not secondary_header_path.exists():
            raise FileNotFoundError(f"secondary filter header not found: {secondary_header_path}")
        secondary_kind = detect_filter_kind(secondary_header_path)

    start_deg = parse_deg_list(args.start_deg, "start_deg")
    target_deg = parse_deg_list(args.target_deg, "target_deg")
    max_delta_deg = parse_deg_scalar_or_list(args.max_delta_deg, "max_delta_deg")
    cur_delta_deg = parse_deg_scalar_or_list(args.cur_delta_deg, "cur_delta_deg")
    secondary_max_delta_deg = (
        parse_deg_scalar_or_list(args.secondary_max_delta_deg, "secondary_max_delta_deg")
        if args.secondary_max_delta_deg
        else list(max_delta_deg)
    )
    secondary_cur_delta_deg = (
        parse_deg_scalar_or_list(args.secondary_cur_delta_deg, "secondary_cur_delta_deg")
        if args.secondary_cur_delta_deg
        else list(cur_delta_deg)
    )
    vmax_deg = parse_deg_scalar_or_list(args.max_vel_deg, "max_vel_deg")
    amax_deg = parse_deg_scalar_or_list(args.max_acc_deg, "max_acc_deg")
    jmax_deg = parse_deg_scalar_or_list(args.max_jerk_deg, "max_jerk_deg")
    max_error_deg = parse_deg_scalar_or_list(args.max_error_deg, "max_error_deg")
    min_start_step_deg = parse_deg_scalar_or_list(args.min_start_step_deg, "min_start_step_deg")
    stop_pos_eps_deg = parse_deg_scalar_or_list(args.stop_pos_eps_deg, "stop_pos_eps_deg")
    stop_vel_eps_deg = parse_deg_scalar_or_list(args.stop_vel_eps_deg, "stop_vel_eps_deg")
    stop_acc_eps_deg = parse_deg_scalar_or_list(args.stop_acc_eps_deg, "stop_acc_eps_deg")
    new3_max_snap_deg = parse_deg_scalar_or_list(args.new3_max_snap_deg, "new3_max_snap_deg")
    new4_max_snap_deg = parse_deg_scalar_or_list(args.new4_max_snap_deg, "new4_max_snap_deg")
    new5_max_snap_deg = parse_deg_scalar_or_list(args.new5_max_snap_deg, "new5_max_snap_deg")
    new7_max_snap_deg = parse_deg_scalar_or_list(args.new7_max_snap_deg, "new7_max_snap_deg")
    stage1_json = Path(args.stage1_json).resolve()
    stage1_cfg = load_stage1_json_config(stage1_json) if kind == "algorithms" else None
    vmax_deg = [v * args.vmax_scale for v in vmax_deg]
    amax_deg = [a * args.amax_scale for a in amax_deg]
    jmax_deg = [j * args.jmax_scale for j in jmax_deg]

    csv_path = Path(args.csv_path).resolve()
    png_path = Path(args.png_path).resolve()
    summary_path = Path(args.summary_path).resolve()
    csv_path.parent.mkdir(parents=True, exist_ok=True)
    png_path.parent.mkdir(parents=True, exist_ok=True)
    summary_path.parent.mkdir(parents=True, exist_ok=True)

    cfg = {
        "dt": args.dt,
        "steps": args.steps,
        "reach_tol_rad": math.radians(args.reach_tol_deg),
        "start_deg": start_deg,
        "target_deg": target_deg,
        "start_rad": deg_to_rad(start_deg),
        "target_rad": deg_to_rad(target_deg),
        "vmax_deg": vmax_deg,
        "amax_deg": amax_deg,
        "jmax_deg": jmax_deg,
        "max_delta_rad": deg_to_rad(max_delta_deg),
        "cur_delta_rad": deg_to_rad(cur_delta_deg),
        "vmax_rad": deg_to_rad(vmax_deg),
        "amax_rad": deg_to_rad(amax_deg),
        "jmax_rad": deg_to_rad(jmax_deg),
        "max_error_rad": deg_to_rad(max_error_deg),
        "min_start_step_rad": deg_to_rad(min_start_step_deg),
        "stop_pos_eps_rad": deg_to_rad(stop_pos_eps_deg),
        "stop_vel_eps_rad": deg_to_rad(stop_vel_eps_deg),
        "stop_acc_eps_rad": deg_to_rad(stop_acc_eps_deg),
        "start_kick_velocity_ratio": args.start_kick_ratio,
        "alpha": args.alpha,
        "new2_alpha": 0.55 if args.new2_alpha is None else args.new2_alpha,
        "new3_alpha": 0.55 if args.new3_alpha is None else args.new3_alpha,
        "new3_max_snap_rad": deg_to_rad(new3_max_snap_deg),
        "new4_alpha": 0.55 if args.new4_alpha is None else args.new4_alpha,
        "new4_max_snap_rad": deg_to_rad(new4_max_snap_deg),
        "new4_reversal_jerk_boost": args.new4_reversal_jerk_boost,
        "new4_reversal_snap_boost": args.new4_reversal_snap_boost,
        "new4_feedback_anchor_soft": args.new4_feedback_anchor_soft,
        "new4_feedback_anchor_hard": args.new4_feedback_anchor_hard,
        "new5_alpha": 0.55 if args.new5_alpha is None else args.new5_alpha,
        "new5_max_snap_rad": deg_to_rad(new5_max_snap_deg),
        "new5_target_deadband_deg": args.new5_target_deadband_deg,
        "new5_target_filter_alpha": args.new5_target_filter_alpha,
        "new5_scale_filter_alpha": args.new5_scale_filter_alpha,
        "new7_alpha": 0.5 if args.new7_alpha is None else args.new7_alpha,
        "new7_max_snap_rad": deg_to_rad(new7_max_snap_deg),
        "new7_target_deadband_deg": args.new7_target_deadband_deg,
        "new8_alpha": 0.5 if args.new8_alpha is None else args.new8_alpha,
        "new8_target_deadband_deg": args.new8_target_deadband_deg,
        "new9_alpha": 0.5 if args.new9_alpha is None else args.new9_alpha,
        "new9_target_deadband_deg": args.new9_target_deadband_deg,
        "new10_alpha": 0.8 if args.new10_alpha is None else args.new10_alpha,
        "new10_target_deadband_deg": args.new10_target_deadband_deg,
        "new11_alpha": 0.8 if args.new11_alpha is None else args.new11_alpha,
        "new11_target_deadband_deg": args.new11_target_deadband_deg,
        "tau": args.tau,
        "secondary_alpha": args.alpha if args.secondary_alpha is None else args.secondary_alpha,
        "kp": args.kp,
        "kd": args.kd,
        "min_duration": args.min_duration,
        "target_eps_rad": math.radians(args.target_eps_deg),
        "duration_scale": args.duration_scale,
        "secondary_max_delta_rad": deg_to_rad(secondary_max_delta_deg),
        "secondary_cur_delta_rad": deg_to_rad(secondary_cur_delta_deg),
        "secondary_filter_header": str(secondary_header_path) if secondary_header_path else "",
        "secondary_filter_kind": secondary_kind or "",
        "stage1_json": str(stage1_json),
    }
    if stage1_cfg is not None:
        cfg["cutF_hz"] = stage1_cfg["cutF_hz"]
        cfg["ki"] = stage1_cfg["ki"]
        cfg["maxDerivate"] = stage1_cfg["maxDerivate"]
        cfg["maxAcc"] = stage1_cfg["maxAcc"]

    cpp_source = build_cpp_source(
        kind, header_path, cfg, csv_path, secondary_kind=secondary_kind, secondary_header_path=secondary_header_path
    )
    extra_sources = []
    if kind == "algorithms":
        extra_sources.append((header_path.parent / "algorithms.cpp").resolve())
    temp_dir, runner_path = compile_runner(cpp_source, extra_sources=extra_sources)
    try:
        subprocess.run([str(runner_path)], check=True)
    finally:
        temp_dir.cleanup()

    time_s, pos_rad, vel_rad, acc_rad, stage1_pos_rad = load_positions(csv_path)
    vel_deg, acc_deg, jerk_deg, vel_source, acc_source = plot_scatter(
        time_s=time_s,
        pos_rad=pos_rad,
        dt=args.dt,
        start_deg=start_deg,
        target_deg=target_deg,
        png_path=png_path,
        vel_rad=vel_rad,
        acc_rad=acc_rad,
        stage1_pos_rad=stage1_pos_rad,
    )
    write_summary(
        summary_path,
        header_path,
        kind,
        cfg,
        time_s,
        pos_rad,
        vel_deg,
        acc_deg,
        jerk_deg,
        vel_source,
        acc_source,
        stage1_pos_rad=stage1_pos_rad,
    )

    print(f"filter_header : {header_path}")
    print(f"filter_kind   : {kind}")
    if secondary_header_path is not None:
        print(f"secondary_filter_header : {secondary_header_path}")
        print(f"secondary_filter_kind   : {secondary_kind}")
        print(f"secondary_alpha         : {cfg['secondary_alpha']}")
    print(f"dt            : {args.dt}")
    print(f"min_duration  : {args.min_duration}")
    print(f"target_eps_deg: {args.target_eps_deg}")
    print(f"duration_scale: {args.duration_scale}")
    print(f"tau           : {args.tau}")
    print(f"start_deg     : {format_deg(start_deg)}")
    print(f"target_deg    : {format_deg(target_deg)}")
    print(f"vmax_scale    : {args.vmax_scale}")
    print(f"amax_scale    : {args.amax_scale}")
    print(f"jmax_scale    : {args.jmax_scale}")
    print(f"start_kick_ratio: {args.start_kick_ratio}")
    if kind == "new2":
        print(f"new2_alpha    : {cfg['new2_alpha']}")
        print(f"min_start_step_deg : {format_deg(min_start_step_deg)}")
        print(f"stop_pos_eps_deg   : {format_deg(stop_pos_eps_deg)}")
        print(f"stop_vel_eps_deg   : {format_deg(stop_vel_eps_deg)}")
        print(f"stop_acc_eps_deg   : {format_deg(stop_acc_eps_deg)}")
    if kind == "new3":
        print(f"new3_alpha    : {cfg['new3_alpha']}")
        print(f"new3_max_snap_deg : {format_deg(new3_max_snap_deg)}")
    if kind == "new4":
        print(f"new4_alpha    : {cfg['new4_alpha']}")
        print(f"new4_max_snap_deg : {format_deg(new4_max_snap_deg)}")
        print(f"new4_reversal_jerk_boost : {cfg['new4_reversal_jerk_boost']}")
        print(f"new4_reversal_snap_boost : {cfg['new4_reversal_snap_boost']}")
        print(f"new4_feedback_anchor_soft : {cfg['new4_feedback_anchor_soft']}")
        print(f"new4_feedback_anchor_hard : {cfg['new4_feedback_anchor_hard']}")
    if kind == "new5":
        print(f"new5_alpha    : {cfg['new5_alpha']}")
        print(f"new5_max_snap_deg : {format_deg(new5_max_snap_deg)}")
        print(f"new5_target_deadband_deg : {cfg['new5_target_deadband_deg']}")
        print(f"new5_target_filter_alpha : {cfg['new5_target_filter_alpha']}")
        print(f"new5_scale_filter_alpha : {cfg['new5_scale_filter_alpha']}")
    if kind == "new7":
        print(f"new7_alpha    : {cfg['new7_alpha']}")
        print(f"new7_max_snap_deg : {format_deg(new7_max_snap_deg)}")
        print(f"new7_target_deadband_deg : {cfg['new7_target_deadband_deg']}")
    if kind == "new8":
        print(f"new8_alpha    : {cfg['new8_alpha']}")
        print(f"new8_target_deadband_deg : {cfg['new8_target_deadband_deg']}")
    if kind == "new9":
        print(f"new9_alpha    : {cfg['new9_alpha']}")
        print(f"new9_target_deadband_deg : {cfg['new9_target_deadband_deg']}")
    if kind == "new10":
        print(f"new10_alpha    : {cfg['new10_alpha']}")
        print(f"new10_target_deadband_deg : {cfg['new10_target_deadband_deg']}")
    if kind == "new11":
        print(f"new11_alpha    : {cfg['new11_alpha']}")
        print(f"new11_target_deadband_deg : {cfg['new11_target_deadband_deg']}")
    print(f"csv_path      : {csv_path}")
    print(f"png_path      : {png_path}")
    print(f"summary_path  : {summary_path}")
    print("")
    print("example:")
    print(
        "python3 /home/zj/rokae/src/tools/vis_filter.py "
        f"--filter-header {shlex.quote(str(header_path))} "
        f"--dt {args.dt}"
    )


if __name__ == "__main__":
    try:
        main()
    except Exception as exc:
        print(f"vis_filter failed: {exc}", file=sys.stderr)
        sys.exit(1)
