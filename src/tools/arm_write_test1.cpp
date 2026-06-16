#include "share_memory/data_center.h"
#include "path_utils.h"
// Optional alternatives:
// #define ARM_WRITE_FILTER_HEADER "motion/lowpass_filter.h"
//#define ARM_WRITE_FILTER_HEADER "motion/three_filter.h"
//#define ARM_WRITE_FILTER_HEADER "motion/three_filter_with_jerk.h"
//#define ARM_WRITE_FILTER_HEADER "motion/septic_scurve_filter.h"
#define ARM_WRITE_FILTER_HEADER "motion/three_filter_ruckig_smooth.h"
// #define ARM_WRITE_FILTER_HEADER "motion/s_curve_filter.h"
#ifndef ARM_WRITE_FILTER_HEADER
//#define ARM_WRITE_FILTER_HEADER "motion/three_filter_ruckig.h"
#endif
#include ARM_WRITE_FILTER_HEADER
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <thread>
#include <type_traits>
#include <utility>

namespace {

volatile std::sig_atomic_t g_running = 1;

constexpr int kArmDof = 7;
constexpr int kWriterPeriodMs = 8;
constexpr int kPrintEveryMs = 80;
constexpr int kFinalHoldMs = 3000;
constexpr int kSimMaxSteps = 20000;
constexpr double kReachTolRad = 0.008;
constexpr bool kPingPongMode = true;  //true 走来回
constexpr int kSubstepsPerWrite = 1;  // 先试3，也可以按dt自动算

constexpr double kFilterAlpha = 0.9;
constexpr double kFilterDt = 0.001;
constexpr double kFilterVmaxScale = 1;
constexpr double kFilterAmaxScale = 1;
constexpr double kFilterJmaxScale = 1;
constexpr std::array<double, kArmDof> kDefaultVmaxDeg = {
    175.0, 175.0, 270.0, 270.0, 240.0, 240.0, 240.0,
};
constexpr std::array<double, kArmDof> kDefaultAmaxDeg = {
    1300.0, 1000.0, 2500.0, 2500.0, 5000.0, 5000.0, 5000.0,
};
constexpr std::array<double, kArmDof> kDefaultJmaxDeg = {
    13000.0, 10000.0, 20000.0, 20000.0, 40000.0, 40000.0, 40000.0,
};
constexpr std::array<double, kArmDof> kFilterMaxDeltaDeg = {
    0.7,  0.7,  0.7,  0.7,  0.7,  0.7,  0.7,
};
constexpr std::array<double, kArmDof> kFilterCurDeltaDeg = {
    3,  3,  6,  8,  5,  5,  5,
};

void on_signal(int) {
    g_running = 0;
}

std::string default_log_path() {
    return wheel_utils::rokae_path("logs/arm_write_test1_latest.txt");
}

double rad_to_deg(double rad) {
    return rad * 180.0 / M_PI;
}

double deg_to_rad(double deg) {
    return deg * M_PI / 180.0;
}

std::array<double, kArmDof> home_joint_rad() {
    return {
        deg_to_rad(0.0),
        deg_to_rad(30.0),
        deg_to_rad(0.0),
        deg_to_rad(60.0),
        deg_to_rad(0.0),
        deg_to_rad(0.0),
        deg_to_rad(0.0),
    };
}

std::array<double, kArmDof> init_joint_rad() {
    return {
        deg_to_rad(11.934),
        deg_to_rad(11.825),
        deg_to_rad(3.724),
        deg_to_rad(30.610),
        deg_to_rad(-0.251),
        deg_to_rad(11.078),
        deg_to_rad(0.000),
    };
}

std::string fmt_joint_deg(const double *joints, int precision = 3) {
    std::ostringstream oss;
    oss << "[";
    for (int i = 0; i < kArmDof; ++i) {
        oss << std::fixed << std::setprecision(precision) << rad_to_deg(joints[i]);
        if (i + 1 != kArmDof) {
            oss << ", ";
        }
    }
    oss << "]";
    return oss.str();
}

std::string fmt_joint_deg(const std::array<double, kArmDof> &joints, int precision = 3) {
    return fmt_joint_deg(joints.data(), precision);
}

std::string fmt_joint_values(const std::array<double, kArmDof> &values, int precision = 3) {
    std::ostringstream oss;
    oss << "[";
    for (int i = 0; i < kArmDof; ++i) {
        oss << std::fixed << std::setprecision(precision) << values[i];
        if (i + 1 != kArmDof) {
            oss << ", ";
        }
    }
    oss << "]";
    return oss.str();
}

double max_abs_diff(const double *a, const double *b) {
    double diff = 0.0;
    for (int i = 0; i < kArmDof; ++i) {
        diff = std::max(diff, std::abs(a[i] - b[i]));
    }
    return diff;
}

void copy_array(double dst[kArmDof], const std::array<double, kArmDof> &src) {
    std::copy(src.begin(), src.end(), dst);
}

std::array<double, kArmDof> to_array(const double src[kArmDof]) {
    std::array<double, kArmDof> dst = {};
    std::copy(src, src + kArmDof, dst.begin());
    return dst;
}

std::string fmt_series_deg(const double *values, int precision = 3) {
    std::ostringstream oss;
    oss << "[";
    for (int i = 0; i < kArmDof; ++i) {
        oss << std::fixed << std::setprecision(precision) << rad_to_deg(values[i]);
        if (i + 1 != kArmDof) {
            oss << ", ";
        }
    }
    oss << "]";
    return oss.str();
}

double max_abs_value(const double values[kArmDof]) {
    double result = 0.0;
    for (int i = 0; i < kArmDof; ++i) {
        result = std::max(result, std::abs(values[i]));
    }
    return result;
}

template <typename T>
auto maybe_get_velocity_value_impl(int, const T &filter)
    -> decltype(filter.get_velocity(), double()) {
    return filter.get_velocity();
}

template <typename T>
double maybe_get_velocity_value_impl(long, const T &) {
    return 0.0;
}

template <typename T>
double maybe_get_velocity_value(const T &filter) {
    return maybe_get_velocity_value_impl(0, filter);
}

template <typename T>
auto maybe_get_acceleration_value_impl(int, const T &filter)
    -> decltype(filter.get_acceleration(), double()) {
    return filter.get_acceleration();
}

template <typename T>
double maybe_get_acceleration_value_impl(long, const T &) {
    return 0.0;
}

template <typename T>
double maybe_get_acceleration_value(const T &filter) {
    return maybe_get_acceleration_value_impl(0, filter);
}

template <typename T>
auto maybe_set_dt_impl(int, T &filter, double dt)
    -> decltype(filter.set_dt(dt), void()) {
    filter.set_dt(dt);
}

template <typename T>
void maybe_set_dt_impl(long, T &, double) {}

template <typename T>
void maybe_set_dt(T &filter, double dt) {
    maybe_set_dt_impl(0, filter, dt);
}

template <typename T>
auto maybe_set_joint_index_impl(int, T &filter, int joint_index)
    -> decltype(filter.set_joint_index(joint_index), void()) {
    filter.set_joint_index(joint_index);
}

template <typename T>
void maybe_set_joint_index_impl(long, T &, int) {}

template <typename T>
void maybe_set_joint_index(T &filter, int joint_index) {
    maybe_set_joint_index_impl(0, filter, joint_index);
}

template <typename T>
auto maybe_set_dynamic_limits_deg_impl(
    int,
    T &filter,
    double vmax_deg,
    double amax_deg,
    double jmax_deg) -> decltype(filter.set_dynamic_limits_deg(vmax_deg, amax_deg, jmax_deg), void()) {
    filter.set_dynamic_limits_deg(vmax_deg, amax_deg, jmax_deg);
}

template <typename T>
void maybe_set_dynamic_limits_deg_impl(long, T &, double, double, double) {}

template <typename T>
void maybe_set_dynamic_limits_deg(T &filter,
                                  double vmax_deg,
                                  double amax_deg,
                                  double jmax_deg) {
    maybe_set_dynamic_limits_deg_impl(0, filter, vmax_deg, amax_deg, jmax_deg);
}

template <typename T>
auto init_filter_impl(int, T &filter, double current, int joint_index)
    -> decltype(filter.init(current, joint_index), void()) {
    filter.init(current, joint_index);
}

template <typename T>
void init_filter_impl(long, T &filter, double current, int) {
    filter.init(current);
}

template <typename T>
void init_filter(T &filter, double current, int joint_index) {
    init_filter_impl(0, filter, current, joint_index);
}

template <typename T>
auto maybe_apply_coordinated_limits_impl(
    int,
    T filters[kArmDof],
    const std::array<double, kArmDof> &current,
    const std::array<double, kArmDof> &target)
    -> decltype(T::apply_coordinated_limits_deg(
                    filters,
                    current,
                    target,
                    kDefaultVmaxDeg,
                    kDefaultAmaxDeg,
                    kDefaultJmaxDeg),
                void()) {
    T::apply_coordinated_limits_deg(
        filters,
        current,
        target,
        kDefaultVmaxDeg,
        kDefaultAmaxDeg,
        kDefaultJmaxDeg);
}

template <typename T>
void maybe_apply_coordinated_limits_impl(
    long,
    T[kArmDof],
    const std::array<double, kArmDof> &,
    const std::array<double, kArmDof> &) {}

void maybe_apply_coordinated_limits(LowPassFilter filters[kArmDof],
                                    const std::array<double, kArmDof> &current,
                                    const std::array<double, kArmDof> &target) {
    maybe_apply_coordinated_limits_impl(0, filters, current, target);
}

template <typename T>
auto maybe_reset_coordinated_planner_impl(int)
    -> decltype(T::reset_coordinated_planner(), void()) {
    T::reset_coordinated_planner();
}

template <typename T>
void maybe_reset_coordinated_planner_impl(long) {}

template <typename T>
void maybe_reset_coordinated_planner() {
    maybe_reset_coordinated_planner_impl<T>(0);
}

void configure_filters(LowPassFilter filters[kArmDof], const double start[kArmDof]) {
    maybe_reset_coordinated_planner<LowPassFilter>();
    for (int i = 0; i < kArmDof; ++i) {
        filters[i].set_alpha(kFilterAlpha);
        maybe_set_dt(filters[i], kFilterDt);
        filters[i].set_max_delta(deg_to_rad(kFilterMaxDeltaDeg[i]));
        filters[i].set_cur_delta(deg_to_rad(kFilterCurDeltaDeg[i]));
        maybe_set_joint_index(filters[i], i);
        init_filter(filters[i], start[i], i);
        maybe_set_dynamic_limits_deg(
            filters[i],
            kDefaultVmaxDeg[i] * kFilterVmaxScale,
            kDefaultAmaxDeg[i] * kFilterAmaxScale,
            kDefaultJmaxDeg[i] * kFilterJmaxScale);
    }
}

void write_trajectory_header(std::ostream &os) {
    os << std::right
       << std::setw(7) << "step" << " | "
       << std::setw(7) << "t_ms" << " | "
       << std::setw(12) << "kind" << " | ";
    for (int i = 0; i < kArmDof; ++i) {
        os << std::setw(11) << ("joint" + std::to_string(i + 1));
        if (i + 1 != kArmDof) {
            os << " | ";
        }
    }
    os << " | "
       << std::setw(12) << "max_step" << " | "
       << std::setw(12) << "max_to_home" << " | "
       << std::setw(14) << "max_cmd_actual" << "\n";
}

void write_trajectory_row(std::ostream &os,
                          int step,
                          int t_ms,
                          const char *kind,
                          const double joints[kArmDof],
                          double max_step_deg,
                          double max_to_home_deg,
                          double max_cmd_actual_deg) {
    os << std::right
       << std::setw(7) << step << " | "
       << std::setw(7) << t_ms << " | "
       << std::setw(12) << kind << " | ";
    for (int i = 0; i < kArmDof; ++i) {
        os << std::setw(11) << std::fixed << std::setprecision(3) << rad_to_deg(joints[i]);
        if (i + 1 != kArmDof) {
            os << " | ";
        }
    }
    os << " | "
       << std::setw(12) << std::fixed << std::setprecision(3) << max_step_deg << " | "
       << std::setw(12) << max_to_home_deg << " | "
       << std::setw(14) << max_cmd_actual_deg << "\n";
}

void read_actual(Data::dataCenterClass &dc, double actual[kArmDof]) {
    dc.shmArmOut.get(&dc.armOut, true);
    std::memcpy(actual, dc.armOut.left_arm_joints, sizeof(dc.armOut.left_arm_joints));
}

void write_command(Data::dataCenterClass &dc, const double cmd[kArmDof]) {
    std::memcpy(dc.armIn.left_arm_joints, cmd, sizeof(dc.armIn.left_arm_joints));
    std::memset(dc.armIn.right_arm_joints, 0, sizeof(dc.armIn.right_arm_joints));
    std::memset(dc.armIn.left_arm_cart, 0, sizeof(dc.armIn.left_arm_cart));
    std::memset(dc.armIn.right_arm_cart, 0, sizeof(dc.armIn.right_arm_cart));
    dc.shmArmIn.set(&dc.armIn);
}

void hold_command(Data::dataCenterClass &dc, const double cmd[kArmDof], int hold_ms) {
    const int steps = std::max(1, hold_ms / kWriterPeriodMs);
    for (int i = 0; i < steps && g_running; ++i) {
        write_command(dc, cmd);
        std::this_thread::sleep_for(std::chrono::milliseconds(kWriterPeriodMs));
    }
}

int run_live(std::ofstream &log_fp) {
    Data::dataCenterClass &dc = Data::dataCenterClass::instance();
    double actual[kArmDof] = {};
    read_actual(dc, actual);

    const auto start = to_array(actual);
    const auto home = home_joint_rad();
    auto target = home;

    LowPassFilter filters[kArmDof];
    configure_filters(filters, actual);

    double cmd[kArmDof] = {};
    std::memcpy(cmd, actual, sizeof(cmd));
    write_command(dc, cmd);

    std::cout << "arm_write_test1: live current -> home via LowPassFilter" << std::endl;
    std::cout << "period_ms=" << kWriterPeriodMs
              << " dt=" << kFilterDt
              << " alpha=" << kFilterAlpha
              << " max_delta_deg=" << fmt_joint_values(kFilterMaxDeltaDeg, 3)
              << " cur_delta_deg=" << fmt_joint_values(kFilterCurDeltaDeg, 3) << std::endl;
    std::cout << "ping_pong=" << (kPingPongMode ? "true" : "false") << std::endl;
    std::cout << "start_deg=" << fmt_joint_deg(actual) << std::endl;
    std::cout << "home_deg=" << fmt_joint_deg(home) << std::endl;

    log_fp << "arm_write_test1 live session start\n"
           << "period_ms=" << kWriterPeriodMs
           << " dt=" << kFilterDt
           << " alpha=" << kFilterAlpha
           << " max_delta_deg=" << fmt_joint_values(kFilterMaxDeltaDeg, 3)
           << " cur_delta_deg=" << fmt_joint_values(kFilterCurDeltaDeg, 3) << "\n"
           << "ping_pong=" << (kPingPongMode ? "true" : "false") << "\n"
           << "row_kind=cmd_deg/actual_deg/cmd_vel/cmd_acc\n"
           << "start_deg=" << fmt_joint_deg(actual) << "\n"
           << "home_deg=" << fmt_joint_deg(home) << "\n";
    write_trajectory_header(log_fp);
    write_trajectory_row(log_fp, 0, 0, "initial_cmd", cmd, 0.0,
                         rad_to_deg(max_abs_diff(cmd, home.data())), 0.0);

    const int print_every_steps = std::max(1, kPrintEveryMs / kWriterPeriodMs);
    bool going_home = true;
    auto next_tick = std::chrono::steady_clock::now();

    for (int step = 1; g_running; ++step) {
        next_tick += std::chrono::milliseconds(kWriterPeriodMs);
        read_actual(dc, actual);

        double prev_cmd[kArmDof] = {};
        std::memcpy(prev_cmd, cmd, sizeof(prev_cmd));
        double filter_vel[kArmDof] = {};
        double filter_acc[kArmDof] = {};

        const double *filter_ref_ptr = kPingPongMode ? cmd : actual;
        const std::array<double, kArmDof> filter_ref = to_array(filter_ref_ptr);
        std::array<double, kArmDof> sub_cmd = filter_ref;
        for (int s = 0; s < kSubstepsPerWrite; ++s) {
            maybe_apply_coordinated_limits(filters, filter_ref, target);
            for (int i = 0; i < kArmDof; ++i) {
                sub_cmd[i] = filters[i].update(target[i], filter_ref[i]);
                filter_vel[i] = maybe_get_velocity_value(filters[i]);
                filter_acc[i] = maybe_get_acceleration_value(filters[i]);
            }
        }
        copy_array(cmd, sub_cmd);

        if (!kPingPongMode && max_abs_diff(actual, target.data()) <= kReachTolRad) {
            std::memcpy(cmd, target.data(), sizeof(cmd));
        }
        write_command(dc, cmd);

        const double cmd_step_deg = rad_to_deg(max_abs_diff(cmd, prev_cmd));
        const double cmd_actual_diff_deg = rad_to_deg(max_abs_diff(cmd, actual));
        const double actual_target_diff_deg = rad_to_deg(max_abs_diff(actual, target.data()));

        write_trajectory_row(log_fp, step, step * kWriterPeriodMs, "cmd_deg", cmd,
                             cmd_step_deg,
                             rad_to_deg(max_abs_diff(cmd, target.data())),
                             cmd_actual_diff_deg);
        write_trajectory_row(log_fp, step, step * kWriterPeriodMs, "cmd_vel", filter_vel,
                             rad_to_deg(max_abs_value(filter_vel)), 0.0, 0.0);
        write_trajectory_row(log_fp, step, step * kWriterPeriodMs, "cmd_acc", filter_acc,
                             rad_to_deg(max_abs_value(filter_acc)), 0.0, 0.0);
        write_trajectory_row(log_fp, step, step * kWriterPeriodMs, "actual_deg", actual,
                             0.0, actual_target_diff_deg, 0.0);

        if (step % print_every_steps == 0) {
            std::cout << "step=" << step
                      << " cmd_deg=" << fmt_joint_deg(cmd, 2)
                      << " actual_deg=" << fmt_joint_deg(actual, 2)
                      << " cmd_vel_deg_s=" << fmt_series_deg(filter_vel, 1)
                      << " cmd_acc_deg_s2=" << fmt_series_deg(filter_acc, 1)
                      << " cmd_actual_diff_deg=" << std::fixed << std::setprecision(2)
                      << cmd_actual_diff_deg
                      << " actual_target_diff_deg=" << actual_target_diff_deg
                      << " target=" << (going_home ? "home" : "start")
                      << std::endl;
        }

        if (kPingPongMode) {
            if (max_abs_diff(cmd, target.data()) <= kReachTolRad) {
                going_home = !going_home;
                target = going_home ? home : start;
                configure_filters(filters, cmd);
                std::cout << "switch target to " << (going_home ? "home" : "start") << std::endl;
                log_fp << "switch_target="
                       << (going_home ? "home" : "start")
                       << " step=" << step
                       << " t_ms=" << step * kWriterPeriodMs << "\n";
            }
        } else {
            if (actual_target_diff_deg <= rad_to_deg(kReachTolRad)) {
                std::cout << "home reached." << std::endl;
                break;
            }
        }

        std::this_thread::sleep_until(next_tick);
    }

    hold_command(dc, cmd, kFinalHoldMs);
    log_fp << "arm_write_test1 live session end\n";
    return g_running ? 0 : 130;
}

int run_simulation(std::ofstream &log_fp) {
    const auto init = init_joint_rad();
    const auto home = home_joint_rad();
    const auto start = init;
    auto target = home;

    double actual[kArmDof] = {};
    double cmd[kArmDof] = {};
    copy_array(actual, init);
    copy_array(cmd, init);

    LowPassFilter filters[kArmDof];
    configure_filters(filters, actual);

    std::cout << "arm_write_test1: simulate fixed init -> home via LowPassFilter" << std::endl;
    std::cout << "no shared memory will be read or written in --simulate mode" << std::endl;
    std::cout << "period_ms=" << kWriterPeriodMs
              << " dt=" << kFilterDt
              << " alpha=" << kFilterAlpha
              << " max_delta_deg=" << fmt_joint_values(kFilterMaxDeltaDeg, 3)
              << " cur_delta_deg=" << fmt_joint_values(kFilterCurDeltaDeg, 3) << std::endl;
    std::cout << "ping_pong=" << (kPingPongMode ? "true" : "false") << std::endl;
    std::cout << "init_deg=" << fmt_joint_deg(init) << std::endl;
    std::cout << "home_deg=" << fmt_joint_deg(home) << std::endl;

    log_fp << "arm_write_test1 simulate session start\n"
           << "mode=simulate_no_shared_memory\n"
           << "note=actual_deg is simulated as the previous 8ms command, not robot feedback\n"
           << "period_ms=" << kWriterPeriodMs
           << " dt=" << kFilterDt
           << " alpha=" << kFilterAlpha
           << " max_delta_deg=" << fmt_joint_values(kFilterMaxDeltaDeg, 3)
           << " cur_delta_deg=" << fmt_joint_values(kFilterCurDeltaDeg, 3) << "\n"
           << "ping_pong=" << (kPingPongMode ? "true" : "false") << "\n"
           << "row_kind=cmd_deg/cmd_vel/cmd_acc\n"
           << "init_deg=" << fmt_joint_deg(init) << "\n"
           << "home_deg=" << fmt_joint_deg(home) << "\n";
    write_trajectory_header(log_fp);
    write_trajectory_row(log_fp, 0, 0, "initial_cmd", cmd, 0.0,
                         rad_to_deg(max_abs_diff(cmd, home.data())), 0.0);

    bool going_home = true;
    for (int step = 1; step <= kSimMaxSteps && g_running; ++step) {
        double prev_cmd[kArmDof] = {};
        std::memcpy(prev_cmd, cmd, sizeof(prev_cmd));
        double filter_vel[kArmDof] = {};
        double filter_acc[kArmDof] = {};

        const double *filter_ref_ptr = kPingPongMode ? cmd : actual;
        const std::array<double, kArmDof> filter_ref = to_array(filter_ref_ptr);
        std::array<double, kArmDof> sub_cmd = filter_ref;
        for (int s = 0; s < kSubstepsPerWrite; ++s) {
            maybe_apply_coordinated_limits(filters, filter_ref, target);
            for (int i = 0; i < kArmDof; ++i) {
                sub_cmd[i] = filters[i].update(target[i], filter_ref[i]);
                filter_vel[i] = maybe_get_velocity_value(filters[i]);
                filter_acc[i] = maybe_get_acceleration_value(filters[i]);
            }
        }
        copy_array(cmd, sub_cmd);

        bool reached = false;
        if (!kPingPongMode && max_abs_diff(actual, target.data()) <= kReachTolRad) {
            std::memcpy(cmd, target.data(), sizeof(cmd));
            reached = true;
        }

        const double cmd_step_deg = rad_to_deg(max_abs_diff(cmd, prev_cmd));
        const double cmd_home_diff_deg = rad_to_deg(max_abs_diff(cmd, target.data()));
        const double cmd_actual_diff_deg = rad_to_deg(max_abs_diff(cmd, actual));

        write_trajectory_row(log_fp, step, step * kWriterPeriodMs, "cmd_deg", cmd,
                             cmd_step_deg, cmd_home_diff_deg, cmd_actual_diff_deg);
        write_trajectory_row(log_fp, step, step * kWriterPeriodMs, "cmd_vel", filter_vel,
                             rad_to_deg(max_abs_value(filter_vel)), 0.0, 0.0);
        write_trajectory_row(log_fp, step, step * kWriterPeriodMs, "cmd_acc", filter_acc,
                             rad_to_deg(max_abs_value(filter_acc)), 0.0, 0.0);

        if (step % std::max(1, kPrintEveryMs / kWriterPeriodMs) == 0 || reached) {
            std::cout << "step=" << step
                      << " t_ms=" << step * kWriterPeriodMs
                      << " cmd_deg=" << fmt_joint_deg(cmd, 2)
                      << " cmd_vel_deg_s=" << fmt_series_deg(filter_vel, 1)
                      << " cmd_acc_deg_s2=" << fmt_series_deg(filter_acc, 1)
                      << " cmd_step_deg=" << std::fixed << std::setprecision(2)
                      << cmd_step_deg
                      << " cmd_home_diff_deg=" << cmd_home_diff_deg
                      << " target=" << (going_home ? "home" : "start")
                      << std::endl;
        }

        std::memcpy(actual, cmd, sizeof(actual));

        if (kPingPongMode) {
            if (max_abs_diff(cmd, target.data()) <= kReachTolRad) {
                going_home = !going_home;
                target = going_home ? home : start;
                configure_filters(filters, cmd);
                std::cout << "switch target to " << (going_home ? "home" : "start") << std::endl;
                log_fp << "switch_target="
                       << (going_home ? "home" : "start")
                       << " step=" << step
                       << " t_ms=" << step * kWriterPeriodMs << "\n";
            }
        } else if (reached) {
            std::cout << "home command generated." << std::endl;
            break;
        }
    }

    if (!kPingPongMode && g_running && max_abs_diff(actual, home.data()) > kReachTolRad) {
        std::cerr << "simulation stopped before reaching home; increase kSimMaxSteps" << std::endl;
        log_fp << "warning=simulation stopped before reaching home\n";
    }

    log_fp << "arm_write_test1 simulate session end\n";
    return g_running ? 0 : 130;
}

void print_usage(const char *program) {
    std::cout << "Usage:\n"
              << "  " << program << "              # live mode: read shmArmOut, write shmArmIn\n"
              << "  " << program << " --simulate   # offline mode: fixed init -> home, log only\n"
              << "edit kPingPongMode in source to enable start <-> home looping\n"
              << "log_path=" << default_log_path() << std::endl;
}

}  // namespace

int main(int argc, char **argv) {
    std::signal(SIGINT, on_signal);
    std::signal(SIGTERM, on_signal);

    bool simulate = false;
    for (int i = 1; i < argc; ++i) {
        const std::string arg(argv[i]);
        if (arg == "--simulate") {
            simulate = true;
        } else if (arg == "--help" || arg == "-h") {
            print_usage(argv[0]);
            return 0;
        } else {
            std::cerr << "Unknown argument: " << arg << "\n";
            print_usage(argv[0]);
            return 1;
        }
    }

    const std::string log_path = default_log_path();
    std::ofstream log_fp(log_path, std::ios::out | std::ios::trunc);
    if (!log_fp.is_open()) {
        std::cerr << "Failed to open log file: " << log_path << std::endl;
        return 1;
    }

    if (simulate) {
        return run_simulation(log_fp);
    }
    return run_live(log_fp);
}
