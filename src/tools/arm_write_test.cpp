#include "share_memory/data_center.h"
#include "path_utils.h"
#include "rokae/model.h"
#include "rokae/planner.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <csignal>
#include <cmath>
#include <cstring>
#include <ctime>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <thread>

/*
cd /home/zj/rokae
source install/setup.bash
ros2 run rokae_arm arm_shm_two_joint_writer --mode home_bounce --writer-period-ms 8 --speed 1 --final-hold-ms 1000 --bounce-count 3



*/

namespace {
volatile std::sig_atomic_t g_running = 1;
constexpr double kReachTolRad = 0.002;
constexpr int kReachStableMs = 200;
constexpr int kReachTimeoutMs = 20000;
constexpr double kDefaultSpeedFactor = 1;
constexpr int kWriterPeriodMs = 8;
constexpr int kDefaultPrintEveryMs = 80;
constexpr int kDefaultFinalHoldMs = 1000;
constexpr int kDefaultSegmentHoldMs = 1500;
constexpr double kOfficialPlanPeriod = 0.02;

enum class WriterMode {
    kCurrentToHome,
    kTinyTriplet,
    kHomeBounce,
    kOfficialCos,
};

const char *writer_mode_name(WriterMode mode) {
    switch (mode) {
    case WriterMode::kCurrentToHome:
        return "current_to_home";
    case WriterMode::kTinyTriplet:
        return "tiny_triplet";
    case WriterMode::kHomeBounce:
        return "home_bounce";
    case WriterMode::kOfficialCos:
        return "official_cos";
    }
    return "unknown";
}

std::array<double, 7> default_triplet_delta_deg() {
    return {
        0.0,
        0.5,
        0.0,
        0.5,
        0.0,
        0.0,
        0.0,
    };
}

struct WriterConfig {
    WriterMode mode = WriterMode::kCurrentToHome;
    double speed_factor = kDefaultSpeedFactor;
    int writer_period_ms = kWriterPeriodMs;
    int print_every_ms = kDefaultPrintEveryMs;
    int final_hold_ms = kDefaultFinalHoldMs;
    int segment_hold_ms = kDefaultSegmentHoldMs;
    int bounce_count = 3;
    std::array<double, 7> triplet_delta_deg = default_triplet_delta_deg();
    std::string log_path = wheel_utils::rokae_path("logs/arm_write_test_official_latest.txt");
};

void on_signal(int) {
    g_running = 0;
}

double rad_to_deg(double rad) {
    return rad * 180.0 / M_PI;
}

double deg_to_rad(double deg) {
    return deg * M_PI / 180.0;
}

WriterMode parse_mode_or_die(const std::string &mode_text) {
    if (mode_text == "current_to_home" || mode_text == "home") {
        return WriterMode::kCurrentToHome;
    }
    if (mode_text == "tiny_triplet" || mode_text == "triplet" || mode_text == "tiny") {
        return WriterMode::kTinyTriplet;
    }
    if (mode_text == "home_bounce" || mode_text == "bounce") {
        return WriterMode::kHomeBounce;
    }
    if (mode_text == "official_cos" || mode_text == "official") {
        return WriterMode::kOfficialCos;
    }

    std::cerr << "Unsupported --mode: " << mode_text
              << ". Supported values: current_to_home, tiny_triplet, home_bounce, official_cos" << std::endl;
    std::exit(2);
}

std::array<double, 7> parse_joint_csv_or_die(const std::string &text) {
    std::array<double, 7> out{};
    std::stringstream ss(text);
    std::string item;
    int idx = 0;
    while (std::getline(ss, item, ',')) {
        if (idx >= 7) {
            break;
        }
        out[idx++] = std::stod(item);
    }

    if (idx != 7) {
        std::cerr << "Expected 7 comma-separated values for joint delta, got "
                  << idx << ": " << text << std::endl;
        std::exit(2);
    }
    return out;
}

std::array<double, 7> home_joint_rad() {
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

void make_offset_pose_rad(
    const double base[7],
    const std::array<double, 7> &delta_deg,
    double scale,
    double out[7]) {
    for (int i = 0; i < 7; ++i) {
        out[i] = base[i] + scale * deg_to_rad(delta_deg[i]);
    }
}

std::string fmt_joint_deg_arr(const double joints[7], int precision = 3) {
    std::ostringstream oss;
    oss << "[";
    for (int i = 0; i < 7; ++i) {
        oss << std::fixed << std::setprecision(precision) << rad_to_deg(joints[i]);
        if (i != 6) {
            oss << ", ";
        }
    }
    oss << "]";
    return oss.str();
}

void print_joints(const char *name, const double joints[7]) {
    std::cout << name << " rad: [";
    for (int i = 0; i < 7; ++i) {
        std::cout << std::fixed << std::setprecision(6) << joints[i];
        if (i != 6) {
            std::cout << ", ";
        }
    }
    std::cout << "]" << std::endl;
    std::cout << name << " deg: " << fmt_joint_deg_arr(joints) << std::endl;
}

void write_pose_once(Data::dataCenterClass &dc, const double joints[7]) {
    std::memcpy(dc.armIn.left_arm_joints, joints, sizeof(dc.armIn.left_arm_joints));
    std::memset(dc.armIn.right_arm_joints, 0, sizeof(dc.armIn.right_arm_joints));
    std::memset(dc.armIn.left_arm_cart, 0, sizeof(dc.armIn.left_arm_cart));
    std::memset(dc.armIn.right_arm_cart, 0, sizeof(dc.armIn.right_arm_cart));
    dc.shmArmIn.set(&dc.armIn);
}

void hold_pose(
    Data::dataCenterClass &dc,
    const double joints[7],
    int hold_ms,
    int write_period_ms) {
    const int steps = std::max(1, hold_ms / std::max(1, write_period_ms));
    for (int i = 0; i < steps; ++i) {
        write_pose_once(dc, joints);
        std::this_thread::sleep_for(std::chrono::milliseconds(std::max(1, write_period_ms)));
    }
}

void read_current_pose(Data::dataCenterClass &dc, double joints[7]) {
    dc.shmArmOut.get(&dc.armOut);
    std::memcpy(joints, dc.armOut.left_arm_joints, sizeof(dc.armOut.left_arm_joints));
}

double max_abs_diff(const double a[7], const double b[7]) {
    double diff = 0.0;
    for (int i = 0; i < 7; ++i) {
        diff = std::max(diff, std::abs(a[i] - b[i]));
    }
    return diff;
}

bool command_target_until_reached(
    Data::dataCenterClass &dc,
    const double target[7],
    const char *name,
    int write_period_ms) {
    const int period_ms = std::max(1, write_period_ms);
    const int stable_steps = std::max(1, kReachStableMs / period_ms);
    const int timeout_steps = std::max(1, kReachTimeoutMs / period_ms);
    int stable_count = 0;
    write_pose_once(dc, target);

    for (int step = 0; step < timeout_steps && g_running; ++step) {
        double current[7] = {};
        read_current_pose(dc, current);
        write_pose_once(dc, target);

        const double diff = max_abs_diff(current, target);
        if (diff <= kReachTolRad) {
            if (++stable_count >= stable_steps) {
                std::cout << name
                          << " reached, max_diff_deg=" << rad_to_deg(diff)
                          << std::endl;
                return true;
            }
        } else {
            stable_count = 0;
        }

        if (step % std::max(1, 500 / period_ms) == 0) {
            std::cout << "Tracking " << name
                      << ", max_diff_deg=" << rad_to_deg(diff)
                      << ", current_j1_deg=" << rad_to_deg(current[0])
                      << ", target_j1_deg=" << rad_to_deg(target[0])
                      << std::endl;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(period_ms));
    }

    std::cerr << "Timeout waiting for " << name << std::endl;
    return false;
}

std::array<double, 7> array_from_ptr(const double src[7]) {
    std::array<double, 7> out{};
    std::copy_n(src, 7, out.begin());
    return out;
}

std::string fmt_joint_deg_arr(const std::array<double, 7> &joints, int precision = 3) {
    return fmt_joint_deg_arr(joints.data(), precision);
}

WriterConfig parse_args(int argc, char **argv) {
    WriterConfig cfg;
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--mode" && i + 1 < argc) {
            cfg.mode = parse_mode_or_die(argv[++i]);
        } else if (arg == "--speed" && i + 1 < argc) {
            cfg.speed_factor = std::stod(argv[++i]);
        } else if (arg == "--writer-period-ms" && i + 1 < argc) {
            cfg.writer_period_ms = std::max(1, std::stoi(argv[++i]));
        } else if (arg == "--print-every-ms" && i + 1 < argc) {
            cfg.print_every_ms = std::max(1, std::stoi(argv[++i]));
        } else if (arg == "--final-hold-ms" && i + 1 < argc) {
            cfg.final_hold_ms = std::max(0, std::stoi(argv[++i]));
        } else if (arg == "--segment-hold-ms" && i + 1 < argc) {
            cfg.segment_hold_ms = std::max(1, std::stoi(argv[++i]));
        } else if (arg == "--bounce-count" && i + 1 < argc) {
            cfg.bounce_count = std::max(1, std::stoi(argv[++i]));
        } else if (arg == "--delta-deg" && i + 1 < argc) {
            cfg.triplet_delta_deg = parse_joint_csv_or_die(argv[++i]);
        } else if (arg == "--log-path" && i + 1 < argc) {
            cfg.log_path = argv[++i];
        } else if (arg == "--help" || arg == "-h") {
            std::cout
                << "Usage: ros2 run rokae_arm arm_shm_two_joint_writer [options]\n"
                << "  --mode <home|tiny_triplet|home_bounce|official_cos>  write current->home,\n"
                << "                               tiny targets around actual, current<->home bounce,\n"
                << "                               or official cos trajectory,\n"
                << "                               default current_to_home\n"
                << "  --speed <0~1>            JointMotionGenerator speed factor, default "
                << kDefaultSpeedFactor << "\n"
                << "  --writer-period-ms <n>   shm write period in ms, default "
                << kWriterPeriodMs << "\n"
                << "  --print-every-ms <n>     terminal print period in ms, default "
                << kDefaultPrintEveryMs << "\n"
                << "  --final-hold-ms <n>      hold home target after reaching it, default "
                << kDefaultFinalHoldMs << "\n"
                << "  --segment-hold-ms <n>    hold each tiny target for fixed duration, default "
                << kDefaultSegmentHoldMs << "\n"
                << "  --bounce-count <n>       number of round trips for home_bounce, default "
                << 3 << "\n"
                << "  --delta-deg <7 csv>      tiny_triplet offsets in deg, default "
                << "0,0.5,0,0.5,0,0,0\n"
                << "  --log-path <path>        log file path, default "
                << wheel_utils::rokae_path("logs/arm_write_test_official_latest.txt") << "\n";
            std::exit(0);
        }
    }

    cfg.speed_factor = std::clamp(cfg.speed_factor, 0.0, 1.0);
    return cfg;
}

bool hold_fixed_target_segment(
    Data::dataCenterClass &dc,
    const double target[7],
    const char *name,
    const WriterConfig &cfg,
    std::ofstream &log_fp) {
    const int steps = std::max(1, cfg.segment_hold_ms / cfg.writer_period_ms);
    const int print_every_steps = std::max(1, cfg.print_every_ms / cfg.writer_period_ms);

    std::cout << "Start fixed segment " << name
              << ", hold_ms=" << cfg.segment_hold_ms
              << ", target_deg=" << fmt_joint_deg_arr(target) << std::endl;
    log_fp << "[" << std::time(nullptr) << "] fixed_segment=" << name
           << " hold_ms=" << cfg.segment_hold_ms
           << " target_deg=" << fmt_joint_deg_arr(target) << "\n";

    for (int step_idx = 0; step_idx < steps && g_running; ++step_idx) {
        write_pose_once(dc, target);

        double actual[7] = {};
        read_current_pose(dc, actual);
        const double max_cmd_actual_diff_deg = rad_to_deg(max_abs_diff(target, actual));

        log_fp << "  step=" << step_idx
               << " target_deg=" << fmt_joint_deg_arr(target)
               << " actual_deg=" << fmt_joint_deg_arr(actual)
               << " max_cmd_actual_diff_deg=" << std::fixed << std::setprecision(3)
               << max_cmd_actual_diff_deg << "\n";

        if (step_idx % print_every_steps == 0) {
            std::cout << "  [" << name << "] step=" << step_idx
                      << " target_deg=" << fmt_joint_deg_arr(target, 2)
                      << " actual_deg=" << fmt_joint_deg_arr(actual, 2)
                      << " max_cmd_actual_diff_deg=" << std::fixed << std::setprecision(3)
                      << max_cmd_actual_diff_deg << std::endl;
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(cfg.writer_period_ms));
    }

    return g_running != 0;
}

bool write_conservative_segment(
    Data::dataCenterClass &dc,
    const double actual_now[7],
    const double target[7],
    const char *name,
    const WriterConfig &cfg,
    std::ofstream &log_fp) {
    const std::array<double, 7> q_start = array_from_ptr(actual_now);
    const std::array<double, 7> q_goal = array_from_ptr(target);

    rokae::JointMotionGenerator joint_s(cfg.speed_factor, q_goal);
    joint_s.calculateSynchronizedValues(q_start);

    const auto t0 = std::chrono::steady_clock::now();
    const double total_time = joint_s.getTime();
    std::cout << "Start segment " << name
              << ", total_time_s=" << total_time
              << ", speed_factor=" << cfg.speed_factor << std::endl;
    log_fp << "[" << std::time(nullptr) << "] segment=" << name
           << " start_deg=" << fmt_joint_deg_arr(actual_now)
           << " target_deg=" << fmt_joint_deg_arr(target)
           << " total_time_s=" << total_time
           << " speed_factor=" << cfg.speed_factor << "\n";

    const int print_every_steps = std::max(1, cfg.print_every_ms / cfg.writer_period_ms);
    int step_idx = 0;
    double prev_cmd[7] = {};
    std::memcpy(prev_cmd, actual_now, sizeof(prev_cmd));

    while (g_running) {
        const auto now = std::chrono::steady_clock::now();
        const double t_raw = std::chrono::duration<double>(now - t0).count();
        const double t = std::min(t_raw, total_time);

        std::array<double, 7> delta_q{};
        const bool finished = joint_s.calculateDesiredValues(t, delta_q);

        if (finished) {
            write_pose_once(dc, target);

            double actual[7] = {};
            read_current_pose(dc, actual);
            const double max_cmd_actual_diff_deg = rad_to_deg(max_abs_diff(target, actual));

            log_fp << "  step=" << step_idx
                   << " t_s=" << std::fixed << std::setprecision(4) << t
                   << " finished=true"
                   << " cmd_deg=" << fmt_joint_deg_arr(target)
                   << " actual_deg=" << fmt_joint_deg_arr(actual)
                   << " max_cmd_step_deg=final"
                   << " max_cmd_actual_diff_deg=" << std::setprecision(3)
                   << max_cmd_actual_diff_deg
                   << "\n";

            if (step_idx % print_every_steps == 0) {
                std::cout << "  [" << name << "] step=" << step_idx
                          << " t_s=" << std::fixed << std::setprecision(3) << t
                          << " finished=true"
                          << " cmd_deg=" << fmt_joint_deg_arr(target, 2)
                          << " actual_deg=" << fmt_joint_deg_arr(actual, 2)
                          << " max_cmd_actual_diff_deg=" << std::setprecision(2)
                          << max_cmd_actual_diff_deg << std::endl;
            }

            return command_target_until_reached(dc, target, name, cfg.writer_period_ms);
        }

        double cmd[7] = {};
        for (int i = 0; i < 7; ++i) {
            cmd[i] = q_start[i] + delta_q[i];
        }
        write_pose_once(dc, cmd);

        double actual[7] = {};
        read_current_pose(dc, actual);
        const double max_cmd_actual_diff_deg = rad_to_deg(max_abs_diff(cmd, actual));
        const double max_cmd_step_deg = rad_to_deg(max_abs_diff(cmd, prev_cmd));

        log_fp << "  step=" << step_idx
               << " t_s=" << std::fixed << std::setprecision(4) << t
               << " cmd_deg=" << fmt_joint_deg_arr(cmd)
               << " actual_deg=" << fmt_joint_deg_arr(actual)
               << " max_cmd_step_deg=" << std::setprecision(3) << max_cmd_step_deg
               << " max_cmd_actual_diff_deg=" << std::setprecision(3) << max_cmd_actual_diff_deg
               << "\n";

        if (step_idx % print_every_steps == 0) {
            std::cout << "  [" << name << "] step=" << step_idx
                      << " t_s=" << std::fixed << std::setprecision(3) << t
                      << " cmd_deg=" << fmt_joint_deg_arr(cmd, 2)
                      << " actual_deg=" << fmt_joint_deg_arr(actual, 2)
                      << " max_cmd_step_deg=" << std::setprecision(2)
                      << max_cmd_step_deg
                      << " max_cmd_actual_diff_deg=" << std::setprecision(2)
                      << max_cmd_actual_diff_deg << std::endl;
        }

        std::memcpy(prev_cmd, cmd, sizeof(prev_cmd));
        ++step_idx;
        std::this_thread::sleep_for(std::chrono::milliseconds(cfg.writer_period_ms));
    }

    return false;
}

bool run_home_bounce(
    Data::dataCenterClass &dc,
    const double start_pose[7],
    const WriterConfig &cfg,
    std::ofstream &log_fp) {
    const std::array<double, 7> home_target = home_joint_rad();
    double current_pose[7] = {};
    std::memcpy(current_pose, start_pose, sizeof(current_pose));

    log_fp << "bounce_start_deg=" << fmt_joint_deg_arr(start_pose) << "\n";
    log_fp << "bounce_home_deg=" << fmt_joint_deg_arr(home_target) << "\n";
    log_fp << "bounce_count=" << cfg.bounce_count << "\n\n";

    for (int bounce_idx = 0; bounce_idx < cfg.bounce_count && g_running; ++bounce_idx) {
        const std::string to_home_name = "bounce_" + std::to_string(bounce_idx + 1) + "_to_home";
        if (!write_conservative_segment(dc, current_pose, home_target.data(), to_home_name.c_str(), cfg, log_fp)) {
            return false;
        }
        if (cfg.final_hold_ms > 0) {
            hold_pose(dc, home_target.data(), cfg.final_hold_ms, cfg.writer_period_ms);
        }
        std::memcpy(current_pose, home_target.data(), sizeof(current_pose));

        const std::string to_start_name = "bounce_" + std::to_string(bounce_idx + 1) + "_to_start";
        if (!write_conservative_segment(dc, current_pose, start_pose, to_start_name.c_str(), cfg, log_fp)) {
            return false;
        }
        if (cfg.final_hold_ms > 0) {
            hold_pose(dc, start_pose, cfg.final_hold_ms, cfg.writer_period_ms);
        }
        std::memcpy(current_pose, start_pose, sizeof(current_pose));
    }

    return g_running != 0;
}

int run_official_cos(Data::dataCenterClass &dc,
                     const double start_pose[7],
                     const WriterConfig &cfg,
                     std::ofstream &log_fp) {
    const std::array<double, 7> base = array_from_ptr(start_pose);
    const int print_every_steps = std::max(1, cfg.print_every_ms / cfg.writer_period_ms);
    const auto t0 = std::chrono::steady_clock::now();

    log_fp << "official_cos_base_deg=" << fmt_joint_deg_arr(base) << "\n";
    log_fp << "official_cos_formula=delta=M_PI/30*(1-cos(M_PI/2.5*t))\n";
    log_fp << "official_cos_writer_period_ms=" << cfg.writer_period_ms << "\n";
    log_fp << "official_cos_demo_period_s=" << kOfficialPlanPeriod << "\n\n";

    std::cout << "Running official cos trajectory through shm. Press Ctrl+C to stop." << std::endl;
    std::cout << "base_deg=" << fmt_joint_deg_arr(base)
              << ", writer_period_ms=" << cfg.writer_period_ms
              << ", demo_period_s=" << kOfficialPlanPeriod << std::endl;

    for (int step = 0; g_running; ++step) {
        const auto now = std::chrono::steady_clock::now();
        const double elapsed_seconds = std::chrono::duration<double>(now - t0).count();
        const double delta_angle =
            M_PI / 30.0 * (1.0 - std::cos(M_PI / 2.5 * elapsed_seconds));

        std::array<double, 7> cmd = {{
            base[0] + delta_angle,
            base[1] + delta_angle,
            base[2] - delta_angle,
            base[3] + delta_angle,
            base[4] - delta_angle,
            base[5] + delta_angle,
            base[6] - delta_angle,
        }};

        write_pose_once(dc, cmd.data());

        double actual[7] = {};
        read_current_pose(dc, actual);
        const double cmd_actual_diff_deg = rad_to_deg(max_abs_diff(cmd.data(), actual));

        log_fp << "step=" << step
               << " t_s=" << std::fixed << std::setprecision(6) << elapsed_seconds
               << " delta_deg=" << std::setprecision(6) << rad_to_deg(delta_angle)
               << " cmd_deg=" << fmt_joint_deg_arr(cmd)
               << " actual_deg=" << fmt_joint_deg_arr(actual)
               << " max_cmd_actual_diff_deg=" << std::setprecision(3)
               << cmd_actual_diff_deg << "\n";

        if (step % print_every_steps == 0) {
            std::cout << "step=" << step
                      << " t_s=" << std::fixed << std::setprecision(3) << elapsed_seconds
                      << " delta_deg=" << std::setprecision(3) << rad_to_deg(delta_angle)
                      << " cmd_deg=" << fmt_joint_deg_arr(cmd, 2)
                      << " actual_deg=" << fmt_joint_deg_arr(actual, 2)
                      << " max_cmd_actual_diff_deg=" << std::setprecision(2)
                      << cmd_actual_diff_deg << std::endl;
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(cfg.writer_period_ms));
    }

    return 0;
}
}  // namespace

int main(int argc, char **argv) {
    std::signal(SIGINT, on_signal);
    std::signal(SIGTERM, on_signal);
    const WriterConfig cfg = parse_args(argc, argv);

    Data::dataCenterClass &dc = Data::dataCenterClass::instance();
    std::ofstream log_fp(cfg.log_path, std::ios::out | std::ios::trunc);
    if (!log_fp.is_open()) {
        std::cerr << "Failed to open log file: " << cfg.log_path << std::endl;
        return 1;
    }
    log_fp << "arm_shm_two_joint_writer session start\n";
    log_fp << "mode=" << writer_mode_name(cfg.mode) << "\n";
    log_fp << "speed_factor=" << cfg.speed_factor
           << " writer_period_ms=" << cfg.writer_period_ms
           << " print_every_ms=" << cfg.print_every_ms
           << " segment_hold_ms=" << cfg.segment_hold_ms << "\n\n";

    dc.shmArmOut.get(&dc.armOut, true); //机械臂
    dc.shmArmIn.get(&dc.armIn, true);
    double start_pose[7] = {};
    std::memcpy(start_pose, dc.armOut.left_arm_joints, sizeof(start_pose));

    std::cout << "Read current armOut as start pose." << std::endl;
    std::cout << "log_path: " << cfg.log_path << std::endl;
    print_joints("current", dc.armOut.left_arm_joints);

    if (cfg.mode == WriterMode::kOfficialCos) {
        return run_official_cos(dc, start_pose, cfg, log_fp);
    } else if (cfg.mode == WriterMode::kTinyTriplet) {
        double target_plus[7] = {};
        double target_minus[7] = {};
        double target_back[7] = {};
        make_offset_pose_rad(start_pose, cfg.triplet_delta_deg, 1.0, target_plus);
        make_offset_pose_rad(start_pose, cfg.triplet_delta_deg, -1.0, target_minus);
        std::memcpy(target_back, start_pose, sizeof(target_back));

        log_fp << "start_deg=" << fmt_joint_deg_arr(start_pose) << "\n";
        log_fp << "triplet_delta_deg=" << fmt_joint_deg_arr(cfg.triplet_delta_deg) << "\n";
        log_fp << "target_plus_deg=" << fmt_joint_deg_arr(target_plus) << "\n";
        log_fp << "target_minus_deg=" << fmt_joint_deg_arr(target_minus) << "\n";
        log_fp << "target_back_deg=" << fmt_joint_deg_arr(target_back) << "\n\n";

        std::cout << "Running tiny_triplet shm write test around current actual. Press Ctrl+C to stop." << std::endl;
        if (!hold_fixed_target_segment(dc, target_back, "hold_actual_start", cfg, log_fp)) {
            return 1;
        }
        if (!hold_fixed_target_segment(dc, target_plus, "tiny_plus", cfg, log_fp)) {
            return 1;
        }
        if (!hold_fixed_target_segment(dc, target_minus, "tiny_minus", cfg, log_fp)) {
            return 1;
        }
        if (!hold_fixed_target_segment(dc, target_back, "back_to_start", cfg, log_fp)) {
            return 1;
        }
    } else if (cfg.mode == WriterMode::kHomeBounce) {
        const std::array<double, 7> home_target = home_joint_rad();
        print_joints("home_target", home_target.data());
        std::cout << "start-home diff deg: "
                  << rad_to_deg(max_abs_diff(start_pose, home_target.data()))
                  << std::endl;
        std::cout << "Running home bounce through shm. round_trips=" << cfg.bounce_count
                  << ", writer_period_ms=" << cfg.writer_period_ms << std::endl;

        if (!run_home_bounce(dc, start_pose, cfg, log_fp)) {
            hold_pose(dc, start_pose, cfg.final_hold_ms, cfg.writer_period_ms);
            return 1;
        }
    } else {
        const std::array<double, 7> home_target = home_joint_rad();
        print_joints("home_target", home_target.data());
        std::cout << "target-start diff deg: "
                  << rad_to_deg(max_abs_diff(start_pose, home_target.data()))
                  << std::endl;

        log_fp << "start_deg=" << fmt_joint_deg_arr(start_pose) << "\n";
        log_fp << "home_target_deg=" << fmt_joint_deg_arr(home_target) << "\n";
        log_fp << "start_home_max_diff_deg="
               << rad_to_deg(max_abs_diff(start_pose, home_target.data())) << "\n\n";

        std::cout << "Generating conservative current -> home trajectory through shm. Press Ctrl+C to stop." << std::endl;
        if (!write_conservative_segment(dc, start_pose, home_target.data(), "home_from_actual", cfg, log_fp)) {
            if (cfg.final_hold_ms > 0) {
                std::cout << "Segment did not finish cleanly. Holding home target for "
                          << cfg.final_hold_ms << " ms instead of reverting to start." << std::endl;
                hold_pose(dc, home_target.data(), cfg.final_hold_ms, cfg.writer_period_ms);
            }
            return 1;
        }

        if (cfg.final_hold_ms > 0) {
            std::cout << "Holding home target for " << cfg.final_hold_ms << " ms..." << std::endl;
            hold_pose(dc, home_target.data(), cfg.final_hold_ms, cfg.writer_period_ms);
        }
    }

    std::cout << "Done." << std::endl;
    log_fp << "\narm_shm_two_joint_writer session end\n";
    return 0;
}
