#include "share_memory/data_center.h"
#include "path_utils.h"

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
#include <vector>

namespace {
volatile std::sig_atomic_t g_running = 1;

constexpr int kDefaultWriterPeriodMs = 8;
constexpr int kDefaultHoldMs = 5000;
constexpr int kDefaultPrintEveryMs = 200;
double rad_to_deg(double rad) {
    return rad * 180.0 / M_PI;
}

double deg_to_rad(double deg) {
    return deg * M_PI / 180.0;
}

void on_signal(int) {
    g_running = 0;
}

struct Config {
    int writer_period_ms = kDefaultWriterPeriodMs;
    int hold_ms = kDefaultHoldMs;
    int print_every_ms = kDefaultPrintEveryMs;
    std::string log_path = wheel_utils::rokae_path("logs/arm_shm_v6_step_test_latest.txt");
    std::array<double, 4> step_seq_deg = {0.3, 0.5, 1.0, 2.0};
};

std::string fmt_joint_deg(const double joints[7], int precision = 3) {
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

double max_abs_diff_deg(const double a[7], const double b[7]) {
    double diff_deg = 0.0;
    for (int i = 0; i < 7; ++i) {
        diff_deg = std::max(diff_deg, std::abs(rad_to_deg(a[i] - b[i])));
    }
    return diff_deg;
}

void read_actual_pose(Data::dataCenterClass &dc, double joints[7]) {
    dc.shmArmOut.get(&dc.armOut, true);
    std::memcpy(joints, dc.armOut.left_arm_joints, sizeof(dc.armOut.left_arm_joints));
}

void write_target_pose(Data::dataCenterClass &dc, const double joints[7]) {
    std::memcpy(dc.armIn.left_arm_joints, joints, sizeof(dc.armIn.left_arm_joints));
    std::memset(dc.armIn.right_arm_joints, 0, sizeof(dc.armIn.right_arm_joints));
    std::memset(dc.armIn.left_arm_cart, 0, sizeof(dc.armIn.left_arm_cart));
    std::memset(dc.armIn.right_arm_cart, 0, sizeof(dc.armIn.right_arm_cart));
    dc.shmArmIn.set(&dc.armIn);
}

void print_usage_and_exit() {
    std::cout
        << "Usage: ros2 run rokae_arm arm_shm_v6_step_test [options]\n"
        << "  --writer-period-ms <int>   shm write period in ms, default " << kDefaultWriterPeriodMs << "\n"
        << "  --hold-ms <int>            hold time per segment in ms, default " << kDefaultHoldMs << "\n"
        << "  --print-every-ms <int>     console print period in ms, default " << kDefaultPrintEveryMs << "\n"
        << "  --log-path <path>          log file path, default "
        << wheel_utils::rokae_path("logs/arm_shm_v6_step_test_latest.txt") << "\n"
        << "  --steps-deg <csv>          four comma-separated offsets in deg, default 0.3,0.5,1.0,2.0\n"
        << "  --help                     show this help\n";
    std::exit(0);
}

std::array<double, 4> parse_step_seq_or_die(const std::string &text) {
    std::array<double, 4> out{};
    std::stringstream ss(text);
    std::string item;
    int idx = 0;
    while (std::getline(ss, item, ',')) {
        if (idx >= 4) {
            break;
        }
        out[idx++] = std::stod(item);
    }
    if (idx != 4) {
        std::cerr << "Expected four comma-separated values for --steps-deg, got "
                  << idx << ": " << text << std::endl;
        std::exit(2);
    }
    return out;
}

Config parse_args(int argc, char **argv) {
    Config cfg;
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--writer-period-ms" && i + 1 < argc) {
            cfg.writer_period_ms = std::max(1, std::stoi(argv[++i]));
        } else if (arg == "--hold-ms" && i + 1 < argc) {
            cfg.hold_ms = std::max(1, std::stoi(argv[++i]));
        } else if (arg == "--print-every-ms" && i + 1 < argc) {
            cfg.print_every_ms = std::max(1, std::stoi(argv[++i]));
        } else if (arg == "--log-path" && i + 1 < argc) {
            cfg.log_path = argv[++i];
        } else if (arg == "--steps-deg" && i + 1 < argc) {
            cfg.step_seq_deg = parse_step_seq_or_die(argv[++i]);
        } else if (arg == "--help" || arg == "-h") {
            print_usage_and_exit();
        } else {
            std::cerr << "Unknown argument: " << arg << std::endl;
            print_usage_and_exit();
        }
    }
    return cfg;
}

bool run_segment(
    Data::dataCenterClass &dc,
    const char *name,
    const double target[7],
    const Config &cfg,
    std::ofstream &log_fp) {
    const int steps = std::max(1, cfg.hold_ms / cfg.writer_period_ms);
    const int print_every_steps = std::max(1, cfg.print_every_ms / cfg.writer_period_ms);

    std::cout << "Start segment " << name
              << ", hold_ms=" << cfg.hold_ms
              << ", target_deg=" << fmt_joint_deg(target)
              << std::endl;
    log_fp << "[" << std::time(nullptr) << "] segment=" << name
           << " hold_ms=" << cfg.hold_ms
           << " target_deg=" << fmt_joint_deg(target) << "\n";

    for (int step = 0; step < steps && g_running; ++step) {
        write_target_pose(dc, target);

        double actual[7] = {};
        read_actual_pose(dc, actual);
        const double diff_deg = max_abs_diff_deg(target, actual);

        log_fp << "  step=" << step
               << " target_deg=" << fmt_joint_deg(target)
               << " actual_deg=" << fmt_joint_deg(actual)
               << " max_target_actual_diff_deg=" << std::fixed << std::setprecision(3)
               << diff_deg << "\n";

        if (step % print_every_steps == 0) {
            std::cout << "  [" << name << "] step=" << step
                      << " target_deg=" << fmt_joint_deg(target, 2)
                      << " actual_deg=" << fmt_joint_deg(actual, 2)
                      << " max_target_actual_diff_deg=" << std::fixed << std::setprecision(3)
                      << diff_deg << std::endl;
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(cfg.writer_period_ms));
    }

    return g_running != 0;
}

}  // namespace

int main(int argc, char **argv) {
    std::signal(SIGINT, on_signal);
    std::signal(SIGTERM, on_signal);
    const Config cfg = parse_args(argc, argv);

    Data::dataCenterClass &dc = Data::dataCenterClass::instance();
    std::ofstream log_fp(cfg.log_path, std::ios::out | std::ios::trunc);
    if (!log_fp.is_open()) {
        std::cerr << "Failed to open log file: " << cfg.log_path << std::endl;
        return 1;
    }

    double base[7] = {};
    read_actual_pose(dc, base);

    std::cout << "Read current armOut as V6 step-test base pose." << std::endl;
    std::cout << "log_path: " << cfg.log_path << std::endl;
    std::cout << "base_deg: " << fmt_joint_deg(base) << std::endl;
    std::cout << "writer_period_ms=" << cfg.writer_period_ms
              << ", hold_ms=" << cfg.hold_ms
              << ", steps_deg=[" << cfg.step_seq_deg[0]
              << ", " << cfg.step_seq_deg[1]
              << ", " << cfg.step_seq_deg[2]
              << ", " << cfg.step_seq_deg[3]
              << "] on J2/J4" << std::endl;

    log_fp << "arm_shm_v6_step_test session start\n";
    log_fp << "base_deg=" << fmt_joint_deg(base) << "\n";
    log_fp << "writer_period_ms=" << cfg.writer_period_ms
           << " hold_ms=" << cfg.hold_ms
           << " steps_deg=[" << cfg.step_seq_deg[0]
           << ", " << cfg.step_seq_deg[1]
           << ", " << cfg.step_seq_deg[2]
           << ", " << cfg.step_seq_deg[3]
           << "]\n\n";

    std::vector<std::pair<std::string, std::array<double, 7>>> segments;
    const std::array<double, 7> base_arr = {base[0], base[1], base[2], base[3], base[4], base[5], base[6]};

    segments.push_back({"base_hold_0", base_arr});
    for (size_t i = 0; i < cfg.step_seq_deg.size(); ++i) {
        std::array<double, 7> lifted = base_arr;
        lifted[1] += deg_to_rad(cfg.step_seq_deg[i]);
        lifted[3] += deg_to_rad(cfg.step_seq_deg[i]);

        segments.push_back({"plus_" + std::to_string(i + 1), lifted});
        segments.push_back({"base_return_" + std::to_string(i + 1), base_arr});
    }

    std::cout << "Running external V6 shm step test. Use normal switch_servo_impl=v6." << std::endl;

    for (const auto &segment : segments) {
        if (!run_segment(dc, segment.first.c_str(), segment.second.data(), cfg, log_fp)) {
            std::cerr << "Interrupted during segment: " << segment.first << std::endl;
            return 1;
        }
    }

    std::cout << "V6 shm step test done." << std::endl;
    log_fp << "\narm_shm_v6_step_test session end\n";
    return 0;
}
