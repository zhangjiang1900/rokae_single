#include "share_memory/data_center.h"
#include "path_utils.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <csignal>
#include <cmath>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

namespace {

volatile std::sig_atomic_t g_running = 1;

constexpr int kArmDof = 7;
constexpr int kWriterPeriodMs = 8;
constexpr int kPauseCycles = 0;
constexpr double kLagWarnDeg = 0.8;
constexpr double kLagResumeDeg = 0.8;

void on_signal(int) {
    g_running = 0;
}

double rad_to_deg(double rad) {
    return rad * 180.0 / M_PI;
}

double deg_to_rad(double deg) {
    return deg * M_PI / 180.0;
}

std::string csv_path_default() {
    return wheel_utils::rokae_path("logs/three_filter_ruckig_smooth_from_zero_to_home.csv");
}

std::string log_path_default() {
    return wheel_utils::rokae_path("logs/arm_write_test2_latest.txt");
}

struct CsvPoint {
    int step = 0;
    double t_s = 0.0;
    std::array<double, kArmDof> joints = {};
};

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

double max_abs_diff(const double *a, const double *b) {
    double diff = 0.0;
    for (int i = 0; i < kArmDof; ++i) {
        diff = std::max(diff, std::abs(a[i] - b[i]));
    }
    return diff;
}

double max_abs_diff_joint(const double *a, const double *b, int &joint_index) {
    double diff = 0.0;
    joint_index = 0;
    for (int i = 0; i < kArmDof; ++i) {
        const double cur = std::abs(a[i] - b[i]);
        if (cur > diff) {
            diff = cur;
            joint_index = i;
        }
    }
    return diff;
}

bool parse_csv_line(const std::string &line, CsvPoint &point) {
    std::stringstream ss(line);
    std::string token;
    std::vector<std::string> cols;
    while (std::getline(ss, token, ',')) {
        cols.push_back(token);
    }
    if (cols.size() < 2 + kArmDof) {
        return false;
    }
    try {
        point.step = std::stoi(cols[0]);
        point.t_s = std::stod(cols[1]);
        for (int i = 0; i < kArmDof; ++i) {
            point.joints[i] = std::stod(cols[2 + i]);
        }
    } catch (...) {
        return false;
    }
    return true;
}

std::vector<CsvPoint> load_points(const std::string &csv_path) {
    std::ifstream fp(csv_path);
    if (!fp.is_open()) {
        throw std::runtime_error("failed to open csv: " + csv_path);
    }

    std::vector<CsvPoint> points;
    std::string line;
    bool first_line = true;
    while (std::getline(fp, line)) {
        if (line.empty()) {
            continue;
        }
        if (first_line) {
            first_line = false;
            if (line.rfind("step,", 0) == 0) {
                continue;
            }
        }
        CsvPoint point;
        if (parse_csv_line(line, point)) {
            points.push_back(point);
        }
    }
    return points;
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

void write_command(Data::dataCenterClass &dc, const std::array<double, kArmDof> &cmd) {
    write_command(dc, cmd.data());
}

int run_replay(const std::string &csv_path, std::ofstream &log_fp) {
    const auto points = load_points(csv_path);
    if (points.empty()) {
        std::cerr << "no csv points loaded from " << csv_path << std::endl;
        return 1;
    }

    Data::dataCenterClass &dc = Data::dataCenterClass::instance();
    double actual[kArmDof] = {};
    read_actual(dc, actual);

    std::cout << "arm_write_test2: replay csv to shmArmIn every 8ms" << std::endl;
    std::cout << "csv_path=" << csv_path << std::endl;
    std::cout << "points=" << points.size() << " lag_warn_deg=" << kLagWarnDeg
              << " pause_cycles=" << kPauseCycles << std::endl;
    std::cout << "actual_start_deg=" << fmt_joint_deg(actual, 3) << std::endl;
    std::cout << "csv_first_deg=" << fmt_joint_deg(points.front().joints, 3) << std::endl;
    std::cout << "csv_last_deg=" << fmt_joint_deg(points.back().joints, 3) << std::endl;

    log_fp << "arm_write_test2 session start\n";
    log_fp << "csv_path=" << csv_path << "\n";
    log_fp << "points=" << points.size() << "\n";
    log_fp << "period_ms=" << kWriterPeriodMs
           << " lag_warn_deg=" << kLagWarnDeg
           << " lag_resume_deg=" << kLagResumeDeg
           << " pause_cycles=" << kPauseCycles << "\n";
    log_fp << "actual_start_deg=" << fmt_joint_deg(actual, 3) << "\n";
    log_fp << "csv_first_deg=" << fmt_joint_deg(points.front().joints, 3) << "\n";
    log_fp << "csv_last_deg=" << fmt_joint_deg(points.back().joints, 3) << "\n";

    auto next_tick = std::chrono::steady_clock::now();
    for (size_t idx = 0; idx < points.size() && g_running; ++idx) {
        next_tick += std::chrono::milliseconds(kWriterPeriodMs);

        const auto &point = points[idx];
        write_command(dc, point.joints);
        read_actual(dc, actual);

        int lag_joint = 0;
        const double lag_rad = max_abs_diff_joint(point.joints.data(), actual, lag_joint);
        const double lag_deg = rad_to_deg(lag_rad);

        log_fp << "idx=" << idx
               << " csv_step=" << point.step
               << " t_ms=" << static_cast<long long>(idx) * kWriterPeriodMs
               << " cmd_deg=" << fmt_joint_deg(point.joints, 3)
               << " actual_deg=" << fmt_joint_deg(actual, 3)
               << " lag_max_deg=" << std::fixed << std::setprecision(4) << lag_deg
               << " lag_joint=j" << (lag_joint + 1)
               << "\n";

        if (lag_deg > kLagWarnDeg) {
            std::cout << "warn idx=" << idx
                      << " csv_step=" << point.step
                      << " lag_deg=" << std::fixed << std::setprecision(3) << lag_deg
                      << " joint=j" << (lag_joint + 1)
                      << " hold=" << kPauseCycles << " cycles"
                      << std::endl;
            log_fp << "warn idx=" << idx
                   << " csv_step=" << point.step
                   << " lag_deg=" << lag_deg
                   << " lag_joint=j" << (lag_joint + 1)
                   << " action=hold_current_point\n";

            for (int hold = 0; hold < kPauseCycles && g_running; ++hold) {
                next_tick += std::chrono::milliseconds(kWriterPeriodMs);
                write_command(dc, point.joints);
                read_actual(dc, actual);
                int hold_joint = 0;
                const double hold_lag_deg = rad_to_deg(
                    max_abs_diff_joint(point.joints.data(), actual, hold_joint));
                log_fp << "  hold_cycle=" << (hold + 1)
                       << " actual_deg=" << fmt_joint_deg(actual, 3)
                       << " lag_max_deg=" << std::fixed << std::setprecision(4) << hold_lag_deg
                       << " lag_joint=j" << (hold_joint + 1)
                       << "\n";
                std::this_thread::sleep_until(next_tick);
            }
            read_actual(dc, actual);
            int resume_joint = 0;
            const double resume_lag_deg = rad_to_deg(
                max_abs_diff_joint(point.joints.data(), actual, resume_joint));
            std::cout << "resume idx=" << idx
                      << " lag_deg=" << std::fixed << std::setprecision(3) << resume_lag_deg
                      << " joint=j" << (resume_joint + 1)
                      << std::endl;
            log_fp << "resume idx=" << idx
                   << " lag_deg=" << resume_lag_deg
                   << " lag_joint=j" << (resume_joint + 1)
                   << "\n";
        }

        std::this_thread::sleep_until(next_tick);
    }

    if (g_running) {
        write_command(dc, points.back().joints);
    }
    read_actual(dc, actual);
    log_fp << "final_actual_deg=" << fmt_joint_deg(actual, 3) << "\n";
    log_fp << "final_cmd_deg=" << fmt_joint_deg(points.back().joints, 3) << "\n";
    log_fp << "arm_write_test2 session end\n";
    return g_running ? 0 : 130;
}

void print_usage(const char *program) {
    std::cout << "Usage:\n"
              << "  " << program << "\n"
              << "  " << program << " --csv /path/to/plan.csv\n"
              << "default_csv=" << csv_path_default() << "\n"
              << "log_path=" << log_path_default() << std::endl;
}

}  // namespace

int main(int argc, char **argv) {
    std::signal(SIGINT, on_signal);
    std::signal(SIGTERM, on_signal);

    std::string csv_path = csv_path_default();
    for (int i = 1; i < argc; ++i) {
        const std::string arg(argv[i]);
        if (arg == "--csv") {
            if (i + 1 >= argc) {
                std::cerr << "--csv requires a value\n";
                return 1;
            }
            csv_path = argv[++i];
        } else if (arg == "--help" || arg == "-h") {
            print_usage(argv[0]);
            return 0;
        } else {
            std::cerr << "unknown argument: " << arg << "\n";
            print_usage(argv[0]);
            return 1;
        }
    }

    std::ofstream log_fp(log_path_default(), std::ios::out | std::ios::trunc);
    if (!log_fp.is_open()) {
        std::cerr << "failed to open log file: " << log_path_default() << std::endl;
        return 1;
    }

    try {
        return run_replay(csv_path, log_fp);
    } catch (const std::exception &e) {
        std::cerr << e.what() << std::endl;
        log_fp << "exception=" << e.what() << "\n";
        return 1;
    }
}
