#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstddef>
#include <fstream>
#include <fcntl.h>
#include <iomanip>
#include <iostream>
#include <limits>
#include <optional>
#include <sstream>
#include <string>
#include <unistd.h>
#include <vector>

#include "rokae/model.h"
#include "rokae/robot.h"
#include "rokae/utility.h"

namespace {

constexpr double kDegToRad = M_PI / 180.0;
constexpr double kRadToDeg = 180.0 / M_PI;
constexpr double kMmToM = 0.001;

struct BlockSample {
    int tick = -1;
    long long elapsed_ms = -1;
    long long fk_model_calc_us_log = -1;
    long long ik_model_calc_us_log = -1;
    std::array<double, 7> q_now_left_deg{};
    bool has_q_now_left = false;
    std::array<double, 7> desired_target_deg{};
    bool has_desired_target = false;
    std::array<double, 16> tf_q_cache{};
    bool has_tf_q_cache = false;
    std::array<double, 16> tf_new{};
    bool has_tf_new = false;
    std::string elapsed_status;
};

struct Config {
    std::string log_path = "/home/zj/rokae/logs/arm_node_vr_teleop_latest.txt";
    std::string robot_ip = "192.168.0.160";
    std::string local_ip = "192.168.0.99";
    int max_samples = 5;
    int repeat = 20;
    double search_elbow_accuracy = 10.0;
    double search_psi_accuracy_deg = 10.0;
    double elbow_hint_scan_step_deg = 10.0;
    bool connect_robot = true;
};

struct TimingStats {
    long long min_us = std::numeric_limits<long long>::max();
    long long max_us = 0;
    long long sum_us = 0;
    int count = 0;
};

struct FkSummary {
    TimingStats stats;
    bool ok = true;
    std::string error_text;
    rokae::CartesianPosition last_pose{};
    std::array<double, 16> last_tf_m{};
    bool has_pose = false;
};

struct IkSummary {
    TimingStats stats;
    bool ok = true;
    std::string error_text;
    std::array<double, 7> last_q_rad{};
    bool has_q = false;
    int last_ret = 0;
    bool has_ret = false;
};

struct HintScanResult {
    bool found = false;
    double best_elbow_deg = 0.0;
    int best_ret = -1;
    std::array<double, 7> best_q_rad{};
    double best_max_abs_delta_deg = std::numeric_limits<double>::infinity();
};

class ScopedFdSilencer {
  public:
    ScopedFdSilencer(bool silence_stdout, bool silence_stderr) {
        if (silence_stdout) {
            stdout_saved_ = redirect_fd(STDOUT_FILENO);
        }
        if (silence_stderr) {
            stderr_saved_ = redirect_fd(STDERR_FILENO);
        }
    }

    ~ScopedFdSilencer() {
        restore_fd(STDERR_FILENO, stderr_saved_);
        restore_fd(STDOUT_FILENO, stdout_saved_);
    }

    ScopedFdSilencer(const ScopedFdSilencer &) = delete;
    ScopedFdSilencer &operator=(const ScopedFdSilencer &) = delete;

  private:
    static std::optional<int> redirect_fd(int fd) {
        std::fflush(nullptr);
        const int saved = dup(fd);
        if (saved < 0) {
            return std::nullopt;
        }
        const int null_fd = open("/dev/null", O_WRONLY);
        if (null_fd < 0) {
            close(saved);
            return std::nullopt;
        }
        if (dup2(null_fd, fd) < 0) {
            close(null_fd);
            close(saved);
            return std::nullopt;
        }
        close(null_fd);
        return saved;
    }

    static void restore_fd(int fd, const std::optional<int> &saved) {
        if (!saved.has_value()) {
            return;
        }
        std::fflush(nullptr);
        dup2(*saved, fd);
        close(*saved);
    }

    std::optional<int> stdout_saved_;
    std::optional<int> stderr_saved_;
};

template <size_t N>
std::string fmt_array(const std::array<double, N> &values, int precision = 6) {
    std::ostringstream oss;
    oss << "[";
    for (size_t i = 0; i < N; ++i) {
        oss << std::fixed << std::setprecision(precision) << values[i];
        if (i + 1 != N) {
            oss << ", ";
        }
    }
    oss << "]";
    return oss.str();
}

bool parse_bracket_numbers(const std::string &line, std::vector<double> &out) {
    const auto l = line.find('[');
    const auto r = line.rfind(']');
    if (l == std::string::npos || r == std::string::npos || r <= l) {
        return false;
    }
    std::string body = line.substr(l + 1, r - l - 1);
    for (char &ch : body) {
        if (ch == ',' || ch == ';' || ch == '[' || ch == ']') {
            ch = ' ';
        }
    }

    std::stringstream ss(body);
    out.clear();
    double value = 0.0;
    while (ss >> value) {
        out.push_back(value);
    }
    return !out.empty();
}

bool parse_array7_deg_line(const std::string &line, const std::string &key, std::array<double, 7> &out) {
    if (line.rfind(key + "=", 0) != 0) {
        return false;
    }
    std::vector<double> values;
    if (!parse_bracket_numbers(line, values) || values.size() != 7) {
        return false;
    }
    for (size_t i = 0; i < 7; ++i) {
        out[i] = values[i];
    }
    return true;
}

bool parse_matrix4_line(std::istream &is, std::array<double, 16> &out) {
    std::string line;
    if (!std::getline(is, line)) {
        return false;
    }
    std::vector<double> values;
    if (!parse_bracket_numbers(line, values) || values.size() != 16) {
        return false;
    }
    for (size_t i = 0; i < 16; ++i) {
        out[i] = values[i];
    }
    return true;
}

bool parse_int_after_key(const std::string &line, const std::string &key, int &value) {
    const std::string prefix = key + "=";
    const auto pos = line.find(prefix);
    if (pos == std::string::npos) {
        return false;
    }
    try {
        value = std::stoi(line.substr(pos + prefix.size()));
        return true;
    } catch (...) {
        return false;
    }
}

bool parse_ll_after_key(const std::string &line, const std::string &key, long long &value) {
    const std::string prefix = key + "=";
    const auto pos = line.find(prefix);
    if (pos == std::string::npos) {
        return false;
    }
    try {
        value = std::stoll(line.substr(pos + prefix.size()));
        return true;
    } catch (...) {
        return false;
    }
}

bool parse_text_after_key(const std::string &line, const std::string &key, std::string &value) {
    const std::string prefix = key + "=";
    const auto pos = line.find(prefix);
    if (pos == std::string::npos) {
        return false;
    }
    value = line.substr(pos + prefix.size());
    return true;
}

std::array<double, 7> deg7_to_rad7(const std::array<double, 7> &deg) {
    std::array<double, 7> out{};
    for (size_t i = 0; i < 7; ++i) {
        out[i] = deg[i] * kDegToRad;
    }
    return out;
}

std::array<double, 7> rad7_to_deg7(const std::array<double, 7> &rad) {
    std::array<double, 7> out{};
    for (size_t i = 0; i < 7; ++i) {
        out[i] = rad[i] * kRadToDeg;
    }
    return out;
}

std::array<double, 16> tf16_mm_to_m(const std::array<double, 16> &tf_mm) {
    std::array<double, 16> tf_m = tf_mm;
    tf_m[3] *= kMmToM;
    tf_m[7] *= kMmToM;
    tf_m[11] *= kMmToM;
    return tf_m;
}

std::array<double, 16> frame_to_tf16_m(const rokae::Frame &frame) {
    const double rx = frame.rpy[0];
    const double ry = frame.rpy[1];
    const double rz = frame.rpy[2];

    const double cx = std::cos(rx);
    const double sx = std::sin(rx);
    const double cy = std::cos(ry);
    const double sy = std::sin(ry);
    const double cz = std::cos(rz);
    const double sz = std::sin(rz);

    return {
        cz * cy,
        cz * sy * sx - sz * cx,
        cz * sy * cx + sz * sx,
        frame.trans[0],

        sz * cy,
        sz * sy * sx + cz * cx,
        sz * sy * cx - cz * sx,
        frame.trans[1],

        -sy,
        cy * sx,
        cy * cx,
        frame.trans[2],

        0.0, 0.0, 0.0, 1.0};
}

std::array<double, 16> posture6_to_tf16_m(const std::array<double, 6> &posture_m_rad) {
    std::array<double, 16> tf{};
    rokae::Utils::postureToTransArray(posture_m_rad, tf);
    return tf;
}

rokae::CartesianPosition tf16_m_to_pose(const std::array<double, 16> &tf_m) {
    rokae::CartesianPosition pose{};
    pose.pos = tf_m;
    pose.trans[0] = tf_m[3];
    pose.trans[1] = tf_m[7];
    pose.trans[2] = tf_m[11];

    const double r11 = tf_m[0], r21 = tf_m[4], r31 = tf_m[8];
    const double r22 = tf_m[5], r23 = tf_m[6];
    const double r32 = tf_m[9], r33 = tf_m[10];

    pose.rpy[1] = std::atan2(-r31, std::sqrt(r11 * r11 + r21 * r21));
    if (std::abs(std::cos(pose.rpy[1])) > 1e-9) {
        pose.rpy[0] = std::atan2(r32, r33);
        pose.rpy[2] = std::atan2(r21, r11);
    } else {
        pose.rpy[0] = std::atan2(-r23, r22);
        pose.rpy[2] = 0.0;
    }
    return pose;
}

rokae::CartesianPosition tf16_log_mm_to_pose_m(const std::array<double, 16> &tf_log_mm) {
    return tf16_m_to_pose(tf16_mm_to_m(tf_log_mm));
}

std::array<double, 7> diff_deg(const std::array<double, 7> &a_deg, const std::array<double, 7> &b_deg) {
    std::array<double, 7> out{};
    for (size_t i = 0; i < 7; ++i) {
        out[i] = a_deg[i] - b_deg[i];
    }
    return out;
}

double max_abs_value(const std::array<double, 7> &values) {
    double max_abs = 0.0;
    for (double v : values) {
        max_abs = std::max(max_abs, std::abs(v));
    }
    return max_abs;
}

double max_abs_delta_deg_between_rad_sets(const std::array<double, 7> &a_rad,
                                          const std::array<double, 7> &b_rad) {
    double max_abs = 0.0;
    for (size_t i = 0; i < 7; ++i) {
        max_abs = std::max(max_abs, std::abs((a_rad[i] - b_rad[i]) * kRadToDeg));
    }
    return max_abs;
}

void push_timing(TimingStats &stats, long long us) {
    stats.min_us = std::min(stats.min_us, us);
    stats.max_us = std::max(stats.max_us, us);
    stats.sum_us += us;
    ++stats.count;
}

void print_timing_stats(const std::string &name, const TimingStats &stats) {
    if (stats.count == 0) {
        std::cout << name << ": no data" << std::endl;
        return;
    }
    std::cout << name
              << ": min_us=" << stats.min_us
              << " avg_us=" << (stats.sum_us / stats.count)
              << " max_us=" << stats.max_us
              << " count=" << stats.count
              << std::endl;
}

template <typename Fn>
TimingStats benchmark_repeat(int repeat, Fn &&fn) {
    TimingStats stats;
    for (int rep = 0; rep < repeat; ++rep) {
        const auto begin = std::chrono::steady_clock::now();
        fn();
        const auto us = std::chrono::duration_cast<std::chrono::microseconds>(
            std::chrono::steady_clock::now() - begin).count();
        push_timing(stats, us);
    }
    return stats;
}

std::vector<BlockSample> parse_severe_samples(const std::string &log_path, int max_samples) {
    std::ifstream in(log_path);
    if (!in.is_open()) {
        throw std::runtime_error("failed to open log: " + log_path);
    }

    std::vector<BlockSample> severe_samples;
    BlockSample current;
    bool in_block = false;

    std::string line;
    while (std::getline(in, line)) {
        if (line == "##############################") {
            if (in_block) {
                if (current.elapsed_status.find("SEVERE_OVERRUN") != std::string::npos) {
                    severe_samples.push_back(current);
                    if (static_cast<int>(severe_samples.size()) >= max_samples) {
                        break;
                    }
                }
                current = BlockSample{};
            }
            in_block = true;
            continue;
        }
        if (!in_block) {
            continue;
        }

        if (line.find("V2_DEBUG tick=") != std::string::npos) {
            parse_int_after_key(line, "tick", current.tick);
        } else if (line == "tf_q_cache=") {
            current.has_tf_q_cache = parse_matrix4_line(in, current.tf_q_cache);
        } else if (line == "tf_new=") {
            current.has_tf_new = parse_matrix4_line(in, current.tf_new);
        } else if (parse_array7_deg_line(line, "q_now_left", current.q_now_left_deg)) {
            current.has_q_now_left = true;
        } else if (parse_array7_deg_line(line, "desired_target", current.desired_target_deg)) {
            current.has_desired_target = true;
        } else if (line.rfind("fk_model_calc_us=", 0) == 0) {
            parse_ll_after_key(line, "fk_model_calc_us", current.fk_model_calc_us_log);
        } else if (line.rfind("ik_model_calc_us=", 0) == 0) {
            parse_ll_after_key(line, "ik_model_calc_us", current.ik_model_calc_us_log);
        } else if (line.rfind("elapsed_ms=", 0) == 0) {
            parse_ll_after_key(line, "elapsed_ms", current.elapsed_ms);
        } else if (line.rfind("elapsed_status=", 0) == 0) {
            parse_text_after_key(line, "elapsed_status", current.elapsed_status);
        }
    }

    return severe_samples;
}

Config parse_args(int argc, char **argv) {
    Config cfg;
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--log" && i + 1 < argc) {
            cfg.log_path = argv[++i];
        } else if (arg == "--robot-ip" && i + 1 < argc) {
            cfg.robot_ip = argv[++i];
        } else if (arg == "--local-ip" && i + 1 < argc) {
            cfg.local_ip = argv[++i];
        } else if (arg == "--samples" && i + 1 < argc) {
            cfg.max_samples = std::max(1, std::stoi(argv[++i]));
        } else if (arg == "--repeat" && i + 1 < argc) {
            cfg.repeat = std::max(1, std::stoi(argv[++i]));
        } else if (arg == "--search-elbow-accuracy" && i + 1 < argc) {
            cfg.search_elbow_accuracy = std::stod(argv[++i]);
        } else if (arg == "--search-psi-accuracy-deg" && i + 1 < argc) {
            cfg.search_psi_accuracy_deg = std::stod(argv[++i]);
        } else if (arg == "--elbow-hint-scan-step-deg" && i + 1 < argc) {
            cfg.elbow_hint_scan_step_deg = std::stod(argv[++i]);
        } else if (arg == "--no-connect") {
            cfg.connect_robot = false;
        } else {
            throw std::runtime_error("unknown arg: " + arg);
        }
    }
    return cfg;
}

FkSummary benchmark_calc_fk(
    rokae::xMateModel<7> &model,
    const std::array<double, 7> &q_rad,
    int repeat) {
    FkSummary summary;
    summary.stats = benchmark_repeat(repeat, [&]() {
        std::error_code ec;
        summary.last_pose = model.calcFk(q_rad, ec);
        summary.last_tf_m = frame_to_tf16_m(summary.last_pose);
        summary.has_pose = !ec;
        if (ec) {
            summary.ok = false;
            summary.error_text = ec.message();
        }
    });
    return summary;
}

FkSummary benchmark_get_cart_pose(
    rokae::xMateModel<7> &model,
    const std::array<double, 7> &q_rad,
    int repeat) {
    FkSummary summary;
    summary.stats = benchmark_repeat(repeat, [&]() {
        summary.last_tf_m = model.getCartPose(q_rad, rokae::SegmentFrame::flange);
        summary.last_pose = tf16_m_to_pose(summary.last_tf_m);
        summary.has_pose = true;
    });
    return summary;
}

IkSummary benchmark_calc_ik(
    rokae::xMateModel<7> &model,
    const rokae::CartesianPosition &pose,
    int repeat) {
    IkSummary summary;
    summary.stats = benchmark_repeat(repeat, [&]() {
        std::error_code ec;
        summary.last_q_rad = model.calcIk(pose, ec);
        summary.has_q = !ec;
        if (ec) {
            summary.ok = false;
            summary.error_text = ec.message();
        }
    });
    return summary;
}

IkSummary benchmark_calc_ik_search_elbow(
    rokae::xMateModel<7> &model,
    const rokae::CartesianPosition &pose,
    double elbow_accuracy,
    int repeat) {
    IkSummary summary;
    summary.stats = benchmark_repeat(repeat, [&]() {
        std::error_code ec;
        ScopedFdSilencer silencer(true, true);
        summary.last_q_rad = model.calcIk_SearchElbow(pose, elbow_accuracy, ec);
        summary.has_q = !ec;
        if (ec) {
            summary.ok = false;
            summary.error_text = ec.message();
        }
    });
    return summary;
}

IkSummary benchmark_get_joint_pos(
    rokae::xMateModel<7> &model,
    const std::array<double, 16> &pose_tf_m,
    double elbow_hint,
    const std::array<double, 7> &q_seed_rad,
    int repeat) {
    IkSummary summary;
    summary.stats = benchmark_repeat(repeat, [&]() {
        ScopedFdSilencer silencer(true, true);
        summary.last_ret = model.getJointPos(pose_tf_m, elbow_hint, q_seed_rad, summary.last_q_rad);
        summary.has_ret = true;
        summary.has_q = (summary.last_ret >= 0);
        if (summary.last_ret < 0) {
            summary.ok = false;
            summary.error_text = "ret=" + std::to_string(summary.last_ret);
        }
    });
    return summary;
}

IkSummary benchmark_get_joint_pos_search_psi(
    rokae::xMateModel<7> &model,
    const std::array<double, 16> &pose_tf_m,
    double psi_accuracy_deg,
    double elbow_hint,
    const std::array<double, 7> &q_seed_rad,
    int repeat) {
    IkSummary summary;
    summary.stats = benchmark_repeat(repeat, [&]() {
        ScopedFdSilencer silencer(true, true);
        summary.last_ret = model.getJointPosSearchPsi(
            pose_tf_m, psi_accuracy_deg, elbow_hint, q_seed_rad, summary.last_q_rad);
        summary.has_ret = true;
        summary.has_q = (summary.last_ret >= 0);
        if (summary.last_ret < 0) {
            summary.ok = false;
            summary.error_text = "ret=" + std::to_string(summary.last_ret);
        }
    });
    return summary;
}

HintScanResult scan_elbow_hints(
    rokae::xMateModel<7> &model,
    const std::array<double, 16> &pose_tf_m,
    const std::array<double, 7> &q_seed_rad,
    double psi_accuracy_deg,
    double step_deg,
    bool use_search_psi) {
    HintScanResult result;
    const double effective_step_deg = std::max(1.0, step_deg);
    for (double elbow_deg = -180.0; elbow_deg <= 180.0; elbow_deg += effective_step_deg) {
        std::array<double, 7> q_candidate{};
        int ret = -1;
        {
            ScopedFdSilencer silencer(true, true);
            if (use_search_psi) {
                ret = model.getJointPosSearchPsi(
                    pose_tf_m, psi_accuracy_deg, elbow_deg * kDegToRad, q_seed_rad, q_candidate);
            } else {
                ret = model.getJointPos(
                    pose_tf_m, elbow_deg * kDegToRad, q_seed_rad, q_candidate);
            }
        }
        if (ret < 0) {
            continue;
        }
        const double max_abs_delta_deg = max_abs_delta_deg_between_rad_sets(q_candidate, q_seed_rad);
        if (!result.found || max_abs_delta_deg < result.best_max_abs_delta_deg) {
            result.found = true;
            result.best_elbow_deg = elbow_deg;
            result.best_ret = ret;
            result.best_q_rad = q_candidate;
            result.best_max_abs_delta_deg = max_abs_delta_deg;
        }
    }
    return result;
}

void print_ik_summary(
    const std::string &name,
    const IkSummary &summary,
    const std::array<double, 7> *ref_deg,
    const std::string &ref_name) {
    print_timing_stats(name, summary.stats);
    if (summary.has_ret) {
        std::cout << "  ret=" << summary.last_ret << std::endl;
    }
    if (!summary.ok) {
        std::cout << "  status=" << summary.error_text << std::endl;
    }
    if (!summary.has_q) {
        return;
    }

    const std::array<double, 7> last_q_deg = rad7_to_deg7(summary.last_q_rad);
    std::cout << "  last_q_deg=" << fmt_array(last_q_deg, 3) << std::endl;
    if (ref_deg != nullptr) {
        const std::array<double, 7> delta_deg = diff_deg(last_q_deg, *ref_deg);
        std::cout << "  delta_vs_" << ref_name << "_deg=" << fmt_array(delta_deg, 3)
                  << " max_abs_deg=" << std::fixed << std::setprecision(3)
                  << max_abs_value(delta_deg) << std::endl;
    }
}

void print_fk_summary(const std::string &name, const FkSummary &summary) {
    print_timing_stats(name, summary.stats);
    if (!summary.ok) {
        std::cout << "  status=" << summary.error_text << std::endl;
    }
    if (!summary.has_pose) {
        return;
    }
    std::cout << "  last_xyz_m=[" << std::fixed << std::setprecision(6)
              << summary.last_pose.trans[0] << ", "
              << summary.last_pose.trans[1] << ", "
              << summary.last_pose.trans[2] << "]" << std::endl;
    std::cout << "  last_rpy_deg=[" << std::fixed << std::setprecision(3)
              << summary.last_pose.rpy[0] * kRadToDeg << ", "
              << summary.last_pose.rpy[1] * kRadToDeg << ", "
              << summary.last_pose.rpy[2] * kRadToDeg << "]" << std::endl;
    std::cout << "  last_elbow_deg=" << std::fixed << std::setprecision(3)
              << summary.last_pose.elbow * kRadToDeg << std::endl;
}

void print_hint_scan_result(const std::string &name,
                            const HintScanResult &result,
                            const std::array<double, 7> *ref_deg,
                            const std::string &ref_name,
                            double step_deg) {
    std::cout << "  " << name << "(step_deg=" << std::fixed << std::setprecision(1)
              << step_deg << "): ";
    if (!result.found) {
        std::cout << "no valid hint found" << std::endl;
        return;
    }
    std::cout << "best_elbow_deg=" << std::fixed << std::setprecision(1)
              << result.best_elbow_deg
              << " ret=" << result.best_ret
              << " best_max_abs_delta_deg=" << std::fixed << std::setprecision(3)
              << result.best_max_abs_delta_deg << std::endl;
    const std::array<double, 7> best_q_deg = rad7_to_deg7(result.best_q_rad);
    std::cout << "    best_q_deg=" << fmt_array(best_q_deg, 3) << std::endl;
    if (ref_deg != nullptr) {
        const std::array<double, 7> delta_deg = diff_deg(best_q_deg, *ref_deg);
        std::cout << "    delta_vs_" << ref_name << "_deg=" << fmt_array(delta_deg, 3)
                  << " max_abs_deg=" << std::fixed << std::setprecision(3)
                  << max_abs_value(delta_deg) << std::endl;
    }
}

bool supports_xmate_extended_model_api(const std::string &robot_type) {
    return robot_type.rfind("xMate", 0) == 0 ||
           robot_type.rfind("XMC", 0) == 0 ||
           robot_type.rfind("XMS", 0) == 0;
}

}  // namespace

int main(int argc, char **argv) {
    try {
        const Config cfg = parse_args(argc, argv);
        const std::vector<BlockSample> samples = parse_severe_samples(cfg.log_path, cfg.max_samples);

        std::cout << "log_path=" << cfg.log_path << std::endl;
        std::cout << "severe_samples_found=" << samples.size() << std::endl;
        std::cout << "search_elbow_accuracy=" << cfg.search_elbow_accuracy << std::endl;
        std::cout << "search_psi_accuracy_deg=" << cfg.search_psi_accuracy_deg << std::endl;

        if (samples.empty()) {
            std::cout << "no severe samples found" << std::endl;
            return 0;
        }

        for (size_t i = 0; i < samples.size(); ++i) {
            const auto &s = samples[i];
            std::cout << "\n===== severe sample " << i
                      << " tick=" << s.tick
                      << " elapsed_ms=" << s.elapsed_ms
                      << " =====" << std::endl;
            std::cout << "log fk_model_calc_us=" << s.fk_model_calc_us_log
                      << " ik_model_calc_us=" << s.ik_model_calc_us_log << std::endl;
            if (s.has_q_now_left) {
                std::cout << "q_now_left_deg=" << fmt_array(s.q_now_left_deg, 3) << std::endl;
            }
            if (s.has_desired_target) {
                std::cout << "desired_target_deg=" << fmt_array(s.desired_target_deg, 3) << std::endl;
            }
            if (s.has_tf_new) {
                const auto tf_new_m = tf16_mm_to_m(s.tf_new);
                std::cout << "tf_new_xyz_m=[" << std::fixed << std::setprecision(6)
                          << tf_new_m[3] << ", " << tf_new_m[7] << ", " << tf_new_m[11] << "]"
                          << std::endl;
            }
        }

        if (!cfg.connect_robot) {
            std::cout << "\n--no-connect specified, only log parsing done." << std::endl;
            return 0;
        }

        std::error_code ec;
        rokae::xMateErProRobot robot;
        robot.connectToRobot(cfg.robot_ip, cfg.local_ip);
        ec.clear();
        robot.setRtNetworkTolerance(50, ec);
        if (ec) {
            std::cerr << "setRtNetworkTolerance(50) failed: " << ec.message() << std::endl;
            return 1;
        }
        const auto info = robot.robotInfo(ec);
        if (ec) {
            std::cerr << "robotInfo failed: " << ec.message() << std::endl;
            return 1;
        }
        std::cout << "\nconnected robot type: " << info.type << std::endl;
        const bool supports_extended_model_api = supports_xmate_extended_model_api(info.type);
        if (!supports_extended_model_api) {
            std::cout << "note: skip xMate-only extended model API checks "
                         "(getCartPose/getJointPos/getJointPosSearchPsi) on this robot type"
                      << std::endl;
        }

        ec.clear();
        const rokae::Toolset active_toolset = robot.toolset(ec);
        if (ec) {
            std::cerr << "toolset failed: " << ec.message() << std::endl;
            return 1;
        }
        ec.clear();
        const std::array<double, 6> base_in_world = robot.baseFrame(ec);
        if (ec) {
            std::cerr << "baseFrame failed: " << ec.message() << std::endl;
            return 1;
        }

        auto model = robot.model();

        for (size_t sample_idx = 0; sample_idx < samples.size(); ++sample_idx) {
            const auto &s = samples[sample_idx];
            if (!s.has_q_now_left) {
                std::cout << "\nskip sample " << sample_idx << " because q_now_left missing" << std::endl;
                continue;
            }

            const std::array<double, 7> q_seed_rad = deg7_to_rad7(s.q_now_left_deg);
            const std::array<double, 7> *desired_target_deg_ptr =
                s.has_desired_target ? &s.desired_target_deg : nullptr;

            const FkSummary calc_fk_current = benchmark_calc_fk(model, q_seed_rad, cfg.repeat);
            const FkSummary get_cart_pose_current = benchmark_get_cart_pose(model, q_seed_rad, cfg.repeat);

            std::cout << "\n===== benchmark sample " << sample_idx
                      << " tick=" << s.tick
                      << " repeat=" << cfg.repeat << " =====" << std::endl;
            std::cout << "log fk_model_calc_us=" << s.fk_model_calc_us_log
                      << " ik_model_calc_us=" << s.ik_model_calc_us_log
                      << " elapsed_ms=" << s.elapsed_ms << std::endl;

            std::cout << "\n-- FK on q_now_left --" << std::endl;
            print_fk_summary("model.calcFk(q_now_left)", calc_fk_current);
            if (supports_extended_model_api) {
                print_fk_summary("model.getCartPose(q_now_left, flange)", get_cart_pose_current);
            } else {
                std::cout << "model.getCartPose(q_now_left, flange): skipped" << std::endl;
            }

            const double elbow_hint_rad = calc_fk_current.has_pose ? calc_fk_current.last_pose.elbow : 0.0;

            if (calc_fk_current.has_pose) {
                std::cout << "\n-- IK on roundtrip pose from model.calcFk(q_now_left) --" << std::endl;
                const IkSummary calc_ik_roundtrip =
                    benchmark_calc_ik(model, calc_fk_current.last_pose, cfg.repeat);
                const IkSummary calc_ik_search_roundtrip =
                    benchmark_calc_ik_search_elbow(
                        model, calc_fk_current.last_pose, cfg.search_elbow_accuracy, cfg.repeat);
                const IkSummary get_joint_pos_roundtrip =
                    benchmark_get_joint_pos(
                        model, calc_fk_current.last_tf_m, elbow_hint_rad, q_seed_rad, cfg.repeat);
                const IkSummary get_joint_pos_search_roundtrip =
                    benchmark_get_joint_pos_search_psi(
                        model,
                        calc_fk_current.last_tf_m,
                        cfg.search_psi_accuracy_deg,
                        elbow_hint_rad,
                        q_seed_rad,
                        cfg.repeat);

                print_ik_summary("model.calcIk(calcFk(q_now_left))",
                                 calc_ik_roundtrip,
                                 &s.q_now_left_deg,
                                 "q_now_left");
                print_ik_summary("model.calcIk_SearchElbow(calcFk(q_now_left))",
                                 calc_ik_search_roundtrip,
                                 &s.q_now_left_deg,
                                 "q_now_left");
                if (supports_extended_model_api) {
                    print_ik_summary("model.getJointPos(calcFk(q_now_left))",
                                     get_joint_pos_roundtrip,
                                     &s.q_now_left_deg,
                                     "q_now_left");
                    print_ik_summary("model.getJointPosSearchPsi(calcFk(q_now_left))",
                                     get_joint_pos_search_roundtrip,
                                     &s.q_now_left_deg,
                                     "q_now_left");
                    if (!get_joint_pos_roundtrip.has_q) {
                        const HintScanResult hint_scan =
                            scan_elbow_hints(model,
                                             get_cart_pose_current.last_tf_m,
                                             q_seed_rad,
                                             cfg.search_psi_accuracy_deg,
                                             cfg.elbow_hint_scan_step_deg,
                                             false);
                        print_hint_scan_result("scan getJointPos",
                                               hint_scan,
                                               &s.q_now_left_deg,
                                               "q_now_left",
                                               cfg.elbow_hint_scan_step_deg);
                    }
                    if (!get_joint_pos_search_roundtrip.has_q) {
                        const HintScanResult hint_scan =
                            scan_elbow_hints(model,
                                             get_cart_pose_current.last_tf_m,
                                             q_seed_rad,
                                             cfg.search_psi_accuracy_deg,
                                             cfg.elbow_hint_scan_step_deg,
                                             true);
                        print_hint_scan_result("scan getJointPosSearchPsi",
                                               hint_scan,
                                               &s.q_now_left_deg,
                                               "q_now_left",
                                               cfg.elbow_hint_scan_step_deg);
                    }
                } else {
                    std::cout << "model.getJointPos(calcFk(q_now_left)): skipped" << std::endl;
                    std::cout << "model.getJointPosSearchPsi(calcFk(q_now_left)): skipped" << std::endl;
                }
            }

            if (s.has_tf_new) {
                const std::array<double, 16> log_tf_new_end_m = tf16_mm_to_m(s.tf_new);
                const rokae::CartesianPosition log_pose_m = tf16_log_mm_to_pose_m(s.tf_new);
                const std::array<double, 6> log_end_posture_m_rad = {
                    log_pose_m.trans[0],
                    log_pose_m.trans[1],
                    log_pose_m.trans[2],
                    log_pose_m.rpy[0],
                    log_pose_m.rpy[1],
                    log_pose_m.rpy[2]};
                const std::array<double, 6> log_flan_posture_m_rad =
                    rokae::Utils::EndInRefToFlanInBase(base_in_world, active_toolset, log_end_posture_m_rad);
                const std::array<double, 16> log_tf_new_flan_m = posture6_to_tf16_m(log_flan_posture_m_rad);

                std::cout << "\n-- IK on log tf_new (mm->m corrected) --" << std::endl;
                std::cout << "  elbow_hint_deg=" << std::fixed << std::setprecision(3)
                          << elbow_hint_rad * kRadToDeg << std::endl;
                std::cout << "  log_tf_new_end_xyz_m=[" << std::fixed << std::setprecision(6)
                          << log_tf_new_end_m[3] << ", "
                          << log_tf_new_end_m[7] << ", "
                          << log_tf_new_end_m[11] << "]" << std::endl;
                std::cout << "  log_tf_new_flan_xyz_m=[" << std::fixed << std::setprecision(6)
                          << log_tf_new_flan_m[3] << ", "
                          << log_tf_new_flan_m[7] << ", "
                          << log_tf_new_flan_m[11] << "]" << std::endl;

                const IkSummary calc_ik_log =
                    benchmark_calc_ik(model, log_pose_m, cfg.repeat);
                const IkSummary calc_ik_search_log =
                    benchmark_calc_ik_search_elbow(
                        model, log_pose_m, cfg.search_elbow_accuracy, cfg.repeat);
                const IkSummary get_joint_pos_log =
                    benchmark_get_joint_pos(
                        model, log_tf_new_flan_m, elbow_hint_rad, q_seed_rad, cfg.repeat);
                const IkSummary get_joint_pos_search_log =
                    benchmark_get_joint_pos_search_psi(
                        model,
                        log_tf_new_flan_m,
                        cfg.search_psi_accuracy_deg,
                        elbow_hint_rad,
                        q_seed_rad,
                        cfg.repeat);

                print_ik_summary("model.calcIk(tf_new_log)", calc_ik_log, desired_target_deg_ptr, "desired_target");
                print_ik_summary("model.calcIk_SearchElbow(tf_new_log)",
                                 calc_ik_search_log,
                                 desired_target_deg_ptr,
                                 "desired_target");
                if (supports_extended_model_api) {
                    print_ik_summary("model.getJointPos(tf_new_log)",
                                     get_joint_pos_log,
                                     desired_target_deg_ptr,
                                     "desired_target");
                    print_ik_summary("model.getJointPosSearchPsi(tf_new_log)",
                                     get_joint_pos_search_log,
                                     desired_target_deg_ptr,
                                     "desired_target");
                    if (!get_joint_pos_log.has_q) {
                        const HintScanResult hint_scan =
                            scan_elbow_hints(model,
                                             log_tf_new_flan_m,
                                             q_seed_rad,
                                             cfg.search_psi_accuracy_deg,
                                             cfg.elbow_hint_scan_step_deg,
                                             false);
                        print_hint_scan_result("scan getJointPos",
                                               hint_scan,
                                               desired_target_deg_ptr,
                                               "desired_target",
                                               cfg.elbow_hint_scan_step_deg);
                    }
                    if (!get_joint_pos_search_log.has_q) {
                        const HintScanResult hint_scan =
                            scan_elbow_hints(model,
                                             log_tf_new_flan_m,
                                             q_seed_rad,
                                             cfg.search_psi_accuracy_deg,
                                             cfg.elbow_hint_scan_step_deg,
                                             true);
                        print_hint_scan_result("scan getJointPosSearchPsi",
                                               hint_scan,
                                               desired_target_deg_ptr,
                                               "desired_target",
                                               cfg.elbow_hint_scan_step_deg);
                    }
                } else {
                    std::cout << "model.getJointPos(tf_new_log): skipped" << std::endl;
                    std::cout << "model.getJointPosSearchPsi(tf_new_log): skipped" << std::endl;
                }
            }
        }
    } catch (const std::exception &e) {
        std::cerr << "rokae_Ik exception: " << e.what() << std::endl;
        return 1;
    }

    return 0;
}
