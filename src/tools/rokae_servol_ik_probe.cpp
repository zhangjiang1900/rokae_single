#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstddef>
#include <fstream>
#include <functional>
#include <iomanip>
#include <iostream>
#include <limits>
#include <map>
#include <memory>
#include <numeric>
#include <optional>
#include <random>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <Eigen/Geometry>

#include "rokae/model.h"
#include "rokae/robot.h"
#include "rokae/utility.h"

namespace {

using Clock = std::chrono::steady_clock;
using JointArray = std::array<double, 7>;
using MatrixArray = std::array<double, 16>;
using Transform = Eigen::Isometry3d;
using SoftLimits = std::array<double[2], 7>;

constexpr double kPi = 3.14159265358979323846;
constexpr double kRadToDeg = 180.0 / kPi;
constexpr double kDegToRad = kPi / 180.0;
constexpr const char *kMotionConfirmation = "I_UNDERSTAND_SERVOL_MOVES_ROBOT";

std::atomic_bool g_stop_requested{false};

void signal_handler(int) {
  g_stop_requested.store(true);
}

enum class RunMode { read_only, servol_motion };

struct Config {
  RunMode mode{RunMode::read_only};
  std::string robot_ip{"192.168.0.160"};
  std::string local_ip{"192.168.0.99"};
  int warmup{20};
  int samples{200};
  int stress_samples{0};
  int rpc_stress_samples{0};
  int stress_seed{20260718};
  double stress_local_range_deg{0.0};
  int cartesian_stress_samples{0};
  double cartesian_stress_translation_mm{5.0};
  double cartesian_stress_rotation_deg{1.0};
  std::string csv_path;

  double dx_mm{5.0};
  double dy_mm{0.0};
  double dz_mm{0.0};
  double rx_deg{0.0};
  double ry_deg{0.0};
  double rz_deg{0.0};
  double duration_s{2.0};
  double settle_s{1.0};
  double period_ms{8.0};
  double servo_lookahead_s{0.008};
  double servo_kp{0.0};
  double joint_margin_deg{2.0};
  double max_predicted_joint_delta_deg{10.0};
  std::string motion_confirmation;
};

[[noreturn]] void usage_error(const std::string &message) {
  throw std::invalid_argument(message + "\nRun with --help for usage.");
}

double parse_double(const std::string &text, const std::string &option) {
  std::size_t consumed = 0;
  double value = 0.0;
  try {
    value = std::stod(text, &consumed);
  } catch (const std::exception &) {
    usage_error(option + " expects a number, got: " + text);
  }
  if (consumed != text.size() || !std::isfinite(value)) {
    usage_error(option + " expects a finite number, got: " + text);
  }
  return value;
}

int parse_int(const std::string &text, const std::string &option) {
  std::size_t consumed = 0;
  long value = 0;
  try {
    value = std::stol(text, &consumed);
  } catch (const std::exception &) {
    usage_error(option + " expects an integer, got: " + text);
  }
  if (consumed != text.size() || value < std::numeric_limits<int>::min() ||
      value > std::numeric_limits<int>::max()) {
    usage_error(option + " expects an integer, got: " + text);
  }
  return static_cast<int>(value);
}

void print_help(const char *program) {
  std::cout
      << "ROKAE xCoreSDK v0.7.1 ServoL / public-IK probe\n\n"
      << "Usage:\n"
      << "  " << program << " [read-only options]\n"
      << "  " << program << " --motion [bounded motion options] --confirm-motion "
      << kMotionConfirmation << "\n\n"
      << "Default read-only mode:\n"
      << "  Connects over the normal SDK channel, reads the current pose/joints/toolset,\n"
      << "  benchmarks public IK APIs, and performs FK closure checks. It does not change\n"
      << "  operation mode, power state, motion mode, or send a motion command.\n\n"
      << "Common options:\n"
      << "  --robot-ip IP             Robot address (default 192.168.0.160)\n"
      << "  --local-ip IP             Local realtime interface (default 192.168.0.99)\n"
      << "  --warmup N                Untimed warm-up calls per API (default 20)\n"
      << "  --samples N               Timed calls per API (default 200)\n"
      << "  --stress-samples N        FK->IK offline sweep targets; 0 disables (default 0)\n"
      << "  --rpc-stress-samples N    Sweep targets also sent to calcIk RPC (default 0)\n"
      << "  --stress-seed N           Deterministic random seed (default 20260718)\n"
      << "  --stress-local-range-deg V\n"
      << "                            Sample current joints +/- V deg; 0 uses full limits\n"
      << "  --cartesian-stress-samples N\n"
      << "                            IK-only random targets around measured TCP\n"
      << "  --cartesian-stress-translation-mm V (default 5)\n"
      << "  --cartesian-stress-rotation-deg V  (default 1)\n"
      << "  --csv PATH                Also write timing/matching rows to CSV\n"
      << "  --help                    Show this help without connecting\n\n"
      << "ServoL comparison options (physical robot motion):\n"
      << "  --motion                  Enable the bounded ServoL comparison mode\n"
      << "  --dx-mm V --dy-mm V --dz-mm V\n"
      << "                            Base-frame relative translation (default +5,0,0 mm)\n"
      << "  --rx-deg V --ry-deg V --rz-deg V\n"
      << "                            Base-frame fixed-axis relative rotation (default 0)\n"
      << "  --duration-s V            Quintic path duration, >=2 s (default 2)\n"
      << "  --settle-s V              Hold target before measuring, 0.2..5 s (default 1)\n"
      << "  --period-ms V             Command period: 1,2,4,8 ms (default 8)\n"
      << "  --lookahead-s V           setServoJoint lookahead (default 0.008)\n"
      << "  --servo-kp V              setServoJoint gain (default 0, matches production)\n"
      << "  --joint-margin-deg V      Required controller soft-limit margin (default 2)\n"
      << "  --max-joint-delta-deg V   Maximum predicted per-joint move (default 10)\n"
      << "  --confirm-motion TOKEN    Must equal: " << kMotionConfirmation << "\n\n"
      << "Hard motion bounds: translation norm <=10 mm, rotation-vector norm <=2 deg,\n"
      << "duration 2..10 s, and controller soft limits must be enabled. The tool does\n"
      << "not return to the start pose and does not power the robot off afterward.\n";
}

Config parse_args(int argc, char **argv) {
  Config cfg;
  auto require_value = [&](int &index, const std::string &option) -> std::string {
    if (index + 1 >= argc) {
      usage_error(option + " requires a value");
    }
    return argv[++index];
  };

  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "--help" || arg == "-h") {
      print_help(argv[0]);
      std::exit(0);
    } else if (arg == "--motion") {
      cfg.mode = RunMode::servol_motion;
    } else if (arg == "--readonly") {
      cfg.mode = RunMode::read_only;
    } else if (arg == "--robot-ip") {
      cfg.robot_ip = require_value(i, arg);
    } else if (arg == "--local-ip") {
      cfg.local_ip = require_value(i, arg);
    } else if (arg == "--warmup") {
      cfg.warmup = parse_int(require_value(i, arg), arg);
    } else if (arg == "--samples") {
      cfg.samples = parse_int(require_value(i, arg), arg);
    } else if (arg == "--stress-samples") {
      cfg.stress_samples = parse_int(require_value(i, arg), arg);
    } else if (arg == "--rpc-stress-samples") {
      cfg.rpc_stress_samples = parse_int(require_value(i, arg), arg);
    } else if (arg == "--stress-seed") {
      cfg.stress_seed = parse_int(require_value(i, arg), arg);
    } else if (arg == "--stress-local-range-deg") {
      cfg.stress_local_range_deg = parse_double(require_value(i, arg), arg);
    } else if (arg == "--cartesian-stress-samples") {
      cfg.cartesian_stress_samples = parse_int(require_value(i, arg), arg);
    } else if (arg == "--cartesian-stress-translation-mm") {
      cfg.cartesian_stress_translation_mm =
          parse_double(require_value(i, arg), arg);
    } else if (arg == "--cartesian-stress-rotation-deg") {
      cfg.cartesian_stress_rotation_deg =
          parse_double(require_value(i, arg), arg);
    } else if (arg == "--csv") {
      cfg.csv_path = require_value(i, arg);
    } else if (arg == "--dx-mm") {
      cfg.dx_mm = parse_double(require_value(i, arg), arg);
    } else if (arg == "--dy-mm") {
      cfg.dy_mm = parse_double(require_value(i, arg), arg);
    } else if (arg == "--dz-mm") {
      cfg.dz_mm = parse_double(require_value(i, arg), arg);
    } else if (arg == "--rx-deg") {
      cfg.rx_deg = parse_double(require_value(i, arg), arg);
    } else if (arg == "--ry-deg") {
      cfg.ry_deg = parse_double(require_value(i, arg), arg);
    } else if (arg == "--rz-deg") {
      cfg.rz_deg = parse_double(require_value(i, arg), arg);
    } else if (arg == "--duration-s") {
      cfg.duration_s = parse_double(require_value(i, arg), arg);
    } else if (arg == "--settle-s") {
      cfg.settle_s = parse_double(require_value(i, arg), arg);
    } else if (arg == "--period-ms") {
      cfg.period_ms = parse_double(require_value(i, arg), arg);
    } else if (arg == "--lookahead-s") {
      cfg.servo_lookahead_s = parse_double(require_value(i, arg), arg);
    } else if (arg == "--servo-kp") {
      cfg.servo_kp = parse_double(require_value(i, arg), arg);
    } else if (arg == "--joint-margin-deg") {
      cfg.joint_margin_deg = parse_double(require_value(i, arg), arg);
    } else if (arg == "--max-joint-delta-deg") {
      cfg.max_predicted_joint_delta_deg = parse_double(require_value(i, arg), arg);
    } else if (arg == "--confirm-motion") {
      cfg.motion_confirmation = require_value(i, arg);
    } else {
      usage_error("unknown option: " + arg);
    }
  }

  if (cfg.warmup < 0 || cfg.warmup > 10000) {
    usage_error("--warmup must be in [0, 10000]");
  }
  if (cfg.samples < 1 || cfg.samples > 100000) {
    usage_error("--samples must be in [1, 100000]");
  }
  if (cfg.stress_samples < 0 || cfg.stress_samples > 1000000) {
    usage_error("--stress-samples must be in [0, 1000000]");
  }
  if (cfg.rpc_stress_samples < 0 ||
      cfg.rpc_stress_samples > cfg.stress_samples) {
    usage_error("--rpc-stress-samples must be in [0, --stress-samples]");
  }
  if (cfg.stress_local_range_deg < 0.0 || cfg.stress_local_range_deg > 180.0) {
    usage_error("--stress-local-range-deg must be in [0, 180]");
  }
  if (cfg.cartesian_stress_samples < 0 ||
      cfg.cartesian_stress_samples > 100000) {
    usage_error("--cartesian-stress-samples must be in [0, 100000]");
  }
  if (cfg.cartesian_stress_translation_mm < 0.0 ||
      cfg.cartesian_stress_translation_mm > 100.0) {
    usage_error("--cartesian-stress-translation-mm must be in [0, 100]");
  }
  if (cfg.cartesian_stress_rotation_deg < 0.0 ||
      cfg.cartesian_stress_rotation_deg > 30.0) {
    usage_error("--cartesian-stress-rotation-deg must be in [0, 30]");
  }
  if (cfg.robot_ip.empty() || cfg.local_ip.empty()) {
    usage_error("robot and local IP addresses must not be empty");
  }

  if (cfg.mode == RunMode::servol_motion) {
    if (cfg.stress_samples != 0 || cfg.rpc_stress_samples != 0 ||
        cfg.stress_local_range_deg != 0.0 ||
        cfg.cartesian_stress_samples != 0) {
      usage_error("offline stress options cannot be combined with --motion");
    }
    if (cfg.motion_confirmation != kMotionConfirmation) {
      usage_error(std::string("motion mode requires --confirm-motion ") + kMotionConfirmation);
    }
    const double translation_norm_mm =
        std::hypot(cfg.dx_mm, std::hypot(cfg.dy_mm, cfg.dz_mm));
    const double rotation_norm_deg =
        std::hypot(cfg.rx_deg, std::hypot(cfg.ry_deg, cfg.rz_deg));
    if (translation_norm_mm > 10.0 + 1e-12) {
      usage_error("relative translation norm exceeds the hard 10 mm bound");
    }
    if (rotation_norm_deg > 2.0 + 1e-12) {
      usage_error("relative rotation norm exceeds the hard 2 degree bound");
    }
    if (translation_norm_mm < 1e-9 && rotation_norm_deg < 1e-9) {
      usage_error("motion target is zero; specify a small translation or rotation");
    }
    if (cfg.duration_s < 2.0 || cfg.duration_s > 10.0) {
      usage_error("--duration-s must be in [2, 10]");
    }
    if (cfg.settle_s < 0.2 || cfg.settle_s > 5.0) {
      usage_error("--settle-s must be in [0.2, 5]");
    }
    const std::array<double, 4> allowed_periods{{1.0, 2.0, 4.0, 8.0}};
    const bool period_ok = std::any_of(allowed_periods.begin(), allowed_periods.end(),
                                       [&](double value) {
                                         return std::abs(value - cfg.period_ms) < 1e-9;
                                       });
    if (!period_ok) {
      usage_error("--period-ms must be one of 1, 2, 4, 8");
    }
    if (cfg.servo_lookahead_s <= 0.0 || cfg.servo_lookahead_s > 0.2) {
      usage_error("--lookahead-s must be in (0, 0.2]");
    }
    if (cfg.servo_kp < 0.0 || cfg.servo_kp > 2000.0) {
      usage_error("--servo-kp must be in [0, 2000]");
    }
    if (cfg.joint_margin_deg < 0.5 || cfg.joint_margin_deg > 10.0) {
      usage_error("--joint-margin-deg must be in [0.5, 10]");
    }
    if (cfg.max_predicted_joint_delta_deg <= 0.0 ||
        cfg.max_predicted_joint_delta_deg > 15.0) {
      usage_error("--max-joint-delta-deg must be in (0, 15]");
    }
  }
  return cfg;
}

void require_ok(const std::error_code &ec, const std::string &operation) {
  if (ec) {
    throw std::runtime_error(operation + " failed: " + ec.message() +
                             " (" + std::to_string(ec.value()) + ")");
  }
}

bool all_finite(const JointArray &q) {
  return std::all_of(q.begin(), q.end(), [](double value) { return std::isfinite(value); });
}

Transform array_to_transform(const MatrixArray &values) {
  Eigen::Matrix4d matrix;
  for (int row = 0; row < 4; ++row) {
    for (int col = 0; col < 4; ++col) {
      matrix(row, col) = values[static_cast<std::size_t>(row * 4 + col)];
    }
  }
  Transform tf = Transform::Identity();
  tf.matrix() = matrix;
  return tf;
}

MatrixArray transform_to_array(const Transform &tf) {
  MatrixArray values{};
  for (int row = 0; row < 4; ++row) {
    for (int col = 0; col < 4; ++col) {
      values[static_cast<std::size_t>(row * 4 + col)] = tf.matrix()(row, col);
    }
  }
  return values;
}

Transform posture_to_transform(const std::array<double, 6> &posture) {
  MatrixArray matrix{};
  rokae::Utils::postureToTransArray(posture, matrix);
  return array_to_transform(matrix);
}

std::array<double, 6> transform_to_posture(const Transform &tf) {
  const MatrixArray matrix = transform_to_array(tf);
  std::array<double, 6> posture{};
  rokae::Utils::transArrayToPosture(matrix, posture);
  return posture;
}

Transform frame_to_transform(const rokae::Frame &frame) {
  return posture_to_transform({frame.trans[0], frame.trans[1], frame.trans[2],
                               frame.rpy[0], frame.rpy[1], frame.rpy[2]});
}

Transform cartesian_to_transform(const rokae::CartesianPosition &pose) {
  return posture_to_transform({pose.trans[0], pose.trans[1], pose.trans[2],
                               pose.rpy[0], pose.rpy[1], pose.rpy[2]});
}

rokae::CartesianPosition transform_to_cartesian(const Transform &tf) {
  return rokae::CartesianPosition(transform_to_posture(tf));
}

double rotation_error_deg(const Transform &actual, const Transform &target) {
  const Eigen::Matrix3d relative = target.linear().transpose() * actual.linear();
  const double cosine = std::clamp((relative.trace() - 1.0) * 0.5, -1.0, 1.0);
  return std::acos(cosine) * kRadToDeg;
}

double position_error_mm(const Transform &actual, const Transform &target) {
  return (actual.translation() - target.translation()).norm() * 1000.0;
}

double wrap_radians(double value) {
  return std::remainder(value, 2.0 * kPi);
}

std::array<double, 7> joint_delta_deg(const JointArray &candidate,
                                      const JointArray &reference) {
  std::array<double, 7> delta{};
  for (std::size_t i = 0; i < delta.size(); ++i) {
    delta[i] = wrap_radians(candidate[i] - reference[i]) * kRadToDeg;
  }
  return delta;
}

double rms(const std::array<double, 7> &values) {
  double sum_sq = 0.0;
  for (double value : values) {
    sum_sq += value * value;
  }
  return std::sqrt(sum_sq / static_cast<double>(values.size()));
}

double max_abs(const std::array<double, 7> &values) {
  double result = 0.0;
  for (double value : values) {
    result = std::max(result, std::abs(value));
  }
  return result;
}

template <std::size_t N>
std::string format_array(const std::array<double, N> &values, int precision) {
  std::ostringstream stream;
  stream << '[';
  for (std::size_t i = 0; i < N; ++i) {
    if (i != 0) {
      stream << ", ";
    }
    stream << std::fixed << std::setprecision(precision) << values[i];
  }
  stream << ']';
  return stream.str();
}

std::array<double, 7> joints_to_degrees(const JointArray &q) {
  std::array<double, 7> result{};
  std::transform(q.begin(), q.end(), result.begin(),
                 [](double value) { return value * kRadToDeg; });
  return result;
}

struct TimingStats {
  std::string name;
  int count{0};
  int successes{0};
  int failures{0};
  double min_us{0.0};
  double median_us{0.0};
  double p95_us{0.0};
  double p99_us{0.0};
  double mean_us{0.0};
  double max_us{0.0};
};

double percentile(const std::vector<double> &sorted, double probability) {
  if (sorted.empty()) {
    return 0.0;
  }
  const double position = probability * static_cast<double>(sorted.size() - 1);
  const std::size_t lower = static_cast<std::size_t>(std::floor(position));
  const std::size_t upper = static_cast<std::size_t>(std::ceil(position));
  const double fraction = position - static_cast<double>(lower);
  return sorted[lower] * (1.0 - fraction) + sorted[upper] * fraction;
}

TimingStats benchmark(const std::string &name, int warmup, int samples,
                      const std::function<bool()> &call) {
  for (int i = 0; i < warmup; ++i) {
    (void)call();
  }

  TimingStats stats;
  stats.name = name;
  stats.count = samples;
  std::vector<double> durations;
  durations.reserve(static_cast<std::size_t>(samples));
  for (int i = 0; i < samples; ++i) {
    const auto start = Clock::now();
    bool success = false;
    try {
      success = call();
    } catch (const std::exception &) {
      success = false;
    }
    const auto end = Clock::now();
    durations.push_back(
        std::chrono::duration<double, std::micro>(end - start).count());
    if (success) {
      ++stats.successes;
    } else {
      ++stats.failures;
    }
  }

  std::sort(durations.begin(), durations.end());
  stats.min_us = durations.front();
  stats.median_us = percentile(durations, 0.50);
  stats.p95_us = percentile(durations, 0.95);
  stats.p99_us = percentile(durations, 0.99);
  stats.mean_us =
      std::accumulate(durations.begin(), durations.end(), 0.0) /
      static_cast<double>(durations.size());
  stats.max_us = durations.back();
  return stats;
}

void print_timing(const TimingStats &stats) {
  std::cout << std::left << std::setw(42) << stats.name << std::right
            << " ok=" << std::setw(5) << stats.successes
            << " fail=" << std::setw(5) << stats.failures
            << " min=" << std::fixed << std::setprecision(3) << std::setw(10)
            << stats.min_us << " us"
            << " median=" << std::setw(10) << stats.median_us << " us"
            << " p95=" << std::setw(10) << stats.p95_us << " us"
            << " p99=" << std::setw(10) << stats.p99_us << " us"
            << " mean=" << std::setw(10) << stats.mean_us << " us"
            << " max=" << std::setw(10) << stats.max_us << " us\n";
}

struct Candidate {
  std::string name;
  JointArray q{};
  std::vector<int> conf;
  double fk_position_error_mm{std::numeric_limits<double>::quiet_NaN()};
  double fk_rotation_error_deg{std::numeric_limits<double>::quiet_NaN()};
  double reference_rms_deg{std::numeric_limits<double>::quiet_NaN()};
  double reference_max_deg{std::numeric_limits<double>::quiet_NaN()};
  std::array<double, 7> reference_delta_deg{};
};

struct SolveResults {
  std::vector<Candidate> candidates;
  std::vector<std::string> failures;
};

void append_candidate(SolveResults &results, const std::string &name,
                      const JointArray &q, const std::vector<int> &conf = {}) {
  if (!all_finite(q)) {
    results.failures.push_back(name + ": non-finite solution");
    return;
  }
  Candidate candidate;
  candidate.name = name;
  candidate.q = q;
  candidate.conf = conf;
  results.candidates.push_back(candidate);
}

SolveResults solve_candidates(rokae::xMateModel<7> &model,
                              const rokae::CartesianPosition &target_end_in_ref,
                              const rokae::CartesianPosition &target_flange_in_base,
                              const MatrixArray &target_flange_matrix,
                              const rokae::Toolset &toolset,
                              double fk_elbow,
                              const JointArray &q_seed) {
  SolveResults results;
  std::error_code ec;

  {
    rokae::CartesianPosition pose = target_end_in_ref;
    pose.hasElbow = false;
    const JointArray q = model.calcIk(pose, ec);
    if (ec) {
      results.failures.push_back("calcIk/current-tool/no-elbow: " + ec.message());
    } else {
      append_candidate(results, "calcIk/current-tool/no-elbow", q);
    }
  }
  ec.clear();
  {
    rokae::CartesianPosition pose = target_end_in_ref;
    pose.hasElbow = false;
    const JointArray q = model.calcIk(pose, toolset, ec);
    if (ec) {
      results.failures.push_back("calcIk/explicit-tool/no-elbow: " + ec.message());
    } else {
      append_candidate(results, "calcIk/explicit-tool/no-elbow", q);
    }
  }
  ec.clear();
  {
    rokae::CartesianPosition pose = target_end_in_ref;
    pose.hasElbow = true;
    pose.elbow = fk_elbow;
    const JointArray q = model.calcIk(pose, toolset, ec);
    if (ec) {
      results.failures.push_back("calcIk/explicit-tool/fk-elbow: " + ec.message());
    } else {
      append_candidate(results, "calcIk/explicit-tool/fk-elbow", q);
    }
  }
  ec.clear();
  {
    rokae::CartesianPosition pose = target_end_in_ref;
    pose.hasElbow = true;
    pose.elbow = q_seed[2];
    const JointArray q = model.calcIk(pose, toolset, ec);
    if (ec) {
      results.failures.push_back("calcIk/explicit-tool/current-J3: " + ec.message());
    } else {
      append_candidate(results, "calcIk/explicit-tool/current-J3", q);
    }
  }

  {
    JointArray q{};
    const int ret = model.getJointPos(target_flange_matrix, fk_elbow, q_seed, q);
    if (ret != 0) {
      results.failures.push_back("getJointPos/fk-elbow: ret=" + std::to_string(ret));
    } else {
      append_candidate(results, "getJointPos/fk-elbow", q);
    }
  }
  {
    JointArray q{};
    const int ret = model.getJointPos(target_flange_matrix, q_seed[2], q_seed, q);
    if (ret != 0) {
      results.failures.push_back("getJointPos/current-J3: ret=" + std::to_string(ret));
    } else {
      append_candidate(results, "getJointPos/current-J3", q);
    }
  }

  ec.clear();
  std::vector<std::vector<int>> confs;
  const auto all_solutions = model.calcAllIkSolutions(target_flange_in_base, confs, ec);
  if (ec) {
    results.failures.push_back("calcAllIkSolutions: " + ec.message());
  } else if (all_solutions.empty()) {
    results.failures.push_back("calcAllIkSolutions: returned no solutions");
  } else {
    for (std::size_t i = 0; i < all_solutions.size(); ++i) {
      if (all_solutions[i].size() < 7) {
        results.failures.push_back("calcAllIkSolutions[" + std::to_string(i) +
                                   "]: fewer than seven joints");
        continue;
      }
      JointArray q{};
      std::copy_n(all_solutions[i].begin(), q.size(), q.begin());
      const std::vector<int> conf = i < confs.size() ? confs[i] : std::vector<int>{};
      append_candidate(results, "calcAllIkSolutions[" + std::to_string(i) + "]", q,
                       conf);
    }
  }

  const Transform target_flange_tf = array_to_transform(target_flange_matrix);
  for (Candidate &candidate : results.candidates) {
    try {
      const Transform fk = array_to_transform(model.getCartPose(candidate.q));
      candidate.fk_position_error_mm = position_error_mm(fk, target_flange_tf);
      candidate.fk_rotation_error_deg = rotation_error_deg(fk, target_flange_tf);
    } catch (const std::exception &exception) {
      results.failures.push_back(candidate.name + "/getCartPose: " + exception.what());
    }
  }
  return results;
}

std::vector<TimingStats> benchmark_apis(
    rokae::xMateModel<7> &model,
    const rokae::CartesianPosition &target_end_in_ref,
    const rokae::CartesianPosition &target_flange_in_base,
    const MatrixArray &target_flange_matrix,
    const rokae::Toolset &toolset,
    double fk_elbow,
    const JointArray &q_seed,
    int warmup,
    int samples) {
  std::vector<TimingStats> rows;
  rows.push_back(benchmark("calcIk/current-tool/no-elbow", warmup, samples, [&]() {
    std::error_code ec;
    rokae::CartesianPosition pose = target_end_in_ref;
    pose.hasElbow = false;
    const auto q = model.calcIk(pose, ec);
    return !ec && all_finite(q);
  }));
  rows.push_back(benchmark("calcIk/explicit-tool/no-elbow", warmup, samples, [&]() {
    std::error_code ec;
    rokae::CartesianPosition pose = target_end_in_ref;
    pose.hasElbow = false;
    const auto q = model.calcIk(pose, toolset, ec);
    return !ec && all_finite(q);
  }));
  rows.push_back(benchmark("calcIk/explicit-tool/fk-elbow", warmup, samples, [&]() {
    std::error_code ec;
    rokae::CartesianPosition pose = target_end_in_ref;
    pose.hasElbow = true;
    pose.elbow = fk_elbow;
    const auto q = model.calcIk(pose, toolset, ec);
    return !ec && all_finite(q);
  }));
  rows.push_back(benchmark("calcIk/explicit-tool/current-J3", warmup, samples, [&]() {
    std::error_code ec;
    rokae::CartesianPosition pose = target_end_in_ref;
    pose.hasElbow = true;
    pose.elbow = q_seed[2];
    const auto q = model.calcIk(pose, toolset, ec);
    return !ec && all_finite(q);
  }));
  rows.push_back(benchmark("getJointPos/fk-elbow", warmup, samples, [&]() {
    JointArray q{};
    return model.getJointPos(target_flange_matrix, fk_elbow, q_seed, q) == 0 &&
           all_finite(q);
  }));
  rows.push_back(benchmark("getJointPos/current-J3", warmup, samples, [&]() {
    JointArray q{};
    return model.getJointPos(target_flange_matrix, q_seed[2], q_seed, q) == 0 &&
           all_finite(q);
  }));
  rows.push_back(benchmark("calcAllIkSolutions", warmup, samples, [&]() {
    std::error_code ec;
    std::vector<std::vector<int>> confs;
    const auto solutions = model.calcAllIkSolutions(target_flange_in_base, confs, ec);
    return !ec && !solutions.empty();
  }));
  return rows;
}

void compare_to_reference(std::vector<Candidate> &candidates,
                          const JointArray &reference) {
  for (Candidate &candidate : candidates) {
    candidate.reference_delta_deg = joint_delta_deg(candidate.q, reference);
    candidate.reference_rms_deg = rms(candidate.reference_delta_deg);
    candidate.reference_max_deg = max_abs(candidate.reference_delta_deg);
  }
  std::stable_sort(candidates.begin(), candidates.end(),
                   [](const Candidate &lhs, const Candidate &rhs) {
                     return lhs.reference_rms_deg < rhs.reference_rms_deg;
                   });
}

void print_candidates(const SolveResults &results, const JointArray &reference,
                      const std::string &reference_name) {
  std::vector<Candidate> ranked = results.candidates;
  compare_to_reference(ranked, reference);
  std::cout << "\nIK candidates ranked by wrapped 7-joint RMS error vs "
            << reference_name << ":\n";
  for (std::size_t i = 0; i < ranked.size(); ++i) {
    const Candidate &candidate = ranked[i];
    std::cout << "  " << std::setw(2) << i + 1 << ". " << candidate.name
              << "\n      q_deg=" << format_array(joints_to_degrees(candidate.q), 4)
              << "\n      delta_deg=" << format_array(candidate.reference_delta_deg, 4)
              << " rms=" << std::fixed << std::setprecision(5)
              << candidate.reference_rms_deg
              << " max=" << candidate.reference_max_deg
              << " fk_pos=" << candidate.fk_position_error_mm << " mm"
              << " fk_rot=" << candidate.fk_rotation_error_deg << " deg";
    if (!candidate.conf.empty()) {
      std::cout << " conf=[";
      for (std::size_t j = 0; j < candidate.conf.size(); ++j) {
        if (j != 0) {
          std::cout << ", ";
        }
        std::cout << candidate.conf[j];
      }
      std::cout << ']';
    }
    std::cout << '\n';
  }
  if (!results.failures.empty()) {
    std::cout << "\nUnavailable/failed public IK calls:\n";
    for (const std::string &failure : results.failures) {
      std::cout << "  - " << failure << '\n';
    }
  }
  if (!ranked.empty()) {
    std::cout << "\nClosest public candidate: " << ranked.front().name
              << " (RMS=" << std::fixed << std::setprecision(5)
              << ranked.front().reference_rms_deg << " deg, max="
              << ranked.front().reference_max_deg << " deg)\n";
  }
}

std::string csv_escape(const std::string &value) {
  if (value.find_first_of(",\"\n") == std::string::npos) {
    return value;
  }
  std::string result = "\"";
  for (char ch : value) {
    if (ch == '\"') {
      result += "\"\"";
    } else {
      result += ch;
    }
  }
  result += '\"';
  return result;
}

void write_csv(const std::string &path, const std::vector<TimingStats> &timings,
               const SolveResults &results, const JointArray &reference) {
  if (path.empty()) {
    return;
  }
  std::ofstream output(path);
  if (!output) {
    throw std::runtime_error("cannot open CSV output: " + path);
  }
  output << "record_type,name,count,success,failure,min_us,median_us,p95_us,p99_us,"
            "mean_us,max_us,joint_rms_deg,joint_max_deg,fk_pos_error_mm,"
            "fk_rot_error_deg,q_deg,delta_deg\n";
  output << std::setprecision(12);
  for (const TimingStats &row : timings) {
    output << "timing," << csv_escape(row.name) << ',' << row.count << ','
           << row.successes << ',' << row.failures << ',' << row.min_us << ','
           << row.median_us << ',' << row.p95_us << ',' << row.p99_us << ','
           << row.mean_us << ',' << row.max_us << ",,,,,,\n";
  }
  std::vector<Candidate> ranked = results.candidates;
  compare_to_reference(ranked, reference);
  for (const Candidate &candidate : ranked) {
    output << "matching," << csv_escape(candidate.name) << ",,,,,,,,,,"
           << candidate.reference_rms_deg << ',' << candidate.reference_max_deg << ','
           << candidate.fk_position_error_mm << ',' << candidate.fk_rotation_error_deg
           << ',' << csv_escape(format_array(joints_to_degrees(candidate.q), 8))
           << ',' << csv_escape(format_array(candidate.reference_delta_deg, 8)) << '\n';
  }
  std::cout << "CSV written: " << path << '\n';
}

struct CoordinateContext {
  rokae::Toolset toolset;
  Transform world_T_base{Transform::Identity()};
  Transform world_T_reference{Transform::Identity()};
  Transform flange_T_end{Transform::Identity()};
};

CoordinateContext read_coordinate_context(rokae::xMateErProRobot &robot) {
  CoordinateContext context;
  std::error_code ec;
  context.toolset = robot.toolset(ec);
  require_ok(ec, "toolset");
  ec.clear();
  const auto base = robot.baseFrame(ec);
  require_ok(ec, "baseFrame");
  context.world_T_base = posture_to_transform(base);
  context.world_T_reference = frame_to_transform(context.toolset.ref);
  context.flange_T_end = frame_to_transform(context.toolset.end);
  return context;
}

struct IkTarget {
  Transform base_T_end{Transform::Identity()};
  Transform base_T_flange{Transform::Identity()};
  Transform reference_T_end{Transform::Identity()};
  rokae::CartesianPosition end_in_reference;
  rokae::CartesianPosition flange_in_base;
  MatrixArray flange_matrix{};
};

IkTarget make_target(const Transform &base_T_end,
                     const CoordinateContext &coordinates) {
  IkTarget target;
  target.base_T_end = base_T_end;
  target.base_T_flange = base_T_end * coordinates.flange_T_end.inverse();
  target.reference_T_end = coordinates.world_T_reference.inverse() *
                           coordinates.world_T_base * base_T_end;
  target.end_in_reference = transform_to_cartesian(target.reference_T_end);
  target.flange_in_base = transform_to_cartesian(target.base_T_flange);
  target.flange_matrix = transform_to_array(target.base_T_flange);
  return target;
}

double current_fk_elbow(rokae::xMateModel<7> &model, const JointArray &q,
                        const rokae::Toolset &toolset) {
  std::error_code ec;
  const rokae::CartesianPosition fk = model.calcFk(q, toolset, ec);
  if (ec || !std::isfinite(fk.elbow)) {
    std::cerr << "Warning: calcFk did not provide a usable elbow; using current J3."
              << (ec ? " Error: " + ec.message() : "") << '\n';
    return q[2];
  }
  return fk.elbow;
}

void print_coordinate_summary(const CoordinateContext &coordinates,
                              const Transform &base_T_end,
                              const Transform &base_T_flange) {
  const auto end = transform_to_posture(base_T_end);
  const auto flange = transform_to_posture(base_T_flange);
  const auto tool = transform_to_posture(coordinates.flange_T_end);
  const auto reference = transform_to_posture(coordinates.world_T_reference);
  const auto base = transform_to_posture(coordinates.world_T_base);
  auto posture_degrees = [](std::array<double, 6> value) {
    for (std::size_t i = 3; i < 6; ++i) {
      value[i] *= kRadToDeg;
    }
    return value;
  };
  std::cout << "Coordinate convention: ServoL=B_T_E; calcIk=R_T_E; "
               "calcAll/getJointPos=B_T_F\n"
            << "  base_T_end [m,deg]="
            << format_array(posture_degrees(end), 6) << '\n'
            << "  base_T_flange [m,deg]="
            << format_array(posture_degrees(flange), 6) << '\n'
            << "  flange_T_end [m,deg]="
            << format_array(posture_degrees(tool), 6) << '\n'
            << "  world_T_reference [m,deg]="
            << format_array(posture_degrees(reference), 6) << '\n'
            << "  world_T_base [m,deg]="
            << format_array(posture_degrees(base), 6) << '\n';
}

void print_timings(const std::vector<TimingStats> &timings, int warmup) {
  std::cout << "\nIK timing after " << warmup
            << " warm-up calls (wall-clock per public API invocation):\n";
  for (const TimingStats &timing : timings) {
    print_timing(timing);
  }
  std::cout << "Note: calcIk/calcAllIkSolutions may include SDK RPC/controller latency; "
               "getJointPos is the xMateModel seeded API. These are end-to-end API "
               "times, not guaranteed pure numerical-kernel times.\n";
}

struct StressMethodStats {
  explicit StressMethodStats(std::string method_name)
      : name(std::move(method_name)) {}

  std::string name;
  std::size_t calls{0};
  std::size_t api_successes{0};
  std::size_t fk_closed{0};
  std::size_t generated_branch_matches{0};
  double worst_fk_position_mm{0.0};
  double worst_fk_rotation_deg{0.0};
  double worst_branch_rms_deg{0.0};
  double worst_branch_max_deg{0.0};
  std::vector<double> durations_us;
  std::map<std::string, std::size_t> failures;
  std::map<int, std::size_t> return_codes;
  std::map<int, std::size_t> return_code_fk_closed;
  std::map<int, std::size_t> return_code_branch_matches;
  std::vector<std::string> fk_failure_examples;
  std::vector<std::string> branch_change_examples;
};

void stress_begin_call(StressMethodStats &stats, double duration_us) {
  ++stats.calls;
  stats.durations_us.push_back(duration_us);
}

void stress_record_failure(StressMethodStats &stats, const std::string &reason) {
  ++stats.failures[reason];
}

void stress_record_solution(StressMethodStats &stats,
                            rokae::xMateModel<7> &model,
                            const JointArray &solution,
                            const JointArray &generated_q,
                            const Transform &target_flange,
                            std::size_t sample_index,
                            const std::optional<int> return_code = std::nullopt) {
  ++stats.api_successes;
  const auto delta = joint_delta_deg(solution, generated_q);
  const double branch_rms = rms(delta);
  const double branch_max = max_abs(delta);
  stats.worst_branch_rms_deg = std::max(stats.worst_branch_rms_deg, branch_rms);
  stats.worst_branch_max_deg = std::max(stats.worst_branch_max_deg, branch_max);
  const bool branch_matches = branch_rms <= 0.001 && branch_max <= 0.003;
  if (branch_matches) {
    ++stats.generated_branch_matches;
    if (return_code) {
      ++stats.return_code_branch_matches[*return_code];
    }
  }

  double position_mm = std::numeric_limits<double>::infinity();
  double rotation_deg = std::numeric_limits<double>::infinity();
  bool fk_closes = false;
  try {
    const Transform fk = array_to_transform(model.getCartPose(solution));
    position_mm = position_error_mm(fk, target_flange);
    rotation_deg = rotation_error_deg(fk, target_flange);
    stats.worst_fk_position_mm =
        std::max(stats.worst_fk_position_mm, position_mm);
    stats.worst_fk_rotation_deg =
        std::max(stats.worst_fk_rotation_deg, rotation_deg);
    fk_closes = position_mm <= 0.001 && rotation_deg <= 0.0001;
    if (fk_closes) {
      ++stats.fk_closed;
      if (return_code) {
        ++stats.return_code_fk_closed[*return_code];
      }
    }
  } catch (const std::exception &exception) {
    stress_record_failure(stats, std::string("FK validation: ") + exception.what());
  }
  auto make_example = [&]() {
    std::ostringstream example;
    example << "sample=" << sample_index
            << " generated_q_deg=" << format_array(joints_to_degrees(generated_q), 4)
            << " solution_q_deg=" << format_array(joints_to_degrees(solution), 4)
            << " branch_rms_deg=" << branch_rms
            << " branch_max_deg=" << branch_max
            << " fk_pos_mm=" << position_mm
            << " fk_rot_deg=" << rotation_deg;
    return example.str();
  };
  if (!fk_closes && stats.fk_failure_examples.size() < 5) {
    stats.fk_failure_examples.push_back(make_example());
  }
  if (!branch_matches && stats.branch_change_examples.size() < 5) {
    stats.branch_change_examples.push_back(make_example());
  }
}

TimingStats stress_timing_summary(const StressMethodStats &stress) {
  TimingStats timing;
  timing.name = stress.name;
  timing.count = static_cast<int>(stress.calls);
  timing.successes = static_cast<int>(stress.api_successes);
  timing.failures = static_cast<int>(stress.calls - stress.api_successes);
  if (stress.durations_us.empty()) {
    return timing;
  }
  std::vector<double> values = stress.durations_us;
  std::sort(values.begin(), values.end());
  timing.min_us = values.front();
  timing.median_us = percentile(values, 0.50);
  timing.p95_us = percentile(values, 0.95);
  timing.p99_us = percentile(values, 0.99);
  timing.mean_us = std::accumulate(values.begin(), values.end(), 0.0) /
                   static_cast<double>(values.size());
  timing.max_us = values.back();
  return timing;
}

void print_stress_method(const StressMethodStats &stats) {
  if (stats.calls == 0) {
    return;
  }
  std::cout << "\n[stress] " << stats.name << '\n'
            << "  calls=" << stats.calls
            << " api_success=" << stats.api_successes
            << " api_failure=" << stats.calls - stats.api_successes
            << " fk_closed=" << stats.fk_closed
            << " generated_branch_match=" << stats.generated_branch_matches << '\n'
            << "  worst_fk_position_mm=" << std::setprecision(10)
            << stats.worst_fk_position_mm
            << " worst_fk_rotation_deg=" << stats.worst_fk_rotation_deg << '\n'
            << "  worst_branch_rms_deg=" << stats.worst_branch_rms_deg
            << " worst_branch_max_deg=" << stats.worst_branch_max_deg << '\n';
  print_timing(stress_timing_summary(stats));
  if (!stats.failures.empty()) {
    std::cout << "  failure_breakdown:\n";
    for (const auto &entry : stats.failures) {
      std::cout << "    " << entry.first << ": " << entry.second << '\n';
    }
  }
  if (!stats.return_codes.empty()) {
    std::cout << "  return_codes (code=calls/fk_closed/branch_match):";
    for (const auto &entry : stats.return_codes) {
      const auto fk = stats.return_code_fk_closed.find(entry.first);
      const auto branch = stats.return_code_branch_matches.find(entry.first);
      std::cout << " " << entry.first << '=' << entry.second << '/'
                << (fk == stats.return_code_fk_closed.end() ? 0 : fk->second) << '/'
                << (branch == stats.return_code_branch_matches.end() ? 0
                                                                    : branch->second);
    }
    std::cout << '\n';
  }
  if (!stats.fk_failure_examples.empty()) {
    std::cout << "  first_fk_failures:\n";
    for (const std::string &example : stats.fk_failure_examples) {
      std::cout << "    " << example << '\n';
    }
  }
  if (!stats.branch_change_examples.empty()) {
    std::cout << "  first_branch_changes:\n";
    for (const std::string &example : stats.branch_change_examples) {
      std::cout << "    " << example << '\n';
    }
  }
}

SoftLimits fallback_ar5_limits() {
  const std::array<std::array<double, 2>, 7> limits_deg{{
      {{-178.0, 178.0}},
      {{-120.0, 120.0}},
      {{-178.0, 178.0}},
      {{-60.0, 145.0}},
      {{-178.0, 178.0}},
      {{-55.0, 55.0}},
      {{-55.0, 55.0}},
  }};
  SoftLimits limits{};
  for (std::size_t i = 0; i < limits_deg.size(); ++i) {
    limits[i][0] = limits_deg[i][0] * kDegToRad;
    limits[i][1] = limits_deg[i][1] * kDegToRad;
  }
  return limits;
}

std::vector<JointArray> make_stress_joint_samples(
    int count, const JointArray &q_current, const SoftLimits &limits, int seed) {
  std::vector<JointArray> samples;
  samples.reserve(static_cast<std::size_t>(count));
  const double boundary_margin = 0.001 * kDegToRad;

  auto clamp_to_bounds = [&](JointArray q) {
    for (std::size_t i = 0; i < q.size(); ++i) {
      q[i] = std::clamp(q[i], limits[i][0] + boundary_margin,
                        limits[i][1] - boundary_margin);
    }
    return q;
  };
  auto append = [&](const JointArray &q) {
    if (samples.size() < static_cast<std::size_t>(count)) {
      samples.push_back(clamp_to_bounds(q));
    }
  };

  append(q_current);
  append(JointArray{});
  for (std::size_t axis = 0; axis < q_current.size(); ++axis) {
    JointArray lower = q_current;
    lower[axis] = limits[axis][0] + boundary_margin;
    append(lower);
    JointArray upper = q_current;
    upper[axis] = limits[axis][1] - boundary_margin;
    append(upper);
  }
  JointArray all_lower{};
  JointArray all_upper{};
  for (std::size_t axis = 0; axis < q_current.size(); ++axis) {
    all_lower[axis] = limits[axis][0] + boundary_margin;
    all_upper[axis] = limits[axis][1] - boundary_margin;
  }
  append(all_lower);
  append(all_upper);

  std::mt19937_64 generator(static_cast<std::uint64_t>(
      static_cast<std::uint32_t>(seed)));
  while (samples.size() < static_cast<std::size_t>(count)) {
    JointArray q{};
    for (std::size_t axis = 0; axis < q.size(); ++axis) {
      std::uniform_real_distribution<double> distribution(
          limits[axis][0] + boundary_margin,
          limits[axis][1] - boundary_margin);
      q[axis] = distribution(generator);
    }
    samples.push_back(q);
  }
  return samples;
}

void run_offline_stress(const Config &cfg, rokae::xMateErProRobot &robot,
                        rokae::xMateModel<7> &model,
                        const JointArray &q_current,
                        const CoordinateContext &coordinates) {
  if (cfg.stress_samples == 0) {
    return;
  }

  std::error_code ec;
  SoftLimits limits{};
  const bool enabled = robot.getSoftLimit(limits, ec);
  bool valid_limits = !ec;
  if (valid_limits) {
    for (std::size_t i = 0; i < limits.size(); ++i) {
      valid_limits = valid_limits && std::isfinite(limits[i][0]) &&
                     std::isfinite(limits[i][1]) &&
                     limits[i][0] < limits[i][1];
    }
  }
  if (!valid_limits) {
    limits = fallback_ar5_limits();
    std::cout << "\nOFFLINE STRESS: controller limits unavailable ("
              << (ec ? ec.message() : "invalid values")
              << "); using the configured AR5 limits for mathematical samples.\n";
  } else {
    std::cout << "\nOFFLINE STRESS: using controller-reported soft limits (enabled="
              << (enabled ? 1 : 0) << ").\n";
  }
  std::cout << "  No realtime state receiver, control-mode change, power command, "
               "startMove, or sendCommand is used.\n"
            << "  local_targets=" << cfg.stress_samples
            << " rpc_targets_per_elbow_method=" << cfg.rpc_stress_samples
            << " deterministic_seed=" << cfg.stress_seed << '\n';
  for (std::size_t i = 0; i < limits.size(); ++i) {
    std::cout << "  J" << i + 1 << " limits_deg=["
              << limits[i][0] * kRadToDeg << ", "
              << limits[i][1] * kRadToDeg << "]\n";
  }

  SoftLimits sample_limits = limits;
  if (cfg.stress_local_range_deg > 0.0) {
    const double range = cfg.stress_local_range_deg * kDegToRad;
    std::cout << "  local sampling bounds around measured q (+/-"
              << cfg.stress_local_range_deg << " deg):\n";
    for (std::size_t i = 0; i < sample_limits.size(); ++i) {
      sample_limits[i][0] = std::max(sample_limits[i][0], q_current[i] - range);
      sample_limits[i][1] = std::min(sample_limits[i][1], q_current[i] + range);
      std::cout << "    J" << i + 1 << " sample_deg=["
                << sample_limits[i][0] * kRadToDeg << ", "
                << sample_limits[i][1] * kRadToDeg << "]\n";
    }
  }

  const auto samples = make_stress_joint_samples(
      cfg.stress_samples, q_current, sample_limits, cfg.stress_seed);
  StressMethodStats seeded_get{"getJointPos/J3/seed=generated-q"};
  StressMethodStats current_seed_get{"getJointPos/J3/seed=current-q"};
  StressMethodStats calc_current_tool{"calcIk/current-tool/J3"};
  StressMethodStats calc_explicit_tool{"calcIk/explicit-tool/J3"};
  StressMethodStats calc_no_elbow{"calcIk/explicit-tool/no-elbow"};
  StressMethodStats calc_all{"calcAllIkSolutions"};
  std::size_t target_generation_failures = 0;
  const int unsupported_probe_count = std::min(cfg.rpc_stress_samples, 50);

  for (std::size_t index = 0; index < samples.size(); ++index) {
    if (g_stop_requested.load()) {
      throw std::runtime_error("offline stress interrupted by SIGINT/SIGTERM");
    }
    const JointArray &generated_q = samples[index];
    Transform target_flange = Transform::Identity();
    IkTarget target;
    try {
      target_flange = array_to_transform(model.getCartPose(generated_q));
      const Transform target_end = target_flange * coordinates.flange_T_end;
      target = make_target(target_end, coordinates);
    } catch (const std::exception &) {
      ++target_generation_failures;
      continue;
    }

    {
      JointArray solution{};
      const auto start = Clock::now();
      const int ret = model.getJointPos(target.flange_matrix, generated_q[2],
                                        generated_q, solution);
      const double duration = std::chrono::duration<double, std::micro>(
                                  Clock::now() - start)
                                  .count();
      stress_begin_call(seeded_get, duration);
      ++seeded_get.return_codes[ret];
      if (ret < 0 || !all_finite(solution)) {
        stress_record_failure(seeded_get, "ret=" + std::to_string(ret));
      } else {
        stress_record_solution(seeded_get, model, solution, generated_q,
                               target_flange, index, ret);
      }
    }
    {
      JointArray solution{};
      const auto start = Clock::now();
      const int ret = model.getJointPos(target.flange_matrix, generated_q[2],
                                        q_current, solution);
      const double duration = std::chrono::duration<double, std::micro>(
                                  Clock::now() - start)
                                  .count();
      stress_begin_call(current_seed_get, duration);
      ++current_seed_get.return_codes[ret];
      if (ret < 0 || !all_finite(solution)) {
        stress_record_failure(current_seed_get, "ret=" + std::to_string(ret));
      } else {
        stress_record_solution(current_seed_get, model, solution, generated_q,
                               target_flange, index, ret);
      }
    }

    if (index < static_cast<std::size_t>(cfg.rpc_stress_samples)) {
      {
        std::error_code calc_ec;
        rokae::CartesianPosition pose = target.end_in_reference;
        pose.hasElbow = true;
        pose.elbow = generated_q[2];
        const auto start = Clock::now();
        const JointArray solution = model.calcIk(pose, calc_ec);
        const double duration = std::chrono::duration<double, std::micro>(
                                    Clock::now() - start)
                                    .count();
        stress_begin_call(calc_current_tool, duration);
        if (calc_ec || !all_finite(solution)) {
          stress_record_failure(calc_current_tool,
                                calc_ec ? calc_ec.message() : "non-finite");
        } else {
          stress_record_solution(calc_current_tool, model, solution, generated_q,
                                 target_flange, index);
        }
      }
      {
        std::error_code calc_ec;
        rokae::CartesianPosition pose = target.end_in_reference;
        pose.hasElbow = true;
        pose.elbow = generated_q[2];
        const auto start = Clock::now();
        const JointArray solution = model.calcIk(pose, coordinates.toolset, calc_ec);
        const double duration = std::chrono::duration<double, std::micro>(
                                    Clock::now() - start)
                                    .count();
        stress_begin_call(calc_explicit_tool, duration);
        if (calc_ec || !all_finite(solution)) {
          stress_record_failure(calc_explicit_tool,
                                calc_ec ? calc_ec.message() : "non-finite");
        } else {
          stress_record_solution(calc_explicit_tool, model, solution, generated_q,
                                 target_flange, index);
        }
      }
    }

    if (index < static_cast<std::size_t>(unsupported_probe_count)) {
      {
        std::error_code calc_ec;
        rokae::CartesianPosition pose = target.end_in_reference;
        pose.hasElbow = false;
        const auto start = Clock::now();
        const JointArray solution = model.calcIk(pose, coordinates.toolset, calc_ec);
        const double duration = std::chrono::duration<double, std::micro>(
                                    Clock::now() - start)
                                    .count();
        stress_begin_call(calc_no_elbow, duration);
        if (calc_ec || !all_finite(solution)) {
          stress_record_failure(calc_no_elbow,
                                calc_ec ? calc_ec.message() : "non-finite");
        } else {
          stress_record_solution(calc_no_elbow, model, solution, generated_q,
                                 target_flange, index);
        }
      }
      {
        std::error_code calc_ec;
        std::vector<std::vector<int>> confs;
        const auto start = Clock::now();
        const auto solutions =
            model.calcAllIkSolutions(target.flange_in_base, confs, calc_ec);
        const double duration = std::chrono::duration<double, std::micro>(
                                    Clock::now() - start)
                                    .count();
        stress_begin_call(calc_all, duration);
        if (calc_ec || solutions.empty()) {
          stress_record_failure(calc_all, calc_ec ? calc_ec.message() : "no solutions");
        } else {
          bool found = false;
          JointArray closest{};
          double closest_rms = std::numeric_limits<double>::infinity();
          for (const auto &solution_vector : solutions) {
            if (solution_vector.size() < 7) {
              continue;
            }
            JointArray solution{};
            std::copy_n(solution_vector.begin(), solution.size(), solution.begin());
            const double candidate_rms = rms(joint_delta_deg(solution, generated_q));
            if (all_finite(solution) && candidate_rms < closest_rms) {
              found = true;
              closest = solution;
              closest_rms = candidate_rms;
            }
          }
          if (!found) {
            stress_record_failure(calc_all, "no finite seven-joint solution");
          } else {
            stress_record_solution(calc_all, model, closest, generated_q,
                                   target_flange, index);
          }
        }
      }
    }

    if ((index + 1) % 100 == 0 || index + 1 == samples.size()) {
      std::cout << "[stress] progress " << index + 1 << '/' << samples.size()
                << "\r" << std::flush;
    }
  }
  std::cout << '\n';
  std::cout << "OFFLINE STRESS COMPLETE: target_generation_failures="
            << target_generation_failures << '\n';
  print_stress_method(seeded_get);
  print_stress_method(current_seed_get);
  print_stress_method(calc_current_tool);
  print_stress_method(calc_explicit_tool);
  print_stress_method(calc_no_elbow);
  print_stress_method(calc_all);
}

void run_cartesian_stress(const Config &cfg,
                          rokae::xMateModel<7> &model,
                          const JointArray &q_current,
                          const CoordinateContext &coordinates,
                          const Transform &current_base_T_end) {
  if (cfg.cartesian_stress_samples == 0) {
    return;
  }

  std::cout << "\nCARTESIAN MICRO-TARGET STRESS (IK only, no motion):\n"
            << "  targets=" << cfg.cartesian_stress_samples
            << " translation_ball_mm=" << cfg.cartesian_stress_translation_mm
            << " rotation_ball_deg=" << cfg.cartesian_stress_rotation_deg
            << " seed=" << cfg.stress_seed << '\n'
            << "  Branch counters below use measured current q only as a reference; "
               "FK closure and API success are the meaningful fields for nonzero targets.\n";

  StressMethodStats local_get{"cart/getJointPos/current-J3/current-seed"};
  StressMethodStats current_no_elbow{"cart/calcIk/current-tool/no-elbow"};
  StressMethodStats explicit_no_elbow{"cart/calcIk/explicit-tool/no-elbow"};
  StressMethodStats current_with_j3{"cart/calcIk/current-tool/current-J3"};
  StressMethodStats explicit_with_j3{"cart/calcIk/explicit-tool/current-J3"};

  std::mt19937_64 generator(static_cast<std::uint64_t>(
      static_cast<std::uint32_t>(cfg.stress_seed)) ^ 0x9e3779b97f4a7c15ULL);
  std::uniform_real_distribution<double> unit(-1.0, 1.0);
  auto random_ball = [&]() {
    while (true) {
      Eigen::Vector3d value(unit(generator), unit(generator), unit(generator));
      if (value.squaredNorm() <= 1.0) {
        return value;
      }
    }
  };

  for (int index = 0; index < cfg.cartesian_stress_samples; ++index) {
    if (g_stop_requested.load()) {
      throw std::runtime_error("Cartesian stress interrupted by SIGINT/SIGTERM");
    }
    Transform target_end = current_base_T_end;
    if (index != 0) {
      target_end.translation() +=
          random_ball() * (cfg.cartesian_stress_translation_mm * 0.001);
      const Eigen::Vector3d rotation_vector =
          random_ball() * (cfg.cartesian_stress_rotation_deg * kDegToRad);
      const double angle = rotation_vector.norm();
      if (angle > 1e-15) {
        target_end.linear() =
            Eigen::AngleAxisd(angle, rotation_vector / angle).toRotationMatrix() *
            current_base_T_end.linear();
      }
    }
    const IkTarget target = make_target(target_end, coordinates);

    {
      JointArray solution{};
      const auto start = Clock::now();
      const int ret = model.getJointPos(target.flange_matrix, q_current[2],
                                        q_current, solution);
      const double duration = std::chrono::duration<double, std::micro>(
                                  Clock::now() - start)
                                  .count();
      stress_begin_call(local_get, duration);
      ++local_get.return_codes[ret];
      if (ret < 0 || !all_finite(solution)) {
        stress_record_failure(local_get, "ret=" + std::to_string(ret));
      } else {
        stress_record_solution(local_get, model, solution, q_current,
                               target.base_T_flange,
                               static_cast<std::size_t>(index), ret);
      }
    }

    auto run_calc_ik = [&](StressMethodStats &stats, bool explicit_tool,
                           bool with_elbow) {
      std::error_code calc_ec;
      rokae::CartesianPosition pose = target.end_in_reference;
      pose.hasElbow = with_elbow;
      pose.elbow = with_elbow ? q_current[2] : 0.0;
      const auto start = Clock::now();
      const JointArray solution = explicit_tool
          ? model.calcIk(pose, coordinates.toolset, calc_ec)
          : model.calcIk(pose, calc_ec);
      const double duration = std::chrono::duration<double, std::micro>(
                                  Clock::now() - start)
                                  .count();
      stress_begin_call(stats, duration);
      if (calc_ec || !all_finite(solution)) {
        stress_record_failure(stats, calc_ec ? calc_ec.message() : "non-finite");
      } else {
        stress_record_solution(stats, model, solution, q_current,
                               target.base_T_flange,
                               static_cast<std::size_t>(index));
      }
    };
    run_calc_ik(current_no_elbow, false, false);
    run_calc_ik(explicit_no_elbow, true, false);
    run_calc_ik(current_with_j3, false, true);
    run_calc_ik(explicit_with_j3, true, true);

    if ((index + 1) % 25 == 0 || index + 1 == cfg.cartesian_stress_samples) {
      std::cout << "[cart-stress] progress " << index + 1 << '/'
                << cfg.cartesian_stress_samples << "\r" << std::flush;
    }
  }
  std::cout << '\n';
  print_stress_method(local_get);
  print_stress_method(current_no_elbow);
  print_stress_method(explicit_no_elbow);
  print_stress_method(current_with_j3);
  print_stress_method(explicit_with_j3);
}

int run_read_only(const Config &cfg, rokae::xMateErProRobot &robot,
                  rokae::xMateModel<7> &model) {
  std::error_code ec;
  const JointArray q_current = robot.jointPos(ec);
  require_ok(ec, "jointPos");
  if (!all_finite(q_current)) {
    throw std::runtime_error("jointPos returned a non-finite value");
  }

  JointArray q_streamed{};
  double elbow_streamed = std::numeric_limits<double>::quiet_NaN();
  bool state_stream_started = false;
  try {
    robot.startReceiveRobotState(
        std::chrono::milliseconds(1),
        {rokae::RtSupportedFields::jointPos_m,
         rokae::RtSupportedFields::elbow_m});
    state_stream_started = true;
    while (robot.updateRobotState(Clock::duration::zero()) != 0U) {
    }
    if (robot.updateRobotState(std::chrono::milliseconds(2)) == 0U) {
      throw std::runtime_error("read-only elbow snapshot timed out");
    }
    if (robot.getStateData(rokae::RtSupportedFields::jointPos_m, q_streamed) != 0 ||
        robot.getStateData(rokae::RtSupportedFields::elbow_m, elbow_streamed) != 0) {
      throw std::runtime_error("read-only elbow snapshot getStateData failed");
    }
    robot.stopReceiveRobotState();
    state_stream_started = false;
  } catch (...) {
    if (state_stream_started) {
      try {
        robot.stopReceiveRobotState();
      } catch (...) {
      }
    }
    throw;
  }
  if (!all_finite(q_streamed) || !std::isfinite(elbow_streamed)) {
    throw std::runtime_error("read-only elbow snapshot is non-finite");
  }
  const CoordinateContext coordinates = read_coordinate_context(robot);

  ec.clear();
  const auto flange_pose = robot.cartPosture(rokae::CoordinateType::flangeInBase, ec);
  require_ok(ec, "cartPosture(flangeInBase)");
  const Transform base_T_flange_reported = cartesian_to_transform(flange_pose);
  const Transform base_T_end = base_T_flange_reported * coordinates.flange_T_end;
  const IkTarget target = make_target(base_T_end, coordinates);

  ec.clear();
  const auto end_pose = robot.cartPosture(rokae::CoordinateType::endInRef, ec);
  require_ok(ec, "cartPosture(endInRef)");
  const Transform reference_T_end_reported = cartesian_to_transform(end_pose);
  const double coordinate_pos_error =
      position_error_mm(target.reference_T_end, reference_T_end_reported);
  const double coordinate_rot_error =
      rotation_error_deg(target.reference_T_end, reference_T_end_reported);

  std::cout << "\nREAD-ONLY MODE: no control mode, power, or motion command is changed.\n"
            << "Current q_deg=" << format_array(joints_to_degrees(q_current), 5) << '\n';
  print_coordinate_summary(coordinates, target.base_T_end, target.base_T_flange);
  std::cout << "  coordinate cross-check R_T_E: position_error="
            << coordinate_pos_error << " mm rotation_error=" << coordinate_rot_error
            << " deg\n";

  const double elbow = current_fk_elbow(model, q_current, coordinates.toolset);
  std::cout << "IK elbow probes: calcFk elbow=" << elbow * kRadToDeg
            << " deg, current J3=" << q_current[2] * kRadToDeg
            << " deg, streamed elbow_m=" << elbow_streamed * kRadToDeg
            << " deg, same-frame streamed J3=" << q_streamed[2] * kRadToDeg
            << " deg, |elbow_m-J3|="
            << std::abs(elbow_streamed - q_streamed[2]) * kRadToDeg
            << " deg\n";

  SolveResults results = solve_candidates(
      model, target.end_in_reference, target.flange_in_base, target.flange_matrix,
      coordinates.toolset, elbow, q_current);
  const auto timings = benchmark_apis(
      model, target.end_in_reference, target.flange_in_base, target.flange_matrix,
      coordinates.toolset, elbow, q_current, cfg.warmup, cfg.samples);
  print_timings(timings, cfg.warmup);
  print_candidates(results, q_current, "measured current joints");
  write_csv(cfg.csv_path, timings, results, q_current);
  run_offline_stress(cfg, robot, model, q_current, coordinates);
  run_cartesian_stress(cfg, model, q_current, coordinates, base_T_end);
  std::cout << "\nRead-only result checks public IK roundtrip at the current TCP. It cannot "
               "identify ServoL's hidden internal branch; use --motion for that measured "
               "comparison.\n";
  return 0;
}

struct RealtimeState {
  MatrixArray base_T_end{};
  JointArray q{};
  double elbow{std::numeric_limits<double>::quiet_NaN()};
};

RealtimeState read_realtime_state(rokae::xMateErProRobot &robot,
                                  std::chrono::milliseconds timeout) {
  if (robot.updateRobotState(timeout) == 0U) {
    throw std::runtime_error("updateRobotState timed out without a fresh state frame");
  }
  RealtimeState state;
  if (robot.getStateData(rokae::RtSupportedFields::tcpPose_m, state.base_T_end) != 0) {
    throw std::runtime_error("getStateData(tcpPose_m) failed");
  }
  if (robot.getStateData(rokae::RtSupportedFields::jointPos_m, state.q) != 0) {
    throw std::runtime_error("getStateData(jointPos_m) failed");
  }
  if (robot.getStateData(rokae::RtSupportedFields::elbow_m, state.elbow) != 0) {
    throw std::runtime_error("getStateData(elbow_m) failed");
  }
  if (!all_finite(state.q)) {
    throw std::runtime_error("realtime joint state contains a non-finite value");
  }
  if (!std::isfinite(state.elbow)) {
    throw std::runtime_error("realtime elbow state contains a non-finite value");
  }
  return state;
}

class RealtimeCleanup {
 public:
  explicit RealtimeCleanup(rokae::xMateErProRobot &robot) : robot_(robot) {}
  RealtimeCleanup(const RealtimeCleanup &) = delete;
  RealtimeCleanup &operator=(const RealtimeCleanup &) = delete;

  ~RealtimeCleanup() { cleanup(); }

  void set_controller(std::shared_ptr<rokae::RtMotionControlCobot<7>> controller) {
    controller_ = std::move(controller);
  }
  void mark_rt_mode() { rt_mode_ = true; }
  void mark_state_receiving() { state_receiving_ = true; }
  void mark_servo_configured() { servo_configured_ = true; }
  void mark_move_started() { move_started_ = true; }

  void cleanup() noexcept {
    if (cleaned_) {
      return;
    }
    cleaned_ = true;
    if (controller_) {
      if (move_started_) {
        try {
          controller_->stopMove();
        } catch (const std::exception &exception) {
          std::cerr << "Cleanup warning: stopMove: " << exception.what() << '\n';
        } catch (...) {
          std::cerr << "Cleanup warning: stopMove threw an unknown exception\n";
        }
      }
      if (servo_configured_) {
        try {
          controller_->stopServoJoint();
        } catch (...) {
          std::cerr << "Cleanup warning: stopServoJoint failed\n";
        }
      }
    }
    if (state_receiving_) {
      try {
        robot_.stopReceiveRobotState();
      } catch (...) {
        std::cerr << "Cleanup warning: stopReceiveRobotState failed\n";
      }
    }
    controller_.reset();
    if (rt_mode_) {
      std::error_code ec;
      robot_.setMotionControlMode(rokae::MotionControlMode::NrtCommand, ec);
      if (ec) {
        std::cerr << "Cleanup warning: setMotionControlMode(NrtCommand): "
                  << ec.message() << '\n';
      }
    }
  }

 private:
  rokae::xMateErProRobot &robot_;
  std::shared_ptr<rokae::RtMotionControlCobot<7>> controller_;
  bool rt_mode_{false};
  bool state_receiving_{false};
  bool servo_configured_{false};
  bool move_started_{false};
  bool cleaned_{false};
};

std::optional<std::string> joint_limit_violation(const JointArray &q,
                                                 const SoftLimits &limits,
                                                 double margin_deg) {
  const double margin = margin_deg * kDegToRad;
  for (std::size_t i = 0; i < q.size(); ++i) {
    const double lower = limits[i][0] + margin;
    const double upper = limits[i][1] - margin;
    if (!(q[i] >= lower && q[i] <= upper)) {
      std::ostringstream message;
      message << "J" << i + 1 << '=' << q[i] * kRadToDeg
              << " deg is outside required [" << lower * kRadToDeg << ", "
              << upper * kRadToDeg << "] deg";
      return message.str();
    }
  }
  return std::nullopt;
}

const Candidate *find_candidate(const SolveResults &results, const std::string &name) {
  const auto found = std::find_if(results.candidates.begin(), results.candidates.end(),
                                  [&](const Candidate &candidate) {
                                    return candidate.name == name;
                                  });
  return found == results.candidates.end() ? nullptr : &*found;
}

void enforce_motion_safety(const JointArray &q_start, const SoftLimits &limits,
                           const SolveResults &predictions, const Config &cfg) {
  if (const auto violation =
          joint_limit_violation(q_start, limits, cfg.joint_margin_deg)) {
    throw std::runtime_error("motion refused: start joint margin check failed: " +
                             *violation);
  }

  const Candidate *predicted =
      find_candidate(predictions, "getJointPos/fk-elbow");
  if (predicted == nullptr) {
    throw std::runtime_error(
        "motion refused: getJointPos/fixed-elbow did not produce a target "
        "solution, so the commanded ServoL branch cannot be safety-checked");
  }
  if (const auto violation =
          joint_limit_violation(predicted->q, limits, cfg.joint_margin_deg)) {
    throw std::runtime_error("motion refused: predicted target joint margin check "
                             "failed: " + *violation);
  }
  const auto delta = joint_delta_deg(predicted->q, q_start);
  const double largest_delta = max_abs(delta);
  if (largest_delta > cfg.max_predicted_joint_delta_deg) {
    std::ostringstream message;
    message << "motion refused: predicted maximum joint change " << largest_delta
            << " deg exceeds --max-joint-delta-deg "
            << cfg.max_predicted_joint_delta_deg;
    throw std::runtime_error(message.str());
  }
  if (!std::isfinite(predicted->fk_position_error_mm) ||
      !std::isfinite(predicted->fk_rotation_error_deg) ||
      predicted->fk_position_error_mm > 0.5 ||
      predicted->fk_rotation_error_deg > 0.1) {
    std::ostringstream message;
    message << "motion refused: predicted IK FK residual is too large ("
            << predicted->fk_position_error_mm << " mm, "
            << predicted->fk_rotation_error_deg << " deg)";
    throw std::runtime_error(message.str());
  }
}

Transform make_motion_target(const Transform &start, const Config &cfg) {
  Transform target = start;
  target.translation() +=
      Eigen::Vector3d(cfg.dx_mm, cfg.dy_mm, cfg.dz_mm) * 0.001;
  const Eigen::Matrix3d delta_rotation =
      (Eigen::AngleAxisd(cfg.rz_deg * kDegToRad, Eigen::Vector3d::UnitZ()) *
       Eigen::AngleAxisd(cfg.ry_deg * kDegToRad, Eigen::Vector3d::UnitY()) *
       Eigen::AngleAxisd(cfg.rx_deg * kDegToRad, Eigen::Vector3d::UnitX()))
          .toRotationMatrix();
  target.linear() = delta_rotation * start.linear();
  return target;
}

double quintic(double u) {
  u = std::clamp(u, 0.0, 1.0);
  return u * u * u * (10.0 + u * (-15.0 + 6.0 * u));
}

Transform interpolate(const Transform &start, const Transform &target, double ratio) {
  const double s = quintic(ratio);
  Transform result = Transform::Identity();
  result.translation() =
      start.translation() + s * (target.translation() - start.translation());
  const Eigen::Quaterniond q_start(start.linear());
  const Eigen::Quaterniond q_target(target.linear());
  result.linear() = q_start.slerp(s, q_target).normalized().toRotationMatrix();
  return result;
}

void send_servol_trajectory(rokae::xMateErProRobot &robot,
                            const std::shared_ptr<rokae::RtMotionControlCobot<7>> &controller,
                            const Transform &start, const Transform &target,
                            double fixed_elbow, const Config &cfg,
                            RealtimeState &last_state) {
  const auto period = std::chrono::duration_cast<Clock::duration>(
      std::chrono::duration<double, std::milli>(cfg.period_ms));
  const int path_steps = static_cast<int>(std::ceil(
      cfg.duration_s * 1000.0 / cfg.period_ms));
  const int settle_steps = static_cast<int>(std::ceil(
      cfg.settle_s * 1000.0 / cfg.period_ms));

  auto next_tick = Clock::now();
  for (int step = 0; step <= path_steps; ++step) {
    if (g_stop_requested.load()) {
      throw std::runtime_error("motion interrupted by SIGINT/SIGTERM");
    }
    last_state = read_realtime_state(robot, std::chrono::milliseconds(1));
    const double ratio = static_cast<double>(step) /
                         static_cast<double>(std::max(path_steps, 1));
    rokae::CartesianPosition command;
    command.pos = transform_to_array(interpolate(start, target, ratio));
    command.hasElbow = true;
    command.elbow = fixed_elbow;
    controller->sendCommand(command);
    next_tick += period;
    std::this_thread::sleep_until(next_tick);
  }
  for (int step = 0; step < settle_steps; ++step) {
    if (g_stop_requested.load()) {
      throw std::runtime_error("motion interrupted by SIGINT/SIGTERM");
    }
    last_state = read_realtime_state(robot, std::chrono::milliseconds(1));
    rokae::CartesianPosition command;
    command.pos = transform_to_array(target);
    command.hasElbow = true;
    command.elbow = fixed_elbow;
    controller->sendCommand(command);
    next_tick += period;
    std::this_thread::sleep_until(next_tick);
  }
  last_state = read_realtime_state(robot, std::chrono::milliseconds(2));
}

int run_motion(const Config &cfg, rokae::xMateErProRobot &robot,
               rokae::xMateModel<7> &model) {
  std::error_code ec;
  const auto initial_operation_state = robot.operationState(ec);
  require_ok(ec, "operationState");
  std::cout << "Initial operationState enum="
            << static_cast<int>(initial_operation_state) << '\n';
  if (initial_operation_state != rokae::OperationState::idle &&
      initial_operation_state != rokae::OperationState::jog) {
    throw std::runtime_error(
        "motion refused: robot must be stationary (operationState idle or jog); got enum=" +
        std::to_string(static_cast<int>(initial_operation_state)) + ". "
        "Stop the arm driver, RL task, drag mode, and other realtime clients first");
  }
  ec.clear();
  const auto original_power = robot.powerState(ec);
  require_ok(ec, "powerState");
  ec.clear();
  const auto original_operate_mode = robot.operateMode(ec);
  require_ok(ec, "operateMode");

  SoftLimits soft_limits{};
  ec.clear();
  const bool soft_limits_enabled = robot.getSoftLimit(soft_limits, ec);
  require_ok(ec, "getSoftLimit");
  if (!soft_limits_enabled) {
    throw std::runtime_error(
        "motion refused: controller soft limits are disabled; this diagnostic will "
        "not substitute hard-coded limits");
  }
  for (std::size_t i = 0; i < soft_limits.size(); ++i) {
    if (!std::isfinite(soft_limits[i][0]) ||
        !std::isfinite(soft_limits[i][1]) ||
        soft_limits[i][0] >= soft_limits[i][1]) {
      throw std::runtime_error("motion refused: controller returned invalid soft limits "
                               "for J" + std::to_string(i + 1));
    }
  }

  const CoordinateContext coordinates = read_coordinate_context(robot);
  std::cout << "\nSERVOL MOTION MODE CONFIRMED\n"
            << "  Stop all arm/VR/RL processes before continuing; SDK realtime ownership "
               "must be exclusive.\n"
            << "  requested translation_mm=[" << cfg.dx_mm << ", " << cfg.dy_mm
            << ", " << cfg.dz_mm << "] rotation_deg=[" << cfg.rx_deg << ", "
            << cfg.ry_deg << ", " << cfg.rz_deg << "]\n"
            << "  duration=" << cfg.duration_s << " s settle=" << cfg.settle_s
            << " s period=" << cfg.period_ms << " ms\n"
            << "  original power enum=" << static_cast<int>(original_power)
            << " operate mode enum=" << static_cast<int>(original_operate_mode)
            << "\n  The target will be held, not automatically reversed. Power will not be "
               "turned off during cleanup.\n";

  RealtimeCleanup cleanup(robot);
  robot.setRtNetworkTolerance(20, ec);
  require_ok(ec, "setRtNetworkTolerance(20)");
  ec.clear();
  robot.setOperateMode(rokae::OperateMode::automatic, ec);
  require_ok(ec, "setOperateMode(automatic)");
  ec.clear();
  robot.setMotionControlMode(rokae::MotionControlMode::RtCommand, ec);
  require_ok(ec, "setMotionControlMode(RtCommand)");
  cleanup.mark_rt_mode();
  ec.clear();
  robot.setPowerState(true, ec);
  require_ok(ec, "setPowerState(true)");

  auto controller = robot.getRtMotionController().lock();
  if (!controller) {
    throw std::runtime_error("getRtMotionController returned an expired controller");
  }
  cleanup.set_controller(controller);
  robot.startReceiveRobotState(
      std::chrono::milliseconds(1),
      {rokae::RtSupportedFields::tcpPose_m,
       rokae::RtSupportedFields::jointPos_m,
       rokae::RtSupportedFields::elbow_m});
  cleanup.mark_state_receiving();
  while (robot.updateRobotState(Clock::duration::zero()) != 0U) {
  }
  const RealtimeState start_state =
      read_realtime_state(robot, std::chrono::milliseconds(2));
  const Transform start_base_T_end = array_to_transform(start_state.base_T_end);
  const Transform target_base_T_end = make_motion_target(start_base_T_end, cfg);
  const IkTarget start_target = make_target(start_base_T_end, coordinates);
  const IkTarget target = make_target(target_base_T_end, coordinates);

  ec.clear();
  const auto reported_flange =
      robot.cartPosture(rokae::CoordinateType::flangeInBase, ec);
  require_ok(ec, "cartPosture(flangeInBase) before motion");
  const Transform reported_base_T_end =
      cartesian_to_transform(reported_flange) * coordinates.flange_T_end;
  const double tcp_crosscheck_mm =
      position_error_mm(start_base_T_end, reported_base_T_end);
  const double tcp_crosscheck_deg =
      rotation_error_deg(start_base_T_end, reported_base_T_end);
  if (tcp_crosscheck_mm > 2.0 || tcp_crosscheck_deg > 0.5) {
    std::ostringstream message;
    message << "motion refused: realtime tcpPose_m and Toolset-derived TCP disagree by "
            << tcp_crosscheck_mm << " mm / " << tcp_crosscheck_deg
            << " deg. Check TCP/base/toolset semantics before moving";
    throw std::runtime_error(message.str());
  }

  print_coordinate_summary(coordinates, start_target.base_T_end,
                           start_target.base_T_flange);
  std::cout << "Start q_deg="
            << format_array(joints_to_degrees(start_state.q), 5) << '\n';
  const double fk_elbow =
      current_fk_elbow(model, start_state.q, coordinates.toolset);
  const double fixed_elbow = start_state.elbow;
  const double measured_elbow_j3_error_deg =
      std::abs(fixed_elbow - start_state.q[2]) * kRadToDeg;
  std::cout << "IK elbow probes: elbow_m=" << fixed_elbow * kRadToDeg
            << " deg, calcFk elbow=" << fk_elbow * kRadToDeg
            << " deg, current J3=" << start_state.q[2] * kRadToDeg
            << " deg, |elbow_m-J3|=" << measured_elbow_j3_error_deg
            << " deg\n";
  if (measured_elbow_j3_error_deg > 0.1) {
    throw std::runtime_error(
        "motion refused: AR elbow_m differs from current J3 by more than 0.1 deg");
  }

  SolveResults predictions = solve_candidates(
      model, target.end_in_reference, target.flange_in_base, target.flange_matrix,
      coordinates.toolset, fixed_elbow, start_state.q);
  const auto timings = benchmark_apis(
      model, target.end_in_reference, target.flange_in_base, target.flange_matrix,
      coordinates.toolset, fixed_elbow, start_state.q, cfg.warmup, cfg.samples);
  print_timings(timings, cfg.warmup);
  std::cout << "\nPre-motion public IK predictions:\n";
  print_candidates(predictions, start_state.q, "start joints (not ServoL result)");
  enforce_motion_safety(start_state.q, soft_limits, predictions, cfg);

  std::cout << "\nSafety checks passed. Starting bounded Cartesian ServoL stream...\n";
  controller->setServoJoint(cfg.period_ms / 1000.0, cfg.servo_lookahead_s,
                            cfg.servo_kp, ec);
  require_ok(ec, "setServoJoint");
  cleanup.mark_servo_configured();
  controller->startMove(rokae::RtControllerMode::cartesianPosition);
  cleanup.mark_move_started();
  rokae::CartesianPosition prime;
  prime.pos = start_state.base_T_end;
  prime.hasElbow = true;
  prime.elbow = fixed_elbow;
  controller->sendCommand(prime);

  RealtimeState final_state = start_state;
  send_servol_trajectory(robot, controller, start_base_T_end, target_base_T_end,
                         fixed_elbow, cfg, final_state);
  const Transform final_tcp = array_to_transform(final_state.base_T_end);
  cleanup.cleanup();

  std::cout << "\nServoL stream stopped and realtime mode cleaned up.\n"
            << "Measured final q_deg="
            << format_array(joints_to_degrees(final_state.q), 5) << '\n'
            << "Measured final elbow_deg=" << final_state.elbow * kRadToDeg
            << " commanded fixed elbow_deg=" << fixed_elbow * kRadToDeg
            << " elbow_error_deg="
            << std::abs(final_state.elbow - fixed_elbow) * kRadToDeg << '\n'
            << "Final TCP tracking error: position="
            << position_error_mm(final_tcp, target_base_T_end) << " mm rotation="
            << rotation_error_deg(final_tcp, target_base_T_end) << " deg\n";
  print_candidates(predictions, final_state.q, "measured post-ServoL joints");
  write_csv(cfg.csv_path, timings, predictions, final_state.q);
  std::cout << "\nInterpretation: the top-ranked public candidate is the closest observable "
               "match to ServoL's selected branch for this one start/target pair. It does "
               "not prove the controller uses that exact public function; repeat from "
               "several safe bent configurations and with translation-only/rotation-only "
               "targets.\n";
  return 0;
}

}  // namespace

int main(int argc, char **argv) {
  try {
    const Config cfg = parse_args(argc, argv);
    std::signal(SIGINT, signal_handler);
    std::signal(SIGTERM, signal_handler);

    std::cout << "SDK source root: src/xCoreSDK-v0.7.1.ar_5\n"
              << "SDK runtime version: " << rokae::xMateErProRobot::sdkVersion()
              << "\nConnecting to robot " << cfg.robot_ip << " via local "
              << cfg.local_ip << "...\n";
    rokae::xMateErProRobot robot(cfg.robot_ip, cfg.local_ip);
    std::error_code ec;
    const auto info = robot.robotInfo(ec);
    require_ok(ec, "robotInfo");
    std::cout << "Connected robot type: " << info.type << '\n';
    auto model = robot.model();

    if (cfg.mode == RunMode::read_only) {
      return run_read_only(cfg, robot, model);
    }
    return run_motion(cfg, robot, model);
  } catch (const std::invalid_argument &exception) {
    std::cerr << "Argument error: " << exception.what() << '\n';
    return 2;
  } catch (const rokae::Exception &exception) {
    std::cerr << "ROKAE SDK error: " << exception.what() << '\n';
    return 1;
  } catch (const std::exception &exception) {
    std::cerr << "Error: " << exception.what() << '\n';
    return g_stop_requested.load() ? 130 : 1;
  }
}
