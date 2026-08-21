/*
 * SE(3) Cartesian Online Path Planner
 *
 * 功能：
 *   1. 输入笛卡尔起点 A 和终点 B：x/y/z + quaternion。
 *   2. 不指定 A -> B 的固定总时间。
 *   3. 每调用一次 next()，返回一个控制周期对应的中间笛卡尔位姿。
 *   4. 位置严格沿 A -> B 直线。
 *   5. 姿态使用四元数 SLERP，并选择最短旋转路径。
 *   6. 平移与旋转共用同一个归一化进度 s，因此同步到达 B。
 *   7. 使用速度、等效加速度和等效 jerk 限制逐步推进。
 *
 * 图片中使用的参数：
 *   - 最大 TCP 线速度：7000 mm/s
 *   - 最大 TCP 旋转速度：500 deg/s
 *   - 加速度上升时间：0.09 s
 *   - 到位停止阶段加速度上升时间：0.17 s
 *   - 速度平滑系数：1.0
 *
 * 注意：
 *   1. 图片没有提供 TCP 最大加速度和 TCP 最大 jerk。
 *      本文件使用以下工程等效映射：
 *
 *          a_max = v_max / acceleration_rise_time
 *          j_max = a_max / acceleration_rise_time
 *
 *      这不是机器人控制器内部算法的精确复刻。
 *
 *   2. 图片中的各关节最大加速度、关节最大 jerk、关节柔性系数，
 *      不能直接当作 TCP 笛卡尔参数使用，因此没有放进本规划器。
 *
 *   3. 本规划器只输出 SE(3) 笛卡尔路径。
 *      - 如果机器人有实时笛卡尔伺服接口，可以直接发送输出位姿。
 *      - 如果机器人只接收关节角，需要在输出后增加 IK。
 *
 *   4. 单位：
 *      - 位置：mm
 *      - 线速度：mm/s
 *      - 四元数：qx, qy, qz, qw
 *      - 内部角度：rad
 *
 * 编译演示程序：
 *
 *   g++ -std=c++17 -O2 se3_cartesian_path_planner.cpp \
 *       -DSE3_CARTESIAN_PATH_PLANNER_DEMO -o se3_demo
 *
 *   ./se3_demo
 */

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <iomanip>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <vector>

namespace se3_planner
{

constexpr double kPi = 3.14159265358979323846;
constexpr double kDegToRad = kPi / 180.0;
constexpr double kRadToDeg = 180.0 / kPi;
constexpr double kEpsilon = 1e-12;

// ============================================================================
// 基本三维向量
// ============================================================================

struct Vector3
{
  double x{0.0};
  double y{0.0};
  double z{0.0};

  Vector3 operator+(const Vector3& other) const
  {
    return {x + other.x, y + other.y, z + other.z};
  }

  Vector3 operator-(const Vector3& other) const
  {
    return {x - other.x, y - other.y, z - other.z};
  }

  Vector3 operator*(double scalar) const
  {
    return {x * scalar, y * scalar, z * scalar};
  }

  double squaredNorm() const
  {
    return x * x + y * y + z * z;
  }

  double norm() const
  {
    return std::sqrt(squaredNorm());
  }

  bool isFinite() const
  {
    return
      std::isfinite(x) &&
      std::isfinite(y) &&
      std::isfinite(z);
  }
};

// ============================================================================
// 四元数
// 存储顺序：qx, qy, qz, qw
// ============================================================================

struct Quaternion
{
  double x{0.0};
  double y{0.0};
  double z{0.0};
  double w{1.0};

  bool isFinite() const
  {
    return
      std::isfinite(x) &&
      std::isfinite(y) &&
      std::isfinite(z) &&
      std::isfinite(w);
  }

  double squaredNorm() const
  {
    return x * x + y * y + z * z + w * w;
  }

  double norm() const
  {
    return std::sqrt(squaredNorm());
  }

  Quaternion normalized() const
  {
    const double quaternion_norm = norm();

    if (!isFinite() || quaternion_norm < kEpsilon) {
      throw std::invalid_argument("Quaternion is invalid or has zero norm.");
    }

    return {
      x / quaternion_norm,
      y / quaternion_norm,
      z / quaternion_norm,
      w / quaternion_norm
    };
  }

  Quaternion operator-() const
  {
    return {-x, -y, -z, -w};
  }

  Quaternion operator+(const Quaternion& other) const
  {
    return {
      x + other.x,
      y + other.y,
      z + other.z,
      w + other.w
    };
  }

  Quaternion operator*(double scalar) const
  {
    return {
      x * scalar,
      y * scalar,
      z * scalar,
      w * scalar
    };
  }

  Quaternion operator*(const Quaternion& other) const
  {
    // Hamilton product.
    return {
      w * other.x + x * other.w + y * other.z - z * other.y,
      w * other.y - x * other.z + y * other.w + z * other.x,
      w * other.z + x * other.y - y * other.x + z * other.w,
      w * other.w - x * other.x - y * other.y - z * other.z
    };
  }

  static double dot(
    const Quaternion& first,
    const Quaternion& second)
  {
    return
      first.x * second.x +
      first.y * second.y +
      first.z * second.z +
      first.w * second.w;
  }

  /**
   * @brief 四元数最短路径球面线性插值。
   */
  static Quaternion slerp(
    const Quaternion& input_from,
    const Quaternion& input_to,
    double progress)
  {
    const double t = std::clamp(progress, 0.0, 1.0);

    Quaternion from = input_from.normalized();
    Quaternion to = input_to.normalized();

    double cosine = dot(from, to);

    // q 和 -q 表示同一姿态。
    // 令 dot >= 0，保证选择不超过 pi 的最短旋转。
    if (cosine < 0.0) {
      to = -to;
      cosine = -cosine;
    }

    cosine = std::clamp(cosine, -1.0, 1.0);

    // 两个四元数非常接近时，线性插值更稳定。
    if (cosine > 0.9995) {
      return (
        from * (1.0 - t) +
        to * t
      ).normalized();
    }

    const double theta = std::acos(cosine);
    const double sine_theta = std::sin(theta);

    if (std::abs(sine_theta) < kEpsilon) {
      return from;
    }

    const double from_weight =
      std::sin((1.0 - t) * theta) / sine_theta;

    const double to_weight =
      std::sin(t * theta) / sine_theta;

    return (
      from * from_weight +
      to * to_weight
    ).normalized();
  }

  /**
   * @brief 两个姿态间的最短旋转角，范围 [0, pi]。
   */
  static double angularDistance(
    const Quaternion& input_first,
    const Quaternion& input_second)
  {
    const Quaternion first = input_first.normalized();
    const Quaternion second = input_second.normalized();

    const double cosine = std::clamp(
      std::abs(dot(first, second)),
      0.0,
      1.0);

    return 2.0 * std::acos(cosine);
  }

  /**
   * @brief 由 ZYX 欧拉角构造四元数。
   *
   * 旋转顺序：
   *
   *     R = Rz(yaw) * Ry(pitch) * Rx(roll)
   */
  static Quaternion fromRPYRadians(
    double roll,
    double pitch,
    double yaw)
  {
    const double half_roll = 0.5 * roll;
    const double half_pitch = 0.5 * pitch;
    const double half_yaw = 0.5 * yaw;

    const Quaternion qx{
      std::sin(half_roll),
      0.0,
      0.0,
      std::cos(half_roll)
    };

    const Quaternion qy{
      0.0,
      std::sin(half_pitch),
      0.0,
      std::cos(half_pitch)
    };

    const Quaternion qz{
      0.0,
      0.0,
      std::sin(half_yaw),
      std::cos(half_yaw)
    };

    return (qz * qy * qx).normalized();
  }

  static Quaternion fromRPYDegrees(
    double roll_deg,
    double pitch_deg,
    double yaw_deg)
  {
    return fromRPYRadians(
      roll_deg * kDegToRad,
      pitch_deg * kDegToRad,
      yaw_deg * kDegToRad);
  }
};

// ============================================================================
// 笛卡尔位姿：xyz + quaternion
// ============================================================================

struct CartesianPose
{
  double x_mm{0.0};
  double y_mm{0.0};
  double z_mm{0.0};

  double qx{0.0};
  double qy{0.0};
  double qz{0.0};
  double qw{1.0};

  Vector3 position() const
  {
    return {x_mm, y_mm, z_mm};
  }

  Quaternion orientation() const
  {
    return {qx, qy, qz, qw};
  }

  bool isFinite() const
  {
    return
      position().isFinite() &&
      orientation().isFinite();
  }

  CartesianPose normalized() const
  {
    if (!isFinite()) {
      throw std::invalid_argument("Cartesian pose contains NaN or infinity.");
    }

    const Quaternion q = orientation().normalized();

    return {
      x_mm,
      y_mm,
      z_mm,
      q.x,
      q.y,
      q.z,
      q.w
    };
  }

  static CartesianPose fromXYZRPYDegrees(
    double x_mm,
    double y_mm,
    double z_mm,
    double roll_deg,
    double pitch_deg,
    double yaw_deg)
  {
    const Quaternion q = Quaternion::fromRPYDegrees(
      roll_deg,
      pitch_deg,
      yaw_deg);

    return {
      x_mm,
      y_mm,
      z_mm,
      q.x,
      q.y,
      q.z,
      q.w
    };
  }
};

// ============================================================================
// SE(3) 在线路径规划器
// ============================================================================

class SE3CartesianPathPlanner
{
public:
  struct Config
  {
    // ---------------- 图片中的控制器参数 ----------------

    // 最大 TCP 线速度：7000 mm/s。
    double controller_max_tcp_linear_speed_mm_s{7000.0};

    // 最大 TCP 旋转速度：500 deg/s。
    double controller_max_tcp_angular_speed_deg_s{500.0};

    // 加速度上升时间：0.09 s。
    double acceleration_rise_time_s{0.09};

    // 到位停止阶段加速度上升时间：0.17 s。
    double stop_acceleration_rise_time_s{0.17};

    // 图片中的速度平滑系数，范围 [1, 10]。
    // 本实现将其作为加减速时间倍率。
    double speed_smoothing_factor{1.0};

    // ---------------- 用户运行参数 ----------------

    // 每调用一次 next() 所对应的控制周期。
    double period_s{0.008};

    // 图片给的是控制器硬上限，实际运行需要乘速度比例。
    //
    // 默认：
    //   7000 * 0.01 = 70 mm/s
    double linear_speed_ratio{0.01};

    // 默认：
    //   500 * 0.02 = 10 deg/s
    double angular_speed_ratio{0.02};

    // 到达阈值。
    double position_tolerance_mm{0.10};
    double orientation_tolerance_deg{0.10};
  };

  struct Point
  {
    CartesianPose pose;

    // 路径归一化进度 [0, 1]。
    double progress{0.0};

    // 当前笛卡尔运动状态。
    double linear_speed_mm_s{0.0};
    double linear_acceleration_mm_s2{0.0};
    double angular_speed_deg_s{0.0};
    double angular_acceleration_deg_s2{0.0};

    // true 表示该点是终点 B。
    bool reached{false};
  };

  SE3CartesianPathPlanner()
  : SE3CartesianPathPlanner(Config{})
  {
  }

  explicit SE3CartesianPathPlanner(
    const Config& input_config)
  : config_(sanitizeConfig(input_config))
  {
  }

  /**
   * @brief 设置 A -> B 路径。
   *
   * 调用后：
   *   - 第一次 next() 返回 A；
   *   - 后续每次 next() 返回一个新中间点；
   *   - 返回 B 后，再调用 next() 返回 false。
   */
  bool setPath(
    const CartesianPose& input_start,
    const CartesianPose& input_target)
  {
    try {
      start_pose_ = input_start.normalized();
      target_pose_ = input_target.normalized();
    } catch (const std::exception&) {
      has_path_ = false;
      return false;
    }

    const Vector3 start_position =
      start_pose_.position();

    const Vector3 target_position =
      target_pose_.position();

    position_delta_ =
      target_position - start_position;

    total_distance_mm_ =
      position_delta_.norm();

    start_orientation_ =
      start_pose_.orientation().normalized();

    target_orientation_ =
      target_pose_.orientation().normalized();

    // 提前固定四元数符号，后续全部沿最短旋转路径插值。
    if (
      Quaternion::dot(
        start_orientation_,
        target_orientation_) < 0.0)
    {
      target_orientation_ =
        -target_orientation_;

      target_pose_.qx = target_orientation_.x;
      target_pose_.qy = target_orientation_.y;
      target_pose_.qz = target_orientation_.z;
      target_pose_.qw = target_orientation_.w;
    }

    total_rotation_angle_rad_ =
      Quaternion::angularDistance(
        start_orientation_,
        target_orientation_);

    calculateNormalizedLimits();

    progress_ = 0.0;
    progress_speed_ = 0.0;
    progress_acceleration_ = 0.0;

    first_point_pending_ = true;
    final_point_emitted_ = false;
    has_path_ = true;

    return true;
  }

  /**
   * @brief 返回下一个笛卡尔路径点。
   *
   * @return
   *   true：成功返回一个点；
   *   false：没有有效路径，或者终点已经返回过。
   */
  bool next(Point& output)
  {
    if (!has_path_ || final_point_emitted_) {
      return false;
    }

    // 第一次直接返回 A，便于调用端明确获得完整路径起点。
    if (first_point_pending_) {
      first_point_pending_ = false;

      output = makePoint(0.0);

      if (isZeroLengthPath()) {
        output.pose = target_pose_;
        output.progress = 1.0;
        output.reached = true;
        final_point_emitted_ = true;
      }

      return true;
    }

    advanceProgress();

    output = makePoint(progress_);

    if (progress_ >= 1.0 - kEpsilon) {
      output.pose = target_pose_;
      output.progress = 1.0;
      output.linear_speed_mm_s = 0.0;
      output.linear_acceleration_mm_s2 = 0.0;
      output.angular_speed_deg_s = 0.0;
      output.angular_acceleration_deg_s2 = 0.0;
      output.reached = true;

      final_point_emitted_ = true;
    }

    return true;
  }

  /**
   * @brief 只返回位姿，不返回速度等附加状态。
   */
  bool nextPose(CartesianPose& output_pose)
  {
    Point point;

    if (!next(point)) {
      return false;
    }

    output_pose = point.pose;
    return true;
  }

  /**
   * @brief 一次性生成全部路径点。
   *
   * 实时伺服优先使用 next()；
   * 离线检查或打印时可以使用该函数。
   */
  std::vector<Point> generateAll(
    std::size_t maximum_points = 1000000)
  {
    if (!has_path_) {
      return {};
    }

    // 从路径头重新开始生成。
    progress_ = 0.0;
    progress_speed_ = 0.0;
    progress_acceleration_ = 0.0;
    first_point_pending_ = true;
    final_point_emitted_ = false;

    std::vector<Point> points;
    points.reserve(1024);

    Point point;

    while (points.size() < maximum_points && next(point)) {
      points.push_back(point);
    }

    if (!points.empty() && !points.back().reached) {
      throw std::runtime_error(
        "Maximum point count reached before target pose.");
    }

    return points;
  }

  bool hasPath() const
  {
    return has_path_;
  }

  bool isFinished() const
  {
    return final_point_emitted_;
  }

  double getProgress() const
  {
    return progress_;
  }

  double getTotalDistanceMm() const
  {
    return total_distance_mm_;
  }

  double getTotalRotationDeg() const
  {
    return total_rotation_angle_rad_ * kRadToDeg;
  }

private:
  struct NormalizedLimits
  {
    // s 的单位是无量纲，因此：
    //   max_speed        单位 1/s
    //   max_acceleration 单位 1/s^2
    //   max_jerk         单位 1/s^3
    double max_speed{0.0};
    double max_acceleration_up{0.0};
    double max_acceleration_stop{0.0};
    double max_jerk_up{0.0};
    double max_jerk_stop{0.0};

    double acceleration_rise_time_s{0.0};
    double stop_rise_time_s{0.0};
  };

  static Config sanitizeConfig(
    Config config)
  {
    config.controller_max_tcp_linear_speed_mm_s =
      sanitizePositive(
        config.controller_max_tcp_linear_speed_mm_s,
        7000.0);

    config.controller_max_tcp_angular_speed_deg_s =
      sanitizePositive(
        config.controller_max_tcp_angular_speed_deg_s,
        500.0);

    config.acceleration_rise_time_s =
      sanitizePositive(
        config.acceleration_rise_time_s,
        0.09);

    config.stop_acceleration_rise_time_s =
      sanitizePositive(
        config.stop_acceleration_rise_time_s,
        0.17);

    // 图片中说明：停止阶段上升时间只有大于等于普通上升时间时生效。
    config.stop_acceleration_rise_time_s =
      std::max(
        config.stop_acceleration_rise_time_s,
        config.acceleration_rise_time_s);

    config.speed_smoothing_factor =
      std::clamp(
        sanitizePositive(
          config.speed_smoothing_factor,
          1.0),
        1.0,
        10.0);

    config.period_s =
      sanitizePositive(
        config.period_s,
        0.008);

    config.linear_speed_ratio =
      std::clamp(
        sanitizePositive(
          config.linear_speed_ratio,
          0.01),
        1e-5,
        1.0);

    config.angular_speed_ratio =
      std::clamp(
        sanitizePositive(
          config.angular_speed_ratio,
          0.02),
        1e-5,
        1.0);

    config.position_tolerance_mm =
      sanitizePositive(
        config.position_tolerance_mm,
        0.10);

    config.orientation_tolerance_deg =
      sanitizePositive(
        config.orientation_tolerance_deg,
        0.10);

    return config;
  }

  static double sanitizePositive(
    double value,
    double fallback)
  {
    return
      std::isfinite(value) && value > 0.0
      ? value
      : fallback;
  }

  static double finiteMinimum(
    double first,
    double second)
  {
    const bool first_valid =
      std::isfinite(first) && first > 0.0;

    const bool second_valid =
      std::isfinite(second) && second > 0.0;

    if (first_valid && second_valid) {
      return std::min(first, second);
    }

    if (first_valid) {
      return first;
    }

    if (second_valid) {
      return second;
    }

    return 0.0;
  }

  bool isZeroLengthPath() const
  {
    return
      total_distance_mm_ <= config_.position_tolerance_mm &&
      total_rotation_angle_rad_ <=
        config_.orientation_tolerance_deg * kDegToRad;
  }

  void calculateNormalizedLimits()
  {
    const double smoothing =
      config_.speed_smoothing_factor;

    const double acceleration_rise_time_s =
      config_.acceleration_rise_time_s *
      smoothing;

    const double stop_rise_time_s =
      config_.stop_acceleration_rise_time_s *
      smoothing;

    const double max_linear_speed_mm_s =
      config_.controller_max_tcp_linear_speed_mm_s *
      config_.linear_speed_ratio;

    const double max_angular_speed_rad_s =
      config_.controller_max_tcp_angular_speed_deg_s *
      config_.angular_speed_ratio *
      kDegToRad;

    // 图片未给 TCP 加速度和 jerk，使用等效推导。
    const double max_linear_acceleration_up_mm_s2 =
      max_linear_speed_mm_s /
      acceleration_rise_time_s;

    const double max_linear_acceleration_stop_mm_s2 =
      max_linear_speed_mm_s /
      stop_rise_time_s;

    const double max_linear_jerk_up_mm_s3 =
      max_linear_acceleration_up_mm_s2 /
      acceleration_rise_time_s;

    const double max_linear_jerk_stop_mm_s3 =
      max_linear_acceleration_stop_mm_s2 /
      stop_rise_time_s;

    const double max_angular_acceleration_up_rad_s2 =
      max_angular_speed_rad_s /
      acceleration_rise_time_s;

    const double max_angular_acceleration_stop_rad_s2 =
      max_angular_speed_rad_s /
      stop_rise_time_s;

    const double max_angular_jerk_up_rad_s3 =
      max_angular_acceleration_up_rad_s2 /
      acceleration_rise_time_s;

    const double max_angular_jerk_stop_rad_s3 =
      max_angular_acceleration_stop_rad_s2 /
      stop_rise_time_s;

    const double infinity =
      std::numeric_limits<double>::infinity();

    // 使用统一进度 s：
    //
    //   |p_dot|     = distance * s_dot
    //   |omega|     = angle    * s_dot
    //   |p_ddot|    = distance * s_ddot
    //   |alpha|     = angle    * s_ddot
    //
    // 因此把平移和旋转限制都换算到 s 空间，并取更严格的一方。
    const double progress_speed_from_translation =
      total_distance_mm_ > kEpsilon
      ? max_linear_speed_mm_s / total_distance_mm_
      : infinity;

    const double progress_speed_from_rotation =
      total_rotation_angle_rad_ > kEpsilon
      ? max_angular_speed_rad_s / total_rotation_angle_rad_
      : infinity;

    const double progress_acceleration_up_from_translation =
      total_distance_mm_ > kEpsilon
      ? max_linear_acceleration_up_mm_s2 / total_distance_mm_
      : infinity;

    const double progress_acceleration_up_from_rotation =
      total_rotation_angle_rad_ > kEpsilon
      ? max_angular_acceleration_up_rad_s2 /
        total_rotation_angle_rad_
      : infinity;

    const double progress_acceleration_stop_from_translation =
      total_distance_mm_ > kEpsilon
      ? max_linear_acceleration_stop_mm_s2 / total_distance_mm_
      : infinity;

    const double progress_acceleration_stop_from_rotation =
      total_rotation_angle_rad_ > kEpsilon
      ? max_angular_acceleration_stop_rad_s2 /
        total_rotation_angle_rad_
      : infinity;

    const double progress_jerk_up_from_translation =
      total_distance_mm_ > kEpsilon
      ? max_linear_jerk_up_mm_s3 / total_distance_mm_
      : infinity;

    const double progress_jerk_up_from_rotation =
      total_rotation_angle_rad_ > kEpsilon
      ? max_angular_jerk_up_rad_s3 /
        total_rotation_angle_rad_
      : infinity;

    const double progress_jerk_stop_from_translation =
      total_distance_mm_ > kEpsilon
      ? max_linear_jerk_stop_mm_s3 / total_distance_mm_
      : infinity;

    const double progress_jerk_stop_from_rotation =
      total_rotation_angle_rad_ > kEpsilon
      ? max_angular_jerk_stop_rad_s3 /
        total_rotation_angle_rad_
      : infinity;

    limits_.max_speed = finiteMinimum(
      progress_speed_from_translation,
      progress_speed_from_rotation);

    limits_.max_acceleration_up = finiteMinimum(
      progress_acceleration_up_from_translation,
      progress_acceleration_up_from_rotation);

    limits_.max_acceleration_stop = finiteMinimum(
      progress_acceleration_stop_from_translation,
      progress_acceleration_stop_from_rotation);

    limits_.max_jerk_up = finiteMinimum(
      progress_jerk_up_from_translation,
      progress_jerk_up_from_rotation);

    limits_.max_jerk_stop = finiteMinimum(
      progress_jerk_stop_from_translation,
      progress_jerk_stop_from_rotation);

    limits_.acceleration_rise_time_s =
      acceleration_rise_time_s;

    limits_.stop_rise_time_s =
      stop_rise_time_s;

    if (
      !isZeroLengthPath() &&
      (
        limits_.max_speed <= 0.0 ||
        limits_.max_acceleration_up <= 0.0 ||
        limits_.max_acceleration_stop <= 0.0 ||
        limits_.max_jerk_up <= 0.0 ||
        limits_.max_jerk_stop <= 0.0
      ))
    {
      throw std::runtime_error(
        "Failed to derive valid normalized motion limits.");
    }

    // 两个物理条件都必须满足，因此取更严格的归一化误差阈值。
    const double progress_tolerance_from_translation =
      total_distance_mm_ > kEpsilon
      ? config_.position_tolerance_mm / total_distance_mm_
      : infinity;

    const double progress_tolerance_from_rotation =
      total_rotation_angle_rad_ > kEpsilon
      ? (
          config_.orientation_tolerance_deg *
          kDegToRad /
          total_rotation_angle_rad_
        )
      : infinity;

    progress_tolerance_ = finiteMinimum(
      progress_tolerance_from_translation,
      progress_tolerance_from_rotation);

    progress_tolerance_ =
      std::clamp(
        progress_tolerance_,
        1e-10,
        1.0);
  }

  /**
   * @brief 每周期推进标量进度 s。
   */
  void advanceProgress()
  {
    if (progress_ >= 1.0 - kEpsilon) {
      progress_ = 1.0;
      progress_speed_ = 0.0;
      progress_acceleration_ = 0.0;
      return;
    }

    const double dt = config_.period_s;
    const double remaining =
      std::max(0.0, 1.0 - progress_);

    const double speed_tolerance =
      std::max(
        limits_.max_speed * 1e-3,
        1e-9);

    const double acceleration_tolerance =
      std::max(
        limits_.max_acceleration_stop * 1e-3,
        1e-9);

    if (
      remaining <= progress_tolerance_ &&
      progress_speed_ <= speed_tolerance &&
      std::abs(progress_acceleration_) <=
        acceleration_tolerance)
    {
      progress_ = 1.0;
      progress_speed_ = 0.0;
      progress_acceleration_ = 0.0;
      return;
    }

    // 基于剩余距离的制动速度。
    const double speed_by_braking_distance =
      std::sqrt(
        std::max(
          0.0,
          2.0 *
          limits_.max_acceleration_stop *
          remaining));

    // 使用图片中的停止阶段上升时间提前减速，
    // 给 jerk 限制留出减速度建立时间。
    const double speed_by_stop_time =
      remaining /
      std::max(
        limits_.stop_rise_time_s,
        dt);

    const double desired_speed =
      std::min(
        limits_.max_speed,
        std::min(
          speed_by_braking_distance,
          speed_by_stop_time));

    double desired_acceleration =
      (desired_speed - progress_speed_) / dt;

    desired_acceleration =
      std::clamp(
        desired_acceleration,
        -limits_.max_acceleration_stop,
        limits_.max_acceleration_up);

    // 当期望加速度比当前加速度更小时，进入减速/收加速度阶段，
    // 使用停止阶段的 jerk 限制。
    const bool reducing_acceleration =
      desired_acceleration <
      progress_acceleration_;

    const double jerk_limit =
      reducing_acceleration
      ? limits_.max_jerk_stop
      : limits_.max_jerk_up;

    const double max_acceleration_change =
      jerk_limit * dt;

    progress_acceleration_ +=
      std::clamp(
        desired_acceleration -
        progress_acceleration_,
        -max_acceleration_change,
        max_acceleration_change);

    progress_acceleration_ =
      std::clamp(
        progress_acceleration_,
        -limits_.max_acceleration_stop,
        limits_.max_acceleration_up);

    const double previous_speed =
      progress_speed_;

    progress_speed_ +=
      progress_acceleration_ * dt;

    progress_speed_ =
      std::clamp(
        progress_speed_,
        0.0,
        limits_.max_speed);

    // 梯形积分得到本周期进度增量。
    double progress_step =
      0.5 *
      (previous_speed + progress_speed_) *
      dt;

    if (
      !std::isfinite(progress_step) ||
      progress_step < 0.0)
    {
      throw std::runtime_error(
        "Invalid progress step.");
    }

    // 禁止越过目标。
    if (progress_step >= remaining) {
      progress_ = 1.0;
      progress_speed_ = 0.0;
      progress_acceleration_ = 0.0;
      return;
    }

    progress_ += progress_step;
    progress_ =
      std::clamp(progress_, 0.0, 1.0);
  }

  Point makePoint(
    double input_progress) const
  {
    const double progress =
      std::clamp(input_progress, 0.0, 1.0);

    const Vector3 start_position =
      start_pose_.position();

    const Vector3 current_position =
      start_position +
      position_delta_ * progress;

    const Quaternion current_orientation =
      Quaternion::slerp(
        start_orientation_,
        target_orientation_,
        progress);

    Point point;

    point.pose = {
      current_position.x,
      current_position.y,
      current_position.z,
      current_orientation.x,
      current_orientation.y,
      current_orientation.z,
      current_orientation.w
    };

    point.progress = progress;

    point.linear_speed_mm_s =
      progress_speed_ *
      total_distance_mm_;

    point.linear_acceleration_mm_s2 =
      progress_acceleration_ *
      total_distance_mm_;

    point.angular_speed_deg_s =
      progress_speed_ *
      total_rotation_angle_rad_ *
      kRadToDeg;

    point.angular_acceleration_deg_s2 =
      progress_acceleration_ *
      total_rotation_angle_rad_ *
      kRadToDeg;

    point.reached =
      progress >= 1.0 - kEpsilon;

    return point;
  }

private:
  Config config_;
  NormalizedLimits limits_;

  CartesianPose start_pose_;
  CartesianPose target_pose_;

  Vector3 position_delta_;

  Quaternion start_orientation_;
  Quaternion target_orientation_;

  double total_distance_mm_{0.0};
  double total_rotation_angle_rad_{0.0};

  double progress_{0.0};
  double progress_speed_{0.0};
  double progress_acceleration_{0.0};
  double progress_tolerance_{1e-8};

  bool first_point_pending_{false};
  bool final_point_emitted_{false};
  bool has_path_{false};
};

}  // namespace se3_planner

// ============================================================================
// 可选演示 main
//
// 只有定义 SE3_CARTESIAN_PATH_PLANNER_DEMO 时才会编译。
// ============================================================================

#ifdef SE3_CARTESIAN_PATH_PLANNER_DEMO

int main()
{
  using se3_planner::CartesianPose;
  using se3_planner::SE3CartesianPathPlanner;

  SE3CartesianPathPlanner::Config config;

  // 图片中的参数。
  config.controller_max_tcp_linear_speed_mm_s = 7000.0;
  config.controller_max_tcp_angular_speed_deg_s = 500.0;
  config.acceleration_rise_time_s = 0.09;
  config.stop_acceleration_rise_time_s = 0.17;
  config.speed_smoothing_factor = 1.0;

  // 你的控制周期。
  config.period_s = 0.008;

  // 真机首次建议使用保守速度比例。
  config.linear_speed_ratio = 0.01;   // 70 mm/s
  config.angular_speed_ratio = 0.02;  // 10 deg/s

  SE3CartesianPathPlanner planner(config);

  // A：xyz(mm) + RPY(deg)。
  const CartesianPose pose_a =
    CartesianPose::fromXYZRPYDegrees(
      300.0,
      0.0,
      500.0,
      0.0,
      0.0,
      0.0);

  // B：xyz(mm) + RPY(deg)。
  const CartesianPose pose_b =
    CartesianPose::fromXYZRPYDegrees(
      400.0,
      50.0,
      550.0,
      0.0,
      0.0,
      20.0);

  if (!planner.setPath(pose_a, pose_b)) {
    std::cerr << "Failed to set SE(3) path.\n";
    return 1;
  }

  std::cout
    << "distance_mm="
    << planner.getTotalDistanceMm()
    << ", rotation_deg="
    << planner.getTotalRotationDeg()
    << '\n';

  std::cout
    << "index,progress,"
    << "x_mm,y_mm,z_mm,"
    << "qx,qy,qz,qw,"
    << "linear_speed_mm_s,"
    << "angular_speed_deg_s,"
    << "reached\n";

  SE3CartesianPathPlanner::Point point;
  std::size_t index = 0;

  while (planner.next(point)) {
    std::cout
      << index++ << ','
      << std::fixed << std::setprecision(8)
      << point.progress << ','
      << point.pose.x_mm << ','
      << point.pose.y_mm << ','
      << point.pose.z_mm << ','
      << point.pose.qx << ','
      << point.pose.qy << ','
      << point.pose.qz << ','
      << point.pose.qw << ','
      << point.linear_speed_mm_s << ','
      << point.angular_speed_deg_s << ','
      << (point.reached ? 1 : 0)
      << '\n';

    // 实机中把这一点直接发送到实时笛卡尔伺服接口：
    //
    // robot.servoCartesian(
    //   point.pose.x_mm,
    //   point.pose.y_mm,
    //   point.pose.z_mm,
    //   point.pose.qx,
    //   point.pose.qy,
    //   point.pose.qz,
    //   point.pose.qw);
    //
    // 并保证相邻两次 next() 的真实调用间隔为 config.period_s。
  }

  return 0;
}

#endif
