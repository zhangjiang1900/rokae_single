/*
 * Online SE(3) Cartesian command filter.
 *
 * This planner intentionally follows ArmVelPlanner's update semantics:
 *   - reset() once from the current commanded/feedback pose;
 *   - update() once per control period with the latest target pose;
 *   - retain velocity and acceleration state when the target changes;
 *   - return one bounded Cartesian command for the current period.
 *
 * Translation is filtered in millimetres. Rotation is filtered on SO(3)
 * using a shortest-path quaternion error and world-frame angular velocity.
 */

#pragma once

#include <algorithm>
#include <cmath>
#include <limits>

namespace se3_online_filter
{

constexpr double kPi = 3.14159265358979323846;
constexpr double kDegToRad = kPi / 180.0;
constexpr double kRadToDeg = 180.0 / kPi;
constexpr double kEpsilon = 1e-12;

struct Vector3
{
  double x{0.0};
  double y{0.0};
  double z{0.0};

  Vector3 operator+(const Vector3 &other) const
  {
    return {x + other.x, y + other.y, z + other.z};
  }

  Vector3 operator-(const Vector3 &other) const
  {
    return {x - other.x, y - other.y, z - other.z};
  }

  Vector3 operator*(double scalar) const
  {
    return {x * scalar, y * scalar, z * scalar};
  }

  Vector3 &operator+=(const Vector3 &other)
  {
    x += other.x;
    y += other.y;
    z += other.z;
    return *this;
  }

  double dot(const Vector3 &other) const
  {
    return x * other.x + y * other.y + z * other.z;
  }

  double squaredNorm() const
  {
    return dot(*this);
  }

  double norm() const
  {
    return std::sqrt(squaredNorm());
  }

  bool isFinite() const
  {
    return std::isfinite(x) && std::isfinite(y) && std::isfinite(z);
  }
};

struct Quaternion
{
  // Storage order is qx, qy, qz, qw.
  double x{0.0};
  double y{0.0};
  double z{0.0};
  double w{1.0};

  bool isFinite() const
  {
    return std::isfinite(x) && std::isfinite(y) &&
           std::isfinite(z) && std::isfinite(w);
  }

  double squaredNorm() const
  {
    return x * x + y * y + z * z + w * w;
  }

  double norm() const
  {
    return std::sqrt(squaredNorm());
  }

  bool isValid() const
  {
    return isFinite() && norm() > kEpsilon;
  }

  Quaternion normalized() const
  {
    const double quaternion_norm = norm();
    if (!isFinite() || quaternion_norm <= kEpsilon) {
      return {};
    }
    return {
      x / quaternion_norm,
      y / quaternion_norm,
      z / quaternion_norm,
      w / quaternion_norm};
  }

  Quaternion conjugate() const
  {
    return {-x, -y, -z, w};
  }

  Quaternion operator-() const
  {
    return {-x, -y, -z, -w};
  }

  Quaternion operator*(const Quaternion &other) const
  {
    return {
      w * other.x + x * other.w + y * other.z - z * other.y,
      w * other.y - x * other.z + y * other.w + z * other.x,
      w * other.z + x * other.y - y * other.x + z * other.w,
      w * other.w - x * other.x - y * other.y - z * other.z};
  }

  static double dot(const Quaternion &first, const Quaternion &second)
  {
    return first.x * second.x + first.y * second.y +
           first.z * second.z + first.w * second.w;
  }

  static Quaternion fromRotationVector(const Vector3 &rotation_vector)
  {
    const double angle = rotation_vector.norm();
    if (angle <= kEpsilon) {
      return {
        0.5 * rotation_vector.x,
        0.5 * rotation_vector.y,
        0.5 * rotation_vector.z,
        1.0};
    }

    const double half_angle = 0.5 * angle;
    const double scale = std::sin(half_angle) / angle;
    return {
      rotation_vector.x * scale,
      rotation_vector.y * scale,
      rotation_vector.z * scale,
      std::cos(half_angle)};
  }

  static Vector3 rotationVector(
    const Quaternion &input_target,
    const Quaternion &input_current)
  {
    Quaternion target = input_target.normalized();
    const Quaternion current = input_current.normalized();

    // q and -q describe the same attitude. Keep the shortest branch.
    if (dot(target, current) < 0.0) {
      target = -target;
    }

    Quaternion error = (target * current.conjugate()).normalized();
    if (error.w < 0.0) {
      error = -error;
    }

    const double vector_norm =
      std::sqrt(error.x * error.x + error.y * error.y + error.z * error.z);
    if (vector_norm <= kEpsilon) {
      return {2.0 * error.x, 2.0 * error.y, 2.0 * error.z};
    }

    const double angle = 2.0 * std::atan2(vector_norm, error.w);
    const double scale = angle / vector_norm;
    return {error.x * scale, error.y * scale, error.z * scale};
  }
};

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

  bool isValid() const
  {
    return position().isFinite() && orientation().isValid();
  }

  CartesianPose normalized() const
  {
    const Quaternion quaternion = orientation().normalized();
    return {
      x_mm, y_mm, z_mm,
      quaternion.x, quaternion.y, quaternion.z, quaternion.w};
  }
};

class SE3CartesianPathPlanner
{
public:
  struct Config
  {
    // Controller limits. Runtime ratios keep first hardware tests conservative.
    double controller_max_tcp_linear_speed_mm_s{7000.0};
    double controller_max_tcp_angular_speed_deg_s{500.0};
    double linear_speed_ratio{0.01};    // 70 mm/s
    double angular_speed_ratio{0.02};   // 10 deg/s

    // The stop rise time is used for symmetric online acceleration/jerk
    // limits because a dynamic target can reverse at any control period.
    double acceleration_rise_time_s{0.09};
    double stop_acceleration_rise_time_s{0.17};
    double speed_smoothing_factor{1.0};

    double linear_time_constant_s{0.10};
    double angular_time_constant_s{0.10};
    double period_s{0.008};

    double position_tolerance_mm{0.10};
    double orientation_tolerance_deg{0.10};
    double linear_velocity_tolerance_mm_s{0.50};
    double angular_velocity_tolerance_deg_s{0.10};
    double linear_acceleration_tolerance_mm_s2{5.0};
    double angular_acceleration_tolerance_deg_s2{1.0};
  };

  struct Point
  {
    CartesianPose pose;
    double linear_speed_mm_s{0.0};
    double linear_acceleration_mm_s2{0.0};
    double angular_speed_deg_s{0.0};
    double angular_acceleration_deg_s2{0.0};
    bool reached{false};
  };

  SE3CartesianPathPlanner()
  : SE3CartesianPathPlanner(Config{})
  {
  }

  explicit SE3CartesianPathPlanner(const Config &input_config)
  : config_(sanitizeConfig(input_config))
  {
    calculateLimits();
  }

  bool reset(const CartesianPose &current_pose)
  {
    if (!current_pose.isValid()) {
      initialized_ = false;
      reached_ = false;
      return false;
    }

    const CartesianPose normalized_pose = current_pose.normalized();
    position_ = normalized_pose.position();
    orientation_ = normalized_pose.orientation();
    linear_velocity_ = {};
    linear_acceleration_ = {};
    angular_velocity_ = {};
    angular_acceleration_ = {};
    initialized_ = true;
    reached_ = false;
    return true;
  }

  /**
   * Update once per configured control period.
   *
   * target_pose may change every call. current_pose is used only for initial
   * reset, matching ArmVelPlanner's command-state filtering semantics.
   */
  Point update(
    const CartesianPose &target_pose,
    const CartesianPose &current_pose)
  {
    if (!initialized_) {
      const CartesianPose &initial_pose =
        current_pose.isValid() ? current_pose : target_pose;
      if (!reset(initial_pose)) {
        return makePoint(false);
      }
    }

    if (!target_pose.isValid()) {
      reached_ = false;
      return makePoint(false);
    }

    const CartesianPose normalized_target = target_pose.normalized();
    const bool translation_reached = updateTranslation(normalized_target.position());
    const bool rotation_reached = updateRotation(normalized_target.orientation());
    reached_ = translation_reached && rotation_reached;
    return makePoint(reached_);
  }

  CartesianPose updatePose(
    const CartesianPose &target_pose,
    const CartesianPose &current_pose)
  {
    return update(target_pose, current_pose).pose;
  }

  bool isInitialized() const
  {
    return initialized_;
  }

  bool isReached() const
  {
    return reached_;
  }

  CartesianPose getCommandPose() const
  {
    return {
      position_.x, position_.y, position_.z,
      orientation_.x, orientation_.y, orientation_.z, orientation_.w};
  }

private:
  struct Limits
  {
    double max_linear_speed_mm_s{0.0};
    double max_linear_acceleration_mm_s2{0.0};
    double max_linear_jerk_mm_s3{0.0};
    double max_angular_speed_rad_s{0.0};
    double max_angular_acceleration_rad_s2{0.0};
    double max_angular_jerk_rad_s3{0.0};
  };

  static double sanitizePositive(double value, double fallback)
  {
    return std::isfinite(value) && value > 0.0 ? value : fallback;
  }

  static Config sanitizeConfig(Config config)
  {
    config.controller_max_tcp_linear_speed_mm_s = sanitizePositive(
      config.controller_max_tcp_linear_speed_mm_s, 7000.0);
    config.controller_max_tcp_angular_speed_deg_s = sanitizePositive(
      config.controller_max_tcp_angular_speed_deg_s, 500.0);
    config.linear_speed_ratio = std::clamp(
      sanitizePositive(config.linear_speed_ratio, 0.01), 1e-5, 1.0);
    config.angular_speed_ratio = std::clamp(
      sanitizePositive(config.angular_speed_ratio, 0.02), 1e-5, 1.0);
    config.acceleration_rise_time_s = sanitizePositive(
      config.acceleration_rise_time_s, 0.09);
    config.stop_acceleration_rise_time_s = std::max(
      sanitizePositive(config.stop_acceleration_rise_time_s, 0.17),
      config.acceleration_rise_time_s);
    config.speed_smoothing_factor = std::clamp(
      sanitizePositive(config.speed_smoothing_factor, 1.0), 1.0, 10.0);
    config.linear_time_constant_s = sanitizePositive(
      config.linear_time_constant_s, 0.10);
    config.angular_time_constant_s = sanitizePositive(
      config.angular_time_constant_s, 0.10);
    config.period_s = sanitizePositive(config.period_s, 0.008);
    config.position_tolerance_mm = sanitizePositive(
      config.position_tolerance_mm, 0.10);
    config.orientation_tolerance_deg = sanitizePositive(
      config.orientation_tolerance_deg, 0.10);
    config.linear_velocity_tolerance_mm_s = sanitizePositive(
      config.linear_velocity_tolerance_mm_s, 0.50);
    config.angular_velocity_tolerance_deg_s = sanitizePositive(
      config.angular_velocity_tolerance_deg_s, 0.10);
    config.linear_acceleration_tolerance_mm_s2 = sanitizePositive(
      config.linear_acceleration_tolerance_mm_s2, 5.0);
    config.angular_acceleration_tolerance_deg_s2 = sanitizePositive(
      config.angular_acceleration_tolerance_deg_s2, 1.0);
    return config;
  }

  void calculateLimits()
  {
    limits_.max_linear_speed_mm_s =
      config_.controller_max_tcp_linear_speed_mm_s * config_.linear_speed_ratio;
    limits_.max_angular_speed_rad_s =
      config_.controller_max_tcp_angular_speed_deg_s *
      config_.angular_speed_ratio * kDegToRad;

    const double conservative_rise_time =
      config_.stop_acceleration_rise_time_s * config_.speed_smoothing_factor;
    limits_.max_linear_acceleration_mm_s2 =
      limits_.max_linear_speed_mm_s / conservative_rise_time;
    limits_.max_linear_jerk_mm_s3 =
      limits_.max_linear_acceleration_mm_s2 / conservative_rise_time;
    limits_.max_angular_acceleration_rad_s2 =
      limits_.max_angular_speed_rad_s / conservative_rise_time;
    limits_.max_angular_jerk_rad_s3 =
      limits_.max_angular_acceleration_rad_s2 / conservative_rise_time;
  }

  static Vector3 limitNorm(const Vector3 &value, double maximum_norm)
  {
    if (!value.isFinite() || !std::isfinite(maximum_norm) || maximum_norm <= 0.0) {
      return {};
    }
    const double value_norm = value.norm();
    if (value_norm <= maximum_norm || value_norm <= kEpsilon) {
      return value;
    }
    return value * (maximum_norm / value_norm);
  }

  bool updateTranslation(const Vector3 &target_position)
  {
    const double dt = config_.period_s;
    const Vector3 error = target_position - position_;
    const double distance = error.norm();

    if (distance <= config_.position_tolerance_mm &&
        linear_velocity_.norm() <= config_.linear_velocity_tolerance_mm_s &&
        linear_acceleration_.norm() <= config_.linear_acceleration_tolerance_mm_s2) {
      position_ = target_position;
      linear_velocity_ = {};
      linear_acceleration_ = {};
      return true;
    }

    Vector3 desired_velocity = limitNorm(
      error * (1.0 / config_.linear_time_constant_s),
      limits_.max_linear_speed_mm_s);
    const double braking_speed = std::sqrt(std::max(
      0.0, 2.0 * limits_.max_linear_acceleration_mm_s2 * distance));
    desired_velocity = limitNorm(desired_velocity, braking_speed);

    Vector3 desired_acceleration = limitNorm(
      (desired_velocity - linear_velocity_) * (1.0 / dt),
      limits_.max_linear_acceleration_mm_s2);
    const Vector3 acceleration_change = limitNorm(
      desired_acceleration - linear_acceleration_,
      limits_.max_linear_jerk_mm_s3 * dt);
    linear_acceleration_ += acceleration_change;
    linear_acceleration_ = limitNorm(
      linear_acceleration_, limits_.max_linear_acceleration_mm_s2);

    linear_velocity_ += linear_acceleration_ * dt;
    linear_velocity_ = limitNorm(linear_velocity_, limits_.max_linear_speed_mm_s);

    const Vector3 position_step = linear_velocity_ * dt;
    const Vector3 candidate_position = position_ + position_step;
    const Vector3 remaining_error = target_position - candidate_position;
    if (error.dot(remaining_error) <= 0.0 && position_step.dot(error) > 0.0) {
      position_ = target_position;
      linear_velocity_ = {};
      linear_acceleration_ = {};
      return true;
    }

    position_ = candidate_position;
    return false;
  }

  bool updateRotation(const Quaternion &target_orientation_input)
  {
    const double dt = config_.period_s;
    Quaternion target_orientation = target_orientation_input.normalized();
    if (Quaternion::dot(target_orientation, orientation_) < 0.0) {
      target_orientation = -target_orientation;
    }

    const Vector3 error = Quaternion::rotationVector(
      target_orientation, orientation_);
    const double angle = error.norm();
    const double orientation_tolerance_rad =
      config_.orientation_tolerance_deg * kDegToRad;
    const double angular_velocity_tolerance_rad_s =
      config_.angular_velocity_tolerance_deg_s * kDegToRad;
    const double angular_acceleration_tolerance_rad_s2 =
      config_.angular_acceleration_tolerance_deg_s2 * kDegToRad;

    if (angle <= orientation_tolerance_rad &&
        angular_velocity_.norm() <= angular_velocity_tolerance_rad_s &&
        angular_acceleration_.norm() <= angular_acceleration_tolerance_rad_s2) {
      orientation_ = target_orientation;
      angular_velocity_ = {};
      angular_acceleration_ = {};
      return true;
    }

    Vector3 desired_velocity = limitNorm(
      error * (1.0 / config_.angular_time_constant_s),
      limits_.max_angular_speed_rad_s);
    const double braking_speed = std::sqrt(std::max(
      0.0, 2.0 * limits_.max_angular_acceleration_rad_s2 * angle));
    desired_velocity = limitNorm(desired_velocity, braking_speed);

    Vector3 desired_acceleration = limitNorm(
      (desired_velocity - angular_velocity_) * (1.0 / dt),
      limits_.max_angular_acceleration_rad_s2);
    const Vector3 acceleration_change = limitNorm(
      desired_acceleration - angular_acceleration_,
      limits_.max_angular_jerk_rad_s3 * dt);
    angular_acceleration_ += acceleration_change;
    angular_acceleration_ = limitNorm(
      angular_acceleration_, limits_.max_angular_acceleration_rad_s2);

    angular_velocity_ += angular_acceleration_ * dt;
    angular_velocity_ = limitNorm(
      angular_velocity_, limits_.max_angular_speed_rad_s);

    const Vector3 rotation_step = angular_velocity_ * dt;
    Quaternion candidate_orientation =
      (Quaternion::fromRotationVector(rotation_step) * orientation_).normalized();
    const Vector3 remaining_error = Quaternion::rotationVector(
      target_orientation, candidate_orientation);
    if (error.dot(remaining_error) <= 0.0 && rotation_step.dot(error) > 0.0) {
      orientation_ = target_orientation;
      angular_velocity_ = {};
      angular_acceleration_ = {};
      return true;
    }

    orientation_ = candidate_orientation;
    return false;
  }

  Point makePoint(bool reached) const
  {
    Point point;
    point.pose = getCommandPose();
    point.linear_speed_mm_s = linear_velocity_.norm();
    point.linear_acceleration_mm_s2 = linear_acceleration_.norm();
    point.angular_speed_deg_s = angular_velocity_.norm() * kRadToDeg;
    point.angular_acceleration_deg_s2 = angular_acceleration_.norm() * kRadToDeg;
    point.reached = reached;
    return point;
  }

  Config config_;
  Limits limits_;
  Vector3 position_{};
  Quaternion orientation_{};
  Vector3 linear_velocity_{};
  Vector3 linear_acceleration_{};
  Vector3 angular_velocity_{};
  Vector3 angular_acceleration_{};
  bool initialized_{false};
  bool reached_{false};
};

}  // namespace se3_online_filter
