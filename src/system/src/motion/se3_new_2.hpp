/*
 * Synchronized online SE(3) Cartesian command filter.
 *
 * The public API intentionally matches se3_cartesian_path_planner.hpp so the
 * existing Cas plan and runtime JSON loader can use this implementation with
 * only an include change.
 *
 * Update semantics follow ArmVelPlanner:
 *   - reset once from the current command/feedback pose;
 *   - update once per control period with the latest target;
 *   - retain velocity and acceleration state when the target changes;
 *   - return one bounded pose command for the current period.
 *
 * For a settled target, translation and rotation share one time-to-go and all
 * velocity/acceleration/jerk limiting uses a common pair scale. Their
 * normalized progress therefore remains synchronized. While a VR target is
 * changing, command-state continuity and physical limits take priority; once
 * the target settles, the two components converge together.
 */

#pragma once

#include <algorithm>
#include <cmath>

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
    double controller_max_tcp_linear_speed_mm_s{7000.0};
    double controller_max_tcp_angular_speed_deg_s{500.0};
    double linear_speed_ratio{0.01};
    double angular_speed_ratio{0.02};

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
    return updateInternal(target_pose, current_pose, false);
  }

  /**
   * Update a latched, fixed target such as X-home.
   *
   * Dynamic VR retargeting intentionally keeps the normal update() behavior.
   * A fixed target additionally gets ArmVelPlanner-style post-integration
   * crossing protection: if either synchronized SE(3) channel crosses the
   * target, position and orientation are absorbed together and all motion
   * state is cleared.
   */
  Point updateFixedTarget(
    const CartesianPose &target_pose,
    const CartesianPose &current_pose)
  {
    return updateInternal(target_pose, current_pose, true);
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
  Point updateInternal(
    const CartesianPose &target_pose,
    const CartesianPose &current_pose,
    bool absorb_fixed_target_crossing)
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

    const CartesianPose target = target_pose.normalized();
    if (shouldSnapToTarget(target)) {
      setReached(target);
      return makePoint(true);
    }

    const bool crossed_target = updateSynchronized(
      target, absorb_fixed_target_crossing);
    if (crossed_target || shouldSnapToTarget(target)) {
      setReached(target);
    } else {
      reached_ = false;
    }
    return makePoint(reached_);
  }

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

  static double pairLimitScale(
    const Vector3 &linear_value,
    double max_linear_norm,
    const Vector3 &angular_value,
    double max_angular_norm)
  {
    double scale = 1.0;
    const double linear_norm = linear_value.norm();
    const double angular_norm = angular_value.norm();

    if (linear_norm > max_linear_norm && linear_norm > kEpsilon) {
      scale = std::min(scale, max_linear_norm / linear_norm);
    }
    if (angular_norm > max_angular_norm && angular_norm > kEpsilon) {
      scale = std::min(scale, max_angular_norm / angular_norm);
    }
    return std::clamp(scale, 0.0, 1.0);
  }

  bool updateSynchronized(
    const CartesianPose &target,
    bool absorb_fixed_target_crossing)
  {
    constexpr double kCommandSpeedMargin = 0.98;
    const double dt = config_.period_s;
    const Vector3 linear_error = target.position() - position_;
    const Vector3 angular_error = Quaternion::rotationVector(
      target.orientation(), orientation_);
    const double distance_mm = linear_error.norm();
    const double angle_rad = angular_error.norm();
    const double current_linear_acceleration_norm =
      linear_acceleration_.norm();
    const double current_angular_acceleration_norm =
      angular_acceleration_.norm();
    const double reserved_linear_speed =
      current_linear_acceleration_norm * current_linear_acceleration_norm /
        (2.0 * limits_.max_linear_jerk_mm_s3) +
      current_linear_acceleration_norm * dt +
      0.5 * limits_.max_linear_jerk_mm_s3 * dt * dt;
    const double reserved_angular_speed =
      current_angular_acceleration_norm * current_angular_acceleration_norm /
        (2.0 * limits_.max_angular_jerk_rad_s3) +
      current_angular_acceleration_norm * dt +
      0.5 * limits_.max_angular_jerk_rad_s3 * dt * dt;
    const double available_linear_speed = std::max(
      kEpsilon,
      kCommandSpeedMargin * limits_.max_linear_speed_mm_s -
        reserved_linear_speed);
    const double available_angular_speed = std::max(
      kEpsilon,
      kCommandSpeedMargin * limits_.max_angular_speed_rad_s -
        reserved_angular_speed);

    // A common time-to-go makes both desired twists remove the same fraction
    // of their remaining error. The slower physical channel sets the pace.
    const double conservative_rise_time_s =
      config_.stop_acceleration_rise_time_s *
      config_.speed_smoothing_factor;
    double time_to_go_s = std::max(
      config_.linear_time_constant_s,
      config_.angular_time_constant_s);
    // The jerk-limited acceleration state cannot follow a first-order target
    // faster than its own rise time without sustained terminal oscillation.
    // Two conservative rise intervals provide damping while preserving the
    // configured time constants whenever they are already slower.
    time_to_go_s = std::max(time_to_go_s, 2.0 * conservative_rise_time_s);
    time_to_go_s = std::max(
      time_to_go_s,
      distance_mm / available_linear_speed);
    time_to_go_s = std::max(
      time_to_go_s,
      angle_rad / available_angular_speed);

    Vector3 desired_linear_velocity = linear_error * (1.0 / time_to_go_s);
    Vector3 desired_angular_velocity = angular_error * (1.0 / time_to_go_s);

    // Apply braking as one pairwise scale. If either channel must slow down to
    // stop inside its remaining error, the other channel slows by the same
    // normalized amount and cannot arrive early.
    const double linear_braking_speed = std::sqrt(std::max(
      0.0, 2.0 * limits_.max_linear_acceleration_mm_s2 * distance_mm));
    const double angular_braking_speed = std::sqrt(std::max(
      0.0, 2.0 * limits_.max_angular_acceleration_rad_s2 * angle_rad));
    const double braking_scale = pairLimitScale(
      desired_linear_velocity,
      linear_braking_speed,
      desired_angular_velocity,
      angular_braking_speed);
    desired_linear_velocity = desired_linear_velocity * braking_scale;
    desired_angular_velocity = desired_angular_velocity * braking_scale;

    Vector3 desired_linear_acceleration =
      (desired_linear_velocity - linear_velocity_) * (1.0 / dt);
    Vector3 desired_angular_acceleration =
      (desired_angular_velocity - angular_velocity_) * (1.0 / dt);
    const double acceleration_scale = pairLimitScale(
      desired_linear_acceleration,
      limits_.max_linear_acceleration_mm_s2,
      desired_angular_acceleration,
      limits_.max_angular_acceleration_rad_s2);
    desired_linear_acceleration =
      desired_linear_acceleration * acceleration_scale;
    desired_angular_acceleration =
      desired_angular_acceleration * acceleration_scale;

    // Jerk-aware velocity braking. Without this envelope, acceleration would
    // remain high until velocity reached its cap and a hard velocity clamp
    // would create a spike in the actual command-derived acceleration/jerk.
    // sqrt(2 * jerk * velocity_error) is the largest acceleration that can be
    // brought back to zero within the remaining velocity error.
    const Vector3 linear_velocity_error_vector =
      desired_linear_velocity - linear_velocity_;
    const Vector3 angular_velocity_error_vector =
      desired_angular_velocity - angular_velocity_;
    const double linear_velocity_error =
      linear_velocity_error_vector.norm();
    const double angular_velocity_error =
      angular_velocity_error_vector.norm();
    const double linear_acceleration_braking_limit = std::sqrt(std::max(
      0.0, 2.0 * limits_.max_linear_jerk_mm_s3 * linear_velocity_error));
    const double angular_acceleration_braking_limit = std::sqrt(std::max(
      0.0, 2.0 * limits_.max_angular_jerk_rad_s3 * angular_velocity_error));
    const double acceleration_braking_scale = pairLimitScale(
      desired_linear_acceleration,
      linear_acceleration_braking_limit,
      desired_angular_acceleration,
      angular_acceleration_braking_limit);
    desired_linear_acceleration =
      desired_linear_acceleration * acceleration_braking_scale;
    desired_angular_acceleration =
      desired_angular_acceleration * acceleration_braking_scale;

    // Begin ramping the current acceleration to zero when its jerk-limited
    // stopping change in velocity would consume the remaining velocity error.
    // Use one decision for the pair so the two progress channels stay coupled.
    const double linear_acceleration_along_error =
      linear_velocity_error > kEpsilon
        ? linear_acceleration_.dot(linear_velocity_error_vector) /
            linear_velocity_error
        : 0.0;
    const double angular_acceleration_along_error =
      angular_velocity_error > kEpsilon
        ? angular_acceleration_.dot(angular_velocity_error_vector) /
            angular_velocity_error
        : 0.0;
    const bool linear_acceleration_must_brake =
      linear_acceleration_along_error > 0.0 &&
      linear_acceleration_along_error * linear_acceleration_along_error /
          (2.0 * limits_.max_linear_jerk_mm_s3) +
          linear_acceleration_along_error * dt +
          0.5 * limits_.max_linear_jerk_mm_s3 * dt * dt >=
        linear_velocity_error;
    const bool angular_acceleration_must_brake =
      angular_acceleration_along_error > 0.0 &&
      angular_acceleration_along_error * angular_acceleration_along_error /
          (2.0 * limits_.max_angular_jerk_rad_s3) +
          angular_acceleration_along_error * dt +
          0.5 * limits_.max_angular_jerk_rad_s3 * dt * dt >=
        angular_velocity_error;
    const double linear_speed_headroom = std::max(
      0.0,
      kCommandSpeedMargin * limits_.max_linear_speed_mm_s -
        linear_velocity_.norm());
    const double angular_speed_headroom = std::max(
      0.0,
      kCommandSpeedMargin * limits_.max_angular_speed_rad_s -
        angular_velocity_.norm());
    const double linear_acceleration_stopping_speed =
      reserved_linear_speed;
    const double angular_acceleration_stopping_speed =
      reserved_angular_speed;
    const bool linear_speed_limit_needs_braking =
      linear_acceleration_.dot(linear_velocity_) > 0.0 &&
      linear_acceleration_stopping_speed >= linear_speed_headroom;
    const bool angular_speed_limit_needs_braking =
      angular_acceleration_.dot(angular_velocity_) > 0.0 &&
      angular_acceleration_stopping_speed >= angular_speed_headroom;
    if (linear_acceleration_must_brake ||
        angular_acceleration_must_brake ||
        linear_speed_limit_needs_braking ||
        angular_speed_limit_needs_braking) {
      desired_linear_acceleration = {};
      desired_angular_acceleration = {};
    }

    Vector3 linear_acceleration_change =
      desired_linear_acceleration - linear_acceleration_;
    Vector3 angular_acceleration_change =
      desired_angular_acceleration - angular_acceleration_;
    const double jerk_scale = pairLimitScale(
      linear_acceleration_change,
      limits_.max_linear_jerk_mm_s3 * dt,
      angular_acceleration_change,
      limits_.max_angular_jerk_rad_s3 * dt);
    linear_acceleration_ += linear_acceleration_change * jerk_scale;
    angular_acceleration_ += angular_acceleration_change * jerk_scale;

    // Numerical protection: use one common scale so a limit in either channel
    // cannot desynchronize the pair.
    const double bounded_acceleration_scale = pairLimitScale(
      linear_acceleration_,
      limits_.max_linear_acceleration_mm_s2,
      angular_acceleration_,
      limits_.max_angular_acceleration_rad_s2);
    linear_acceleration_ =
      linear_acceleration_ * bounded_acceleration_scale;
    angular_acceleration_ =
      angular_acceleration_ * bounded_acceleration_scale;

    linear_velocity_ += linear_acceleration_ * dt;
    angular_velocity_ += angular_acceleration_ * dt;
    const double velocity_scale = pairLimitScale(
      linear_velocity_,
      limits_.max_linear_speed_mm_s,
      angular_velocity_,
      limits_.max_angular_speed_rad_s);
    linear_velocity_ = linear_velocity_ * velocity_scale;
    angular_velocity_ = angular_velocity_ * velocity_scale;

    const Vector3 position_step = linear_velocity_ * dt;
    const Vector3 rotation_step = angular_velocity_ * dt;
    const Vector3 candidate_position = position_ + position_step;
    const Quaternion candidate_orientation =
      (Quaternion::fromRotationVector(rotation_step) * orientation_)
        .normalized();

    if (absorb_fixed_target_crossing) {
      const Vector3 remaining_linear_error =
        target.position() - candidate_position;
      const Vector3 remaining_angular_error = Quaternion::rotationVector(
        target.orientation(), candidate_orientation);
      const bool translation_crossed =
        distance_mm > kEpsilon &&
        position_step.dot(linear_error) > 0.0 &&
        linear_error.dot(remaining_linear_error) <= 0.0;
      const bool rotation_crossed =
        angle_rad > kEpsilon &&
        rotation_step.dot(angular_error) > 0.0 &&
        angular_error.dot(remaining_angular_error) <= 0.0;

      // Home is one synchronized SE(3) trajectory. Never absorb translation
      // and rotation independently: doing so would recreate a position-first
      // or orientation-first tail. The caller snaps both channels and clears
      // both dynamic states together.
      if (translation_crossed || rotation_crossed) {
        return true;
      }
    }

    position_ = candidate_position;
    orientation_ = candidate_orientation;
    return false;
  }

  bool shouldSnapToTarget(const CartesianPose &target) const
  {
    const double position_error_mm =
      (target.position() - position_).norm();
    const double orientation_error_rad = Quaternion::rotationVector(
      target.orientation(), orientation_).norm();

    return
      position_error_mm <= config_.position_tolerance_mm &&
      orientation_error_rad <= config_.orientation_tolerance_deg * kDegToRad &&
      linear_velocity_.norm() <= config_.linear_velocity_tolerance_mm_s &&
      angular_velocity_.norm() <=
        config_.angular_velocity_tolerance_deg_s * kDegToRad &&
      linear_acceleration_.norm() <=
        config_.linear_acceleration_tolerance_mm_s2 &&
      angular_acceleration_.norm() <=
        config_.angular_acceleration_tolerance_deg_s2 * kDegToRad;
  }

  void setReached(const CartesianPose &target)
  {
    position_ = target.position();
    orientation_ = target.orientation();
    linear_velocity_ = {};
    linear_acceleration_ = {};
    angular_velocity_ = {};
    angular_acceleration_ = {};
    reached_ = true;
  }

  Point makePoint(bool reached) const
  {
    Point point;
    point.pose = getCommandPose();
    point.linear_speed_mm_s = linear_velocity_.norm();
    point.linear_acceleration_mm_s2 = linear_acceleration_.norm();
    point.angular_speed_deg_s = angular_velocity_.norm() * kRadToDeg;
    point.angular_acceleration_deg_s2 =
      angular_acceleration_.norm() * kRadToDeg;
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
