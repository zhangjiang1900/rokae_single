// Copyright 2026 Ronggang Shen shenronggang@openloong.net
//
// Cartesian ServoL candidate guard used only by RemotePlanRokaeCasTestClass.
// It estimates the minimum-norm joint velocity required by one filtered TCP
// step at the measured joint configuration, then checks both joint speed and
// one-period joint-position limits.  It does not change the joint IK, joint
// teleoperation, VLA, or SDK ServoL command paths.

#pragma once

#include "rokae_kinematic_solver.hpp"

#include <Eigen/Dense>
#include <Eigen/SVD>

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>

namespace cartesian_jacobian_guard
{
class CartesianJacobianGuard
{
public:
  static constexpr int kArmDof = 7;

  struct Config
  {
    bool enabled{true};
    bool shadow_mode{false};
    double period_s{0.008};
    double finite_difference_step_rad{1e-6};
    double svd_relative_tolerance{1e-6};

    // Conservative command-space joint speed limits.  They are independent
    // of the Cartesian filter limits and are intentionally runtime tunable.
    std::array<double, kArmDof> max_joint_velocity_deg_s{
      43.75, 43.75, 67.50, 67.50, 60.00, 60.00, 60.00};
    double joint_velocity_safety_ratio{1.0};

    // Controller-confirmed soft limits.  The guard keeps the configured
    // margin inside each limit and predicts one 8 ms Jacobian step ahead.
    std::array<double, kArmDof> joint_position_min_deg{
      -178.0, -120.0, -178.0, -60.0, -178.0, -55.0, -55.0};
    std::array<double, kArmDof> joint_position_max_deg{
      178.0, 120.0, 178.0, 145.0, 178.0, 55.0, 55.0};
    double joint_position_margin_deg{1.0};

    // A truncated singular direction is rejected when the requested TCP
    // twist cannot be reconstructed within these physical-unit residuals.
    double max_linear_reconstruction_error_mm_s{0.50};
    double max_angular_reconstruction_error_deg_s{0.10};

    // Live joint feedback is considered compatible with the live TCP only
    // when the local FK agrees within these bounds.  This detects stale joint
    // samples and frame/tool-model mismatches before they can authorize motion.
    double max_fk_position_error_mm{5.0};
    double max_fk_orientation_error_deg{3.0};
  };

  enum class Reason
  {
    kAccepted,
    kDisabled,
    kInvalidInput,
    kFkMismatch,
    kInvalidJacobian,
    kJointPositionLimit,
    kJointVelocityLimit,
    kTwistReconstruction
  };

  struct Result
  {
    bool accepted{true};
    bool would_reject{false};
    Reason reason{Reason::kAccepted};
    int worst_joint_index{-1};
    double worst_joint_velocity_deg_s{0.0};
    double worst_joint_velocity_limit_deg_s{0.0};
    double joint_velocity_utilization{0.0};
    int position_limit_joint_index{-1};
    double current_joint_position_deg{0.0};
    double predicted_joint_position_deg{0.0};
    double protected_joint_min_deg{0.0};
    double protected_joint_max_deg{0.0};
    double requested_linear_speed_mm_s{0.0};
    double requested_angular_speed_deg_s{0.0};
    double linear_reconstruction_error_mm_s{0.0};
    double angular_reconstruction_error_deg_s{0.0};
    double fk_position_error_mm{0.0};
    double fk_orientation_error_deg{0.0};
    double minimum_singular_value{0.0};
    double condition_number{0.0};
  };

  CartesianJacobianGuard()
  : CartesianJacobianGuard(Config{})
  {
  }

  explicit CartesianJacobianGuard(const Config &config)
  : config_(sanitizeConfig(config))
  {
  }

  const Config &config() const
  {
    return config_;
  }

  Result evaluate(
    const Eigen::Matrix4d &last_command_tf_mm,
    const Eigen::Matrix4d &candidate_tf_mm,
    const Eigen::Matrix4d &actual_tf_mm,
    const Vector7d &actual_joints,
    bool right_arm = false) const
  {
    Result result;
    if (!config_.enabled) {
      result.reason = Reason::kDisabled;
      return result;
    }

    if (!transformValid(last_command_tf_mm) ||
      !transformValid(candidate_tf_mm) ||
      !transformValid(actual_tf_mm) ||
      !actual_joints.allFinite())
    {
      return reject(result, Reason::kInvalidInput);
    }

    const Eigen::Vector3d linear_velocity_m_s =
      (candidate_tf_mm.block<3, 1>(0, 3) -
      last_command_tf_mm.block<3, 1>(0, 3)) *
      (1e-3 / config_.period_s);
    const Eigen::Vector3d angular_velocity_rad_s = rotationVector(
      candidate_tf_mm.block<3, 3>(0, 0) *
      last_command_tf_mm.block<3, 3>(0, 0).transpose()) /
      config_.period_s;

    result.requested_linear_speed_mm_s =
      linear_velocity_m_s.norm() * 1e3;
    result.requested_angular_speed_deg_s =
      angular_velocity_rad_s.norm() * kRadToDeg;

    // Re-sending the last accepted pose is always a safe guard action.  Do
    // not reject a zero command merely because the robot is already singular.
    if (result.requested_linear_speed_mm_s <= 1e-9 &&
      result.requested_angular_speed_deg_s <= 1e-9)
    {
      return result;
    }

    const Eigen::Matrix4d fk_tf_mm = vfa7_fk_tool(actual_joints, right_arm);
    if (!transformValid(fk_tf_mm)) {
      return reject(result, Reason::kInvalidJacobian);
    }
    result.fk_position_error_mm =
      (fk_tf_mm.block<3, 1>(0, 3) -
      actual_tf_mm.block<3, 1>(0, 3)).norm();
    result.fk_orientation_error_deg =
      rotationVector(
      fk_tf_mm.block<3, 3>(0, 0) *
      actual_tf_mm.block<3, 3>(0, 0).transpose()).norm() *
      kRadToDeg;
    if (result.fk_position_error_mm > config_.max_fk_position_error_mm ||
      result.fk_orientation_error_deg >
      config_.max_fk_orientation_error_deg)
    {
      return reject(result, Reason::kFkMismatch);
    }

    const Matrix67d jacobian = spatialToolJacobian(actual_joints, right_arm);
    if (!jacobian.allFinite()) {
      return reject(result, Reason::kInvalidJacobian);
    }

    Vector6d requested_twist;
    requested_twist.head<3>() = linear_velocity_m_s;
    requested_twist.tail<3>() = angular_velocity_rad_s;

    Eigen::JacobiSVD<Matrix67d> svd(
      jacobian, Eigen::ComputeFullU | Eigen::ComputeFullV);
    const Eigen::Matrix<double, 6, 1> singular_values =
      svd.singularValues();
    if (!singular_values.allFinite() ||
      !svd.matrixU().allFinite() ||
      !svd.matrixV().allFinite())
    {
      return reject(result, Reason::kInvalidJacobian);
    }

    const double maximum_singular_value = singular_values.maxCoeff();
    result.minimum_singular_value = singular_values.minCoeff();
    const double singular_cutoff = std::max(
      std::numeric_limits<double>::epsilon(),
      maximum_singular_value * config_.svd_relative_tolerance);
    result.condition_number =
      result.minimum_singular_value > singular_cutoff
      ? maximum_singular_value / result.minimum_singular_value
      : std::numeric_limits<double>::infinity();

    Eigen::Matrix<double, 6, 1> inverse_singular_values;
    for (int i = 0; i < singular_values.size(); ++i) {
      inverse_singular_values(i) =
        singular_values(i) > singular_cutoff
        ? 1.0 / singular_values(i)
        : 0.0;
    }

    const Vector7d predicted_joint_velocity =
      svd.matrixV().leftCols<6>() *
      inverse_singular_values.asDiagonal() *
      svd.matrixU().transpose() * requested_twist;
    if (!predicted_joint_velocity.allFinite()) {
      return reject(result, Reason::kInvalidJacobian);
    }

    for (int i = 0; i < kArmDof; ++i) {
      const double signed_velocity_deg_s =
        predicted_joint_velocity(i) * kRadToDeg;
      const double velocity_deg_s = std::abs(signed_velocity_deg_s);
      const double limit_deg_s =
        config_.max_joint_velocity_deg_s[i] *
        config_.joint_velocity_safety_ratio;
      const double utilization = velocity_deg_s / limit_deg_s;
      if (utilization > result.joint_velocity_utilization) {
        result.joint_velocity_utilization = utilization;
        result.worst_joint_index = i;
        result.worst_joint_velocity_deg_s = velocity_deg_s;
        result.worst_joint_velocity_limit_deg_s = limit_deg_s;
      }

      const double current_position_deg = actual_joints(i) * kRadToDeg;
      const double predicted_position_deg =
        current_position_deg + signed_velocity_deg_s * config_.period_s;
      const double protected_min_deg =
        config_.joint_position_min_deg[i] +
        config_.joint_position_margin_deg;
      const double protected_max_deg =
        config_.joint_position_max_deg[i] -
        config_.joint_position_margin_deg;

      // If feedback is already in the protected margin, permit only motion
      // back toward the valid interval.  Otherwise reject a candidate whose
      // one-period Jacobian projection enters that margin.
      constexpr double kDirectionEpsilonDegS = 1e-12;
      const bool outward_from_lower =
        current_position_deg <= protected_min_deg &&
        signed_velocity_deg_s < -kDirectionEpsilonDegS;
      const bool outward_from_upper =
        current_position_deg >= protected_max_deg &&
        signed_velocity_deg_s > kDirectionEpsilonDegS;
      const bool crosses_lower =
        current_position_deg > protected_min_deg &&
        predicted_position_deg < protected_min_deg;
      const bool crosses_upper =
        current_position_deg < protected_max_deg &&
        predicted_position_deg > protected_max_deg;
      if (result.position_limit_joint_index < 0 &&
        (outward_from_lower || outward_from_upper ||
        crosses_lower || crosses_upper))
      {
        result.position_limit_joint_index = i;
        result.current_joint_position_deg = current_position_deg;
        result.predicted_joint_position_deg = predicted_position_deg;
        result.protected_joint_min_deg = protected_min_deg;
        result.protected_joint_max_deg = protected_max_deg;
      }
    }

    const Vector6d reconstructed_twist =
      jacobian * predicted_joint_velocity;
    const Vector6d reconstruction_error =
      reconstructed_twist - requested_twist;
    result.linear_reconstruction_error_mm_s =
      reconstruction_error.head<3>().norm() * 1e3;
    result.angular_reconstruction_error_deg_s =
      reconstruction_error.tail<3>().norm() * kRadToDeg;

    if (result.position_limit_joint_index >= 0) {
      return reject(result, Reason::kJointPositionLimit);
    }
    if (result.joint_velocity_utilization > 1.0) {
      return reject(result, Reason::kJointVelocityLimit);
    }
    if (result.linear_reconstruction_error_mm_s >
      config_.max_linear_reconstruction_error_mm_s ||
      result.angular_reconstruction_error_deg_s >
      config_.max_angular_reconstruction_error_deg_s)
    {
      return reject(result, Reason::kTwistReconstruction);
    }
    return result;
  }

  static const char *reasonName(Reason reason)
  {
    switch (reason) {
      case Reason::kAccepted: return "accepted";
      case Reason::kDisabled: return "disabled";
      case Reason::kInvalidInput: return "invalid-input";
      case Reason::kFkMismatch: return "fk-mismatch";
      case Reason::kInvalidJacobian: return "invalid-jacobian";
      case Reason::kJointPositionLimit: return "joint-position-limit";
      case Reason::kJointVelocityLimit: return "joint-velocity-limit";
      case Reason::kTwistReconstruction: return "twist-reconstruction";
    }
    return "unknown";
  }

private:
  using Matrix67d = Eigen::Matrix<double, 6, 7>;
  static constexpr double kRadToDeg =
    57.295779513082320876798154814105;

  static Config sanitizeConfig(Config config)
  {
    config.period_s = sanitizePositive(config.period_s, 0.008);
    config.finite_difference_step_rad = sanitizePositive(
      config.finite_difference_step_rad, 1e-6);
    config.svd_relative_tolerance = std::clamp(
      sanitizePositive(config.svd_relative_tolerance, 1e-6),
      1e-12, 0.1);
    config.joint_velocity_safety_ratio = std::clamp(
      sanitizePositive(config.joint_velocity_safety_ratio, 1.0),
      1e-3, 1.0);
    for (double &limit : config.max_joint_velocity_deg_s) {
      limit = sanitizePositive(limit, 30.0);
    }
    const Config defaults;
    double minimum_joint_range_deg =
      std::numeric_limits<double>::infinity();
    for (int i = 0; i < kArmDof; ++i) {
      if (!std::isfinite(config.joint_position_min_deg[i]) ||
        !std::isfinite(config.joint_position_max_deg[i]) ||
        config.joint_position_min_deg[i] >=
        config.joint_position_max_deg[i])
      {
        config.joint_position_min_deg[i] =
          defaults.joint_position_min_deg[i];
        config.joint_position_max_deg[i] =
          defaults.joint_position_max_deg[i];
      }
      const double range_deg =
        config.joint_position_max_deg[i] -
        config.joint_position_min_deg[i];
      minimum_joint_range_deg = std::min(
        minimum_joint_range_deg, range_deg);
    }
    config.joint_position_margin_deg =
      std::isfinite(config.joint_position_margin_deg) &&
      config.joint_position_margin_deg >= 0.0
      ? config.joint_position_margin_deg
      : defaults.joint_position_margin_deg;
    if (2.0 * config.joint_position_margin_deg >=
      minimum_joint_range_deg)
    {
      config.joint_position_margin_deg = std::min(
        defaults.joint_position_margin_deg,
        0.25 * minimum_joint_range_deg);
    }
    config.max_linear_reconstruction_error_mm_s = sanitizePositive(
      config.max_linear_reconstruction_error_mm_s, 0.50);
    config.max_angular_reconstruction_error_deg_s = sanitizePositive(
      config.max_angular_reconstruction_error_deg_s, 0.10);
    config.max_fk_position_error_mm = sanitizePositive(
      config.max_fk_position_error_mm, 5.0);
    config.max_fk_orientation_error_deg = sanitizePositive(
      config.max_fk_orientation_error_deg, 3.0);
    return config;
  }

  static double sanitizePositive(double value, double fallback)
  {
    return std::isfinite(value) && value > 0.0 ? value : fallback;
  }

  static bool transformValid(const Eigen::Matrix4d &tf)
  {
    if (!tf.allFinite()) {
      return false;
    }
    const Eigen::Matrix3d rotation = tf.block<3, 3>(0, 0);
    return std::abs(tf(3, 0)) <= 1e-9 &&
      std::abs(tf(3, 1)) <= 1e-9 &&
      std::abs(tf(3, 2)) <= 1e-9 &&
      std::abs(tf(3, 3) - 1.0) <= 1e-9 &&
      std::abs(rotation.determinant() - 1.0) <= 1e-5 &&
      (rotation.transpose() * rotation -
      Eigen::Matrix3d::Identity()).norm() <= 1e-5;
  }

  static Eigen::Vector3d rotationVector(const Eigen::Matrix3d &rotation)
  {
    Eigen::AngleAxisd angle_axis(rotation);
    if (!std::isfinite(angle_axis.angle()) ||
      std::abs(angle_axis.angle()) <= 1e-12 ||
      !angle_axis.axis().allFinite())
    {
      return Eigen::Vector3d::Zero();
    }
    return angle_axis.axis() * angle_axis.angle();
  }

  Matrix67d spatialToolJacobian(
    const Vector7d &joints,
    bool right_arm) const
  {
    const double step = config_.finite_difference_step_rad;
    const Eigen::Matrix4d base_tf_mm = vfa7_fk_tool(joints, right_arm);
    Matrix67d jacobian = Matrix67d::Zero();
    if (!transformValid(base_tf_mm)) {
      jacobian.setConstant(std::numeric_limits<double>::quiet_NaN());
      return jacobian;
    }

    for (int joint = 0; joint < kArmDof; ++joint) {
      Vector7d displaced_joints = joints;
      displaced_joints(joint) += step;
      const Eigen::Matrix4d displaced_tf_mm =
        vfa7_fk_tool(displaced_joints, right_arm);
      if (!transformValid(displaced_tf_mm)) {
        jacobian.setConstant(std::numeric_limits<double>::quiet_NaN());
        return jacobian;
      }

      jacobian.block<3, 1>(0, joint) =
        (displaced_tf_mm.block<3, 1>(0, 3) -
        base_tf_mm.block<3, 1>(0, 3)) * (1e-3 / step);
      jacobian.block<3, 1>(3, joint) = rotationVector(
        displaced_tf_mm.block<3, 3>(0, 0) *
        base_tf_mm.block<3, 3>(0, 0).transpose()) / step;
    }
    return jacobian;
  }

  Result reject(Result result, Reason reason) const
  {
    result.would_reject = true;
    result.accepted = config_.shadow_mode;
    result.reason = reason;
    return result;
  }

  Config config_;
};
}  // namespace cartesian_jacobian_guard
