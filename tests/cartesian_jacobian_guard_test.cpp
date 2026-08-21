// Copyright 2026 Ronggang Shen shenronggang@openloong.net
//
// Offline smoke test for the Cartesian-only ServoL Jacobian guard.

#include "motion/cartesian_jacobian_guard.hpp"
#include "motion/se3_new_2.hpp"

#include <Eigen/Geometry>

#include <array>
#include <chrono>
#include <cmath>
#include <iostream>
#include <limits>
#include <string>

namespace
{
using Guard = cartesian_jacobian_guard::CartesianJacobianGuard;
using Filter = se3_online_filter::SE3CartesianPathPlanner;
using Pose = se3_online_filter::CartesianPose;

int failures = 0;

void expect(bool condition, const std::string &message)
{
  if (!condition) {
    ++failures;
    std::cerr << "FAIL: " << message << '\n';
  }
}

Eigen::Matrix4d translated(
  const Eigen::Matrix4d &source,
  const Eigen::Vector3d &delta_mm)
{
  Eigen::Matrix4d result = source;
  result.block<3, 1>(0, 3) += delta_mm;
  return result;
}

Eigen::Matrix4d spatiallyRotated(
  const Eigen::Matrix4d &source,
  const Eigen::Vector3d &axis,
  double angle_deg)
{
  Eigen::Matrix4d result = source;
  const Eigen::Matrix3d delta = Eigen::AngleAxisd(
    angle_deg * M_PI / 180.0, axis.normalized()).toRotationMatrix();
  result.block<3, 3>(0, 0) = delta * source.block<3, 3>(0, 0);
  return result;
}

Pose toPose(const Eigen::Matrix4d &transform)
{
  const Eigen::Quaterniond quaternion(transform.block<3, 3>(0, 0));
  return {
    transform(0, 3), transform(1, 3), transform(2, 3),
    quaternion.x(), quaternion.y(), quaternion.z(), quaternion.w()};
}

double poseDistanceMm(const Pose &lhs, const Pose &rhs)
{
  return (lhs.position() - rhs.position()).norm();
}

double poseAngleDeg(const Pose &lhs, const Pose &rhs)
{
  return se3_online_filter::Quaternion::rotationVector(
    lhs.orientation(), rhs.orientation()).norm() *
    se3_online_filter::kRadToDeg;
}
}  // namespace

int main()
{
  Vector7d joints;
  joints << 0.0, 11.729 * M_PI / 180.0, 0.0,
    47.249 * M_PI / 180.0, 0.0, 31.022 * M_PI / 180.0, 0.0;
  const Eigen::Matrix4d actual = vfa7_fk_tool(joints, false);
  const Eigen::Matrix4d translated_candidate = translated(
    actual, Eigen::Vector3d(0.1, 0.0, 0.0));
  const Eigen::Matrix4d rotated_candidate = spatiallyRotated(
    actual, Eigen::Vector3d::UnitZ(), 0.01);

  Guard guard;
  const std::array<double, Guard::kArmDof> expected_joint_min_deg{
    -178.0, -120.0, -178.0, -60.0, -178.0, -55.0, -55.0};
  const std::array<double, Guard::kArmDof> expected_joint_max_deg{
    178.0, 120.0, 178.0, 145.0, 178.0, 55.0, 55.0};
  expect(guard.config().joint_position_min_deg == expected_joint_min_deg &&
    guard.config().joint_position_max_deg == expected_joint_max_deg &&
    std::abs(guard.config().joint_position_margin_deg - 0.001) <= 1e-12 &&
    !guard.config().shadow_mode,
    "default active guard limits and 0.001 degree margin must match the robot");
  const Guard::Result zero = guard.evaluate(
    actual, actual, actual, joints, false);
  expect(zero.accepted && !zero.would_reject,
    "zero-motion hold must be accepted");

  const Guard::Result translation = guard.evaluate(
    actual, translated_candidate, actual, joints, false);
  expect(translation.accepted && !translation.would_reject,
    "small nominal translation must be accepted");

  const Guard::Result rotation = guard.evaluate(
    actual, rotated_candidate, actual, joints, false);
  expect(rotation.accepted && !rotation.would_reject,
    "small nominal rotation must be accepted");

  Guard::Config active_low_limit_config;
  active_low_limit_config.shadow_mode = false;
  active_low_limit_config.max_joint_velocity_deg_s.fill(0.01);
  Guard active_low_limit_guard(active_low_limit_config);
  const Guard::Result active_rejection = active_low_limit_guard.evaluate(
    actual, translated_candidate, actual, joints, false);
  expect(!active_rejection.accepted && active_rejection.would_reject &&
    active_rejection.reason == Guard::Reason::kJointVelocityLimit,
    "active mode must reject a candidate above its joint-speed limit");

  Guard::Config shadow_low_limit_config = active_low_limit_config;
  shadow_low_limit_config.shadow_mode = true;
  Guard shadow_low_limit_guard(shadow_low_limit_config);
  const Guard::Result shadow_rejection = shadow_low_limit_guard.evaluate(
    actual, translated_candidate, actual, joints, false);
  expect(shadow_rejection.accepted && shadow_rejection.would_reject &&
    shadow_rejection.reason == Guard::Reason::kJointVelocityLimit,
    "shadow mode must report without blocking the same unsafe candidate");

  Guard::Config active_config;
  active_config.shadow_mode = false;
  Guard active_guard(active_config);

  Guard::Config active_position_config = active_config;
  active_position_config.max_joint_velocity_deg_s.fill(1e9);
  Guard active_position_guard(active_position_config);

  Vector7d near_upper_joints = joints;
  near_upper_joints(5) = 54.9995 * M_PI / 180.0;
  const Eigen::Matrix4d near_upper_actual =
    vfa7_fk_tool(near_upper_joints, false);
  Vector7d upper_outward_joints = near_upper_joints;
  upper_outward_joints(5) += 0.01 * M_PI / 180.0;
  const Eigen::Matrix4d upper_outward_candidate =
    vfa7_fk_tool(upper_outward_joints, false);
  const Guard::Result upper_outward = active_position_guard.evaluate(
    near_upper_actual,
    upper_outward_candidate,
    near_upper_actual,
    near_upper_joints,
    false);
  expect(!upper_outward.accepted && upper_outward.would_reject &&
    upper_outward.reason == Guard::Reason::kJointPositionLimit &&
    upper_outward.position_limit_joint_index == 5,
    "J6 outward motion inside its upper protected margin must be rejected");

  Vector7d upper_inward_joints = near_upper_joints;
  upper_inward_joints(5) -= 0.01 * M_PI / 180.0;
  const Eigen::Matrix4d upper_inward_candidate =
    vfa7_fk_tool(upper_inward_joints, false);
  const Guard::Result upper_inward = active_position_guard.evaluate(
    near_upper_actual,
    upper_inward_candidate,
    near_upper_actual,
    near_upper_joints,
    false);
  expect(upper_inward.accepted && !upper_inward.would_reject,
    "J6 inward recovery from its upper protected margin must be accepted");

  Vector7d near_lower_joints = joints;
  near_lower_joints(5) = -54.9995 * M_PI / 180.0;
  const Eigen::Matrix4d near_lower_actual =
    vfa7_fk_tool(near_lower_joints, false);
  Vector7d lower_outward_joints = near_lower_joints;
  lower_outward_joints(5) -= 0.01 * M_PI / 180.0;
  const Eigen::Matrix4d lower_outward_candidate =
    vfa7_fk_tool(lower_outward_joints, false);
  const Guard::Result lower_outward = active_position_guard.evaluate(
    near_lower_actual,
    lower_outward_candidate,
    near_lower_actual,
    near_lower_joints,
    false);
  expect(!lower_outward.accepted && lower_outward.would_reject &&
    lower_outward.reason == Guard::Reason::kJointPositionLimit &&
    lower_outward.position_limit_joint_index == 5,
    "J6 outward motion inside its lower protected margin must be rejected");

  Vector7d projected_upper_joints = joints;
  projected_upper_joints(5) = 54.995 * M_PI / 180.0;
  const Eigen::Matrix4d projected_upper_actual =
    vfa7_fk_tool(projected_upper_joints, false);
  Vector7d projected_upper_target_joints = projected_upper_joints;
  projected_upper_target_joints(5) += 0.02 * M_PI / 180.0;
  const Eigen::Matrix4d projected_upper_candidate =
    vfa7_fk_tool(projected_upper_target_joints, false);
  const Guard::Result projected_upper = active_position_guard.evaluate(
    projected_upper_actual,
    projected_upper_candidate,
    projected_upper_actual,
    projected_upper_joints,
    false);
  expect(!projected_upper.accepted &&
    projected_upper.reason == Guard::Reason::kJointPositionLimit &&
    projected_upper.current_joint_position_deg <
    projected_upper.protected_joint_max_deg &&
    projected_upper.predicted_joint_position_deg >
    projected_upper.protected_joint_max_deg,
    "one-period J6 projection into the upper margin must be rejected");

  Vector7d outside_upper_joints = joints;
  outside_upper_joints(5) = 55.0005 * M_PI / 180.0;
  const Eigen::Matrix4d outside_upper_actual =
    vfa7_fk_tool(outside_upper_joints, false);
  const Guard::Result outside_zero_hold = active_position_guard.evaluate(
    outside_upper_actual,
    outside_upper_actual,
    outside_upper_actual,
    outside_upper_joints,
    false);
  expect(outside_zero_hold.accepted && !outside_zero_hold.would_reject,
    "zero-motion hold must remain accepted outside the protected interval");

  Guard::Config shadow_position_config = active_position_config;
  shadow_position_config.shadow_mode = true;
  Guard shadow_position_guard(shadow_position_config);
  const Guard::Result shadow_position = shadow_position_guard.evaluate(
    near_upper_actual,
    upper_outward_candidate,
    near_upper_actual,
    near_upper_joints,
    false);
  expect(shadow_position.accepted && shadow_position.would_reject &&
    shadow_position.reason == Guard::Reason::kJointPositionLimit,
    "position-limit shadow mode must report without blocking");

  const Eigen::Matrix4d mismatched_actual = translated(
    actual, Eigen::Vector3d(100.0, 0.0, 0.0));
  const Guard::Result fk_mismatch = active_guard.evaluate(
    actual, translated_candidate, mismatched_actual, joints, false);
  expect(!fk_mismatch.accepted &&
    fk_mismatch.reason == Guard::Reason::kFkMismatch,
    "live FK/TCP frame mismatch must be rejected");

  Vector7d invalid_joints = joints;
  invalid_joints(3) = std::numeric_limits<double>::quiet_NaN();
  const Guard::Result invalid = active_guard.evaluate(
    actual, translated_candidate, actual, invalid_joints, false);
  expect(!invalid.accepted &&
    invalid.reason == Guard::Reason::kInvalidInput,
    "non-finite live joints must be rejected in active mode");

  Guard::Config residual_config;
  residual_config.shadow_mode = false;
  residual_config.svd_relative_tolerance = 0.1;
  residual_config.max_joint_velocity_deg_s.fill(1e9);
  residual_config.max_linear_reconstruction_error_mm_s = 1e-8;
  residual_config.max_angular_reconstruction_error_deg_s = 1e-8;
  Guard residual_guard(residual_config);
  const Eigen::Matrix4d combined_candidate = spatiallyRotated(
    translated_candidate, Eigen::Vector3d::UnitY(), 0.02);
  const Guard::Result residual = residual_guard.evaluate(
    actual, combined_candidate, actual, joints, false);
  expect(!residual.accepted &&
    residual.reason == Guard::Reason::kTwistReconstruction,
    "an SVD-truncated, unreconstructable TCP twist must be rejected");

  Filter::Config filter_config;
  filter_config.period_s = 0.008;
  Filter filter(filter_config);
  const Pose start_pose = toPose(actual);
  const Pose target_pose = toPose(translated(
    actual, Eigen::Vector3d(100.0, 0.0, 0.0)));
  expect(filter.reset(start_pose), "filter must initialize at the safe pose");
  Filter trial_filter = filter;
  const Filter::Point trial_point = trial_filter.update(
    target_pose, start_pose);
  const Eigen::Vector3d trial_delta_mm(
    trial_point.pose.x_mm - start_pose.x_mm,
    trial_point.pose.y_mm - start_pose.y_mm,
    trial_point.pose.z_mm - start_pose.z_mm);
  const Guard::Result trial_result = active_low_limit_guard.evaluate(
    actual,
    translated(actual, trial_delta_mm),
    actual,
    joints,
    false);
  expect(!trial_result.accepted,
    "the forced-low-limit filter preview must be rejected");
  expect(poseDistanceMm(filter.getCommandPose(), start_pose) <= 1e-12 &&
    poseAngleDeg(filter.getCommandPose(), start_pose) <= 1e-12,
    "rejecting an uncommitted preview must leave filter state unchanged");
  filter.reset(start_pose);
  const Filter::Point held_point = filter.update(start_pose, start_pose);
  expect(poseDistanceMm(held_point.pose, start_pose) <= 1e-12 &&
    poseAngleDeg(held_point.pose, start_pose) <= 1e-12,
    "resetting at the last accepted pose must generate a continuous hold");

  constexpr int kTimingIterations = 1000;
  double maximum_evaluation_us = 0.0;
  const auto timing_begin = std::chrono::steady_clock::now();
  for (int i = 0; i < kTimingIterations; ++i) {
    const auto evaluation_begin = std::chrono::steady_clock::now();
    const Guard::Result result = guard.evaluate(
      actual,
      (i % 2 == 0) ? translated_candidate : rotated_candidate,
      actual,
      joints,
      false);
    const auto evaluation_end = std::chrono::steady_clock::now();
    expect(result.accepted, "timed nominal candidate must stay accepted");
    maximum_evaluation_us = std::max(
      maximum_evaluation_us,
      std::chrono::duration<double, std::micro>(
        evaluation_end - evaluation_begin).count());
  }
  const auto timing_end = std::chrono::steady_clock::now();
  const double average_evaluation_us =
    std::chrono::duration<double, std::micro>(
      timing_end - timing_begin).count() / kTimingIterations;
  expect(maximum_evaluation_us < 8000.0,
    "single guard evaluation must fit inside the 8 ms command period");

  std::cout << "nominal_translation_worst_joint_deg_s="
            << translation.worst_joint_velocity_deg_s << '\n'
            << "timing_average_us=" << average_evaluation_us << '\n'
            << "timing_max_us=" << maximum_evaluation_us << '\n';

  if (failures != 0) {
    std::cerr << failures << " guard test(s) failed\n";
    return 1;
  }
  std::cout << "all Cartesian Jacobian guard tests passed\n";
  return 0;
}
