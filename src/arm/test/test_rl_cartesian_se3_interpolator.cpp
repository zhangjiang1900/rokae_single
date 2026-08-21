#include "rl_cartesian_se3_interpolator.hpp"

#include <Eigen/Geometry>

#include <cmath>
#include <iostream>
#include <stdexcept>

namespace
{
constexpr double kPi = 3.14159265358979323846;

void require(const bool condition, const char *message)
{
    if (!condition) {
        throw std::runtime_error(message);
    }
}

bool near(const double lhs, const double rhs, const double tolerance = 1e-10)
{
    return std::abs(lhs - rhs) <= tolerance;
}

rokae_arm::CartesianSe3Pose pose(
    const double x,
    const Eigen::Quaterniond &orientation = Eigen::Quaterniond::Identity())
{
    return rokae_arm::CartesianSe3Pose{
        Eigen::Vector3d{x, 0.0, 0.0}, orientation};
}

void test_linear_translation_and_shortest_path_slerp()
{
    rokae_arm::RlCartesianSe3Interpolator interpolator(0.1);
    interpolator.reset(pose(0.0), 1.0);
    const Eigen::Quaterniond half_turn(
        Eigen::AngleAxisd(kPi, Eigen::Vector3d::UnitZ()));
    require(interpolator.setTarget(pose(0.2, half_turn), 1.0), "target was not accepted");

    const auto midpoint = interpolator.sample(1.05);
    require(near(midpoint.pose.translation_m.x(), 0.1), "midpoint translation is wrong");
    require(near(midpoint.alpha, 0.5), "midpoint alpha is wrong");
    require(near(midpoint.pose.orientation_wxyz.norm(), 1.0), "midpoint quaternion is not normalized");
    const Eigen::Vector3d rotated =
        midpoint.pose.orientation_wxyz * Eigen::Vector3d::UnitX();
    require(near(rotated.x(), 0.0, 1e-9), "SLERP X rotation is wrong");
    require(near(rotated.y(), 1.0, 1e-9), "SLERP Y rotation is wrong");
}

void test_segment_completes_by_time_not_loop_count()
{
    rokae_arm::RlCartesianSe3Interpolator interpolator(0.1);
    interpolator.reset(pose(0.0), 0.0);
    require(interpolator.setTarget(pose(0.1), 0.0), "target was not accepted");
    require(near(interpolator.sample(0.019).pose.translation_m.x(), 0.019), "substep interpolation is wrong");
    require(near(interpolator.sample(0.101).pose.translation_m.x(), 0.1), "segment did not finish at 100 ms");
    require(near(interpolator.sample(0.3).pose.translation_m.x(), 0.1), "finished segment did not hold target");
}

void test_early_retarget_is_pose_continuous_and_latest_target_wins()
{
    rokae_arm::RlCartesianSe3Interpolator interpolator(0.1);
    interpolator.reset(pose(0.0), 2.0);
    require(interpolator.setTarget(pose(0.1), 2.0), "first target was not accepted");
    const auto before = interpolator.sample(2.04);
    require(near(before.pose.translation_m.x(), 0.04), "pre-retarget sample is wrong");

    require(interpolator.setTarget(pose(-0.2), 2.04), "latest target was not accepted");
    const auto after = interpolator.sample(2.04);
    require(near(after.pose.translation_m.x(), before.pose.translation_m.x()), "retarget caused a pose jump");
    require(near(interpolator.sample(2.14).pose.translation_m.x(), -0.2), "latest target did not win");
    require(interpolator.generation() == 2, "generation did not advance once per target");
}

void test_repeated_target_does_not_restart_segment()
{
    rokae_arm::RlCartesianSe3Interpolator interpolator(0.1);
    interpolator.reset(pose(0.0), 3.0);
    require(interpolator.setTarget(pose(0.1), 3.0), "target was not accepted");
    require(!interpolator.setTarget(pose(0.1), 3.04), "repeated endpoint restarted segment");
    require(near(interpolator.sample(3.05).pose.translation_m.x(), 0.05), "repeated target changed timing");
    require(interpolator.generation() == 1, "repeated target changed generation");
}

void test_quaternion_antipodes_take_zero_rotation_path()
{
    const Eigen::Quaterniond identity = Eigen::Quaterniond::Identity();
    const Eigen::Quaterniond antipode(-1.0, 0.0, 0.0, 0.0);
    const auto midpoint = rokae_arm::slerpShortestPath(identity, antipode, 0.5);
    require(near(std::abs(midpoint.dot(identity)), 1.0), "quaternion antipodes rotated");
}

void test_default_on_switch_and_explicit_disable()
{
    require(rokae_arm::parseRlCartesianInterpolationToggle(nullptr).enabled, "default switch is not enabled");
    require(rokae_arm::parseRlCartesianInterpolationToggle("1").enabled, "numeric enable switch is wrong");
    require(rokae_arm::parseRlCartesianInterpolationToggle("true").enabled, "text enable switch is wrong");
    require(!rokae_arm::parseRlCartesianInterpolationToggle("0").enabled, "numeric disable switch is wrong");
    require(!rokae_arm::parseRlCartesianInterpolationToggle("off").enabled, "text disable switch is wrong");
    const auto invalid =
        rokae_arm::parseRlCartesianInterpolationToggle("sometimes");
    require(invalid.enabled, "invalid switch must fail closed to enabled");
    require(!invalid.recognized, "invalid switch must be reported");
}
}  // namespace

int main()
{
    test_linear_translation_and_shortest_path_slerp();
    test_segment_completes_by_time_not_loop_count();
    test_early_retarget_is_pose_continuous_and_latest_target_wins();
    test_repeated_target_does_not_restart_segment();
    test_quaternion_antipodes_take_zero_rotation_path();
    test_default_on_switch_and_explicit_disable();
    std::cout << "RL Cartesian SE(3) interpolator tests passed" << std::endl;
    return 0;
}
