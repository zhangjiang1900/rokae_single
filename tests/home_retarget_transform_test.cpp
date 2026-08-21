#include "motion/home_retarget.hpp"

#include <Eigen/Geometry>

#include <cassert>
#include <cmath>
#include <iostream>

namespace
{
Eigen::Matrix4d makeTransform(
    const Eigen::Vector3d &translation,
    const Eigen::Vector3d &axis,
    double angle)
{
    Eigen::Matrix4d tf = Eigen::Matrix4d::Identity();
    tf.block<3, 3>(0, 0) =
        Eigen::AngleAxisd(angle, axis.normalized()).toRotationMatrix();
    tf.block<3, 1>(0, 3) = translation;
    return tf;
}

Eigen::Matrix4d legacyCompose(
    const Eigen::Matrix4d &anchor,
    const Eigen::Matrix4d &delta)
{
    Eigen::Matrix4d desired = Eigen::Matrix4d::Identity();
    desired.block<3, 3>(0, 0) =
        anchor.block<3, 3>(0, 0) * delta.block<3, 3>(0, 0);
    desired.block<3, 1>(0, 3) =
        anchor.block<3, 1>(0, 3) + delta.block<3, 1>(0, 3);
    return desired;
}
}

int main()
{
    using cartesian_home_retarget::HomeRetarget;

    const Eigen::Matrix4d reference_home = makeTransform(
        {420.0, -35.0, 510.0}, {0.0, 1.0, 0.0}, 0.25);
    const Eigen::Matrix4d reference_anchor = makeTransform(
        {455.0, -10.0, 485.0}, {1.0, 1.0, 0.0}, -0.30);
    const Eigen::Matrix4d delta = makeTransform(
        {18.0, -7.0, 11.0}, {0.0, 0.0, 1.0}, 0.12);

    HomeRetarget identity;
    assert(identity.configure(reference_home, reference_home));
    assert(identity.activeFromReference().isApprox(
        Eigen::Matrix4d::Identity(), 1e-12));
    assert(identity.applyDelta(reference_anchor, delta).isApprox(
        legacyCompose(reference_anchor, delta), 1e-12));

    const Eigen::Matrix4d active_home = makeTransform(
        {510.0, 80.0, 430.0}, {1.0, -1.0, 0.5}, 0.55);
    HomeRetarget retarget;
    assert(retarget.configure(reference_home, active_home));
    assert(retarget.toActive(reference_home).isApprox(active_home, 1e-8));

    const Eigen::Matrix4d active_anchor =
        retarget.toActive(reference_anchor);
    const Eigen::Matrix4d expected_active_target =
        retarget.toActive(legacyCompose(reference_anchor, delta));
    assert(retarget.applyDelta(active_anchor, delta).isApprox(
        expected_active_target, 1e-8));

    const Eigen::Matrix4d zero_delta = Eigen::Matrix4d::Identity();
    assert(retarget.applyDelta(active_home, zero_delta).isApprox(
        active_home, 1e-8));

    std::cout << "home retarget transform tests passed" << std::endl;
    return 0;
}
