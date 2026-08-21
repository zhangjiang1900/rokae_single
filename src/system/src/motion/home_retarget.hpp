#pragma once

#include <Eigen/Dense>

#include <cmath>

namespace cartesian_home_retarget
{
class HomeRetarget
{
public:
    using Matrix4d = Eigen::Matrix4d;

    bool configure(
        const Matrix4d &reference_home_tf,
        const Matrix4d &active_home_tf)
    {
        valid_ = false;
        if (!isRigidTransform(reference_home_tf) ||
            !isRigidTransform(active_home_tf))
        {
            return false;
        }

        // Preserve the current Cartesian behavior exactly while both homes
        // are configured identically.  Later only active_home_joint_ changes.
        if (reference_home_tf.isApprox(active_home_tf, 1e-12))
        {
            active_from_reference_.setIdentity();
            reference_from_active_.setIdentity();
        }
        else
        {
            active_from_reference_ =
                active_home_tf * rigidInverse(reference_home_tf);
            reference_from_active_ =
                reference_home_tf * rigidInverse(active_home_tf);
        }

        valid_ = isRigidTransform(active_from_reference_) &&
                 isRigidTransform(reference_from_active_) &&
                 (active_from_reference_ * reference_home_tf)
                     .isApprox(active_home_tf, 1e-8) &&
                 (reference_from_active_ * active_home_tf)
                     .isApprox(reference_home_tf, 1e-8);
        return valid_;
    }

    bool valid() const {return valid_;}

    const Matrix4d &activeFromReference() const
    {
        return active_from_reference_;
    }

    const Matrix4d &referenceFromActive() const
    {
        return reference_from_active_;
    }

    Matrix4d toActive(const Matrix4d &reference_tf) const
    {
        return valid_ ? active_from_reference_ * reference_tf : reference_tf;
    }

    Matrix4d toReference(const Matrix4d &active_tf) const
    {
        return valid_ ? reference_from_active_ * active_tf : active_tf;
    }

    Matrix4d applyDelta(
        const Matrix4d &active_anchor_tf,
        const Matrix4d &reference_delta_tf) const
    {
        // The existing teleop convention is intentionally preserved:
        // rotation is post-multiplied in the TCP-local frame, while translation
        // is added in the canonical reference-home frame.  Retargeting the
        // completed pose then rotates/translates that whole canonical workspace.
        const Matrix4d reference_anchor_tf = toReference(active_anchor_tf);
        Matrix4d reference_desired_tf = Matrix4d::Identity();
        reference_desired_tf.block<3, 3>(0, 0) =
            reference_anchor_tf.block<3, 3>(0, 0) *
            reference_delta_tf.block<3, 3>(0, 0);
        reference_desired_tf.block<3, 1>(0, 3) =
            reference_anchor_tf.block<3, 1>(0, 3) +
            reference_delta_tf.block<3, 1>(0, 3);
        return toActive(reference_desired_tf);
    }

private:
    static bool isRigidTransform(const Matrix4d &tf)
    {
        if (!tf.allFinite())
        {
            return false;
        }

        const Eigen::Matrix3d rotation = tf.block<3, 3>(0, 0);
        const Eigen::Vector4d expected_last_row(0.0, 0.0, 0.0, 1.0);
        return std::abs(rotation.determinant() - 1.0) < 1e-6 &&
               (rotation.transpose() * rotation - Eigen::Matrix3d::Identity()).norm() < 1e-6 &&
               (tf.row(3).transpose() - expected_last_row).norm() < 1e-9;
    }

    static Matrix4d rigidInverse(const Matrix4d &tf)
    {
        Matrix4d inverse = Matrix4d::Identity();
        const Eigen::Matrix3d rotation = tf.block<3, 3>(0, 0);
        const Eigen::Vector3d translation = tf.block<3, 1>(0, 3);
        inverse.block<3, 3>(0, 0) = rotation.transpose();
        inverse.block<3, 1>(0, 3) = -rotation.transpose() * translation;
        return inverse;
    }

    Matrix4d active_from_reference_ = Matrix4d::Identity();
    Matrix4d reference_from_active_ = Matrix4d::Identity();
    bool valid_ = false;
};
}
