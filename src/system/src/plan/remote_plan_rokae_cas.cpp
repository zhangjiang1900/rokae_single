#include "remote_plan_rokae_cas.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <iomanip>
#include <iostream>
#include <sstream>

namespace Plan
{
    namespace
    {
        constexpr int kArmDof = 7;
        constexpr double kGripperToggleThreshold = 0.5;

        // System-side Cartesian target tracker. This is not a torque
        // impedance controller; it shapes ServoL pose targets before they
        // reach the arm RT loop.
        constexpr double kFilterDt = 0.008;
        constexpr double kCartesianFilterTauS = 0.08;
        constexpr double kCartesianErrorClipMm = 12.0;
        constexpr double kCartesianMaxVelocityMmS = 250.0;
        constexpr double kCartesianMaxAccelerationMmS2 = 1200.0;
        constexpr double kCartesianMaxJerkMmS3 = 16000.0;
        constexpr double kRotationalFilterTauS = 0.10;
        constexpr double kRotationalErrorClipRad = deg2rad(5.0);
        constexpr double kRotationalMaxVelocityRadS = deg2rad(90.0);
        constexpr double kRotationalMaxAccelerationRadS2 = deg2rad(360.0);
        constexpr double kRotationalMaxJerkRadS3 = deg2rad(3600.0);
        constexpr double kRotationalSnapRad = deg2rad(0.05);
        constexpr double kMaxAnchorDeltaMm = 180.0;     // keep one LB gesture bounded
        constexpr double kMaxAnchorRotRad = deg2rad(45.0);

        bool all_finite(const double *values, int n)
        {
            for (int i = 0; i < n; ++i)
            {
                if (!std::isfinite(values[i]))
                {
                    return false;
                }
            }
            return true;
        }

        bool cart_pose_is_valid(const double *cart)
        {
            if (!all_finite(cart, 6))
            {
                return false;
            }
            double abs_sum = 0.0;
            for (int i = 0; i < 6; ++i)
            {
                abs_sum += std::abs(cart[i]);
            }
            return abs_sum > 1e-6;
        }

        Eigen::Matrix4d cart_array_to_tf(const double *cart_mm_deg)
        {
            double pose[6] = {
                cart_mm_deg[0],
                cart_mm_deg[1],
                cart_mm_deg[2],
                deg2rad(cart_mm_deg[3]),
                deg2rad(cart_mm_deg[4]),
                deg2rad(cart_mm_deg[5])};
            return getEuler2Matrix(pose, XYZ);
        }

        void tf_to_cart_array(const Eigen::Matrix4d &tf, double *cart_mm_deg)
        {
            double pose[6] = {};
            getMatrix2Euler(tf, pose, XYZ);
            cart_mm_deg[0] = pose[0];
            cart_mm_deg[1] = pose[1];
            cart_mm_deg[2] = pose[2];
            cart_mm_deg[3] = rad2deg(pose[3]);
            cart_mm_deg[4] = rad2deg(pose[4]);
            cart_mm_deg[5] = rad2deg(pose[5]);
        }

        Eigen::Quaterniond normalized_quat(const Eigen::Matrix3d &rot)
        {
            Eigen::Quaterniond q(rot);
            q.normalize();
            return q;
        }

        Eigen::Matrix3d slerp_limited_rotation(
            const Eigen::Matrix3d &from,
            const Eigen::Matrix3d &to,
            double max_angle_rad)
        {
            Eigen::Quaterniond q_from = normalized_quat(from);
            Eigen::Quaterniond q_to = normalized_quat(to);
            if (q_from.dot(q_to) < 0.0)
            {
                q_to.coeffs() *= -1.0;
            }
            const double angle = q_from.angularDistance(q_to);
            if (angle <= max_angle_rad || angle < 1e-9)
            {
                return q_to.toRotationMatrix();
            }
            return q_from.slerp(max_angle_rad / angle, q_to).normalized().toRotationMatrix();
        }

        Eigen::Vector3d clamp_norm(const Eigen::Vector3d &v, double max_norm)
        {
            const double norm = v.norm();
            if (norm <= max_norm || norm < 1e-9)
            {
                return v;
            }
            return v * (max_norm / norm);
        }

        double clamp_scalar(double value, double lower, double upper)
        {
            return std::min(std::max(value, lower), upper);
        }

        std::string fmt_vec3(const Eigen::Vector3d &v, int precision = 2)
        {
            std::ostringstream oss;
            oss << std::fixed << std::setprecision(precision)
                << "[" << v.x() << ", " << v.y() << ", " << v.z() << "]";
            return oss.str();
        }

        std::string fmt_cart_pose(const Eigen::Matrix4d &tf, int precision = 2)
        {
            double cart[6] = {};
            getMatrix2Euler(tf, cart, XYZ);
            std::ostringstream oss;
            oss << std::fixed << std::setprecision(precision)
                << "[" << cart[0] << ", " << cart[1] << ", " << cart[2]
                << " mm, " << rad2deg(cart[3]) << ", " << rad2deg(cart[4])
                << ", " << rad2deg(cart[5]) << " deg]";
            return oss.str();
        }
    }

    RemotePlanRokaeCasClass::RemotePlanRokaeCasClass()
        : PlanBaseClass()
    {
    }

    RemotePlanRokaeCasClass::~RemotePlanRokaeCasClass() = default;

    bool RemotePlanRokaeCasClass::readCurrentTcpTf(Eigen::Matrix4d &tcp_tf)
    {
        dc.shmArmOut.get(&dc.armOut);

        if (cart_pose_is_valid(dc.armOut.left_arm_cart))
        {
            tcp_tf = cart_array_to_tf(dc.armOut.left_arm_cart);
            return true;
        }

        if (all_finite(dc.armOut.left_arm_joints, kArmDof))
        {
            tcp_tf = qm_.getFwdKineT_rokae(dc.armOut.left_arm_joints, false);
            return true;
        }

        return false;
    }

    void RemotePlanRokaeCasClass::resetCartesianTracker(const Eigen::Matrix4d &tcp_tf)
    {
        const Eigen::Vector3d t = tcp_tf.block<3, 1>(0, 3);
        for (int i = 0; i < 3; ++i)
        {
            cart_pos_filter_[i] = ArmVelPlanner(
                static_cast<float>(kCartesianMaxVelocityMmS),
                static_cast<float>(kCartesianMaxAccelerationMmS2),
                static_cast<float>(kCartesianMaxJerkMmS3),
                static_cast<float>(kCartesianFilterTauS),
                static_cast<float>(kFilterDt));
            cart_pos_filter_[i].reset(static_cast<float>(t[i]));
        }

        filtered_orientation_ = normalized_quat(tcp_tf.block<3, 3>(0, 0));
        angular_velocity_rad_ = 0.0;
        angular_acceleration_rad_ = 0.0;
        cart_filter_initialized_ = true;
        last_cmd_tcp_tf_ = tcp_tf;
        target_valid_ = true;
    }

    Eigen::Matrix4d RemotePlanRokaeCasClass::applyWorkspaceLimits(const Eigen::Matrix4d &desired_tf) const
    {
        Eigen::Matrix4d limited = desired_tf;

        const Eigen::Vector3d anchor_t = anchor_tcp_tf_.block<3, 1>(0, 3);
        const Eigen::Vector3d desired_t = desired_tf.block<3, 1>(0, 3);
        limited.block<3, 1>(0, 3) = anchor_t + clamp_norm(desired_t - anchor_t, kMaxAnchorDeltaMm);

        limited.block<3, 3>(0, 0) = slerp_limited_rotation(
            anchor_tcp_tf_.block<3, 3>(0, 0),
            desired_tf.block<3, 3>(0, 0),
            kMaxAnchorRotRad);

        return limited;
    }

    Eigen::Matrix4d RemotePlanRokaeCasClass::clipReferenceError(const Eigen::Matrix4d &desired_tf) const
    {
        if (!cart_filter_initialized_ || !target_valid_)
        {
            return desired_tf;
        }

        Eigen::Matrix4d limited = desired_tf;
        const Eigen::Vector3d last_t = last_cmd_tcp_tf_.block<3, 1>(0, 3);
        const Eigen::Vector3d desired_t = desired_tf.block<3, 1>(0, 3);
        limited.block<3, 1>(0, 3) = last_t + clamp_norm(desired_t - last_t, kCartesianErrorClipMm);

        limited.block<3, 3>(0, 0) = slerp_limited_rotation(
            last_cmd_tcp_tf_.block<3, 3>(0, 0),
            desired_tf.block<3, 3>(0, 0),
            kRotationalErrorClipRad);

        return limited;
    }

    Eigen::Matrix4d RemotePlanRokaeCasClass::filterCartesianTarget(const Eigen::Matrix4d &desired_tf)
    {
        if (!cart_filter_initialized_)
        {
            resetCartesianTracker(desired_tf);
        }

        const Eigen::Matrix4d clipped_tf = clipReferenceError(desired_tf);
        Eigen::Matrix4d filtered_tf = clipped_tf;

        const Eigen::Vector3d clipped_t = clipped_tf.block<3, 1>(0, 3);
        const Eigen::Vector3d last_t = last_cmd_tcp_tf_.block<3, 1>(0, 3);
        for (int i = 0; i < 3; ++i)
        {
            filtered_tf(i, 3) = cart_pos_filter_[i].update(
                static_cast<float>(clipped_t[i]),
                static_cast<float>(last_t[i]));
        }

        Eigen::Quaterniond q_current = filtered_orientation_.normalized();
        Eigen::Quaterniond q_target = normalized_quat(clipped_tf.block<3, 3>(0, 0));
        if (q_current.dot(q_target) < 0.0)
        {
            q_target.coeffs() *= -1.0;
        }

        const double angle = q_current.angularDistance(q_target);
        if (angle <= kRotationalSnapRad &&
            std::abs(angular_velocity_rad_) <= deg2rad(0.5) &&
            std::abs(angular_acceleration_rad_) <= deg2rad(5.0))
        {
            filtered_orientation_ = q_target;
            angular_velocity_rad_ = 0.0;
            angular_acceleration_rad_ = 0.0;
        }
        else if (angle > 1e-9)
        {
            double desired_velocity = angle / kRotationalFilterTauS;
            desired_velocity = std::min(desired_velocity, kRotationalMaxVelocityRadS);

            const double braking_velocity =
                std::sqrt(std::max(0.0, 2.0 * kRotationalMaxAccelerationRadS2 * angle));
            desired_velocity = std::min(desired_velocity, braking_velocity);

            double desired_acceleration = (desired_velocity - angular_velocity_rad_) / kFilterDt;
            desired_acceleration = clamp_scalar(
                desired_acceleration,
                -kRotationalMaxAccelerationRadS2,
                kRotationalMaxAccelerationRadS2);

            const double max_acc_step = kRotationalMaxJerkRadS3 * kFilterDt;
            angular_acceleration_rad_ += clamp_scalar(
                desired_acceleration - angular_acceleration_rad_,
                -max_acc_step,
                max_acc_step);
            angular_acceleration_rad_ = clamp_scalar(
                angular_acceleration_rad_,
                -kRotationalMaxAccelerationRadS2,
                kRotationalMaxAccelerationRadS2);

            angular_velocity_rad_ += angular_acceleration_rad_ * kFilterDt;
            angular_velocity_rad_ = clamp_scalar(angular_velocity_rad_, 0.0, kRotationalMaxVelocityRadS);

            const double step_angle = std::min(angle, angular_velocity_rad_ * kFilterDt);
            if (step_angle >= angle - 1e-9)
            {
                filtered_orientation_ = q_target;
                angular_velocity_rad_ = 0.0;
                angular_acceleration_rad_ = 0.0;
            }
            else
            {
                filtered_orientation_ = q_current.slerp(step_angle / angle, q_target).normalized();
            }
        }

        filtered_tf.block<3, 3>(0, 0) = filtered_orientation_.toRotationMatrix();
        return filtered_tf;
    }

    void RemotePlanRokaeCasClass::writeCartesianTarget(
        const Eigen::Matrix4d &tcp_tf,
        QWheel::outputStruct &outRef)
    {
        double cart[6] = {};
        tf_to_cart_array(tcp_tf, cart);

        dc.shmArmIn.get(&dc.armIn, true);
        std::copy_n(cart, 6, dc.armIn.left_arm_cart);
        std::fill_n(dc.armIn.right_arm_cart, 6, 0.0);
        dc.shmArmIn.set(&dc.armIn);

        std::copy_n(cart, 6, outRef.rob.arm_pose_left_exp);
        outRef.rob.arm_pose_left_exp[6] = 0.0;
        last_cmd_tcp_tf_ = tcp_tf;
        target_valid_ = true;
    }

    void RemotePlanRokaeCasClass::writeGripper(bool open, QWheel::outputStruct &outRef)
    {
        outRef.rob.gripper_pose[0] = dc.gripperOut.gripper[0];
        outRef.rob.gripper_pose[1] = 0.0;
        outRef.rob.gripper_pose_exp[0] = open ? 1.0 : 0.0;
        outRef.rob.gripper_pose_exp[1] = 0.0;

        dc.effectorCtrl.getFromShm();
        dc.effectorCtrl.j[0][0] = static_cast<float>(outRef.rob.gripper_pose_exp[0]);
        dc.effectorCtrl.w[0][0] = 0.0f;
        if (dc.effectorDof > 0)
        {
            dc.effectorCtrl.j[1][0] = 0.0f;
            dc.effectorCtrl.w[1][0] = 0.0f;
        }
        dc.effectorCtrl.setToShm();

        dc.gripperIn.gripper[0] = outRef.rob.gripper_pose_exp[0];
        dc.gripperIn.gripper[1] = 0.0;
        dc.shmGripperIn.set(&dc.gripperIn);
    }

    bool RemotePlanRokaeCasClass::hey(const QWheel::inputStruct &inRef, QWheel::outputStruct &outRef)
    {
        PlanBaseClass::hey(inRef, outRef);
        (void)inRef;
        quitFlag = false;
        running_state = RUNNING;

        first_ = true;
        target_valid_ = false;
        cart_filter_initialized_ = false;
        left_action_was_active_ = false;
        left_grab_was_active_ = false;
        debug_tick_ = 0;

        dc.shmArmOut.get(&dc.armOut);
        dc.shmGripperOut.get(&dc.gripperOut);

        std::copy_n(dc.armOut.left_arm_joints, 7, outRef.rob.arm_joints_left);
        std::fill_n(outRef.rob.arm_joints_right, 7, 0.0);
        std::copy_n(dc.armOut.left_arm_joints, 7, outRef.rob.arm_joints_left_exp);
        std::fill_n(outRef.rob.arm_joints_right_exp, 7, 0.0);

        std::copy_n(dc.armOut.left_arm_cart, 6, outRef.rob.arm_pose_left);
        outRef.rob.arm_pose_left[6] = 0.0;
        std::fill_n(outRef.rob.arm_pose_right, 7, 0.0);
        std::copy_n(dc.armOut.left_arm_cart, 6, outRef.rob.arm_pose_left_exp);
        outRef.rob.arm_pose_left_exp[6] = 0.0;
        std::fill_n(outRef.rob.arm_pose_right_exp, 7, 0.0);

        Eigen::Matrix4d current_tf = Eigen::Matrix4d::Identity();
        if (!readCurrentTcpTf(current_tf))
        {
            current_tf = qm_.getFwdKineT_rokae(init_joint_, false);
        }

        anchor_tcp_tf_ = current_tf;
        resetCartesianTracker(current_tf);
        writeCartesianTarget(current_tf, outRef);

        left_gripper_open_ = dc.gripperOut.gripper[0] >= kGripperToggleThreshold;
        writeGripper(left_gripper_open_, outRef);

        outRef.sys.msg = "remote rokae cartesian ready";
        outRef.sys.running_mode = running_state;
        return true;
    }

    bool RemotePlanRokaeCasClass::run(const QWheel::inputStruct &inRef, QWheel::outputStruct &outRef)
    {
        ++debug_tick_;

        dc.shmArmOut.get(&dc.armOut);
        dc.shmGripperOut.get(&dc.gripperOut);

        std::copy_n(dc.armOut.left_arm_joints, 7, outRef.rob.arm_joints_left);
        std::fill_n(outRef.rob.arm_joints_right, 7, 0.0);
        std::copy_n(dc.armOut.left_arm_joints, 7, outRef.rob.arm_joints_left_exp);
        std::fill_n(outRef.rob.arm_joints_right_exp, 7, 0.0);
        std::copy_n(dc.armOut.left_arm_cart, 6, outRef.rob.arm_pose_left);
        outRef.rob.arm_pose_left[6] = 0.0;
        std::fill_n(outRef.rob.arm_pose_right, 7, 0.0);

        if (first_)
        {
            first_ = false;
            outRef.sys.msg = "enter remote rokae cartesian run";
            outRef.sys.running_mode = running_state;
            return quitFlag;
        }

        Eigen::Matrix4d current_tf = last_cmd_tcp_tf_;
        if (!target_valid_ || !cart_filter_initialized_)
        {
            Eigen::Matrix4d feedback_tf = Eigen::Matrix4d::Identity();
            if (readCurrentTcpTf(feedback_tf))
            {
                current_tf = feedback_tf;
                resetCartesianTracker(feedback_tf);
            }
        }

        if (inRef.remote.online)
        {
            vr_handler_.processRawData(inRef.remote.data, left_remote_cmd_, right_remote_cmd_);

            const bool left_grab_active = left_remote_cmd_.grab >= kGripperToggleThreshold;
            const bool left_grab_rising_edge = left_grab_active && !left_grab_was_active_;
            const bool left_action_rising_edge = left_remote_cmd_.action_flag && !left_action_was_active_;
            if (left_grab_rising_edge)
            {
                left_gripper_open_ = !left_gripper_open_;
            }

            if (left_remote_cmd_.init_flag)
            {
                resetCartesianTracker(current_tf);
                writeCartesianTarget(current_tf, outRef);
                outRef.sys.msg = "cartesian VR ignores X-home; hold current TCP";
                left_action_was_active_ = false;
            }
            else if (left_remote_cmd_.action_flag)
            {
                if (!left_action_was_active_)
                {
                    anchor_tcp_tf_ = target_valid_ ? last_cmd_tcp_tf_ : current_tf;
                    resetCartesianTracker(anchor_tcp_tf_);
                }

                Eigen::Matrix4d tf_delta_vr = qm_.getDeltaVR(left_remote_cmd_, false);
                Eigen::Matrix4d desired_tf = Eigen::Matrix4d::Identity();
                desired_tf.block<3, 3>(0, 0) =
                    anchor_tcp_tf_.block<3, 3>(0, 0) * tf_delta_vr.block<3, 3>(0, 0);
                desired_tf.block<3, 1>(0, 3) =
                    anchor_tcp_tf_.block<3, 1>(0, 3) + tf_delta_vr.block<3, 1>(0, 3);

                const Eigen::Matrix4d bounded_tf = applyWorkspaceLimits(desired_tf);
                const Eigen::Matrix4d cmd_tf = filterCartesianTarget(bounded_tf);
                writeCartesianTarget(cmd_tf, outRef);
                if (left_action_rising_edge || debug_tick_ % 25 == 0)
                {
                    const Eigen::Vector3d vr_delta = tf_delta_vr.block<3, 1>(0, 3);
                    const Eigen::Vector3d bounded_delta =
                        bounded_tf.block<3, 1>(0, 3) - anchor_tcp_tf_.block<3, 1>(0, 3);
                    const Eigen::Vector3d cmd_delta =
                        cmd_tf.block<3, 1>(0, 3) - anchor_tcp_tf_.block<3, 1>(0, 3);
                    const double rot_cmd_deg = rad2deg(
                        normalized_quat(anchor_tcp_tf_.block<3, 3>(0, 0))
                            .angularDistance(normalized_quat(cmd_tf.block<3, 3>(0, 0))));
                    std::cout << "[RemoteCas] action=1 rising=" << left_action_rising_edge
                              << " vr_delta_mm=" << fmt_vec3(vr_delta)
                              << " bounded_delta_mm=" << fmt_vec3(bounded_delta)
                              << " cmd_delta_mm=" << fmt_vec3(cmd_delta)
                              << " cmd_rot_deg=" << std::fixed << std::setprecision(2)
                              << rot_cmd_deg
                              << " cmd_cart=" << fmt_cart_pose(cmd_tf)
                              << std::endl;
                }
                outRef.sys.msg = "remote rokae cartesian active";
                left_action_was_active_ = true;
            }
            else
            {
                writeCartesianTarget(current_tf, outRef);
                if (debug_tick_ % 125 == 0)
                {
                    std::cout << "[RemoteCas] action=0 init=" << left_remote_cmd_.init_flag
                              << " hold_cart=" << fmt_cart_pose(current_tf)
                              << " hint=hold left LB to move Cartesian ServoL"
                              << std::endl;
                }
                outRef.sys.msg = "remote rokae cartesian hold";
                left_action_was_active_ = false;
            }

            writeGripper(left_gripper_open_, outRef);
            left_grab_was_active_ = left_grab_active;
        }
        else
        {
            writeCartesianTarget(current_tf, outRef);
            writeGripper(left_gripper_open_, outRef);
            left_action_was_active_ = false;
            left_grab_was_active_ = false;
            outRef.sys.msg = "remote offline, hold current cartesian target";
        }

        outRef.sys.running_mode = running_state;
        return quitFlag;
    }

    bool RemotePlanRokaeCasClass::bye(QWheel::inputStruct &inRef)
    {
        PlanBaseClass::bye(inRef);
        (void)inRef;

        Eigen::Matrix4d current_tf = last_cmd_tcp_tf_;
        Eigen::Matrix4d feedback_tf = Eigen::Matrix4d::Identity();
        if (readCurrentTcpTf(feedback_tf))
        {
            current_tf = feedback_tf;
        }

        dc.shmArmIn.get(&dc.armIn, true);
        double cart[6] = {};
        tf_to_cart_array(current_tf, cart);
        std::copy_n(cart, 6, dc.armIn.left_arm_cart);
        std::fill_n(dc.armIn.right_arm_cart, 6, 0.0);
        dc.shmArmIn.set(&dc.armIn);

        first_ = true;
        target_valid_ = false;
        cart_filter_initialized_ = false;
        left_action_was_active_ = false;
        left_grab_was_active_ = false;
        return true;
    }
}
