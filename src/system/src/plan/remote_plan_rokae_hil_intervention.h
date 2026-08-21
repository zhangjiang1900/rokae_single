#pragma once

#include "plan.h"
#include "cartesian_home_definition.hpp"
#include "qwheel_data.h"
#include "qwheel_error.h"
#include "motion/cartesian_jacobian_guard.hpp"
#include "motion/home_retarget.hpp"
#include "motion/qwheel_motion.h"
#include "motion/robot_kinematic.h"
#include "motion/se3_new_2.hpp"
#include "vr_processing/vr_handler.h"

#include <Eigen/Dense>

#include <array>
#include <cstdint>

namespace Plan
{
    // HIL-only Cartesian VR plan. RemoteCas remains the unchanged recording
    // controller. This class writes arm/gripper commands only while LB is held;
    // release preserves the final smooth ServoL target and becomes read-only.
    // Every later LB press preserves the current Cartesian command with a zero
    // first VR delta. Live feedback remains available for guards/telemetry.
    class RemotePlanRokaeHilInterventionClass final : public PlanBaseClass
    {
    private:
        using CartesianPose = se3_online_filter::CartesianPose;
        using CartesianFilter = se3_online_filter::SE3CartesianPathPlanner;
        using CartesianGuard =
            cartesian_jacobian_guard::CartesianJacobianGuard;

        QWheelMotion qm_;
        VRHandler vr_handler_;
        ArmDelta left_remote_cmd_{};
        ArmDelta right_remote_cmd_{};
        CartesianFilter::Config teleop_filter_config_{};
        CartesianFilter::Config home_filter_config_{};
        CartesianFilter teleop_filter_{};
        CartesianFilter home_filter_{};
        CartesianGuard::Config cartesian_guard_config_{};
        CartesianGuard cartesian_guard_{};
        CartesianGuard::Result last_guard_result_{};
        cartesian_home_retarget::HomeRetarget home_retarget_{};

        Eigen::Matrix4d anchor_tcp_tf_ = Eigen::Matrix4d::Identity();
        Eigen::Matrix4d desired_tcp_tf_ = Eigen::Matrix4d::Identity();
        Eigen::Matrix4d reference_home_tf_ = Eigen::Matrix4d::Identity();
        Eigen::Matrix4d active_home_tf_ = Eigen::Matrix4d::Identity();
        CartesianPose desired_pose_{};
        CartesianPose last_command_pose_{};
        double last_command_cart_[6] = {};

        // Fixed canonical home used by the already calibrated VR mapping.
        // Do not edit this array when selecting another operational home.
        const std::array<double, 7> reference_home_joint_ = {
            deg2rad(0.000), deg2rad(11.729), deg2rad(0.000),
            deg2rad(47.249), deg2rad(0.000), deg2rad(31.022), deg2rad(0.000)};

        // Operational Cartesian home.  To retarget later, edit only these seven
        // joint angles; FK supplies XYZ/orientation and HomeRetarget maps the
        // complete canonical workspace.  Equal values currently mean identity.
        const std::array<double, 7> active_home_joint_ =
            cartesian_home::jointRadians();

        bool first_ = true;
        bool left_back_home_ = false;
        bool desired_pose_valid_ = false;
        bool last_command_cart_valid_ = false;
        bool left_action_was_active_ = false;
        bool suppress_action_until_release_ = false;
        bool release_settling_ = false;
        bool prev_init_flag_ = false;
        bool left_grab_was_active_ = false;
        bool left_gripper_open_ = false;
        bool home_elbow_active_ = false;
        double home_elbow_command_rad_ = 0.0;

        // Match joint Home completion semantics: the filtered fixed command
        // may finish with a small physical TCP residual.
        int home_settle_cnt_ = 0;
        int home_active_cnt_ = 0;
        int home_timeout_cycles_ = 0;
        uint64_t debug_tick_ = 0;
        uint64_t guard_reject_count_ = 0;

        bool readCurrentTcp(Eigen::Matrix4d &tcp_tf, CartesianPose &tcp_pose);
        bool readCurrentCartesianCommand(
            Eigen::Matrix4d &command_tf,
            CartesianPose &command_pose,
            double *raw_command_cart);
        bool readCurrentJoints(Vector7d &joints) const;
        bool configureHomeRetargeting();
        Eigen::Matrix4d buildRetargetedDesiredTcp(
            const Eigen::Matrix4d &active_anchor_tf,
            const Eigen::Matrix4d &vr_delta_tf) const;
        bool acceptCartesianCandidate(
            const CartesianPose &candidate_pose,
            const Eigen::Matrix4d &current_tf,
            const Vector7d &current_joints,
            const char *motion_phase);
        void resetCartesianTracker(
            const Eigen::Matrix4d &tcp_tf,
            const CartesianPose &tcp_pose);
        void updateRobotTelemetry(QWheel::outputStruct &outRef);
        void writeCartesianCommand(
            const CartesianPose &command_pose,
            QWheel::outputStruct &outRef);
        void writeGripper(QWheel::outputStruct &outRef);

    public:
        RemotePlanRokaeHilInterventionClass();
        ~RemotePlanRokaeHilInterventionClass() override;

        bool hey(const QWheel::inputStruct &inRef, QWheel::outputStruct &outRef) override;
        bool run(const QWheel::inputStruct &inRef, QWheel::outputStruct &outRef) override;
        bool bye(QWheel::inputStruct &inRef) override;
    };
}
