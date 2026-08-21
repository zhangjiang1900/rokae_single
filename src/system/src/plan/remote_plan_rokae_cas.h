#pragma once

#include "plan.h"
#include "qwheel_data.h"
#include "motion/arm_vel_planner.hpp"
#include "motion/qwheel_motion.h"
#include "vr_processing/vr_handler.h"

#include <Eigen/Dense>
#include <array>
#include <cstdint>

namespace Plan
{
    class RemotePlanRokaeCasClass final : public PlanBaseClass
    {
    private:
        VRHandler vr_handler_;
        QWheelMotion qm_;
        ArmDelta left_remote_cmd_{};
        ArmDelta right_remote_cmd_{};

        Eigen::Matrix4d anchor_tcp_tf_ = Eigen::Matrix4d::Identity();
        Eigen::Matrix4d last_cmd_tcp_tf_ = Eigen::Matrix4d::Identity();
        std::array<ArmVelPlanner, 3> cart_pos_filter_{};
        Eigen::Quaterniond filtered_orientation_ = Eigen::Quaterniond::Identity();
        double angular_velocity_rad_ = 0.0;
        double angular_acceleration_rad_ = 0.0;
        bool first_ = true;
        bool target_valid_ = false;
        bool cart_filter_initialized_ = false;
        bool left_action_was_active_ = false;
        bool left_grab_was_active_ = false;
        bool left_gripper_open_ = false;
        uint64_t debug_tick_ = 0;

        double init_joint_[7] = {
            deg2rad(0.000), deg2rad(11.729), deg2rad(0.000),
            deg2rad(47.249), deg2rad(0.000), deg2rad(31.022), deg2rad(0.000)};

        bool readCurrentTcpTf(Eigen::Matrix4d &tcp_tf);
        void resetCartesianTracker(const Eigen::Matrix4d &tcp_tf);
        void writeCartesianTarget(const Eigen::Matrix4d &tcp_tf, QWheel::outputStruct &outRef);
        Eigen::Matrix4d applyWorkspaceLimits(const Eigen::Matrix4d &desired_tf) const;
        Eigen::Matrix4d clipReferenceError(const Eigen::Matrix4d &desired_tf) const;
        Eigen::Matrix4d filterCartesianTarget(const Eigen::Matrix4d &desired_tf);
        void writeGripper(bool open, QWheel::outputStruct &outRef);

    public:
        RemotePlanRokaeCasClass();
        ~RemotePlanRokaeCasClass() override;

        bool hey(const QWheel::inputStruct &inRef, QWheel::outputStruct &outRef) override;
        bool run(const QWheel::inputStruct &inRef, QWheel::outputStruct &outRef) override;
        bool bye(QWheel::inputStruct &inRef) override;
    };
}
