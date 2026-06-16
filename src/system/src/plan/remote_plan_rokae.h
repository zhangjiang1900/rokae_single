#pragma once

#include "plan.h"
#include "qwheel_data.h"
#include "qwheel_error.h"
#include "motion/robot_kinematic.h"
#include "motion/arm_lowfilter.h"
#include "motion/arm_vel_planner.hpp"
#include "motion/qwheel_motion.h"
#include "motion/rokae_kinematic_solver.hpp"
#include "vr_processing/vr_handler.h"

#include <array>
#include <cstdint>
#include <cstring>
#include <string>

namespace Plan
{
    class RemotePlanRokaeClass final : public PlanBaseClass
    {
    private:
        ArmDelta vr_delta_pose_left_{};
        bool flag_remote_left_ = true;

        double joints_cache_left_[7] = {
            deg2rad(0.000), deg2rad(30.000), deg2rad(0.000),
            deg2rad(60.000), deg2rad(0.000), deg2rad(0.000), deg2rad(0.000)};
        double joints_left_exp_[7] = {
            deg2rad(0.000), deg2rad(30.000), deg2rad(0.000),
            deg2rad(60.000), deg2rad(0.000), deg2rad(0.000), deg2rad(0.000)};

        double init_joint_[2][7] = {
            {deg2rad(0.000), deg2rad(11.729), deg2rad(0.000),
             deg2rad(47.249), deg2rad(0.000), deg2rad(31.022), deg2rad(0.000)},
            {deg2rad(-130.000), deg2rad(-75.000), deg2rad(105.000),
             deg2rad(-100.000), deg2rad(-5.000), deg2rad(30.000), deg2rad(-70.000)}};

        QWheelMotion qm_;
        VRHandler vr_handler_;
        ArmDelta left_remote_cmd_{};
        ArmDelta right_remote_cmd_{};
        ArmVelPlanner lowpass_filter_left_[7];
        ArmVelPlanner lowpass_filter_right_[7];

        bool first_ = true;
        bool hey_first_ = true;
        bool left_arm_at_home_ = false;
        bool left_back_home_ = false;
        // 回零到位阈值。0.01rad(0.57°)太紧：实测 J4 伺服稳态误差 0.794° 进不了带，
        // 导致 left_back_home_ 永不清除、LB 失效。放宽到 0.025rad(1.43°)覆盖该误差并留余量。
        double epsilon_ = 0.025;
        uint64_t debug_tick_ = 0;
        bool left_grab_was_active_ = false;
        bool left_gripper_open_ = false;

    public:
        RemotePlanRokaeClass();
        ~RemotePlanRokaeClass() override;

        bool hey(const QWheel::inputStruct &inRef, QWheel::outputStruct &outRef) override;
        bool run(const QWheel::inputStruct &inRef, QWheel::outputStruct &outRef) override;
        bool bye(QWheel::inputStruct &inRef) override;
    };
}
