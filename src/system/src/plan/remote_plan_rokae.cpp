#include "remote_plan_rokae.h"
#include "timing/period_config_provider.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <ctime>
#include <cstring>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <sstream>

namespace Plan
{
    namespace
    {
        constexpr int kArmDof = 7;
        constexpr double kElapsedSevereS = 0.030;
        constexpr double kHomeSettleDurationS = 0.4;
        constexpr double kHomeTimeoutDurationS = 6.0;
        constexpr double kGripperToggleThreshold = 0.5;
        constexpr std::array<double, 7> kFilterVmaxDeg = {
            175.0, 175.0, 270.0, 270.0, 240.0, 240.0, 240.0};
        constexpr std::array<double, 7> kFilterAmaxDeg = {
            1300.0, 1000.0, 2500.0, 2500.0, 5000.0, 5000.0, 5000.0};
        constexpr std::array<double, 7> kFilterJmaxDeg = {
            13000.0, 10000.0, 20000.0, 20000.0, 40000.0, 40000.0, 40000.0};

        double filterPeriodS()
        {
            return system_timing::activeControlPeriodSeconds();
        }

        double writerPeriodS()
        {
            return filterPeriodS();
        }

        double elapsedTightS()
        {
            return filterPeriodS() * 0.75;
        }

        void configure_arm_write_filter(ArmVelPlanner &filter, int joint_index, double current)
        {
            const float tau = 0.5f;
            const float vmax = static_cast<float>(deg2rad(kFilterVmaxDeg[joint_index] / 4.0));
            const float amax = static_cast<float>(deg2rad(kFilterAmaxDeg[joint_index] / 4.0));
            const float jmax = static_cast<float>(deg2rad(kFilterJmaxDeg[joint_index] / 4.0));
            filter = ArmVelPlanner(
                vmax, amax, jmax, tau, static_cast<float>(filterPeriodS()));
            filter.reset(static_cast<float>(current));
        }

        void configure_filter_normal(ArmVelPlanner &filter, int joint_index, double current)
        {
            configure_arm_write_filter(filter, joint_index, current);
        }

        void init_filter_to_current(ArmVelPlanner &filter, double current)
        {
            filter.reset(static_cast<float>(current));
        }

        std::string now_string_ms()
        {
            const auto now = std::chrono::system_clock::now();
            const auto time_t_now = std::chrono::system_clock::to_time_t(now);
            const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                                now.time_since_epoch()) %
                1000;
            std::tm tm_now{};
            localtime_r(&time_t_now, &tm_now);

            std::ostringstream oss;
            oss << std::put_time(&tm_now, "%F %T")
                << "." << std::setw(3) << std::setfill('0') << ms.count();
            return oss.str();
        }

        std::string fmt_vec3(const Eigen::Vector3d &v, int precision = 3)
        {
            std::ostringstream oss;
            oss << std::fixed << std::setprecision(precision)
                << "[" << v.x() << ", " << v.y() << ", " << v.z() << "]";
            return oss.str();
        }

        std::string fmt_joint_deg(const std::array<double, kArmDof> &q, int precision = 3)
        {
            std::ostringstream oss;
            oss << std::fixed << std::setprecision(precision) << "[";
            for (int i = 0; i < kArmDof; ++i)
            {
                if (i > 0)
                {
                    oss << ", ";
                }
                oss << rad2deg(q[i]);
            }
            oss << "]";
            return oss.str();
        }

        std::string fmt_joint_deg_from_ptr(const double *q, int precision = 3)
        {
            std::array<double, kArmDof> arr{};
            for (int i = 0; i < kArmDof; ++i)
            {
                arr[i] = q[i];
            }
            return fmt_joint_deg(arr, precision);
        }

        std::string fmt_rotvec_deg(const Eigen::Matrix3d &rot, int precision);

        std::string fmt_tf4(const Eigen::Matrix4d &tf)
        {
            std::ostringstream oss;
            oss << "[";
            for (int r = 0; r < 4; ++r)
            {
                if (r > 0)
                {
                    oss << "; ";
                }
                oss << "[" << tf(r, 0) << ", " << tf(r, 1) << ", " << tf(r, 2) << ", " << tf(r, 3) << "]";
            }
            oss << "]";
            return oss.str();
        }

        Eigen::Vector3d rotation_to_rotvec_deg(const Eigen::Matrix3d &rot)
        {
            Eigen::AngleAxisd aa(rot);
            Eigen::Vector3d rotvec = aa.axis() * aa.angle();
            if (!std::isfinite(rotvec.x()) || !std::isfinite(rotvec.y()) || !std::isfinite(rotvec.z()))
            {
                rotvec.setZero();
            }
            return rotvec * 180.0 / M_PI;
        }

        std::string fmt_rotvec_deg(const Eigen::Matrix3d &rot, int precision = 2)
        {
            return fmt_vec3(rotation_to_rotvec_deg(rot), precision);
        }

        std::string fmt_posture6_from_tf(const Eigen::Matrix4d &tf)
        {
            const Eigen::Vector3d xyz = tf.block<3, 1>(0, 3);
            const Eigen::Vector3d rpy = tf.block<3, 3>(0, 0).eulerAngles(0, 1, 2) * 180.0 / M_PI;
            std::ostringstream oss;
            oss << std::fixed << std::setprecision(3)
                << "[" << xyz.x() << ", " << xyz.y() << ", " << xyz.z()
                << ", " << rpy.x() << ", " << rpy.y() << ", " << rpy.z() << "]";
            return oss.str();
        }

        const char *elapsed_status_string(double elapsed_s)
        {
            if (elapsed_s > kElapsedSevereS)
            {
                return "SEVERE_OVERRUN";
            }
            if (elapsed_s > writerPeriodS())
            {
                return "OVERRUN";
            }
            if (elapsed_s >= elapsedTightS())
            {
                return "TIGHT";
            }
            return "OK";
        }

        std::string classify_sol_fail_reason(const std::string &err_msg,
                                             bool ik_success,
                                             bool same_to_q_now_left)
        {
            if (same_to_q_now_left && ik_success)
            {
                return "not-a-fail: solver_success_and_same_to_q_now_left";
            }
            if (ik_success)
            {
                return "solver_success";
            }
            if (err_msg.find("joint limits") != std::string::npos ||
                err_msg.find("violate VFA7 joint limits") != std::string::npos)
            {
                return "joint_limit_violation";
            }
            if (err_msg.find("workspace") != std::string::npos ||
                err_msg.find("out of workspace") != std::string::npos ||
                err_msg.find("too close to shoulder") != std::string::npos)
            {
                return "workspace_or_reachability";
            }
            if (err_msg.find("continuity") != std::string::npos)
            {
                return "continuity_reject";
            }
            if (err_msg.find("singularity") != std::string::npos ||
                err_msg.find("Singularity") != std::string::npos)
            {
                return "singularity";
            }
            if (err_msg.find("move distance too large") != std::string::npos)
            {
                return "move_distance_too_large";
            }
            if (err_msg.find("No IK solution") != std::string::npos)
            {
                return "no_ik_solution";
            }
            if (err_msg.find("returned-q_prev") != std::string::npos ||
                err_msg.find("keep seed") != std::string::npos)
            {
                return "seed_held_by_solver";
            }
            return err_msg.empty() ? "unknown" : err_msg;
        }
    }

    RemotePlanRokaeClass::RemotePlanRokaeClass()
        : PlanBaseClass()
    {
    }

    RemotePlanRokaeClass::~RemotePlanRokaeClass() = default;

    bool RemotePlanRokaeClass::hey(const QWheel::inputStruct &inRef, QWheel::outputStruct &outRef)
    {
        PlanBaseClass::hey(inRef, outRef);
        (void)inRef;
        quitFlag = false;
        running_state = RUNNING;

        try
        {
            hey_first_ = false;
            first_ = true;
            left_back_home_ = false;
            left_arm_at_home_ = false;
            home_settle_cnt_ = 0;
            home_active_cnt_ = 0;
            flag_remote_left_ = true;
            left_grab_was_active_ = false;

            vr_delta_pose_left_.init_flag = false;
            vr_delta_pose_left_.action_flag = false;
            vr_delta_pose_left_.pos_delta.setZero();
            vr_delta_pose_left_.rot_delta.setIdentity();
            vr_delta_pose_left_.grab = 0.0;
            vr_delta_pose_left_.joystick = 0.0;
            vr_delta_pose_left_.enable = false;

            left_remote_cmd_ = vr_delta_pose_left_;
            right_remote_cmd_ = vr_delta_pose_left_;

            dc.shmArmOut.get(&dc.armOut);
            dc.shmGripperOut.get(&dc.gripperOut);
            left_gripper_open_ = dc.gripperOut.gripper[0] >= kGripperToggleThreshold;

            std::memcpy(outRef.rob.arm_joints_left, dc.armOut.left_arm_joints, sizeof(dc.armOut.left_arm_joints));
            std::memset(outRef.rob.arm_joints_right, 0, sizeof(outRef.rob.arm_joints_right));
            std::memcpy(outRef.rob.arm_joints_left_exp, dc.armOut.left_arm_joints, sizeof(dc.armOut.left_arm_joints));
            std::memset(outRef.rob.arm_joints_right_exp, 0, sizeof(outRef.rob.arm_joints_right_exp));

            std::memcpy(outRef.rob.arm_pose_left, dc.armOut.left_arm_cart, sizeof(dc.armOut.left_arm_cart));
            std::memset(outRef.rob.arm_pose_right, 0, sizeof(outRef.rob.arm_pose_right));
            std::memcpy(outRef.rob.arm_pose_left_exp, dc.armOut.left_arm_cart, sizeof(dc.armOut.left_arm_cart));
            std::memset(outRef.rob.arm_pose_right_exp, 0, sizeof(outRef.rob.arm_pose_right_exp));
            outRef.rob.arm_pose_left_exp[6] = 0.0;

            std::memcpy(dc.armIn.left_arm_joints, dc.armOut.left_arm_joints, sizeof(dc.armOut.left_arm_joints));
            std::memset(dc.armIn.right_arm_joints, 0, sizeof(dc.armIn.right_arm_joints));
            std::memset(dc.armIn.left_arm_cart, 0, sizeof(dc.armIn.left_arm_cart));
            std::memset(dc.armIn.right_arm_cart, 0, sizeof(dc.armIn.right_arm_cart));
            dc.shmArmIn.set(&dc.armIn);

            outRef.rob.gripper_pose[0] = dc.gripperOut.gripper[0];
            outRef.rob.gripper_pose[1] = 0.0;
            outRef.rob.gripper_pose_exp[0] = left_gripper_open_ ? 1.0 : 0.0;
            outRef.rob.gripper_pose_exp[1] = 0.0;
            dc.gripperIn.gripper[0] = outRef.rob.gripper_pose_exp[0];
            dc.gripperIn.gripper[1] = 0.0;
            dc.shmGripperIn.set(&dc.gripperIn);

            std::memcpy(joints_cache_left_, dc.armOut.left_arm_joints, sizeof(joints_cache_left_));
            std::memcpy(joints_left_exp_, dc.armOut.left_arm_joints, sizeof(joints_left_exp_));

            outRef.sys.msg = "remote rokae ready";
            outRef.sys.running_mode = running_state;
            return true;
        }
        catch (const std::exception &e)
        {
            std::cerr << e.what() << std::endl;
            return false;
        }
    }

    bool RemotePlanRokaeClass::run(const QWheel::inputStruct &inRef, QWheel::outputStruct &outRef)
    {
        const auto cycle_begin = std::chrono::steady_clock::now();
        ++debug_tick_;

        bool last_remote_cmd_pos_delta_valid = false;
        bool last_remote_cmd_rot_delta_valid = false;
        bool last_tf_q_cache_valid = false;
        bool last_tf_delta_vr_valid = false;
        bool last_q_now_left_valid = false;
        bool last_tf_new_valid = false;
        bool last_sol_left_q_end_valid = false;
        bool last_sol_left_ik_success = false;
        std::string last_sol_left_err_msg;
        Eigen::Vector3d last_remote_cmd_pos_delta = Eigen::Vector3d::Zero();
        Eigen::Matrix3d last_remote_cmd_rot_delta = Eigen::Matrix3d::Identity();
        Eigen::Matrix4d last_tf_q_cache = Eigen::Matrix4d::Identity();
        Eigen::Matrix4d last_tf_delta_vr = Eigen::Matrix4d::Identity();
        Eigen::Matrix4d last_tf_new = Eigen::Matrix4d::Identity();
        Vector7d last_q_now_left = Vector7d::Zero();
        Vector7d last_sol_left_q_end = Vector7d::Zero();

        dc.shmArmOut.get(&dc.armOut);
        dc.shmGripperOut.get(&dc.gripperOut);

        std::memcpy(outRef.rob.arm_joints_left, dc.armOut.left_arm_joints, sizeof(dc.armOut.left_arm_joints));
        std::memset(outRef.rob.arm_joints_right, 0, sizeof(outRef.rob.arm_joints_right));
        std::memcpy(outRef.rob.arm_pose_left, dc.armOut.left_arm_cart, sizeof(dc.armOut.left_arm_cart));
        std::memset(outRef.rob.arm_pose_right, 0, sizeof(outRef.rob.arm_pose_right));

        left_arm_at_home_ = true;
        for (int i = 0; i < 7; ++i)
        {
            const double diff_l = std::abs(init_joint_[0][i] - dc.armOut.left_arm_joints[i]);
            if (diff_l >= epsilon_)
            {
                left_arm_at_home_ = false;
            }
        }

        if (first_)
        {
            first_ = false;

            std::memcpy(dc.armIn.left_arm_joints, dc.armOut.left_arm_joints, sizeof(dc.armOut.left_arm_joints));
            std::memset(dc.armIn.right_arm_joints, 0, sizeof(dc.armIn.right_arm_joints));
            std::memset(dc.armIn.left_arm_cart, 0, sizeof(dc.armIn.left_arm_cart));
            std::memset(dc.armIn.right_arm_cart, 0, sizeof(dc.armIn.right_arm_cart));
            dc.shmArmIn.set(&dc.armIn);

            for (int i = 0; i < 7; ++i)
            {
                init_filter_to_current(lowpass_filter_left_[i], dc.armOut.left_arm_joints[i]);
                init_filter_to_current(lowpass_filter_right_[i], 0.0);
                configure_filter_normal(lowpass_filter_left_[i], i, dc.armOut.left_arm_joints[i]);
                configure_filter_normal(lowpass_filter_right_[i], i, 0.0);
            }

            outRef.rob.arm_joints_left_exp[0] = dc.armOut.left_arm_joints[0];
            outRef.rob.arm_joints_left_exp[1] = dc.armOut.left_arm_joints[1];
            outRef.rob.arm_joints_left_exp[2] = dc.armOut.left_arm_joints[2];
            outRef.rob.arm_joints_left_exp[3] = dc.armOut.left_arm_joints[3];
            outRef.rob.arm_joints_left_exp[4] = dc.armOut.left_arm_joints[4];
            outRef.rob.arm_joints_left_exp[5] = dc.armOut.left_arm_joints[5];
            outRef.rob.arm_joints_left_exp[6] = dc.armOut.left_arm_joints[6];
            //std::memset(outRef.rob.arm_joints_right_exp, init_joint[0], sizeof(outRef.rob.arm_joints_right_exp));

            outRef.sys.msg = "enter remote rokae run";
            outRef.sys.running_mode = running_state;
            return quitFlag;
        }

        if (inRef.remote.online){

            vr_handler_.processRawData(inRef.remote.data, left_remote_cmd_, right_remote_cmd_);
            last_remote_cmd_pos_delta = left_remote_cmd_.pos_delta;
            last_remote_cmd_rot_delta = left_remote_cmd_.rot_delta;
            last_remote_cmd_pos_delta_valid = true;
            last_remote_cmd_rot_delta_valid = true;

            const bool left_grab_active = left_remote_cmd_.grab >= kGripperToggleThreshold;
            const bool left_grab_rising_edge = left_grab_active && !left_grab_was_active_;
            if (left_grab_rising_edge)
            {
                left_gripper_open_ = !left_gripper_open_;
            }

            left_arm_at_home_ = true;

            for (int i = 0; i < 7; ++i)
            {
                const double diff_l = std::abs(init_joint_[0][i] - dc.armOut.left_arm_joints[i]);
                if (diff_l >= epsilon_)//0.01 rad = 0.57 deg
                {
                    left_arm_at_home_ = false;
                }
            }

            // 回零触发：必须【边沿触发】——只在 init_flag(=VR button_X) 上升沿置位。
            // 若按 level(X 持续判为按下)反复置位，每次命令侧完成又被重置 -> 反复 reconfigure
            // 滤波器 -> buzzing（vr-back-home-deadlock 记录的失败教训之一）。
            {
                static bool s_prev_init_flag = false;
                if (left_remote_cmd_.init_flag && !s_prev_init_flag)
                {
                    std::cout << "[DIAG][back_home] init_flag 上升沿 -> 触发回 home"
                              << " | q_now(deg)=[";
                    for (int i = 0; i < 7; ++i)
                        std::cout << dc.armOut.left_arm_joints[i] * 180.0 / M_PI << (i < 6 ? ", " : "");
                    std::cout << "]" << std::endl;

                    left_back_home_ = true;      // 仅上升沿置位
                    home_settle_cnt_ = 0;
                    home_active_cnt_ = 0;
                }
                s_prev_init_flag = left_remote_cmd_.init_flag;
            }

            if (left_back_home_)
            {
                //std::cout << "左臂自动回原位中!!!" << std::endl;
                qm_.resetCache(true, false);

                // 命令侧到位：滤波轨迹(命令 getPosition)已到 home 的所有关节。
                // 滤波器会 snap 到目标，故到位后 getPosition 恒等于 init -> 计数稳定累加。
                constexpr double kHomeCmdTol = 1e-3;        // rad，命令到位容差(滤波已snap，几乎为0)
                const int home_settle_cycles =
                    system_timing::cyclesForDuration(
                        kHomeSettleDurationS, filterPeriodS());
                const int home_timeout_cycles =
                    system_timing::cyclesForDuration(
                        kHomeTimeoutDurationS, filterPeriodS());
                home_active_cnt_++;
                bool cmd_at_home = true;
                for (int i = 0; i < 7; ++i)
                {
                    if (std::abs(lowpass_filter_left_[i].getPosition() - init_joint_[0][i]) > kHomeCmdTol)
                    {
                        cmd_at_home = false;
                        break;
                    }
                }
                home_settle_cnt_ = cmd_at_home ? (home_settle_cnt_ + 1) : 0;

                // 完成：actual 进入精确阈值(精确回零) | 命令已到位并稳定(命令侧完成,接受残差) | 硬超时
                const bool home_done =
                    left_arm_at_home_ ||
                    (cmd_at_home && home_settle_cnt_ >= home_settle_cycles) ||
                    (home_active_cnt_ >= home_timeout_cycles);

                if (home_done)
                {
                    if (!left_arm_at_home_)
                    {
                        std::cout << "[DIAG][back_home] 命令侧完成(接受 actual 残差) settle="
                                  << home_settle_cnt_ << " active=" << home_active_cnt_
                                  << " | actual-init(deg)=[";
                        for (int i = 0; i < 7; ++i)
                            std::cout << (dc.armOut.left_arm_joints[i] - init_joint_[0][i]) * 180.0 / M_PI
                                      << (i < 6 ? ", " : "");
                        std::cout << "]" << std::endl;
                    }
                    std::cout << "--------------左臂回原位成功-----------" << std::endl;
                    left_back_home_ = false;
                    home_settle_cnt_ = 0;
                    home_active_cnt_ = 0;
                    std::memcpy(joints_cache_left_, dc.armOut.left_arm_joints, sizeof(joints_cache_left_));
                    std::memcpy(joints_left_exp_, dc.armOut.left_arm_joints, sizeof(joints_left_exp_));
                    qm_.updateLeftHomeRotationCorrection(dc.armOut.left_arm_joints, init_joint_[0]);


                    for (int i = 0; i < 7; ++i)
                    {
                        init_filter_to_current(lowpass_filter_left_[i], dc.armOut.left_arm_joints[i]);
                        configure_filter_normal(lowpass_filter_left_[i], i, dc.armOut.left_arm_joints[i]);
                    }

                }
                else
                {
                    std::memcpy(outRef.rob.arm_joints_left_exp, init_joint_[0], sizeof(init_joint_[0]));
                    outRef.sys.msg = "left arm back home";
                }
            }
            else
            {
                last_tf_q_cache = qm_.getFwdKineT_rokae(joints_cache_left_, false);
                last_tf_q_cache_valid = true;

                last_tf_delta_vr = qm_.getDeltaVR(left_remote_cmd_, false);
                last_tf_delta_vr_valid = true;

                const Eigen::Matrix3d R_cache = last_tf_q_cache.block<3, 3>(0, 0);
                const Eigen::Vector3d t_cache = last_tf_q_cache.block<3, 1>(0, 3);
                const Eigen::Matrix3d R_delta_vr = last_tf_delta_vr.block<3, 3>(0, 0);
                const Eigen::Vector3d t_delta_vr = last_tf_delta_vr.block<3, 1>(0, 3);
                last_tf_new = Eigen::Matrix4d::Identity();
                last_tf_new.block<3, 3>(0, 0) = R_cache * R_delta_vr;
                last_tf_new.block<3, 1>(0, 3) = t_cache + t_delta_vr;
                last_tf_new_valid = true;

                for (int i = 0; i < kArmDof; ++i)
                {
                    last_q_now_left(i) = dc.armOut.left_arm_joints[i];
                }
                last_q_now_left_valid = true;

                if (left_remote_cmd_.action_flag == 1)
                {
                    vr_delta_pose_left_ = left_remote_cmd_;
                    const bool ik_ok =
                        qm_.quatIK_rokae(vr_delta_pose_left_, dc.armOut.left_arm_joints, joints_left_exp_, joints_cache_left_, 0);
                    last_sol_left_ik_success = ik_ok;
                    last_sol_left_err_msg = ik_ok ? std::string() : std::string("quatIK_rokae failed");
                    last_sol_left_q_end_valid = true;
                    for (int i = 0; i < kArmDof; ++i)
                    {
                        last_sol_left_q_end(i) = joints_left_exp_[i];
                    }
                    std::memcpy(outRef.rob.arm_joints_left_exp, joints_left_exp_, sizeof(joints_left_exp_));
                    flag_remote_left_ = true;
                }
                else
                {
                    if (!qm_.isJointDiff(joints_left_exp_, dc.armOut.left_arm_joints))
                    {
                        const bool ik_ok =
                            qm_.quatIK_rokae(vr_delta_pose_left_, dc.armOut.left_arm_joints, joints_left_exp_, joints_cache_left_, 0);
                        last_sol_left_ik_success = ik_ok;
                        last_sol_left_err_msg = ik_ok ? std::string() : std::string("quatIK_rokae failed after release");
                        last_sol_left_q_end_valid = true;
                        for (int i = 0; i < kArmDof; ++i)
                        {
                            last_sol_left_q_end(i) = joints_left_exp_[i];
                        }
                    }
                    else
                    {
                        std::memcpy(joints_cache_left_, dc.armOut.left_arm_joints, sizeof(joints_cache_left_));
                        last_sol_left_q_end_valid = false;
                        last_sol_left_ik_success = false;
                        last_sol_left_err_msg.clear();
                    }
                    std::memcpy(outRef.rob.arm_joints_left_exp, joints_left_exp_, sizeof(joints_left_exp_));
                    outRef.sys.msg = "single-arm remote rokae release settle";
                }
            }

            if (false && right_remote_cmd_.enable)
            {
                for (int i = 0; i < 7; ++i)
                {
                    outRef.rob.arm_joints_left_exp[i] = dc.armOut.left_arm_joints[i];
                    lowpass_filter_left_[i].reset(static_cast<float>(dc.armOut.left_arm_joints[i]));
                    configure_filter_normal(lowpass_filter_left_[i], i, dc.armOut.left_arm_joints[i]);
                }
                std::memcpy(joints_cache_left_, dc.armOut.left_arm_joints, sizeof(joints_cache_left_));
                std::memcpy(joints_left_exp_, dc.armOut.left_arm_joints, sizeof(joints_left_exp_));
                outRef.sys.msg = "remote rokae reset target to actual joints";
            }

            for (int i = 0; i < 7; ++i)
            {
                dc.armIn.right_arm_joints[i] = 0.0;
            }

            for (int i = 0; i < 7; ++i)
            {
                dc.armIn.left_arm_joints[i] = lowpass_filter_left_[i].update(outRef.rob.arm_joints_left_exp[i], dc.armOut.left_arm_joints[i]);
                dc.armIn.right_arm_joints[i] = 0.0;
            }

            std::memset(dc.armIn.left_arm_cart, 0, sizeof(dc.armIn.left_arm_cart));
            std::memset(dc.armIn.right_arm_cart, 0, sizeof(dc.armIn.right_arm_cart));

            dc.shmArmIn.set(&dc.armIn);

            std::memset(outRef.rob.arm_joints_right_exp, 0, sizeof(outRef.rob.arm_joints_right_exp));
            outRef.rob.gripper_pose[0] = dc.gripperOut.gripper[0];
            outRef.rob.gripper_pose[1] = 0.0;
            outRef.rob.gripper_pose_exp[0] = left_gripper_open_ ? 1.0 : 0.0;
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
           
            // [PERF] 下面整段 V2_DEBUG 只是日志，却每 0.008 s 周期 std::cout
            // 刷一大段(带 flush)，是 "VR发布线程过载/无法维持0.008 s周期"
            // 的主因，也会带来运动抖动。默认关闭；
            // 需要时 export ROKAE_V2_DEBUG=1 再启动节点即可恢复。
            static const bool v2_debug_enabled = (std::getenv("ROKAE_V2_DEBUG") != nullptr);
            if (v2_debug_enabled) {
            const std::array<double, 7> desired_target = [&]() {
                std::array<double, 7> q{};
                for (int i = 0; i < kArmDof; ++i)
                {
                    q[i] = outRef.rob.arm_joints_left_exp[i];
                }
                return q;
            }();
            const std::array<double, 7> current_cmd = [&]() {
                std::array<double, 7> q{};
                for (int i = 0; i < kArmDof; ++i)
                {
                    q[i] = dc.armIn.left_arm_joints[i];
                }
                return q;
            }();

            const double elapsed_s =
                std::chrono::duration<double>(
                    std::chrono::steady_clock::now() - cycle_begin).count();
            const char *elapsed_status = elapsed_status_string(elapsed_s);
            std::ostringstream debug_line;
            debug_line << "##############################\n"
                       << "[" << now_string_ms() << "] V2_DEBUG"
                       << " tick=" << debug_tick_ << "\n"
                       << "remote_cmd_pos_delta="
                       << (last_remote_cmd_pos_delta_valid ? fmt_vec3(last_remote_cmd_pos_delta, 6) : std::string("[]")) << "\n"
                       << "remote_cmd_rot_delta_rotvec_deg="
                       << (last_remote_cmd_rot_delta_valid ? fmt_rotvec_deg(last_remote_cmd_rot_delta, 3) : std::string("[]")) << "\n"
                       << "*********************************\n"
                       << "joints_cache_left=" << fmt_joint_deg_from_ptr(joints_cache_left_) << "\n"
                       << "tf_q_cache=\n"
                       << (last_tf_q_cache_valid ? fmt_tf4(last_tf_q_cache) : std::string("[]")) << "\n"
                       << "tf_q_cache_posture_xyzrpy="
                       << (last_tf_q_cache_valid ? fmt_posture6_from_tf(last_tf_q_cache) : std::string("[]")) << "\n"
                       << "tf_q_cache_rotvec_deg="
                       << (last_tf_q_cache_valid ? fmt_rotvec_deg(last_tf_q_cache.block<3, 3>(0, 0), 3) : std::string("[]")) << "\n"
                       << "*********************************\n"
                       << "tf_delta_vr=\n"
                       << (last_tf_delta_vr_valid ? fmt_tf4(last_tf_delta_vr) : std::string("[]")) << "\n"
                       << "tf_delta_vr_rotvec_deg="
                       << (last_tf_delta_vr_valid ? fmt_rotvec_deg(last_tf_delta_vr.block<3, 3>(0, 0), 3) : std::string("[]")) << "\n"
                       << "*********************************\n"
                       << "q_now_left=" << (last_q_now_left_valid ? ([&]() {
                            std::array<double, 7> q{};
                            for (int i = 0; i < kArmDof; ++i) q[i] = last_q_now_left(i);
                            return fmt_joint_deg(q);
                       })() : std::string("[]")) << "\n"
                       << "*********************************\n"
                       << "tf_new=\n"
                       << (last_tf_new_valid ? fmt_tf4(last_tf_new) : std::string("[]")) << "\n"
                       << "xyz q1 q2 q3 q4 = " << (last_tf_new_valid ? ([&]() {
                            const Eigen::Matrix3d r = last_tf_new.block<3, 3>(0, 0);
                            const Eigen::Quaterniond q(r);
                            std::ostringstream oss;
                            oss << last_tf_new(0, 3) << " " << last_tf_new(1, 3) << " " << last_tf_new(2, 3)
                                << " " << q.w() << " " << q.x() << " " << q.y() << " " << q.z()
                                << "  # q1=w, q2=x, q3=y, q4=z";
                            return oss.str();
                       })() : std::string("[]")) << "\n"
                       << "*********************************\n"
                       << "sol_left_q_end=" << (last_sol_left_q_end_valid ? ([&]() {
                            bool same_to_q_now_left = last_q_now_left_valid;
                            std::array<double, 7> q{};
                            for (int i = 0; i < kArmDof; ++i) {
                                q[i] = last_sol_left_q_end(i);
                                if (same_to_q_now_left &&
                                    std::abs(last_sol_left_q_end(i) - last_q_now_left(i)) >= 0.001) {
                                    same_to_q_now_left = false;
                                }
                            }
                            return same_to_q_now_left ? std::string("SAME_to_q_now_left")
                                                      : fmt_joint_deg(q);
                       })() : std::string("[]")) << "\n"
                       << "sol_fail_reason=" << (last_sol_left_q_end_valid ? ([&]() {
                            bool same_to_q_now_left = last_q_now_left_valid;
                            if (same_to_q_now_left) {
                                for (int i = 0; i < kArmDof; ++i) {
                                    if (std::abs(last_sol_left_q_end(i) - last_q_now_left(i)) >= 0.001) {
                                        same_to_q_now_left = false;
                                        break;
                                    }
                                }
                            }
                            return classify_sol_fail_reason(last_sol_left_err_msg,
                                                            last_sol_left_ik_success,
                                                            same_to_q_now_left);
                       })() : std::string("[]")) << "\n"
                       << "*********************************\n"
                       << "desired_target=" << fmt_joint_deg(desired_target) << "\n"
                       << "current_cmd=" << fmt_joint_deg(current_cmd) << "\n"
                       << "dc.armOut.left_arm_joints=" << fmt_joint_deg_from_ptr(dc.armOut.left_arm_joints) << "\n"
                       << "arm_out_left=" << fmt_joint_deg_from_ptr(dc.armOut.left_arm_joints) << "\n"
                       << "elapsed_s=" << elapsed_s << "\n"
                       << "elapsed_status=" << elapsed_status
                       << " (OK:<" << elapsedTightS()
                       << "s, TIGHT:" << elapsedTightS() << "~" << writerPeriodS()
                       << "s, OVERRUN:>" << writerPeriodS()
                       << "s, SEVERE:>" << kElapsedSevereS << "s)\n"
                       << "##############################";
            std::cout << debug_line.str() << std::endl;
            }  // if (v2_debug_enabled)
              
            left_grab_was_active_ = left_grab_active;
        }else{
            outRef.rob.vx_exp = 0;
            outRef.rob.vy_exp = 0;
            left_grab_was_active_ = false;

            std::memcpy(joints_cache_left_, dc.armOut.left_arm_joints, sizeof(joints_cache_left_));
            std::memcpy(joints_left_exp_, dc.armOut.left_arm_joints, sizeof(joints_left_exp_));
            std::memcpy(outRef.rob.arm_joints_left_exp, dc.armOut.left_arm_joints, sizeof(dc.armOut.left_arm_joints));

            for (int i = 0; i < 7; ++i)
            {
                init_filter_to_current(lowpass_filter_left_[i], dc.armOut.left_arm_joints[i]);
                configure_filter_normal(lowpass_filter_left_[i], i, dc.armOut.left_arm_joints[i]);
                dc.armIn.left_arm_joints[i] = dc.armOut.left_arm_joints[i];
                dc.armIn.right_arm_joints[i] = 0.0;
            }
            std::memset(dc.armIn.left_arm_cart, 0, sizeof(dc.armIn.left_arm_cart));
            std::memset(dc.armIn.right_arm_cart, 0, sizeof(dc.armIn.right_arm_cart));
            dc.shmArmIn.set(&dc.armIn);

            outRef.sys.msg = "remote offline, hold current joints";
            
            if (count % system_timing::cyclesForDuration(
                    8.0, filterPeriodS()) == 0)
            {
                std::cout << "遥操作设备不在线-remote.online: " << inRef.remote.online << std::endl;
            }
        }
        count++;
        return quitFlag;
       
    }

    bool RemotePlanRokaeClass::bye(QWheel::inputStruct &inRef)
    {
        PlanBaseClass::bye(inRef);

        dc.shmArmOut.get(&dc.armOut);
        std::memcpy(dc.armIn.left_arm_joints, dc.armOut.left_arm_joints, sizeof(dc.armOut.left_arm_joints));
        std::memset(dc.armIn.right_arm_joints, 0, sizeof(dc.armIn.right_arm_joints));
        std::memset(dc.armIn.left_arm_cart, 0, sizeof(dc.armIn.left_arm_cart));
        std::memset(dc.armIn.right_arm_cart, 0, sizeof(dc.armIn.right_arm_cart));
        dc.shmArmIn.set(&dc.armIn);

        first_ = true;
        hey_first_ = true;
        left_arm_at_home_ = false;
        left_back_home_ = true;
        flag_remote_left_ = true;
        left_grab_was_active_ = false;
        return true;
    }
}
