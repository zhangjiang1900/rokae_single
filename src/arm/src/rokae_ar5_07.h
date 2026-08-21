#include "common.h"

#include "rokae/robot.h"
#include "rokae/model.h"
#include "rokae/planner.h"
#include "rokae/data_types.h"
#include "share_memory/data_center.h"
#include "rokae/utility.h"
#include "rokae/motion_control_rt.h"
#include "rl_cartesian_se3_interpolator.hpp"
#include "timespec.h"
#include "wheel_config/period_config.hpp"
#include <chrono>
#include <cstdint>
#include <iostream>
#include <cstring>
#include <algorithm>
#include <array>
#include <vector>
#include <memory>
#include <mutex>
#include <thread>
#include <string>
#include <atomic>
#define PI (3.141592653589793)
#define rad2deg(x) ((x) * 180.0 / M_PI)
#define deg2rad(x) ((x) * M_PI / 180.0)

class AR5 {
    public:
        struct ServoProfileStatus {
            std::string profile;
            double period_s;
            bool active;
            int mode;
            std::string config_revision;
            std::string config_fingerprint;
        };

        std::mutex mtx;
        
        void setDriverRunLeft(bool run){
            is_driver_run_left = run;
        }

        void setServoModeLeft(bool mode){
            is_servo_mode_left = mode;
        }

        void setMotorRunLeft(bool run){
            is_motor_run_left = run;
        }

        bool isServoReadyLeft() const {
            return is_servo_mode_left && rt_servo_started_ && static_cast<bool>(rtCon_);
        }
        
        bool getDriverRunLeft() const{
            return is_driver_run_left;
        }

        // bool getServoRunLeft() const { 
        //     return is_servo_run_left;
        // }

        bool getMotorRunLeft() const {
            return is_motor_run_left;
        }
    private:
        rokae::xMateErProRobot robot_0;
    public:
        rokae::xMateModel<7> ik_model_;
    private:
        //rokae::xMateErProRobot robot_0;
        
        
        rokae::JointPosition act_joint_value_left;

        rokae::JointPosition act_cart_value_left;

        rokae::JointPosition cmd_joint_value_left;

        rokae::OperationState arm_state_left;

        //RobotStatus arm_status_left; // 机器人状态

        // 关节和笛卡尔速度向量
        std::vector<float> JointVel;
        std::vector<float> CartVel;
        
        int arm_dof = 7;
        //float my_vel_joint[2] = {def2rad(10), deg2rad(20)};
        float my_acc_joint[2] = {0.3, 0.3};
        float my_vel_cart[2] = {100.0, 100.0};
        float my_acc_cart[2] = {30, 30};
        float tol[2] = {0.1, 0.1};
        float id[2] = {0.0, 0.0};
        
         //MoveMode moveop[2] = {ABS, ABS};
        
        //是否上电
        bool is_motor_run_left = false;
        //是否使能
        bool is_driver_run_left = false;
        //是否处于伺服模式
        bool is_servo_mode_left = false;

        //     // 滤波器：变惯量开关，加速度限制，速度限制，控制周期，最小惯量限制，刚度系数，变惯量增益
        // FilterParams arm_filter_params[7] = {
        //     {1, 0.50, 0.10, 0.008, 1.0, 400, 1.2}, // 关节1参数
        //     {1, 0.60, 0.15, 0.008, 1.0, 450, 1.1}, // 关节2参数
        //     {1, 0.70, 0.20, 0.008, 1.0, 500, 1.0}, // 关节3参数
        //     {1, 0.80, 0.25, 0.008, 1.0, 550, 0.9}, // 关节4参数
        //     {1, 0.90, 0.40, 0.008, 1.0, 600, 0.8}, // 关节5参数
        //     {1, 0.90, 0.40, 0.008, 1.0, 600, 0.8}, // 关节6参数
        //     {1, 0.90, 0.40, 0.008, 1.0, 600, 0.8}  // 关节7参数
        //     // {1, 0.50, 0.10, 0.008, 1.0, 400, 1.2}, // 关节1参数
        //     // {1, 0.60, 0.15, 0.008, 1.0, 450, 1.1}, // 关节2参数
        //     // {1, 0.70, 0.25, 0.008, 1.0, 500, 1.0}, // 关节3参数
        //     // {1, 0.80, 0.30, 0.008, 1.0, 550, 0.9}, // 关节4参数
        //     // {1, 0.90, 0.40, 0.008, 1.0, 600, 0.8}, // 关节5参数
        //     // {1, 0.90, 0.40, 0.008, 1.0, 600, 0.8},  // 关节6参数
        //     // {1, 0.90, 0.40, 0.008, 1.0, 600, 0.8}   // 关节7参数
        // };
        // LowFilter arm_filters[7];
        // LowFilter joint_filter_left[7];
        // LowFilter joint_filter_right[7];

        Data::dataCenterClass &dc;
        rokae::JointPosition actJoint[2];
        rokae::JointPosition cmdJoint[2];

        //rokae::CartesianPosition actCartEuler[2];
        rokae::CartesianPosition actCartEuler[2];     //
        rokae::CartesianPosition actCartPose[2];   // 结构化位姿
        Eigen::Matrix3d actRot[2];                 // 旋转矩阵
        Eigen::Quaterniond actCartQuat[2];         // 四元数

        rokae::CartesianPosition cmdCartEuler[2];   // 结构化位姿
        Eigen::Matrix3d cmdRot[2];                 // 旋转矩阵
        Eigen::Quaterniond cmdCartQuat[2];         // 四元数
        bool cmd_cart_valid_[2] = {false, false};

        rokae::JointPosition jPos[2];
        rokae::CartesianPosition cPose[2];
        rokae::CartesianPosition ePose[2];
        rokae::CartesianPosition mPose[2];

        pthread_t _controlThreadHandle;
        pthread_attr_t attr;
        struct sched_param param;

        std::error_code ret_left;
        //rokae::MoveExecution::Error err_left;
        int login_ret = 1;
        int power_ret = 1;
        int enable_ret = 1;
        std::atomic<int> mode_ret{1};
        int32_t last_error_id_ = 0;
        std::string last_error_timestamp_;
        std::string last_error_content_;

        //real time control
        std::shared_ptr<rokae::RtMotionControlCobot<7>> rtCon_;
        bool rt_servo_started_ = false;
        bool rt_joint_servo_active_ = false;
        bool rt_vla_servo_active_ = false;
        bool rt_cartesian_servo_active_ = false;
        std::atomic<bool> rt_switching_{false};
        std::atomic<bool> rt_state_receiving_{false};
        using PeriodProfile = wheel_utils::wheel_config::PeriodConfig::Profile;
        std::array<wheel_utils::wheel_config::ServoSdkTiming,
            wheel_utils::wheel_config::PeriodConfig::kProfileCount>
            servo_profiles_{};
        std::chrono::steady_clock::duration state_receive_period_{};
        mutable std::mutex control_profile_mtx_;
        std::string active_servo_profile_{"none"};
        double active_servo_period_s_{0.0};
        std::string period_config_revision_;
        std::string period_config_fingerprint_;
        // Loaded once from period_config.json before any servo mode is enabled.
        double servo_period_s_ = 0.0;
        double servo_lookahead_s_ = 0.0;
        double servo_gain_ = 0.0;

        // Cartesian ServoL only: getJointPos() expects a flange pose, while
        // ServoL commands contain the configured TCP/end pose in base.
        std::array<double, 16> rt_tcp_to_flange_tf_{
            1.0, 0.0, 0.0, 0.0,
            0.0, 1.0, 0.0, 0.0,
            0.0, 0.0, 1.0, 0.0,
            0.0, 0.0, 0.0, 1.0};
        std::array<double, 16> rt_last_safe_cart_tf_{};
        double rt_last_safe_cart_elbow_ = 0.0;
        bool rt_has_last_safe_cart_ = false;

        // VLA joint ServoJ has its own second-based central timing profile.
        // Python-side VLA executors can still update the shared-memory target at a
        // lower policy cadence (for example 30 Hz chunk playback), while this RT
        // loop continuously tracks the latest target.
        double servo_period_vla_s_ = 0.0;
        double servo_lookahead_vla_s_ = 0.0;
        double servo_kp_vla_ = 0.0;

        double servo_period_rl_s_ = 0.0;
        double servo_lookahead_rl_s_ = 0.0;
        double servo_kp_rl_ = 0.0;
        double rl_transition_period_s_ = 0.1;
        bool rt_rl_cart_interpolation_enabled_ = true;
        rokae_arm::RlCartesianSe3Interpolator rt_rl_cart_interpolator_{0.1};
        std::uint64_t rt_rl_cart_send_count_ = 0;
        std::uint64_t rt_rl_cart_retarget_count_ = 0;
        std::uint64_t rt_rl_cart_ik_reject_count_ = 0;
        std::uint64_t rt_rl_cart_shadow_allow_count_ = 0;
        std::uint64_t rt_rl_cart_cycle_overrun_count_ = 0;

        void selectVrJointProfile(PeriodProfile profile);
        void selectDirectJointProfile(PeriodProfile profile);
        void selectCartesianProfile(PeriodProfile profile);
        bool switchServoModeVrJointImpl(bool servo_mode);
        bool switchServoModeDirectJointImpl(bool servo_mode);
        bool switchServoModeCartesianImpl(bool servo_mode);


        std::atomic<bool> is_servo_mode_{false};      // 实时循环只读的伺服模式标志
        std::atomic<int> servo_mode_mask_{0};  // bit0=left, bit1=right

    
    
    public:
        AR5();
        ~AR5();
        
        // 线程启动函数
        // static void *threadFuncSetJoint(void *arg);
        // static void *threadFuncGetJoint(void *arg);
        static void *threadFuncControl(void *arg);
        void *_controlThreadFunc_joint();
        void *_controlThreadFunc_VLA();
        void *_controlThreadFunc_Cas();
        bool _start();
        bool clearError();
        bool holdOnArm();

        int getLoginResult() const { return login_ret; }
        int getPowerResult() const { return power_ret; }
        int getEnableResult() const { return enable_ret; }
        int getServoMode() const { return mode_ret.load(); }
        ServoProfileStatus getControlProfileStatus() const;
        bool updateRobStatus_left();
        bool updateRobStatus_right();
        bool getError();

        bool enableMunip();
        bool disableMunip();
        bool switchServoMode_vr(bool servo_mode);
        bool switchServoMode_VLA(bool servo_mode);
        bool switchServoMode_RL(bool servo_mode);
        bool switchServoModeVrJoint(bool servo_mode);
        bool switchServoModeVrCart(bool servo_mode);
        bool switchServoModeVlaJoint(bool servo_mode);
        bool switchServoModeVlaCart(bool servo_mode);
        bool switchServoModeRlJoint(bool servo_mode);
        bool switchServoModeRlCart(bool servo_mode);

        bool setJoint_left(const std::vector<float> &JointPos, bool block);
        bool setJoint_right(const std::vector<float> &JointPos, bool block);

        bool solveDeltaIkLeft(
            const std::array<double, 7> &seed_joints,
            const std::array<double, 7> &anchor_joints,
            const std::array<double, 3> &delta_pos_mm,
            const std::array<double, 9> &delta_rot,
            std::array<double, 7> &solution_joints,
            int &solver_code,
            std::string &message,
            rokae::CartesianPosition *anchor_pose_out = nullptr,
            rokae::CartesianPosition *target_pose_out = nullptr);
        bool calcFkLeft(
            const std::array<double, 7> &joints,
            rokae::CartesianPosition &pose,
            int &solver_code,
            std::string &message,
            long long *fk_lock_wait_us = nullptr,
            long long *fk_model_calc_us = nullptr);

        bool setJointServo(double *JPos_left, double *JPos_right);

        bool setCartesian_left(const std::vector<float> &CartesionPos, double elbow, bool has_elbow, bool block);
        bool setCartesian_right(const std::vector<float> &CartesionPos, double elbow, bool has_elbow, bool block);

        bool setCartesianServo_left(const std::vector<double> &CPos);
        bool setCartesianServo_right(const std::vector<double> &CPos);

        bool setCircularMove_left(const std::vector<float> &end_pos, double end_elbow, bool end_has_elbow,
             const std::vector<float> &mid_pos, double mid_elbow, bool mid_has_elbow, bool is_block);

        bool setCircularMove_right(const std::vector<float> &end_pos, double end_elbow, bool end_has_elbow, 
            const std::vector<float> &mid_pos, double mid_elbow, bool mid_has_elbow, bool is_block);

        bool getMotorActual(std::vector<float> &actJointVel, 
            std::vector<float> &actCartVel, 
            std::vector<float> &actQuatVel,
            std::error_code &ec
        );
        bool getMotorCommand(std::vector<float> &cmdJointVel, 
            std::vector<float> &cmdQuatVel,
            std::error_code &ec
        );

        bool getMotorStatus(rokae::OperationState &status_0, std::error_code &ec);

        bool getError(int32_t &errorCode_l);

        bool setSpeed(const std::vector<float> &vel_cart, const std::vector<float> &acc_cart,
                    const std::vector<float> &vel_joint, const std::vector<float> &acc_joint);

        float calJointsDistances(
            const std::vector<float> &currentLeft,
            //const std::vector<float> &currentRight,
            const std::vector<float> &desiredLeft
            //const std::vector<float> &desiredRight
        );

        bool initFilterJoints();
        // void setFilterJoints(JointValue *JPos, LowFilter *joint_filter);
        // void getFilterJoints(JointValue *JPos, LowFilter *joint_filter);
        bool setLightStrip(int color);
};
