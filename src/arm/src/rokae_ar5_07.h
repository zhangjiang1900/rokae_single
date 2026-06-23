#include "common.h"

#include "rokae/robot.h"
#include "rokae/model.h"
#include "rokae/planner.h"
#include "rokae/data_types.h"
#include "share_memory/data_center.h"
#include "rokae/utility.h"
#include "rokae/motion_control_rt.h"
#include "timespec.h"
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
            return is_servo_mode_left && rt_joint_servo_started_ && static_cast<bool>(rtCon_);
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
        int mode_ret = 1;
        int32_t last_error_id_ = 0;
        std::string last_error_timestamp_;
        std::string last_error_content_;

        //real time control
        std::shared_ptr<rokae::RtMotionControlCobot<7>> rtCon_;
        bool rt_joint_servo_started_ = false;
        bool rt_use_control_loop_fallback_ = false;
        bool rt_use_control_loop_v3_ = false;
        bool rt_control_loop_v3_started_ = false;
        bool rt_use_control_loop_v4_ = false;
        bool rt_control_loop_v4_started_ = false;
        bool rt_use_control_loop_v5_ = false;
        bool rt_control_loop_v5_started_ = false;
        bool rt_use_control_loop_v6_ = false;
        bool rt_control_loop_v6_started_ = false;
        bool rt_use_control_loop_v7_ = false;
        bool rt_control_loop_v7_started_ = false;
        std::thread rt_v5_servoj_thread_;
        std::atomic<bool> rt_v5_servoj_thread_stop_{false};
        std::atomic<bool> rt_v5_servoj_thread_running_{false};
        std::atomic<bool> rt_switching_{false};
        std::atomic<bool> rt_state_receiving_{false};
        std::unique_ptr<rokae::xMateModel<7>> follow_model_v3_;
        std::unique_ptr<rokae::FollowPosition<7>> follow_position_v3_;
        std::atomic<uint64_t> rt_v3_update_count_{0};
        std::array<std::atomic<double>, 7> rt_v3_last_callback_cmd_{};
        std::atomic<uint64_t> rt_v3_last_callback_seq_{0};
        std::atomic<uint64_t> rt_v4_update_count_{0};
        std::array<std::atomic<double>, 7> rt_v4_last_callback_cmd_{};
        std::atomic<uint64_t> rt_v4_last_callback_seq_{0};
        std::atomic<uint64_t> rt_v5_update_count_{0};
        std::array<std::atomic<double>, 7> rt_v5_last_callback_cmd_{};
        std::atomic<uint64_t> rt_v5_last_callback_seq_{0};
        std::atomic<uint64_t> rt_v6_update_count_{0};
        std::array<std::atomic<double>, 7> rt_v6_last_callback_cmd_{};
        std::atomic<uint64_t> rt_v6_last_callback_seq_{0};
        std::atomic<bool> rt_v2_callback_seen_{false};
        std::atomic<uint64_t> rt_v2_callback_count_{0};
        // v1 ServoJ/sendCommand 路线与 system/shm 的 8ms 目标节拍对齐。
        double servo_period_s_ = 0.008; // 100ms，与当前 shm/control thread 节拍对齐
        double servo_lookahead_s_ = 0.008;  // 参考官方 servoj_demo: lookahead = 3 * period
        double servo_kp_ = 0.0;  // 参考官方 servoj_demo，避免跟随过软导致长期积累再追赶

        // VLA 伺服模式专用周期：匹配 VLA ~33ms 推理节拍，避免 8ms 下 "冲到目标即停" 的 30Hz 抖动。
        // 仅 switchServoMode_VLA 使用，绝不影响 v4 / VR。
        double servo_period_vla_s_ = 0.04;     // 40ms (25Hz)，需与 execute_openpi_rokae.py CONTROL_HZ 配对
        double servo_lookahead_vla_s_ = 0.08;  // 2 * period，平滑 30Hz 目标之间的插值
        // 控制线程当前生效的下发周期（秒）。默认 = servo_period_s_(8ms)，v4/VR 不变；
        // 仅 switchServoMode_VLA 启用时改为 servo_period_vla_s_，禁用时还原。
        std::atomic<double> rt_active_servo_period_s_{0.008};

        std::atomic<bool> is_servo_mode_{false};      // 实时循环只读的伺服模式标志
        std::atomic<int> servo_mode_mask_{0};  // bit0=left, bit1=right

    
    
    public:
        AR5();
        ~AR5();
        
        // 线程启动函数
        // static void *threadFuncSetJoint(void *arg);
        // static void *threadFuncGetJoint(void *arg);
        static void *threadFuncControl(void *arg);
        void *_controlThreadFunc();  // 修改函数名
        void *_controlThreadFunc_v2();
        void *_controlThreadFunc_v4();
        void *_controlThreadFunc_v3();
        bool _start();
        bool clearError();
        bool holdOnArm();

        int getLoginResult() const { return login_ret; }
        int getPowerResult() const { return power_ret; }
        int getEnableResult() const { return enable_ret; }
        int getServoMode() const { return mode_ret; }
        bool updateRobStatus_left();
        bool updateRobStatus_right();
        bool getError();

        bool enableMunip();
        bool disableMunip();
        bool switchServoMode(bool servo_mode);
        bool switchServoMode_v2(bool servo_mode);
        bool switchServoMode_v3(bool servo_mode);
        bool switchServoMode_v4(bool servo_mode);
        bool switchServoMode_v5(bool servo_mode);
        bool switchServoMode_v6(bool servo_mode);
        bool switchServoMode_v7(bool servo_mode);
        bool switchServoMode_VLA(bool servo_mode);  // v4 同款逻辑，专用 40ms 周期匹配 VLA 推理节拍
        bool switchServoMode_RL(bool servo_mode);   // RL 调试专用，暂同 v4(8ms)，独立改不影响 v4/VLA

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
        bool ensureServoModeByCommandFlag(bool servo_command, int robot_index, std::string & error_msg);
        bool getMotorCommand(std::vector<float> &cmdJointVel, 
            std::vector<float> &cmdQuatVel,
            std::error_code &ec
        );

        bool getMotorStatus(rokae::OperationState &status_0, std::error_code &ec);

        bool getError(int32_t &errorCode_l);

        bool setSpeed(const std::vector<float> &vel_cart, const std::vector<float> &acc_cart,
                    const std::vector<float> &vel_joint, const std::vector<float> &acc_joint);

        float calCartesionDistances(
            const std::vector<float> &currentLeft,
            //const std::vector<float> &currentRight,
            const std::vector<float> &desiredLeft
            //const std::vector<float> &desiredRight
        );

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
