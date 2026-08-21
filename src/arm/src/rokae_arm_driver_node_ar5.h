
#include "rokae_ar5_07.h"
#include "rokae/data_types.h"
#include "arm_common/msg/arm_info.hpp"
#include "arm_common/msg/arm_ctrl.hpp"
#include "arm_common/srv/set_joints.hpp"
#include "arm_common/srv/set_cartesion.hpp"
#include "arm_common/srv/set_enable.hpp"
#include "arm_common/srv/hold_on.hpp"
#include "arm_common/srv/set_speed.hpp"
#include "arm_common/srv/set_circular.hpp"
#include "arm_common/srv/switch_servo.hpp"
#include "arm_common/srv/servo_move.hpp"
#include "arm_common/srv/servo_move_enable.hpp"
#include "arm_common/srv/clear_error.hpp"
#include "arm_common/srv/set_cartesian_with_elbow.hpp"
#include "arm_common/srv/set_circular_with_elbow.hpp"
#include "arm_common/srv/solve_rokae_delta_ik.hpp"
#include "bridge_common/msg/bridge_info.hpp"
#include "control_profile_common/msg/control_profile.hpp"
#include "share_memory/data_center.h"
#include "vr_processing/vr_handler.h"

#define LowPassFilter RokaeArmNodeTrajectoryFilter
#include "motion/three_filter_ruckig_smooth.h"
#undef LowPassFilter
#include "motion/arm_vel_planner.hpp"
#include "motion/algorithms.h"
#include "motion/five_filter.h"

#include "rclcpp/rclcpp.hpp"
#include <array>
#include <mutex>
#include <atomic>
#include <fstream>
#include <thread>
#include <shared_mutex>
#include <vector>

using namespace std;
using namespace Data;

using RokaeArmNodeStage1Filter = ArmVelPlanner;


namespace Predefines {
    // ******   拖拽位姿   ******

    const std::vector<double> ErProDragPosture = {0, M_PI/6, 0, M_PI/3, 0, M_PI_2, 0, 0, M_PI/6, 0, M_PI/3, 0, M_PI_2, 0}; ///< xMateEr3 Pro, xMateEr7 Pro

    inline rokae::Toolset defaultToolset; ///< 默认工具工件
}

class RokaeArmDriverNode : public rclcpp::Node{


    public:
        EIGEN_MAKE_ALIGNED_OPERATOR_NEW
        explicit RokaeArmDriverNode(const rclcpp::NodeOptions &options = rclcpp::NodeOptions());

        ~RokaeArmDriverNode();

        rclcpp::CallbackGroup::SharedPtr get_server_callback_group() const {
            return my_callback_group_;
        }

    private:
        Data::dataCenterClass&  dc;
        AR5 *ar5_arm_driver;

        vector<float> act_joints_dual;
        vector<float> act_cart_dual;
        vector<float> act_quat_dual;

        vector<float> cmd_joints_dual;
        vector<float> cmd_quat_dual;
        //Q1-Q4：0 ， 0, 1 ，0
        double init_joint[2][7] = {{deg2rad(0.000), deg2rad(11.729), deg2rad(0.000), deg2rad(47.249), deg2rad(0.000), deg2rad(31.022), deg2rad(0.000)},
                                    {deg2rad(-130.000), deg2rad(-75.000), deg2rad(105.000), deg2rad(-100.000), deg2rad(-5.000), deg2rad(30.000), deg2rad(-70.000)}};

        double joints_cache_left[7] = {deg2rad(0.000), deg2rad(30.000), deg2rad(0.000), deg2rad(60.000), deg2rad(-0.000), deg2rad(0.000), deg2rad(0.000)},
               joints_cache_right[7] = {deg2rad(-130.000), deg2rad(-75.000), deg2rad(105.000), deg2rad(-100.000), deg2rad(-5.000), deg2rad(30.000), deg2rad(-70.000)};
        
        double joints_left_exp[7] = {deg2rad(0.000), deg2rad(30.000), deg2rad(0.000), deg2rad(60.000), deg2rad(-0.000), deg2rad(0.000), deg2rad(0.000)},
               joints_right_exp[7] = {deg2rad(-130.000), deg2rad(-75.000), deg2rad(105.000), deg2rad(-100.000), deg2rad(-5.000), deg2rad(30.000), deg2rad(-70.000)};
 
        
        int32_t errorCode_l;

        //rokae::RtSupportedFields::jointPos_m arm_status_l;
        rokae::OperationState arm_status_l{rokae::OperationState::unknown};

        std::atomic<bool> zoneMet{false};  // 使用原子操作保证线程安全
        static constexpr float MIN_THRESHOLD_JOINTS = 0.01f;   // rad级别最小误差阈值
        static constexpr float MIN_THRESHOLD_CARTESIAN = 1e-4f; // 0.1 mm, unit: m / 1000.0; // 0.1 mm = 1e-4 m级别最小误差阈值
        std::shared_timed_mutex data_mutex_;
        rclcpp::CallbackGroup::SharedPtr my_callback_group_;
        rclcpp::TimerBase::SharedPtr timer_;
        
        std::atomic<bool> arm_driver_initialized_;
        std::thread init_thread_;

        void initialize_arm_driver(); // 异步初始化函数
         // topic
        void publish_arm_info_callback();
        
        void handle_arm_set_joints(
            const std::shared_ptr<arm_common::srv::SetJoints::Request> request,
            std::shared_ptr<arm_common::srv::SetJoints::Response> response
        );

        void handle_arm_set_cart(
            const shared_ptr<arm_common::srv::SetCartesianWithElbow::Request> request,
            shared_ptr<arm_common::srv::SetCartesianWithElbow::Response> response
        );

        void handle_arm_set_circular(
            const shared_ptr<arm_common::srv::SetCircularWithElbow::Request> request,
            shared_ptr<arm_common::srv::SetCircularWithElbow::Response> response
        );

        void handle_arm_enable(
            const shared_ptr<arm_common::srv::SetEnable::Request> request,
            shared_ptr<arm_common::srv::SetEnable::Response> response
        );

        void handle_arm_hold(
            const shared_ptr<arm_common::srv::HoldOn::Request> request,
            shared_ptr<arm_common::srv::HoldOn::Response> response
        );

        void handle_arm_set_speed(
            const std::shared_ptr<arm_common::srv::SetSpeed::Request> request,
            std::shared_ptr<arm_common::srv::SetSpeed::Response> response
        );

        void handle_arm_switch_servo(
            const std::shared_ptr<arm_common::srv::SwitchServo::Request> request,
            std::shared_ptr<arm_common::srv::SwitchServo::Response> response
        );

        // VLA 专用伺服服务 handler（始终走 switchServoMode_VLA）
        void handle_arm_switch_servo_vla(
            const std::shared_ptr<arm_common::srv::SwitchServo::Request> request,
            std::shared_ptr<arm_common::srv::SwitchServo::Response> response
        );

        // RL 调试专用伺服服务 handler(走 switchServoMode_RL)
        void handle_arm_switch_servo_rl(
            const std::shared_ptr<arm_common::srv::SwitchServo::Request> request,
            std::shared_ptr<arm_common::srv::SwitchServo::Response> response
        );

        void handle_arm_switch_servo_profile(
            const std::string &profile,
            const std::shared_ptr<arm_common::srv::SwitchServo::Request> request,
            std::shared_ptr<arm_common::srv::SwitchServo::Response> response
        );

        void handle_arm_servo_move(
            const shared_ptr<arm_common::srv::ServoMove::Request> request,
            shared_ptr<arm_common::srv::ServoMove::Response> response
        );

        void handle_arm_clear_error(
            const shared_ptr<arm_common::srv::ClearError::Request> request,
            shared_ptr<arm_common::srv::ClearError::Response> response
        );
        
        void handle_servo_move_enable(
            const std::shared_ptr<arm_common::srv::ServoMoveEnable::Request> request,
            std::shared_ptr<arm_common::srv::ServoMoveEnable::Response> response
        );

        void handle_solve_rokae_delta_ik(
            const std::shared_ptr<arm_common::srv::SolveRokaeDeltaIk::Request> request,
            std::shared_ptr<arm_common::srv::SolveRokaeDeltaIk::Response> response
        );


        // void handle_arm_set_cart_rokae(
        //     const std::shared_ptr<arm_common::srv::SetCartesianWithElbow::Request> request,
        //     std::shared_ptr<arm_common::srv::SetCartesianWithElbow::Response> response
        // );

        // void handle_arm_set_circular_rokae(
        //     const std::shared_ptr<arm_common::srv::SetCircularWithElbow::Request> request,
        //     std::shared_ptr<arm_common::srv::SetCircularWithElbow::Response> response
        // );


        // VR控制相关
        std::atomic<bool> vr_control_active_{false};
        std::thread vr_control_thread_;
        void vr_control_loop(); // VR控制循环函数
        std::atomic<bool> vr_teleop_stop_{false};
        std::thread vr_teleop_thread_;
        std::mutex latest_bridge_mtx_;
        bool latest_remote_online_{false};
        std::vector<float> latest_remote_data_;
        bool first_ =true;
        //VRHandler vr_handler_;
        RokaeArmNodeTrajectoryFilter vr_filters_left_[7];
        RokaeArmNodeStage1Filter vr_stage1_filters_left_[7];
        // RokaeArmNodeStage1Filter vr_stage2_filters_left_[7];
        double arm_joints_left_exp[7];
        bool left_back_home = false;     // 左臂回原位请求
        std::ofstream vr_teleop_log_;
        std::ofstream vr_teleop_cycle_log_;
        bool vr_teleop_enabled_{true};
        bool vr_teleop_use_rotation_{true};
        double vr_teleop_position_limit_mm_{120.0};
        int vr_teleop_ik_period_ms_{40};
        bool vr_teleop_sim_udp_{false};
        int vr_teleop_sim_udp_sample_period_ms_{80};
        
        VRHandler vr_handler_;
        ArmDelta vr_delta_pose_left, vr_delta_pose_right;
        ArmDelta left_remote_cmd_;
        ArmDelta right_remote_cmd_;
        Eigen::Matrix3d left_home_rotation_correction_ = Eigen::Matrix3d::Identity();
        void sub_bridge_info_for_vr(std::shared_ptr<bridge_common::msg::BridgeInfo> msg);
        void vr_teleop_loop();
        void vr_teleop_loop_v2();
        void vr_teleop_loop_v3();
        //Matrix4d getDeltaVR();
        Eigen::Matrix4d getDeltaVR(ArmDelta &remote_cmd, bool arm_side);


        bool isJointDiff(double q_base[7], double q_input[7]);

        rclcpp::Publisher<arm_common::msg::ArmInfo>::SharedPtr arm_info_pub_;
        rclcpp::Publisher<control_profile_common::msg::ControlProfile>::SharedPtr
            control_profile_pub_;
        std::shared_ptr<arm_common::msg::ArmInfo> arm_info_msg;

        // 新增服务：vr_control
        // 功能描述：循环从共享内存获取关节角度，下发给机械臂做伺服运动，return bool。
        // rclcpp::Subscription<motion::msg::ArmMotionInfo>::SharedPtr set_joint_sub_;
        rclcpp::Service<arm_common::srv::SetJoints>::SharedPtr set_joint_service_;
        rclcpp::Service<arm_common::srv::SetCartesianWithElbow>::SharedPtr set_cart_service_;
        rclcpp::Service<arm_common::srv::SetCircularWithElbow>::SharedPtr set_circular_service_;
        rclcpp::Service<arm_common::srv::ServoMoveEnable>::SharedPtr servo_move_enable_service_;
        rclcpp::Service<arm_common::srv::SetEnable>::SharedPtr enable_service_;
        rclcpp::Service<arm_common::srv::HoldOn>::SharedPtr hold_service_;
        rclcpp::Service<arm_common::srv::SetSpeed>::SharedPtr set_speed_;
        rclcpp::Service<arm_common::srv::SwitchServo>::SharedPtr switch_servo_service_;
        rclcpp::Service<arm_common::srv::SwitchServo>::SharedPtr switch_servo_vla_service_;
        rclcpp::Service<arm_common::srv::SwitchServo>::SharedPtr switch_servo_rl_service_;
        rclcpp::Service<arm_common::srv::SwitchServo>::SharedPtr switch_servo_vr_joint_service_;
        rclcpp::Service<arm_common::srv::SwitchServo>::SharedPtr switch_servo_vr_cart_service_;
        rclcpp::Service<arm_common::srv::SwitchServo>::SharedPtr switch_servo_vla_joint_service_;
        rclcpp::Service<arm_common::srv::SwitchServo>::SharedPtr switch_servo_vla_cart_service_;
        rclcpp::Service<arm_common::srv::SwitchServo>::SharedPtr switch_servo_rl_joint_service_;
        rclcpp::Service<arm_common::srv::SwitchServo>::SharedPtr switch_servo_rl_cart_service_;
        rclcpp::Service<arm_common::srv::ServoMove>::SharedPtr vr_control_service_; 
        rclcpp::Service<arm_common::srv::ClearError>::SharedPtr clear_error_service_;
        rclcpp::Service<arm_common::srv::SolveRokaeDeltaIk>::SharedPtr solve_rokae_delta_ik_service_;
        rclcpp::Subscription<bridge_common::msg::BridgeInfo>::SharedPtr bridge_info_sub_;
        // rclcpp::Service<arm_common::srv::SetCartesianWithElbow>::SharedPtr set_cart_rokae_service_;
        // rclcpp::Service<arm_common::srv::SetCircularWithElbow>::SharedPtr set_circular_rokae_service_;
            

};
