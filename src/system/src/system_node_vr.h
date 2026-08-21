#pragma once

#include "arm_common/msg/arm_info.hpp"
#include "bridge_common/msg/bridge_info.hpp"
#include "control_profile_common/msg/control_profile.hpp"
#include "plan/cartesian_servo_home_coordinator.hpp"
#include "effector_common/msg/effector_info.hpp"
#include "gripper_common/msg/gripper_info.hpp"
#include "qwheel_data.h"
#include "qwheel_error.h"
#include "rclcpp/qos.hpp"
#include "rclcpp/rclcpp.hpp"
#include "remote_common/msg/vp_control.hpp"
#include "std_msgs/msg/bool.hpp"
#include "system.h"
#include "system_common/msg/error_pair.hpp"
#include "system_common/msg/system_info.hpp"
#include "system_common/srv/gripper_ctrl.hpp"
#include "system_common/srv/reset.hpp"
#include "share_memory/data_center.h"

#include <pthread.h>
#include <atomic>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

class SystemNodeVr : public rclcpp::Node
{
public:
    SystemNodeVr(const rclcpp::NodeOptions &options = rclcpp::NodeOptions());
    ~SystemNodeVr();

    void initialize();
    void publish_thread_func();
    bool set_thread_priority(pthread_t thread, int priority);

    rclcpp::CallbackGroup::SharedPtr publisher_callback_group() const
    {
        return publisher_callback_group_;
    }

private:
    rclcpp::CallbackGroup::SharedPtr publisher_callback_group_;
    rclcpp::CallbackGroup::SharedPtr sub_callback_group_;
    rclcpp::CallbackGroup::SharedPtr server_callback_group_;
    rclcpp::CallbackGroup::SharedPtr client_callback_group_;
    std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> publisher_executor_;
    std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> sub_executor_;
    std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> server_executor_;
    std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> client_executor_;
    std::thread sub_executor_thread_;
    std::thread publisher_executor_thread_;
    std::thread server_executor_thread_;
    std::thread client_executor_thread_;

    rclcpp::Publisher<system_common::msg::SystemInfo>::SharedPtr system_info_pub_;
    rclcpp::Publisher<control_profile_common::msg::ControlProfile>::SharedPtr
        control_profile_pub_;
    rclcpp::Publisher<remote_common::msg::VpControl>::SharedPtr vr_state_pub_;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr vr_teleop_active_pub_;
    std::shared_ptr<system_common::msg::SystemInfo> system_info_msg_;
    system_common::msg::ErrorPair err_pair_;

    rclcpp::Subscription<arm_common::msg::ArmInfo>::SharedPtr arm_info_sub_;
    rclcpp::Subscription<bridge_common::msg::BridgeInfo>::SharedPtr bridge_info_sub_;
    rclcpp::Subscription<effector_common::msg::EffectorInfo>::SharedPtr effector_info_sub_;

    using ResetSrv = system_common::srv::Reset;
    using SystemGripperCtrlSrv = system_common::srv::GripperCtrl;
    rclcpp::Service<ResetSrv>::SharedPtr reset_srv_;
    rclcpp::Service<SystemGripperCtrlSrv>::SharedPtr gripper_ctrl_srv_;

    QWheel::inputStruct in_{};
    QWheel::outputStruct out_{};
    std::mutex data_mtx_;
    std::shared_ptr<QWheelSystem> system_ptr_;
    Data::dataCenterClass &dc;
    std::thread publish_thread_;
    std::atomic<bool> is_running_{false};
    rclcpp::Clock::SharedPtr clock_;
    int temp_step_ = 0;
    int remote_ctrl_mode_ = 4;
    double system_period_s_ = 0.0;
    std::string period_profile_;
    std::unique_ptr<cartesian_home::CartesianServoHomeCoordinator>
        cartesian_home_coordinator_;
    bool cartesian_home_prev_x_ = false;
    bool cartesian_home_x_pressed_ = false;
    bool cartesian_home_lb_pressed_ = false;
    bool cartesian_home_wait_release_ = false;

    double left_arm_exp_joints_[7] = {0.0};
    double right_arm_exp_joints_[7] = {0.0};
    double left_arm_exp_quat_pose_[7] = {0.0};
    double right_arm_exp_quat_pose_[7] = {0.0};
    double left_arm_actual_joints_[7] = {0.0};
    double right_arm_actual_joints_[7] = {0.0};
    double left_arm_actual_pose_[6] = {0.0};
    double right_arm_actual_pose_[6] = {0.0};
    double left_arm_actual_quat_pose_[7] = {0.0};
    double right_arm_actual_quat_pose_[7] = {0.0};
    double gripper_exp_pose_[2] = {0.0, 0.0};
    double gripper_actual_pose_[2] = {0.0, 0.0};
    bool gripper_cur_mode_ = false;
    bool effector_online_ = false;
    int effector_error_code_ = 0;
    bool have_effector_info_ = false;
    std::chrono::steady_clock::time_point last_effector_info_time_{};
    remote_common::msg::VpControl latest_vr_state_{};

    void publish_system_info();
    void sub_arm_info(const std::shared_ptr<arm_common::msg::ArmInfo> msg);
    void sub_bridge_info(std::shared_ptr<bridge_common::msg::BridgeInfo> msg);
    void sub_effector_info(std::shared_ptr<effector_common::msg::EffectorInfo> msg);
    void handle_reset(
        const std::shared_ptr<ResetSrv::Request> request,
        std::shared_ptr<ResetSrv::Response> response);
    void handle_gripper_ctrl(
        const std::shared_ptr<SystemGripperCtrlSrv::Request> request,
        std::shared_ptr<SystemGripperCtrlSrv::Response> response);
};
