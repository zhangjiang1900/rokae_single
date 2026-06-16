#pragma once
#include "system.h"
#include "qwheel_data.h"
#include "qwheel_error.h"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp/qos.hpp"
#include <atomic>
#include "arm_common/msg/arm_info.hpp"
#include "gripper_common/msg/gripper_info.hpp"
#include "vision_common/msg/vision_info.hpp"
#include "system_common/msg/system_info.hpp"
#include "chassis_common/msg/chassis_info.hpp"
#include "bridge_common/msg/bridge_info.hpp"
#include "io_common/msg/io_info.hpp"
#include "task_common/msg/task_info.hpp"
#include "remote_common/msg/remote_info.hpp"
#include "system_common/msg/error_pair.hpp"
#include "camera_common/msg/camera_info.hpp"
// arm
#include "arm_common/srv/hold_on.hpp"
#include "arm_common/srv/set_cartesion.hpp"
#include "arm_common/srv/set_circular.hpp"
#include "arm_common/srv/set_enable.hpp"
#include "arm_common/srv/set_joints.hpp"
#include "arm_common/srv/set_speed.hpp"
#include "arm_common/srv/switch_servo.hpp"
#include "arm_common/srv/clear_error.hpp"

// chassis
#include "chassis_common/srv/hold_on.hpp"
#include "chassis_common/srv/switch_ctrl_mode.hpp"
#include "chassis_common/srv/move_task.hpp"

// gripper
#include "gripper_common/srv/gripper_ctrl.hpp"
#include "gripper_common/srv/gripper_sw_mode.hpp"
// io
#include "io_common/srv/set_go.hpp"
// task
#include "task_common/srv/load_task.hpp"
#include "task_common/srv/task_run.hpp"
#include "task_common/srv/task_stop.hpp"
#include "task_common/srv/mode_switcher.hpp"
// waist
#include "waist_common/msg/waist_info.hpp"
#include "waist_common/srv/waist_sw_mode.hpp"

#include "system_common/srv/sw_running_mode.hpp"
#include "system_common/srv/sw_ctrl_mode.hpp"
#include "system_common/srv/reset.hpp"
#include "system_common/srv/enable.hpp"
#include "system_common/srv/gripper_ctrl.hpp"
#include "system_common/srv/homing.hpp"
#include "system_common/srv/jacking.hpp"
#include "system_common/srv/manual_connect.hpp"
#include "system_common/srv/load_task.hpp"


const int SYSMANUALMODE = 1;     // 系统模式 手动
const int SYSMAUTOMODE = 2;      // 系统模式 自动
const int SYSTEMREMOTEMODE = 3;  // 系统模式 自动
const int CHASSISMANUALMODE = 2; // 底盘模式 Speed
std::atomic<bool> is_send(false);
std::atomic<bool> has_res(false);
class SystemNode : public rclcpp::Node
{
public:
    SystemNode(const rclcpp::NodeOptions &options = rclcpp::NodeOptions());
    ~SystemNode();
    void initialize();
    void publish_thread_func();
    bool set_thread_priority(pthread_t thread, int priority);

    rclcpp::CallbackGroup::SharedPtr publisher_callback_group() const
    {
        return publisher_callback_group_;
    }

private:
    int request_timeout = 5;
    rclcpp::CallbackGroup::SharedPtr publisher_callback_group_;
    rclcpp::CallbackGroup::SharedPtr sub_callback_group_;
    rclcpp::CallbackGroup::SharedPtr server_callback_group_;
    rclcpp::CallbackGroup::SharedPtr client_callback_group_;
    std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> publisher_executor_;
    std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> sub_executor_;
    std::thread sub_executor_thread_;       // 执行器线程
    std::thread publisher_executor_thread_; // 执行器线程
    std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> server_executor_;
    std::thread server_executor_thread_; // 执行器线程
    std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> client_executor_;
    std::thread client_executor_thread_; // 执行器线程

    // pub
    rclcpp::Publisher<system_common::msg::SystemInfo>::SharedPtr system_info_pub_;
    std::shared_ptr<system_common::msg::SystemInfo> system_info_msg;
    system_common::msg::ErrorPair err_pair;

    // sub
    rclcpp::Subscription<arm_common::msg::ArmInfo>::SharedPtr arm_info_sub_;
    rclcpp::Subscription<gripper_common::msg::GripperInfo>::SharedPtr gripper_info_sub_;
    rclcpp::Subscription<waist_common::msg::WaistInfo>::SharedPtr waist_info_sub_;
    rclcpp::Subscription<vision_common::msg::VisionInfo>::SharedPtr vision_info_sub_;
    rclcpp::Subscription<chassis_common::msg::ChassisInfo>::SharedPtr chassis_info_sub_;
    rclcpp::Subscription<bridge_common::msg::BridgeInfo>::SharedPtr bridge_info_sub_;
    rclcpp::Subscription<io_common::msg::IoInfo>::SharedPtr io_info_sub_;
    rclcpp::Subscription<task_common::msg::TaskInfo>::SharedPtr task_info_sub_;
    rclcpp::Subscription<camera_common::msg::CameraInfo>::SharedPtr camera_info_sub_;

    rclcpp::TimerBase::SharedPtr timer_;

    QWheel::inputStruct _in;
    QWheel::outputStruct _out;
    std::mutex data_mtx;
    std::shared_ptr<QWheelSystem> system_ptr;
    string map_name = "gcf2v2"; // TODO 改为从配置文件读取
    std::thread publish_thread_;
    std::atomic<bool> is_running_{false};
    rclcpp::Clock::SharedPtr clock_;
    int temp_step = 0;
    // client manual
    std::array<double, 2> high_speed = {250, 5};    // 前端方向键上限 500，进行比例缩放 高速限速[2 m/s, 100°/s]
    std::array<double, 2> medium_speed = {500, 10}; // 前端方向键上限 500，进行比例缩放 高速限速[1 m/s, 50°/s]
    std::array<double, 2> low_speed = {1000, 25};   // 前端方向键上限 500，进行比例缩放 高速限速[0.5 m/s, 25°/s]
    std::array<double, 2> manual_speed;

    // @NOTE: [min.wu] 数采数据来源于驱动端
    // @NOTE: workaround方法-建这些是为了不和 _in, _out 混用，那些参数会被step()函数覆盖掉修改，改动可能比较大
    double waist_exp_pose[2] = {0.0, 0.0}; // [0]: rotate, [1]: lift
    double waist_actual_pose[2] = {0.0, 0.0};

    double gripper_exp_pose[2] = {0.0, 0.0}; // [0]: left, [1]: right
    double gripper_actual_pose[2] = {0.0, 0.0};

    double left_arm_exp_joints[7] = {0.0};
    double right_arm_exp_joints[7] = {0.0};
    double left_arm_exp_quat_pose[7] = {0.0}; // xyz, wxyz
    double right_arm_exp_quat_pose[7] = {0.0}; // xyz, wxyz

    double left_arm_actual_joints[7] = {0.0};
    double right_arm_actual_joints[7] = {0.0};
    double left_arm_actual_quat_pose[7] = {0.0}; // xyz, wxyz
    double right_arm_actual_quat_pose[7] = {0.0}; // xyz, wxyz

    // pub
    void publish_system_info();
    // sub
    void sub_arm_info(const std::shared_ptr<arm_common::msg::ArmInfo> msg);
    void sub_gripper_info(std::shared_ptr<gripper_common::msg::GripperInfo> msg);
    void sub_waist_info(std::shared_ptr<waist_common::msg::WaistInfo> msg);
    void sub_vision_info(std::shared_ptr<vision_common::msg::VisionInfo> msg);
    void sub_chassis_info(std::shared_ptr<chassis_common::msg::ChassisInfo> msg);
    void sub_bridge_info(std::shared_ptr<bridge_common::msg::BridgeInfo> msg);
    void sub_io_info(std::shared_ptr<io_common::msg::IoInfo> msg);
    void sub_task_info(std::shared_ptr<task_common::msg::TaskInfo> msg);
    void sub_camera_info(std::shared_ptr<camera_common::msg::CameraInfo> msg);

    rclcpp::Client<gripper_common::srv::GripperCtrl>::SharedPtr gripperCtrlCli_;
    rclcpp::Client<io_common::srv::SetGo>::SharedPtr ioSetGoCli_;
    rclcpp::Client<chassis_common::srv::MoveTask>::SharedPtr chassisMoveTaskCli_;
    rclcpp::Client<task_common::srv::LoadTask>::SharedPtr taskLoadTaskCli_;
    // ================================================================================================
    // ================================================================================================
    // system srv
    rclcpp::Service<system_common::srv::Reset>::SharedPtr reset_srv_;
    rclcpp::Service<system_common::srv::Enable>::SharedPtr sysEnableSrv_;
    // ================================================================================================
    using armSetJointsCom = arm_common::srv::SetJoints;
    std::shared_ptr<rclcpp::Client<armSetJointsCom>> armSetJointsCli_;
    using armSetEnableCom = arm_common::srv::SetEnable;
    std::shared_ptr<rclcpp::Client<armSetEnableCom>> armSetEnableCli_;
    rclcpp::Client<armSetEnableCom>::SharedFuture armSetEnableFuture;
    // 临时更新
    using armClearErrorCom = arm_common::srv::ClearError;
    std::shared_ptr<rclcpp::Client<armClearErrorCom>> armClearErrorCli_;
    rclcpp::Client<armClearErrorCom>::SharedFuture armClearErrorFuture;

    // ================================================================================================
    // system切换ctrl_mode 包含 /task/task_run 各个驱动模块模式切换
    using swCtrlModeCom = system_common::srv::SwCtrlMode;
    rclcpp::Service<swCtrlModeCom>::SharedPtr swCtrlModeSrv_;
    void handleSwCtrlMode(
        const std::shared_ptr<swCtrlModeCom::Request> request,
        std::shared_ptr<swCtrlModeCom::Response> response);
    using taskTaskRunCom = task_common::srv::TaskRun;
    std::shared_ptr<rclcpp::Client<taskTaskRunCom>> taskTaskRunCli_;
    using taskTaskStopCom = task_common::srv::TaskStop;
    std::shared_ptr<rclcpp::Client<taskTaskStopCom>> taskTaskStopCli_;
    using armSwModeCom = arm_common::srv::SwitchServo;
    std::shared_ptr<rclcpp::Client<armSwModeCom>> armSwModeCli_;
    rclcpp::Client<armSwModeCom>::SharedFuture armSwModeFuture;
    using chassisSwModeCom = chassis_common::srv::SwitchCtrlMode;
    std::shared_ptr<rclcpp::Client<chassisSwModeCom>> chassisSwModeCli_;
    using gripperSwModeCom = gripper_common::srv::GripperSWMode;
    std::shared_ptr<rclcpp::Client<gripperSwModeCom>> gripperSwModeCli_;
    using waistSwModeCom = waist_common::srv::WaistSWMode;
    std::shared_ptr<rclcpp::Client<waistSwModeCom>> waistSwModeCli_;

    // system切换running_mode 包含 /task/sw_mode /task/task_run /arm/hold_on /chassis/hold_on
    using swRunningModeCom = system_common::srv::SwRunningMode;
    rclcpp::Service<swRunningModeCom>::SharedPtr swRunningModeSrv_;
    void handleSwRunningMode(
        const std::shared_ptr<swRunningModeCom::Request> request,
        std::shared_ptr<swRunningModeCom::Response> response);
    using taskSwModeCom = task_common::srv::ModeSwitcher;
    std::shared_ptr<rclcpp::Client<taskSwModeCom>> taskSwModeCli_;
    using armHoldOnCom = arm_common::srv::HoldOn;
    std::shared_ptr<rclcpp::Client<armHoldOnCom>> armHoldOnCli_;
    using chassisHoldOnCom = chassis_common::srv::HoldOn;
    std::shared_ptr<rclcpp::Client<chassisHoldOnCom>> chassisHoldOnCli_;

    // gripper srv
    rclcpp::Service<system_common::srv::GripperCtrl>::SharedPtr gripper_ctrl_srv_;
    rclcpp::Service<system_common::srv::Homing>::SharedPtr homing_srv_;
    rclcpp::Service<system_common::srv::Jacking>::SharedPtr jacking_srv_;
    rclcpp::Service<system_common::srv::ManualConnect>::SharedPtr connect_srv_;
    rclcpp::Service<system_common::srv::LoadTask>::SharedPtr load_task_srv_;
    rclcpp::Client<chassisSwModeCom>::SharedFuture chassisSwModeFuture;
    rclcpp::Client<taskTaskRunCom>::SharedFuture taskTaskRunFuture;
    rclcpp::Client<taskTaskStopCom>::SharedFuture taskTaskStopFuture;
    void handle_reset(
        const std::shared_ptr<system_common::srv::Reset::Request> request,
        std::shared_ptr<system_common::srv::Reset::Response> response);
    void handle_enable(
        const std::shared_ptr<system_common::srv::Enable::Request> request,
        std::shared_ptr<system_common::srv::Enable::Response> response);
    void handle_gripper_ctrl(
        const std::shared_ptr<system_common::srv::GripperCtrl::Request> request,
        std::shared_ptr<system_common::srv::GripperCtrl::Response> response);
    void handle_homing(
        const std::shared_ptr<system_common::srv::Homing::Request> request,
        std::shared_ptr<system_common::srv::Homing::Response> response);
    void handle_load_task(
        const std::shared_ptr<system_common::srv::LoadTask::Request> request,
        std::shared_ptr<system_common::srv::LoadTask::Response> response);
};
