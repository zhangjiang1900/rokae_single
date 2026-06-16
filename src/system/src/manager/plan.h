#ifndef PLAN_H
#define PLAN_H
#include <atomic>
#include <functional>
#include <memory>
#include <string>
#include <unordered_map>
#include <thread>
#include <chrono>
#include "qwheel_data.h"
#include <rclcpp/rclcpp.hpp>
#include "yaml-cpp/yaml.h"
#include "robot_kinematic.h"
#include "qwheel_error.h"
#include <type_traits> // 引入类型特征库
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "rclcpp_action/client.hpp"
#include "share_memory/share_mem.h"
#include "share_memory/data_center.h"
#include "task_common/srv/mode_switcher.hpp"
#include "task_common/srv/load_task.hpp"
#include "task_common/srv/task_run.hpp"
#include "task_common/srv/task_stop.hpp"
#include "task_common/action/auto_task.hpp"
#include "remote_common/msg/remote_info.hpp"
#include "arm_common/srv/set_enable.hpp"
#include "gripper_common/srv/gripper_ctrl.hpp"
#include "gripper_common/srv/gripper_sw_mode.hpp"
#include "io_common/srv/set_go.hpp"
#include "chassis_common/srv/switch_ctrl_mode.hpp"
#include "chassis_common/srv/move_task.hpp"
#include "remote_common/srv/remote_reset.hpp"
#include "arm_common/srv/switch_servo.hpp"
#include "waist_common/srv/waist_sw_mode.hpp"
#include "gripper_common/srv/gripper_sw_mode.hpp"

namespace CMD
{
    class CmdWrapper;
}

namespace Plan
{
    class PlanBaseClass : public std::enable_shared_from_this<PlanBaseClass>
    {
    public:
        PlanBaseClass(const PlanBaseClass &) = delete;
        PlanBaseClass &operator=(const PlanBaseClass &) = delete;
        virtual ~PlanBaseClass() = default;

        virtual bool hey(const QWheel::inputStruct &inRef, QWheel::outputStruct &outRef) = 0;
        virtual bool run(const QWheel::inputStruct &inRef, QWheel::outputStruct &outRef) = 0;
        virtual bool bye(QWheel::inputStruct &inRef) = 0;
        int count = 0;

        enum RunningState
        {
            RUNNING = 1,
            PAUSE = 2,
            STOP = 3,
            UNLOAD = 99,
            ERROR = -1
        };
        RunningState running_state = STOP;
        RunningState target_running_state = STOP; // 目标运行状态
        // static rclcpp::Node::SharedPtr plan_node_ptr;
        // // client
        // // arm
        // using armEnableCli_ = arm_common::srv::SetEnable;
        // static std::shared_ptr<rclcpp::Client<armEnableCli_>> arm_armEnableCli_;
        // using ArmSwCli = arm_common::srv::SwitchServo;
        // static std::shared_ptr<rclcpp::Client<ArmSwCli>> arm_sw_client_;
        // // waist
        // using WaistSWModeCli = waist_common::srv::WaistSWMode;
        // static std::shared_ptr<rclcpp::Client<WaistSWModeCli>> waist_sw_client_;
        // // chassis
        // using chassisSwModeCli_ = chassis_common::srv::SwitchCtrlMode;
        // static std::shared_ptr<rclcpp::Client<chassisSwModeCli_>> chassisSwModeCli_;
        // // io
        // using SetGoCli = io_common::srv::SetGo;
        // static std::shared_ptr<rclcpp::Client<SetGoCli>> ioSetGoCli_;
        // // gripper
        // using gripperCtrlCli_ = gripper_common::srv::GripperCtrl;
        // static std::shared_ptr<rclcpp::Client<gripperCtrlCli_>> gripperCtrlCli_;
        // using GripperSWModeCli = gripper_common::srv::GripperSWMode;
        // static std::shared_ptr<rclcpp::Client<GripperSWModeCli>> gripper_sw_client_;
        // // task
        // using TaskSWModeCli = task_common::srv::ModeSwitcher;
        // static std::shared_ptr<rclcpp::Client<TaskSWModeCli>> task_sw_client_;
        // using TaskRunCli = task_common::srv::TaskRun;
        // static std::shared_ptr<rclcpp::Client<TaskRunCli>> task_run_client_;
        // using TaskStopCli = task_common::srv::TaskStop;
        // static std::shared_ptr<rclcpp::Client<TaskStopCli>> task_stop_client_;
        // // vr
        // using VrResetCli = remote_common::srv::RemoteReset;
        // static std::shared_ptr<rclcpp::Client<VrResetCli>> vr_reset_client_;
        // using RemoteInfoSub = remote_common::msg::RemoteInfo;
        // std::shared_ptr<rclcpp::Subscription<RemoteInfoSub>> vr_info_sub_;

        // TODO 相机client

        bool init();

        std::string plan_name; // manager内添加到fsm时给定
    //     /**
    //      * @brief 处理VR复位请求的发送逻辑
    //      */
    //     void handle_vr_reset_request();
    //     void handle_vr_reset_response(rclcpp::Client<VrResetCli>::SharedFuture future);
    //     std::shared_ptr<PlanBaseClass::VrResetCli::Response> vr_reset_response;
    //     bool is_vr_reset_sent = false; // VR复位请求发送标记
    //     bool has_received_vr_reset = false;

    //     /**
    //      * @brief 处理机械臂使能请求的发送逻辑
    //      */
    //     void handle_arm_enable_request(bool enable);
    //     void handle_arm_enable_response(rclcpp::Client<armEnableCli_>::SharedFuture future);
    //     std::shared_ptr<PlanBaseClass::armEnableCli_::Response> arm_enable_response;
    //     bool is_arm_enable_sent = false; // 机械臂使能请求发送标记
    //     bool has_received_arm_enable = false;

    //     /**
    //      * @brief 处理机械臂伺服模式切换请求的发送逻辑
    //      */
    //     void handle_arm_sw_request(bool mode);
    //     void handle_arm_sw_response(rclcpp::Client<ArmSwCli>::SharedFuture future);
    //     std::shared_ptr<PlanBaseClass::ArmSwCli::Response> arm_sw_response;
    //     bool is_arm_sw_sent = false; // 机械臂使能请求发送标记
    //     bool has_received_arm_sw = false;

    //     /**
    //      * @brief 处理底盘模式切换请求的发送逻辑
    //      */
    //     void handle_chassis_sw_request(int mode);  //2:手动控制 1:task模式
    //     void handle_chassis_sw_response(rclcpp::Client<chassisSwModeCli_>::SharedFuture future);
    //     std::shared_ptr<PlanBaseClass::chassisSwModeCli_::Response> chassis_sw_response;
    //     bool has_received_chassis_sw = false;
    //     bool is_chassis_sw_sent = false; // 底盘模式切换请求发送标记

    //     /**
    //      * @brief 处理waist模式切换请求的发送逻辑
    //      */
    //     void handle_waist_sw_request(bool mode);
    //     void handle_waist_sw_response(rclcpp::Client<WaistSWModeCli>::SharedFuture future);
    //     std::shared_ptr<PlanBaseClass::WaistSWModeCli::Response> waist_sw_response;
    //     bool has_received_waist_sw = false;
    //     bool is_waist_sw_sent = false; // 底盘模式切换请求发送标记

    //     /**
    //      * @brief 处理gripper模式切换请求的发送逻辑
    //      */
    //     void handle_gripper_sw_request(bool mode);
    //     void handle_gripper_sw_response(rclcpp::Client<GripperSWModeCli>::SharedFuture future);
    //     std::shared_ptr<PlanBaseClass::GripperSWModeCli::Response> gripper_sw_response;
    //     bool has_received_gripper_sw = false;
    //     bool is_gripper_sw_sent = false; // 底盘模式切换请求发送标记

    //     /**
    //      * @brief 处理task模式切换请求的发送逻辑
    //      */
    //     void handle_task_sw_request(bool mode);
    //     void handle_task_sw_response(rclcpp::Client<TaskSWModeCli>::SharedFuture future);
    //     std::shared_ptr<PlanBaseClass::TaskSWModeCli::Response> task_sw_response;
    //     bool has_received_task_sw = false;
    //     bool is_task_sw_sent = false; // task模式切换请求发送标记

    //     /**
    //      * @brief 处理task run请求的发送逻辑
    //      */
    //     void handle_task_run_request(int target_step, int target_cycle);
    //     void handle_task_run_response(rclcpp::Client<TaskRunCli>::SharedFuture future);
    //     std::shared_ptr<PlanBaseClass::TaskRunCli::Response> task_run_response;
    //     bool has_received_task_run = false;
    //     bool is_task_run_sent = false; // task run请求发送标记

    //     /**
    //      * @brief 处理task stop请求的发送逻辑
    //      */
    //     void handle_task_stop_request();
    //     void handle_task_stop_response(rclcpp::Client<TaskStopCli>::SharedFuture future);
    //     std::shared_ptr<PlanBaseClass::TaskStopCli::Response> task_stop_response;
    //     bool has_received_task_stop = false;
    //     bool is_task_stop_sent = false; // task stop请求发送标记
    protected:
        PlanBaseClass(): dc(Data::dataCenterClass::instance())
        {
            // 初始化节点（仅首次创建子类时初始化）
            // if (!plan_node_ptr)
            // {
            //     plan_node_ptr = rclcpp::Node::make_shared(node_name);
            //     RCLCPP_INFO(plan_node_ptr->get_logger(), "全局Plan节点已创建");
            // }

            running_state = STOP;
            quitFlag = false;
            step_count = 0;
        }
        Data::dataCenterClass &dc;

    //     string node_name = "plan_node";
    //     void log_error_throttled(const char *msg);
    //     void log_info_throttled(const char *msg);
        bool quitFlag;
        int step_count;

    // private:
    };

} // namespace Plan
#endif // PLAN_H
