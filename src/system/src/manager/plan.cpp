#include "plan.h"
#include <iostream>

namespace Plan
{
    // rclcpp::Node::SharedPtr PlanBaseClass::plan_node_ptr = nullptr;
    // // std::shared_ptr<rclcpp_action::Client<PlanBaseClass::AutoTaskAction>> PlanBaseClass::auto_task_client = nullptr;
    // // gripper
    // std::shared_ptr<rclcpp::Client<PlanBaseClass::gripperCtrlCli_>> PlanBaseClass::gripperCtrlCli_ = nullptr;
    // std::shared_ptr<rclcpp::Client<PlanBaseClass::GripperSWModeCli>> PlanBaseClass::gripper_sw_client_ = nullptr;
    // // task
    // std::shared_ptr<rclcpp::Client<PlanBaseClass::TaskSWModeCli>> PlanBaseClass::task_sw_client_ = nullptr;
    // std::shared_ptr<rclcpp::Client<PlanBaseClass::TaskRunCli>> PlanBaseClass::task_run_client_ = nullptr;
    // std::shared_ptr<rclcpp::Client<PlanBaseClass::TaskStopCli>> PlanBaseClass::task_stop_client_ = nullptr;

    // // waist
    // std::shared_ptr<rclcpp::Client<PlanBaseClass::WaistSWModeCli>> PlanBaseClass::waist_sw_client_ = nullptr;
    // // arm
    // std::shared_ptr<rclcpp::Client<PlanBaseClass::armEnableCli_>> PlanBaseClass::arm_armEnableCli_ = nullptr;
    // std::shared_ptr<rclcpp::Client<PlanBaseClass::ArmSwCli>> PlanBaseClass::arm_sw_client_ = nullptr;

    // // io
    // std::shared_ptr<rclcpp::Client<PlanBaseClass::SetGoCli>> PlanBaseClass::ioSetGoCli_ = nullptr;
    // // chassis

    // std::shared_ptr<rclcpp::Client<PlanBaseClass::chassisSwModeCli_>> PlanBaseClass::chassisSwModeCli_ = nullptr;
    // // gripper

    // // vr
    // std::shared_ptr<rclcpp::Client<PlanBaseClass::VrResetCli>> PlanBaseClass::vr_reset_client_ = nullptr;

    bool PlanBaseClass::init()
    {
        return false;
    }

    bool PlanBaseClass::hey(const QWheel::inputStruct &inRef, QWheel::outputStruct &outRef)
    {
        running_state = STOP;
        count = 0;
        return true;

    };

    bool PlanBaseClass::run(const QWheel::inputStruct &inRef, QWheel::outputStruct &outRef) { return true; };

    bool PlanBaseClass::bye(QWheel::inputStruct &inRef)
    {
        quitFlag = 1;
        return true;

    };

    // void PlanBaseClass::log_error_throttled(const char *msg)
    // {
    //     char str_buf[256];
    //     snprintf(str_buf, sizeof(str_buf), "%s", msg);
    //     RCLCPP_ERROR_THROTTLE(
    //         plan_node_ptr->get_logger(),
    //         *plan_node_ptr->get_clock(),
    //         1000, // 1秒内最多打印一次
    //         "%s", str_buf);
    // }

    // void PlanBaseClass::log_info_throttled(const char *msg)
    // {
    //     char str_buf[256];
    //     snprintf(str_buf, sizeof(str_buf), "%s", msg);
    //     RCLCPP_INFO_THROTTLE(
    //         plan_node_ptr->get_logger(),
    //         *plan_node_ptr->get_clock(),
    //         1000, // 1秒内最多打印一次
    //         "%s", str_buf);
    // }

    // // 处理VR复位请求逻辑
    // void PlanBaseClass::handle_vr_reset_request()
    // {
    //     // 已收到成功响应，不再处理
    //     if (has_received_vr_reset)
    //     {
    //         return;
    //     }
    //     if (!PlanBaseClass::vr_reset_client_->wait_for_service(std::chrono::seconds(0)))
    //     {
    //         if (count % 1000 == 0)
    //         {
    //             RCLCPP_ERROR(plan_node_ptr->get_logger(), "VR - Reset 服务端未就绪");
    //         }
    //         quitFlag = false;
    //         return;
    //     }
    //     if (is_vr_reset_sent)
    //     {
    //         quitFlag = false;
    //         return;
    //     }
    //     auto vr_reset_request = std::make_shared<VrResetCli::Request>();
    //     vr_reset_request->reset = true;
    //     auto future = vr_reset_client_->async_send_request(
    //         vr_reset_request,
    //         [this](rclcpp::Client<VrResetCli>::SharedFuture future)
    //         {
    //             this->handle_vr_reset_response(future);
    //         });
    //     RCLCPP_INFO(plan_node_ptr->get_logger(), "发送VrReset请求");
    //     is_vr_reset_sent = true; // 标记为已发送
    //     quitFlag = false;
    // }
    // void PlanBaseClass::handle_vr_reset_response(rclcpp::Client<VrResetCli>::SharedFuture future)
    // {
    //     try
    //     {
    //         vr_reset_response = future.get(); // 获取响应结果
    //         if (vr_reset_response)
    //         {
    //             RCLCPP_INFO(plan_node_ptr->get_logger(), "vr reset 收到响应: success=%d, 任务运行完成: message=%s",
    //                         vr_reset_response->success, vr_reset_response->message.c_str());
    //             if (vr_reset_response->success)
    //             {
    //                 has_received_vr_reset = true; // 标记已收到响应
    //             }
    //             else
    //             {
    //                 has_received_vr_reset = false;
    //             }
    //         }
    //         else
    //         {
    //             RCLCPP_ERROR(plan_node_ptr->get_logger(), "vr reset 未收到有效响应");
    //             has_received_vr_reset = false;
    //         }
    //     }
    //     catch (const std::exception &e)
    //     {
    //         RCLCPP_ERROR(plan_node_ptr->get_logger(), "vr reset 响应处理异常: %s", e.what());
    //         has_received_vr_reset = false;
    //     }
    // }

    // // 处理机械臂使能请求逻辑
    // void PlanBaseClass::handle_arm_enable_request(bool enable)
    // {
    //     if (has_received_arm_enable)
    //     {
    //         return;
    //     }
    //     if (!PlanBaseClass::arm_armEnableCli_->wait_for_service(std::chrono::seconds(0)))
    //     {
    //         if (count % 1000 == 0)
    //         {
    //             RCLCPP_ERROR(plan_node_ptr->get_logger(), "Arm - ArmEnable 服务端未就绪");
    //         }
    //         quitFlag = false;
    //         return;
    //     }
    //     if (is_arm_enable_sent)
    //     {
    //         quitFlag = false;
    //         return;
    //     }
    //     auto arm_enable_request = std::make_shared<armEnableCli_::Request>();
    //     arm_enable_request->enable = enable;
    //     arm_enable_request->servo_mode = 1;
    //     auto future = arm_armEnableCli_->async_send_request(
    //         arm_enable_request,
    //         [this](rclcpp::Client<armEnableCli_>::SharedFuture future)
    //         {
    //             this->handle_arm_enable_response(future);
    //         });
    //     RCLCPP_INFO(plan_node_ptr->get_logger(), "发送Arm 使能 请求");
    //     is_arm_enable_sent = true; // 标记为已发送
    //     quitFlag = false;
    // }
    // void PlanBaseClass::handle_arm_enable_response(rclcpp::Client<armEnableCli_>::SharedFuture future)
    // {
    //     try
    //     {
    //         arm_enable_response = future.get(); // 获取响应结果
    //         if (arm_enable_response)
    //         {
    //             RCLCPP_INFO(plan_node_ptr->get_logger(), "arm enable 收到响应: success=%d",
    //                         arm_enable_response->success);
    //             if (arm_enable_response->success)
    //             {
    //                 has_received_arm_enable = true; // 标记已收到响应
    //             }
    //             else
    //             {
    //                 RCLCPP_ERROR(plan_node_ptr->get_logger(), "arm enable 失败");
    //                 has_received_arm_enable = false;
    //             }
    //         }
    //         else
    //         {
    //             RCLCPP_ERROR(plan_node_ptr->get_logger(), "arm enable 未收到有效响应");
    //             has_received_arm_enable = false;
    //         }
    //     }
    //     catch (const std::exception &e)
    //     {
    //         RCLCPP_ERROR(plan_node_ptr->get_logger(), "arm enable 响应处理异常: %s", e.what());
    //         has_received_arm_enable = false;
    //     }
    // }

    // void PlanBaseClass::handle_arm_sw_request(bool mode)
    // {
    //     if (has_received_arm_sw)
    //     {
    //         return;
    //     }
    //     if (!PlanBaseClass::arm_sw_client_->wait_for_service(std::chrono::seconds(0)))
    //     {
    //         if (count % 1000 == 0)
    //         {
    //             RCLCPP_ERROR(plan_node_ptr->get_logger(), "Arm - SW 服务端未就绪");
    //         }
    //         quitFlag = false;
    //         return;
    //     }
    //     if (is_arm_sw_sent)
    //     {
    //         quitFlag = false;
    //         return;
    //     }
    //     auto arm_sw_request = std::make_shared<ArmSwCli::Request>();
    //     arm_sw_request->servo_mode = mode;
    //     auto future = arm_sw_client_->async_send_request(
    //         arm_sw_request,
    //         [this](rclcpp::Client<ArmSwCli>::SharedFuture future)
    //         {
    //             this->handle_arm_sw_response(future);
    //         });
    //     RCLCPP_INFO(plan_node_ptr->get_logger(), "发送Arm切换到伺服模式请求");
    //     is_arm_sw_sent = true; // 标记为已发送
    //     quitFlag = false;
    // }
    // void PlanBaseClass::handle_arm_sw_response(rclcpp::Client<ArmSwCli>::SharedFuture future)
    // {
    //     try
    //     {
    //         arm_sw_response = future.get(); // 获取响应结果
    //         if (arm_sw_response)
    //         {
    //             RCLCPP_INFO(plan_node_ptr->get_logger(), "arm sw 收到响应: success=%d",
    //             arm_sw_response->success);
    //             if (arm_sw_response->success)
    //             {
    //                 has_received_arm_sw = true; // 标记已收到响应
    //             }
    //             else
    //             {
    //                 RCLCPP_ERROR(plan_node_ptr->get_logger(), "arm sw 失败");
    //                 has_received_arm_sw = false;
    //             }
    //         }
    //         else
    //         {
    //             RCLCPP_ERROR(plan_node_ptr->get_logger(), "arm sw 未收到有效响应");
    //             has_received_arm_sw = false;
    //         }
    //     }
    //     catch (const std::exception &e)
    //     {
    //         RCLCPP_ERROR(plan_node_ptr->get_logger(), "arm sw 响应处理异常: %s", e.what());
    //         has_received_arm_sw = false;
    //     }
    // }
    // // 处理底盘模式切换请求逻辑
    // void PlanBaseClass::handle_chassis_sw_request(int mode)
    // {
    //     if (has_received_chassis_sw)
    //     {
    //         return;
    //     }
    //     if (!PlanBaseClass::chassisSwModeCli_->wait_for_service(std::chrono::seconds(0)))
    //     {
    //         if (count % 1000 == 0)
    //         {
    //             RCLCPP_ERROR(plan_node_ptr->get_logger(), "Chassis - sw mode 服务端未就绪");
    //         }
    //         quitFlag = false;
    //         return;
    //     }
    //     if (is_chassis_sw_sent)
    //     {
    //         quitFlag = false;
    //         return;
    //     }
    //     auto chassis_sw_request = std::make_shared<chassisSwModeCli_::Request>();
    //     chassis_sw_request->ctrl_mode = mode;
    //     auto future = chassisSwModeCli_->async_send_request(
    //         chassis_sw_request,
    //         [this](rclcpp::Client<chassisSwModeCli_>::SharedFuture future)
    //         {
    //             this->handle_chassis_sw_response(future);
    //         });
    //     RCLCPP_INFO(plan_node_ptr->get_logger(), "发送Chassis切换至线速度控制请求");
    //     is_chassis_sw_sent = true; // 标记为已发送
    //     quitFlag = false;
    // }
    // void PlanBaseClass::handle_chassis_sw_response(rclcpp::Client<chassisSwModeCli_>::SharedFuture future)
    // {
    //     try
    //     {
    //         chassis_sw_response = future.get(); // 获取响应结果
    //         if (chassis_sw_response)
    //         {
    //             RCLCPP_INFO(plan_node_ptr->get_logger(), "chassis sw 收到响应: success=%d",
    //                         chassis_sw_response->success);
    //             if (chassis_sw_response->success)
    //             {
    //                 has_received_chassis_sw = true; // 标记已收到响应
    //             }
    //             else
    //             {
    //                 RCLCPP_ERROR(plan_node_ptr->get_logger(), "chassis sw 失败");
    //                 has_received_chassis_sw = false;
    //             }
    //         }
    //         else
    //         {
    //             RCLCPP_ERROR(plan_node_ptr->get_logger(), "chassis sw 未收到有效响应");
    //             has_received_chassis_sw = false;
    //         }
    //     }
    //     catch (const std::exception &e)
    //     {
    //         RCLCPP_ERROR(plan_node_ptr->get_logger(), "chassis sw 响应处理异常: %s", e.what());
    //         has_received_chassis_sw = false;
    //     }
    // }

    // // 处理waist模式切换请求逻辑
    // void PlanBaseClass::handle_waist_sw_request(bool mode)
    // {
    //     if (has_received_waist_sw)
    //     {
    //         return;
    //     }
    //     if (!PlanBaseClass::waist_sw_client_->wait_for_service(std::chrono::seconds(0)))
    //     {
    //         if (count % 1000 == 0)
    //         {
    //             RCLCPP_ERROR(plan_node_ptr->get_logger(), "waist - sw mode 服务端未就绪");
    //         }
    //         quitFlag = false;
    //         return;
    //     }
    //     if (is_waist_sw_sent)
    //     {
    //         quitFlag = false;
    //         return;
    //     }
    //     auto waist_sw_request = std::make_shared<WaistSWModeCli::Request>();
    //     waist_sw_request->sw_mode = mode;
    //     auto future = waist_sw_client_->async_send_request(
    //         waist_sw_request,
    //         [this](rclcpp::Client<WaistSWModeCli>::SharedFuture future)
    //         {
    //             this->handle_waist_sw_response(future);
    //         });
    //     RCLCPP_INFO(plan_node_ptr->get_logger(), "发送waist切换至遥操作控制请求");
    //     is_waist_sw_sent = true; // 标记为已发送
    //     quitFlag = false;
    // }
    // void PlanBaseClass::handle_waist_sw_response(rclcpp::Client<WaistSWModeCli>::SharedFuture future)
    // {
    //     try
    //     {
    //         waist_sw_response = future.get(); // 获取响应结果
    //         if (waist_sw_response)
    //         {
    //             RCLCPP_INFO(plan_node_ptr->get_logger(), "waist sw 收到响应: success=%d",
    //                         waist_sw_response->success);
    //             if (waist_sw_response->success)
    //             {
    //                 has_received_waist_sw = true; // 标记已收到响应
    //             }
    //             else
    //             {
    //                 RCLCPP_ERROR(plan_node_ptr->get_logger(), "waist sw 失败");
    //                 has_received_waist_sw = false;
    //             }
    //         }
    //         else
    //         {
    //             RCLCPP_ERROR(plan_node_ptr->get_logger(), "waist sw 未收到有效响应");
    //             has_received_waist_sw = false;
    //         }
    //     }
    //     catch (const std::exception &e)
    //     {
    //         RCLCPP_ERROR(plan_node_ptr->get_logger(), "waist sw 响应处理异常: %s", e.what());
    //         has_received_waist_sw = false;
    //     }
    // }
    
    // // 处理gripper模式切换请求逻辑
    // void PlanBaseClass::handle_gripper_sw_request(bool mode)
    // {
    //     if (has_received_gripper_sw)
    //     {
    //         return;
    //     }
    //     if (!PlanBaseClass::gripper_sw_client_->wait_for_service(std::chrono::seconds(0)))
    //     {
    //         if (count % 1000 == 0)
    //         {
    //             RCLCPP_ERROR(plan_node_ptr->get_logger(), "gripper - sw mode 服务端未就绪");
    //         }
    //         quitFlag = false;
    //         return;
    //     }
    //     if (is_gripper_sw_sent)
    //     {
    //         quitFlag = false;
    //         return;
    //     }
    //     auto gripper_sw_request = std::make_shared<GripperSWModeCli::Request>();
    //     gripper_sw_request->sw_mode = mode;
    //     auto future = gripper_sw_client_->async_send_request(
    //         gripper_sw_request,
    //         [this](rclcpp::Client<GripperSWModeCli>::SharedFuture future)
    //         {
    //             this->handle_gripper_sw_response(future);
    //         });
    //     RCLCPP_INFO(plan_node_ptr->get_logger(), "发送gripper切换至遥操作控制请求");
    //     is_gripper_sw_sent = true; // 标记为已发送
    //     quitFlag = false;
    // }
    // void PlanBaseClass::handle_gripper_sw_response(rclcpp::Client<GripperSWModeCli>::SharedFuture future)
    // {
    //     try
    //     {
    //         gripper_sw_response = future.get(); // 获取响应结果
    //         if (gripper_sw_response)
    //         {
    //             RCLCPP_INFO(plan_node_ptr->get_logger(), "gripper sw 收到响应: success=%d",
    //                         gripper_sw_response->success);
    //             if (gripper_sw_response->success)
    //             {
    //                 has_received_gripper_sw = true; // 标记已收到响应
    //             }
    //             else
    //             {
    //                 RCLCPP_ERROR(plan_node_ptr->get_logger(), "gripper sw 失败");
    //                 has_received_gripper_sw = false;
    //             }
    //         }
    //         else
    //         {
    //             RCLCPP_ERROR(plan_node_ptr->get_logger(), "gripper sw 未收到有效响应");
    //             has_received_gripper_sw = false;
    //         }
    //     }
    //     catch (const std::exception &e)
    //     {
    //         RCLCPP_ERROR(plan_node_ptr->get_logger(), "gripper sw 响应处理异常: %s", e.what());
    //         has_received_gripper_sw = false;
    //     }
    // }


    // // 处理task模式切换请求逻辑
    // void PlanBaseClass::handle_task_sw_request(bool mode)
    // {
    //     // if (has_received_task_sw)
    //     // {
    //     //     return;
    //     // }
    //     if (!PlanBaseClass::task_sw_client_->wait_for_service(std::chrono::seconds(0)))
    //     {
    //         if (count % 1000 == 0)
    //         {
    //             RCLCPP_ERROR(plan_node_ptr->get_logger(), "task - sw mode 服务端未就绪");
    //         }
    //         quitFlag = false;
    //         return;
    //     }
    //     if (is_task_sw_sent)
    //     {
    //         quitFlag = false;
    //         return;
    //     }
    //     auto task_sw_request = std::make_shared<TaskSWModeCli::Request>();
    //     task_sw_request->mode = mode;
    //     auto future = task_sw_client_->async_send_request(
    //         task_sw_request,
    //         [this](rclcpp::Client<TaskSWModeCli>::SharedFuture future)
    //         {
    //             this->handle_task_sw_response(future);
    //         });
    //     RCLCPP_INFO(plan_node_ptr->get_logger(), "发送task切换模式控制请求 mode: %d",mode);
    //     is_task_sw_sent = true; // 标记为已发送
    //     quitFlag = false;
    // }
    // void PlanBaseClass::handle_task_sw_response(rclcpp::Client<TaskSWModeCli>::SharedFuture future)
    // {
    //     try
    //     {
    //         task_sw_response = future.get(); // 获取响应结果
    //         if (task_sw_response)
    //         {
    //             is_task_sw_sent = false;
    //             if (task_sw_response->success)
    //             {
    //                 has_received_task_sw = true; // 标记已收到响应
    //                 RCLCPP_INFO(plan_node_ptr->get_logger(), "task sw 收到响应: success=%d",
    //                 task_sw_response->success);
    //             }
    //             else
    //             {
    //                 RCLCPP_ERROR(plan_node_ptr->get_logger(), "task sw 失败");
    //                 has_received_task_sw = false;
    //             }
    //         }
    //         else
    //         {
    //             RCLCPP_ERROR(plan_node_ptr->get_logger(), "task sw 未收到有效响应");
    //             has_received_task_sw = false;
    //         }
    //     }
    //     catch (const std::exception &e)
    //     {
    //         RCLCPP_ERROR(plan_node_ptr->get_logger(), "task sw 响应处理异常: %s", e.what());
    //         has_received_task_sw = false;
    //     }
    // }


    // // 处理task 运行请求逻辑
    // void PlanBaseClass::handle_task_run_request(int target_step, int target_cycle)
    // {
    //     if (has_received_task_run)
    //     {
    //         return;
    //     }
    //     if (!PlanBaseClass::task_run_client_->wait_for_service(std::chrono::seconds(0)))
    //     {
    //         if (count % 1000 == 0)
    //         {
    //             RCLCPP_ERROR(plan_node_ptr->get_logger(), "task - run 服务端未就绪");
    //         }
    //         quitFlag = false;
    //         return;
    //     }
    //     if (is_task_run_sent)
    //     {
    //         quitFlag = false;
    //         return;
    //     }
    //     auto task_run_request = std::make_shared<TaskRunCli::Request>();
    //     task_run_request->target_step = target_step;
    //     task_run_request->target_cycle = target_cycle;
    //     auto future = task_run_client_->async_send_request(
    //         task_run_request,
    //         [this](rclcpp::Client<TaskRunCli>::SharedFuture future)
    //         {
    //             this->handle_task_run_response(future);
    //         });
    //     RCLCPP_INFO(plan_node_ptr->get_logger(), "发送task运行控制请求");
    //     is_task_run_sent = true; // 标记为已发送
    //     quitFlag = false;
    // }
    // void PlanBaseClass::handle_task_run_response(rclcpp::Client<TaskRunCli>::SharedFuture future)
    // {
    //     try
    //     {
    //         task_run_response = future.get(); // 获取响应结果
    //         if (task_run_response)
    //         {
    //             RCLCPP_INFO(plan_node_ptr->get_logger(), "task run 收到响应: success=%d",
    //                         task_run_response->success);
    //             if (task_run_response->success)
    //             {
    //                 has_received_task_run = true; // 标记已收到响应
    //             }
    //             else
    //             {
    //                 RCLCPP_ERROR(plan_node_ptr->get_logger(), "task run 失败");
    //                 has_received_task_run = false;
    //             }
    //         }
    //         else
    //         {
    //             RCLCPP_ERROR(plan_node_ptr->get_logger(), "task run 未收到有效响应");
    //             has_received_task_run = false;
    //         }
    //     }
    //     catch (const std::exception &e)
    //     {
    //         RCLCPP_ERROR(plan_node_ptr->get_logger(), "task run 响应处理异常: %s", e.what());
    //         has_received_task_run = false;
    //     }
    // }

    // // 处理task stop请求逻辑
    // void PlanBaseClass::handle_task_stop_request()
    // {
    //     if (has_received_task_stop)
    //     {
    //         return;
    //     }
    //     if (!PlanBaseClass::task_stop_client_->wait_for_service(std::chrono::seconds(0)))
    //     {
    //         if (count % 1000 == 0)
    //         {
    //             RCLCPP_ERROR(plan_node_ptr->get_logger(), "task - stop 服务端未就绪");
    //         }
    //         quitFlag = false;
    //         return;
    //     }
    //     if (is_task_stop_sent)
    //     {
    //         quitFlag = false;
    //         return;
    //     }
    //     auto task_stop_request = std::make_shared<TaskStopCli::Request>();
    //     auto future = task_stop_client_->async_send_request(
    //         task_stop_request,
    //         [this](rclcpp::Client<TaskStopCli>::SharedFuture future)
    //         {
    //             this->handle_task_stop_response(future);
    //         });
    //     RCLCPP_INFO(plan_node_ptr->get_logger(), "发送task Stop控制请求");
    //     is_task_stop_sent = true; // 标记为已发送
    //     quitFlag = false;
    // }
    // void PlanBaseClass::handle_task_stop_response(rclcpp::Client<TaskStopCli>::SharedFuture future)
    // {
    //     try
    //     {
    //         task_stop_response = future.get(); // 获取响应结果
    //         if (task_stop_response)
    //         {
    //             RCLCPP_INFO(plan_node_ptr->get_logger(), "task stop 收到响应: success=%d",
    //                         task_stop_response->success);
    //             if (task_stop_response->success)
    //             {
    //                 has_received_task_stop = true; // 标记已收到响应
    //             }
    //             else
    //             {
    //                 RCLCPP_ERROR(plan_node_ptr->get_logger(), "task stop 失败");
    //                 has_received_task_stop = false;
    //             }
    //         }
    //         else
    //         {
    //             RCLCPP_ERROR(plan_node_ptr->get_logger(), "task stop 未收到有效响应");
    //             has_received_task_stop = false;
    //         }
    //     }
    //     catch (const std::exception &e)
    //     {
    //         RCLCPP_ERROR(plan_node_ptr->get_logger(), "task stop 响应处理异常: %s", e.what());
    //         has_received_task_stop = false;
    //     }
    // }
}