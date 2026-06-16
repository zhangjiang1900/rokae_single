#include "system_node.h"
#include <cmath>

SystemNode::SystemNode(const rclcpp::NodeOptions &options)
    : Node("system_node", options)
{
}

SystemNode::~SystemNode()
{
    is_running_ = false;
    if (publish_thread_.joinable())
    {
        publish_thread_.join();
    }
    if (server_executor_thread_.joinable())
    {
        server_executor_thread_.join();
    }
    if (client_executor_thread_.joinable())
    {
        client_executor_thread_.join();
    }
}

void SystemNode::initialize()
{
    manual_speed = low_speed;
    publisher_callback_group_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    sub_callback_group_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    server_callback_group_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    client_callback_group_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    // system info publish
    system_info_msg = std::make_shared<system_common::msg::SystemInfo>();
    rclcpp::QoSInitialization qos_init(rmw_qos_profile_default.history, rmw_qos_profile_default.depth);
    rclcpp::QoS qos(qos_init, rmw_qos_profile_default);
    qos.keep_last(10);
    rclcpp::PublisherOptions pub_options;
    pub_options.callback_group = publisher_callback_group_;
    system_info_pub_ = this->create_publisher<system_common::msg::SystemInfo>(
        "/system/get_info", qos, pub_options);
    RCLCPP_INFO(this->get_logger(), "system_info_pub_ 已绑定到独立回调组");

    // 创建所有订阅者
    rclcpp::SubscriptionOptions sub_options;
    sub_options.callback_group = sub_callback_group_;
    arm_info_sub_ = this->create_subscription<arm_common::msg::ArmInfo>(
        "/arm/get_info", 10, std::bind(&SystemNode::sub_arm_info, this, std::placeholders::_1), sub_options);
    gripper_info_sub_ = this->create_subscription<gripper_common::msg::GripperInfo>(
        "/gripper/get_info", 10, std::bind(&SystemNode::sub_gripper_info, this, std::placeholders::_1), sub_options);
    waist_info_sub_ = this->create_subscription<waist_common::msg::WaistInfo>(
        "/waist/get_info", 10, std::bind(&SystemNode::sub_waist_info, this, std::placeholders::_1), sub_options);
    vision_info_sub_ = this->create_subscription<vision_common::msg::VisionInfo>(
        "/vision/get_info", 10, std::bind(&SystemNode::sub_vision_info, this, std::placeholders::_1), sub_options);
    chassis_info_sub_ = this->create_subscription<chassis_common::msg::ChassisInfo>(
        "/chassis/get_info", 10, std::bind(&SystemNode::sub_chassis_info, this, std::placeholders::_1), sub_options);
    bridge_info_sub_ = this->create_subscription<bridge_common::msg::BridgeInfo>(
        "/bridge/get_info", 10, std::bind(&SystemNode::sub_bridge_info, this, std::placeholders::_1), sub_options);
    io_info_sub_ = this->create_subscription<io_common::msg::IoInfo>(
        "/io_ctrl/io_info_msg", 10, std::bind(&SystemNode::sub_io_info, this, std::placeholders::_1), sub_options);
    task_info_sub_ = this->create_subscription<task_common::msg::TaskInfo>(
        "/task/get_info", 10, std::bind(&SystemNode::sub_task_info, this, std::placeholders::_1), sub_options);
    camera_info_sub_ = this->create_subscription<camera_common::msg::CameraInfo>(
        "/camera/get_info", 10, std::bind(&SystemNode::sub_camera_info, this, std::placeholders::_1), sub_options);

    // 创建所有服务
    reset_srv_ = this->create_service<system_common::srv::Reset>(
        "/system/reset",
        std::bind(&SystemNode::handle_reset, this, std::placeholders::_1, std::placeholders::_2),
        rmw_qos_profile_default,
        server_callback_group_);
    sysEnableSrv_ = this->create_service<system_common::srv::Enable>(
        "/system/enable",
        std::bind(&SystemNode::handle_enable, this, std::placeholders::_1, std::placeholders::_2),
        rmw_qos_profile_default,
        server_callback_group_);
    gripper_ctrl_srv_ = this->create_service<system_common::srv::GripperCtrl>(
        "/system/gripper_ctrl",
        std::bind(&SystemNode::handle_gripper_ctrl, this, std::placeholders::_1, std::placeholders::_2),
        rmw_qos_profile_default,
        server_callback_group_);
    homing_srv_ = this->create_service<system_common::srv::Homing>(
        "/system/homing",
        std::bind(&SystemNode::handle_homing, this, std::placeholders::_1, std::placeholders::_2),
        rmw_qos_profile_default,
        server_callback_group_);
    load_task_srv_ = this->create_service<system_common::srv::LoadTask>(
        "/system/load_task",
        std::bind(&SystemNode::handle_load_task, this, std::placeholders::_1, std::placeholders::_2),
        rmw_qos_profile_default,
        server_callback_group_);

    // ****************************************************************************************************
    armSetJointsCli_ = this->create_client<armSetJointsCom>("/arm/set_joint",
                                                            rmw_qos_profile_default,
                                                            client_callback_group_);
    armSetEnableCli_ = this->create_client<armSetEnableCom>("/arm/set_enable",
                                                            rmw_qos_profile_default,
                                                            client_callback_group_);
    RCLCPP_INFO(this->get_logger(), "armSetEnableCmd 初始化完成");
    armClearErrorCli_ = this->create_client<armClearErrorCom>("/arm/clear_error",
                                                              rmw_qos_profile_default,
                                                              client_callback_group_);
    RCLCPP_INFO(this->get_logger(), "armClearError 初始化完成");
    // ---------------------------------------------------------------------------------------
    // ctrl模式切换 system + task 切换自身状态机和task_run +各个驱动模块模式切换
    swCtrlModeSrv_ = this->create_service<swCtrlModeCom>(
        "/system/set_ctrl_mode",
        std::bind(&SystemNode::handleSwCtrlMode, this, std::placeholders::_1, std::placeholders::_2),
        rmw_qos_profile_default,
        server_callback_group_);
    taskTaskRunCli_ = this->create_client<taskTaskRunCom>("/task/task_run",
                                                          rmw_qos_profile_default,
                                                          client_callback_group_);
    RCLCPP_INFO(this->get_logger(), "taskTaskRunCmd 初始化完成");
    taskTaskStopCli_ = this->create_client<taskTaskStopCom>("/task/task_stop",
                                                            rmw_qos_profile_default,
                                                            client_callback_group_);
    RCLCPP_INFO(this->get_logger(), "taskTaskStopCmd 初始化完成");
    armSwModeCli_ = this->create_client<armSwModeCom>("/arm/switch_servo",
                                                      rmw_qos_profile_default,
                                                      client_callback_group_);
    RCLCPP_INFO(this->get_logger(), "armSwModeCmd 初始化完成");
    chassisSwModeCli_ = this->create_client<chassisSwModeCom>("/chassis/switch_ctrl_mode",
                                                              rmw_qos_profile_default,
                                                              client_callback_group_);
    RCLCPP_INFO(this->get_logger(), "chassisSwModeCmd 初始化完成");
    gripperSwModeCli_ = this->create_client<gripperSwModeCom>("/gripper/switch_mode",
                                                              rmw_qos_profile_default,
                                                              client_callback_group_);
    RCLCPP_INFO(this->get_logger(), "gripperSwModeCmd 初始化完成");
    waistSwModeCli_ = this->create_client<waistSwModeCom>("/waist/switch_mode",
                                                          rmw_qos_profile_default,
                                                          client_callback_group_);
    RCLCPP_INFO(this->get_logger(), "waistSwModeCmd 初始化完成");

    // running模式切换:system + task + arm + chassis 当停止的时候会调用手臂和chassis的hold on
    swRunningModeSrv_ = this->create_service<swRunningModeCom>(
        "/system/set_running_mode",
        std::bind(&SystemNode::handleSwRunningMode, this, std::placeholders::_1, std::placeholders::_2),
        rmw_qos_profile_default,
        server_callback_group_);
    taskSwModeCli_ = this->create_client<taskSwModeCom>("/task/sw_mode",
                                                        rmw_qos_profile_default,
                                                        client_callback_group_);
    RCLCPP_INFO(this->get_logger(), "taskSwModeCmd 初始化完成");
    armHoldOnCli_ = this->create_client<armHoldOnCom>("/arm/hold_on",
                                                      rmw_qos_profile_default,
                                                      client_callback_group_);
    RCLCPP_INFO(this->get_logger(), "armHoldOnCmd 初始化完成");
    chassisHoldOnCli_ = this->create_client<chassisHoldOnCom>("/chassis/hold_on",
                                                              rmw_qos_profile_default,
                                                              client_callback_group_);
    RCLCPP_INFO(this->get_logger(), "chassisHoldOnComCmd 初始化完成");

    // ****************************************************************************************************
    // 手动操作客户端创建
    armSetEnableCli_ = this->create_client<armSetEnableCom>("/arm/set_enable",
                                                            rmw_qos_profile_default,
                                                            client_callback_group_);
    gripperCtrlCli_ = this->create_client<gripper_common::srv::GripperCtrl>("gripper_ctrl",
                                                                            rmw_qos_profile_default,
                                                                            client_callback_group_);
    ioSetGoCli_ = this->create_client<io_common::srv::SetGo>("/io_ctrl/io_set_go_srv",
                                                             rmw_qos_profile_default,
                                                             client_callback_group_);
    chassisMoveTaskCli_ = this->create_client<chassis_common::srv::MoveTask>("/chassis/move_task",
                                                                             rmw_qos_profile_default,
                                                                             client_callback_group_);
    chassisSwModeCli_ = this->create_client<chassis_common::srv::SwitchCtrlMode>("/chassis/switch_ctrl_mode",
                                                                                 rmw_qos_profile_default,
                                                                                 client_callback_group_);
    taskLoadTaskCli_ = this->create_client<task_common::srv::LoadTask>("/task/load_task",
                                                                       rmw_qos_profile_default,
                                                                       client_callback_group_);

    _in.bridge.ctrl_mode = 99;   // 默认切换到空闲模式
    _in.bridge.running_mode = 3; // 默认运行状态是停止

    // system init
    system_ptr = std::make_shared<QWheelSystem>();
    system_ptr->init(_out);
    // 发布者线程最后创建
    clock_ = this->get_clock();
    is_running_ = true;
    publish_thread_ = std::thread(&SystemNode::publish_thread_func, this);
    // 设置线程优先级（50为中等实时优先级，范围1-99）
    pthread_t thread_handle = publish_thread_.native_handle();
    if (!set_thread_priority(thread_handle, 90))
    {
        RCLCPP_WARN(this->get_logger(), "无法设置发布线程优先级，将使用默认值");
    }

    publisher_executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
    // publisher_executor_->add_node(this->shared_from_this()); // 将当前节点添加到执行器
    publisher_executor_->add_callback_group(
        publisher_callback_group_,
        this->get_node_base_interface());
    publisher_executor_thread_ = std::thread([this]()
                                             {RCLCPP_INFO(this->get_logger(), "发布者执行器启动");
                                                publisher_executor_->spin(); 
                                                RCLCPP_INFO(this->get_logger(), "发布者执行器退出"); });

    client_executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
    client_executor_->add_callback_group(
        client_callback_group_,
        this->get_node_base_interface()); // 仅处理客户端回调组
    client_executor_thread_ = std::thread([this]()
                                          {RCLCPP_INFO(this->get_logger(), "客户端执行器启动");
                                            client_executor_->spin();
                                            RCLCPP_INFO(this->get_logger(), "客户端执行器退出"); });
    server_executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
    server_executor_->add_callback_group(
        server_callback_group_,
        this->get_node_base_interface()); // 仅处理客户端回调组
    server_executor_thread_ = std::thread([this]()
                                          {RCLCPP_INFO(this->get_logger(), "服务端执行器启动");
                                            server_executor_->spin();
                                            RCLCPP_INFO(this->get_logger(), "服务端执行器退出"); });
    sub_executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
    sub_executor_->add_callback_group(
        sub_callback_group_, // 关联订阅者回调组
        this->get_node_base_interface());
    sub_executor_thread_ = std::thread([this]()
                                       {RCLCPP_INFO(this->get_logger(), "订阅者执行器启动");
                                        sub_executor_->spin();  // 调度订阅者回调
                                        RCLCPP_INFO(this->get_logger(), "订阅者执行器退出"); });
}
// ===============================================================================================================
// 发布信息
void SystemNode::publish_thread_func()
{
    const auto interval = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::milliseconds(8)); // 计算周期（8ms）
    auto next_run_time = std::chrono::steady_clock::now();
    while (is_running_ && rclcpp::ok())
    {
        std::this_thread::sleep_until(next_run_time);
        publish_system_info();
        next_run_time += interval;
        auto now = std::chrono::steady_clock::now();
        if (next_run_time < now)
        {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *clock_, 1000,
                                 "发布线程过载, 无法维持8ms周期！");
            next_run_time = now + interval; // 重置时间点
        }
    }
    RCLCPP_INFO(this->get_logger(), "发布线程已退出");
}

bool SystemNode::set_thread_priority(pthread_t thread, int priority)
{
    // 检查优先级范围
    if (priority < 1 || priority > 99)
    {
        RCLCPP_ERROR(this->get_logger(), "线程优先级必须在1-99之间，当前值: %d", priority);
        return false;
    }
    struct sched_param param;
    param.sched_priority = priority;
    if (pthread_setschedparam(thread, SCHED_FIFO, &param) != 0)
    {
        RCLCPP_ERROR(this->get_logger(), "设置线程优先级失败: %s", strerror(errno));
        RCLCPP_WARN(this->get_logger(), "提示: 实时优先级需要root权限（使用sudo运行）");
        return false;
    }
    // 验证设置结果
    int policy;
    if (pthread_getschedparam(thread, &policy, &param) == 0)
    {
        RCLCPP_INFO(this->get_logger(), "线程优先级设置成功: %d (策略: %s)",
                    param.sched_priority,
                    (policy == SCHED_FIFO) ? "SCHED_FIFO" : "未知");
    }
    return true;
}
// ===============================================================================================================
// 订阅手臂 msg
void SystemNode::sub_arm_info(const std::shared_ptr<arm_common::msg::ArmInfo> msg)
{
    std::lock_guard<std::mutex> lock(data_mtx);
    if (!msg)
    {
        RCLCPP_WARN(rclcpp::get_logger("SystemNode"), "接收到空的机械臂信息消息");
        return;
    }
    _in.arm.online = msg->online;
    if (msg->error_code_l != 0)
    {
        _in.arm.error_code.insert(msg->error_code_l);
    }
    if (msg->error_code_r != 0)
    {
        _in.arm.error_code.insert(msg->error_code_r);
    }

    _in.arm.enable = msg->enable;
    for (int i = 0; i < 7; i++)
    {
        _in.arm.arm_joints_left[i] = msg->joints_left[i];
        _in.arm.arm_joints_right[i] = msg->joints_right[i];
    }
    for (int i = 0; i < 6; i++)
    {
        _in.arm.arm_pose_left[i] = msg->pose_left[i];
        _in.arm.arm_pose_right[i] = msg->pose_right[i];
    }
     
    for (int i = 0; i < 7; i++)
    {
        _in.arm.arm_pose_quat_left[i] = msg->pose_quat_left[i];
        _in.arm.arm_pose_quat_right[i] = msg->pose_quat_right[i];
    }


    // NOTE: [min.wu] 专门为数采发布的数据，采集自驱动端
    for (int i = 0; i < 7; i++)
    {
        left_arm_exp_joints[i] = msg->command_joints_left[i];
        right_arm_exp_joints[i] = msg->command_joints_right[i];
        left_arm_exp_quat_pose[i] = msg->command_pose_quat_left[i];
        right_arm_exp_quat_pose[i] = msg->command_pose_quat_right[i];

        left_arm_actual_joints[i] = msg->joints_left[i];
        right_arm_actual_joints[i] = msg->joints_right[i];
        left_arm_actual_quat_pose[i] = msg->pose_quat_left[i];
        right_arm_actual_quat_pose[i] = msg->pose_quat_right[i];
    }
}

void SystemNode::sub_gripper_info(std::shared_ptr<gripper_common::msg::GripperInfo> msg)
{
    std::lock_guard<std::mutex> lock(data_mtx);
    if (!msg)
    {
        RCLCPP_WARN(rclcpp::get_logger("SystemNode"), "接收到空的夹爪信息消息");
        return;
    }
    _in.gripper.error_code[0] = msg->error_code[0];
    _in.gripper.error_code[1] = msg->error_code[1];
    _in.gripper.online[0] = msg->online[0];
    _in.gripper.online[1] = msg->online[1];
    _in.gripper.gripper_left = msg->cur_state[0];
    _in.gripper.gripper_right = msg->cur_state[1];
    _in.gripper.gripper_pose_left = msg->cur_pose[0];
    _in.gripper.gripper_pose_right = msg->cur_pose[1];

    // [0]: left, [1]: right
    gripper_exp_pose[0] = msg->exp_pose[0];
    gripper_exp_pose[1] = msg->exp_pose[1];
    gripper_actual_pose[0] = msg->cur_pose[0];
    gripper_actual_pose[1] = msg->cur_pose[1];
}

void SystemNode::sub_waist_info(std::shared_ptr<waist_common::msg::WaistInfo> msg)
{
    std::lock_guard<std::mutex> lock(data_mtx);
    if (!msg)
    {
        RCLCPP_WARN(rclcpp::get_logger("SystemNode"), "接收到空的腰部信息消息");
        return;
    }

    // [0]: rotate , [1]: lift
    waist_exp_pose[0] = msg->exp_pose[0];
    waist_exp_pose[1] = msg->exp_pose[1];
    waist_actual_pose[0] = msg->act_pose[0];
    waist_actual_pose[1] = msg->act_pose[1];
}

void SystemNode::sub_vision_info(std::shared_ptr<vision_common::msg::VisionInfo> msg)
{
    std::lock_guard<std::mutex> lock(data_mtx);
    if (!msg)
    {
        RCLCPP_WARN(rclcpp::get_logger("SystemNode"), "接收到空的视觉信息消息");
        return;
    }
    _in.vision.error_code = msg->error_code;
    _in.vision.online = msg->online;
}

void SystemNode::sub_chassis_info(std::shared_ptr<chassis_common::msg::ChassisInfo> msg)
{
    std::lock_guard<std::mutex> lock(data_mtx);
    if (!msg)
    {
        RCLCPP_WARN(rclcpp::get_logger("SystemNode"), "接收到空的底盘信息消息");
        return;
    }

    _in.chassis.error_code = msg->error_code;
    _in.chassis.online = msg->online;
    _in.chassis.pose[0] = msg->pose[0];
    _in.chassis.pose[1] = msg->pose[1];
    _in.chassis.pose[2] = msg->pose[2];
    _in.chassis.speed[0] = msg->speed[0]; // 角速度
    _in.chassis.speed[1] = msg->speed[1];      // 线速度x
    _in.chassis.speed[2] = msg->speed[2];      // 线速度y
    _in.chassis.ctrl_mode = msg->ctrl_mode;
    _in.chassis.cur_task = msg->cur_task;
    _in.chassis.battery = msg->battery;
}

void SystemNode::sub_bridge_info(std::shared_ptr<bridge_common::msg::BridgeInfo> msg)
{
    std::lock_guard<std::mutex> lock(data_mtx);
    if (!msg)
    {
        RCLCPP_WARN(rclcpp::get_logger("SystemNode"), "接收到空的桥接信息消息");
        return;
    }

    _in.bridge.error_code = msg->error_code;
    _in.bridge.online = msg->online;
    _in.bridge.vx = msg->chassis_move[0];
    _in.bridge.vy = msg->chassis_move[1];
    _in.bridge.arm_mode = msg->arm_mode;
    for (int i = 0; i < 7; i++)
    {
        _in.bridge.arm_left_joint[i] = msg->set_left_joints[i];
        _in.bridge.arm_right_joint[i] = msg->set_right_joints[i];
    }
    _in.bridge.waist[0] = msg->set_waist[0];
    _in.bridge.waist[1] = msg->set_waist[1];
    _in.remote.online = msg->remote.online;
    if (_in.remote.online)
    {
        _in.remote.frame_id = msg->remote.frame_id;
        _in.remote.data = msg->remote.data;
        // std::cout << "remote.data[8]:" << _in.remote.data[11] << std::endl;
        
        // 临时更新手动复位
        if (_in.remote.data[8] == true && !is_send.load(std::memory_order_acquire))
        {
            if (!is_send.load(std::memory_order_acquire))
            {
                is_send.store(true, std::memory_order_release);
                has_res.store(false, std::memory_order_release);
                // 手臂模式切换
                auto armSwModeRequest = std::make_shared<armSwModeCom::Request>();
                armSwModeRequest->servo_mode = true;
                armSwModeFuture = armSwModeCli_->async_send_request(armSwModeRequest);
                RCLCPP_INFO(this->get_logger(), "发送 armSwMode 请求");
            }
        }
        if (!has_res.load(std::memory_order_acquire) && is_send.load(std::memory_order_acquire))
        {
            auto armSwModeStatus = armSwModeFuture.wait_for(std::chrono::milliseconds(1));
            if (armSwModeStatus == std::future_status::ready)
            {
                RCLCPP_INFO(this->get_logger(), "armSwMode 收到返回值");
                is_send.store(false, std::memory_order_release);
                has_res.store(true, std::memory_order_release);
                auto armSwModeResponse = armSwModeFuture.get();
                if (!armSwModeResponse->success)
                {
                    RCLCPP_ERROR(this->get_logger(), "armSwMode 返回异常");
                }
            }
        }
    }
}

void SystemNode::sub_io_info(std::shared_ptr<io_common::msg::IoInfo> msg)
{
    std::lock_guard<std::mutex> lock(data_mtx);
    if (!msg)
    {
        RCLCPP_WARN(rclcpp::get_logger("SystemNode"), "接收到空的IO信息消息");
        return;
    }
    _in.io.online = msg->online;
    // 更新数字输入和输出
    const size_t DIGITAL_MAX = std::min<size_t>(7, msg->digital_input.size());
    for (size_t i = 0; i < DIGITAL_MAX; ++i)
    {
        _in.io.digital_input[i] = msg->digital_input[i];
        _in.io.digital_output[i] = msg->digital_output[i];
    }
    // 更新模拟输入和输出
    const size_t ANALOG_MAX = std::min<size_t>(7, msg->analog_input.size());
    for (size_t i = 0; i < ANALOG_MAX; ++i)
    {
        _in.io.analog_input[i] = msg->analog_input[i];
        _in.io.analog_output[i] = msg->analog_output[i];
    }
    // 更新组输入和输出
    const size_t GROUP_MAX = std::min<size_t>(5, msg->group_input.size());
    for (size_t i = 0; i < GROUP_MAX; ++i)
    {
        _in.io.group_input[i] = msg->group_input[i];
        _in.io.group_output[i] = msg->group_output[i];
    }
    // 更新io信息 io信息直接转发出去
    system_info_msg->io.online = msg->online;
    system_info_msg->io.digital_input = msg->digital_input;
    system_info_msg->io.digital_output = msg->digital_output;
    system_info_msg->io.group_input = msg->group_input;
    system_info_msg->io.group_output = msg->group_output;
    system_info_msg->io.analog_input = msg->analog_input;
    system_info_msg->io.analog_output = msg->analog_output;
}

void SystemNode::sub_task_info(std::shared_ptr<task_common::msg::TaskInfo> msg)
{
    std::lock_guard<std::mutex> lock(data_mtx);
    if (!msg)
    {
        RCLCPP_WARN(rclcpp::get_logger("SystemNode"), "接收到空的 任务 消息");
        return;
    }
    _in.task.online = msg->online;
    _in.task.current_state = msg->current_state;
    _in.task.current_step = msg->current_step;
    _in.task.task_running = msg->task_running;
    _in.task.current_task = msg->current_task;
}
void SystemNode::sub_camera_info(std::shared_ptr<camera_common::msg::CameraInfo> msg)
{
    std::lock_guard<std::mutex> lock(data_mtx);
    if (!msg)
    {
        RCLCPP_WARN(rclcpp::get_logger("SystemNode"), "接收到空的 相机 消息");
        return;
    }
    _in.camera.online[0] = msg->online[0];
    _in.camera.online[1] = msg->online[1];
    _in.camera.online[2] = msg->online[2];
}
void SystemNode::publish_system_info()
{
    std::lock_guard<std::mutex> lock(data_mtx);
    try
    {
        system_ptr->step(_in, _out);
    }
    catch (QwheelErrorCode::QwheelError &e)
    {
        int err_code = e.getErrorCode();
        string err_msg = e.getErrorMessage();
        _out.sys.error_list[err_code] = err_msg;
        std::cerr << "捕获错误，错误码：" << err_code << std::endl;
        std::cerr << "错误信息：" << err_msg << std::endl;
        std::cerr << "完整信息：" << e.what() << std::endl;
    }
    catch (const std::exception &e)
    {
        std::cerr << "发生其他错误： " << e.what() << '\n';
    }
    // 检查各模块是否在线
    if (!_in.arm.online)
    {
        _out.sys.error_list[QwheelErrorCode::ARM_DISCONNECT] = getMessage(QwheelErrorCode::ARM_DISCONNECT);
    }
    if (!_in.chassis.online)
    {
        _out.sys.error_list[QwheelErrorCode::CHASSIS_DISCONNECT] = getMessage(QwheelErrorCode::CHASSIS_DISCONNECT);
    }
    if (!_in.vision.online)
    {
        _out.sys.error_list[QwheelErrorCode::VISION_DISCONNECT] = getMessage(QwheelErrorCode::VISION_DISCONNECT);
    }
    if (!_in.gripper.online[0] || !_in.gripper.online[1])
    {
        _out.sys.error_list[QwheelErrorCode::GRIPPER_DISCONNECT] = getMessage(QwheelErrorCode::GRIPPER_DISCONNECT);
    }
    if (!_in.bridge.online)
    {
        _out.sys.error_list[QwheelErrorCode::BRIDGE_DISCONNECT] = getMessage(QwheelErrorCode::BRIDGE_DISCONNECT);
    }

    // 更新并发布系统信息
    system_info_msg->arm_online = _in.arm.online;
    system_info_msg->gripper.online[0] = _in.gripper.online[0];
    system_info_msg->gripper.online[1] = _in.gripper.online[1];

    system_info_msg->chassis.online = _in.chassis.online;
    system_info_msg->vision.online = _in.vision.online;
    system_info_msg->io.online = _in.io.online;
    system_info_msg->camera_online[0] = _in.camera.online[0];
    system_info_msg->camera_online[0] = _in.camera.online[0];
    system_info_msg->camera_online[1] = _in.camera.online[1];
    system_info_msg->camera_online[2] = _in.camera.online[2];

    // 更新机械臂信息
    for (int i = 0; i < 7; i++)
    {
        // NOTE: [min.wu] 数采不使用这个几个，所以先不修改，但影响到Bridge给到UI那边，所以UI显示还是会有滞后性！！
        system_info_msg->arm_pose_left[i] = _out.rob.arm_pose_left[i];
        system_info_msg->arm_pose_left_exp[i] = _out.rob.arm_pose_left_exp[i];
        system_info_msg->arm_pose_right[i] = _out.rob.arm_pose_right[i];
        system_info_msg->arm_pose_right_exp[i] = _out.rob.arm_pose_right_exp[i];

        // NOTE: [min.wu] 发布给数采使用，来自驱动端的实际位置和期望位置
        system_info_msg->arm_quat_left[i] = left_arm_actual_quat_pose[i];
        system_info_msg->arm_quat_left_exp[i] = left_arm_exp_quat_pose[i];
        system_info_msg->arm_quat_right[i] = right_arm_actual_quat_pose[i];
        system_info_msg->arm_quat_right_exp[i] = right_arm_exp_quat_pose[i];

        system_info_msg->arm_joints_left[i] = left_arm_actual_joints[i];
        system_info_msg->arm_joints_left_exp[i] = left_arm_exp_joints[i];
        system_info_msg->arm_joints_right[i] = right_arm_actual_joints[i];
        system_info_msg->arm_joints_right_exp[i] = right_arm_exp_joints[i];
    }

    // 更新腰部信息
    // NOTE: [min.wu] 发布给数采使用，来自驱动端的实际位置和期望位置
    // [0]: rotate , [1]: lift
    system_info_msg->waist[0] = waist_actual_pose[0];
    system_info_msg->waist[1] = waist_actual_pose[1];
    system_info_msg->waist_exp[0] = waist_exp_pose[0];
    system_info_msg->waist_exp[1] = waist_exp_pose[1];

    // 更新夹爪信息
    system_info_msg->gripper.cur_state[0] = _in.gripper.gripper_left;
    system_info_msg->gripper.cur_state[1] = _in.gripper.gripper_right;  // [min.wu] 这2个数采不采集，先保持不变
    system_info_msg->gripper.cur_pose[0] = gripper_actual_pose[0];
    system_info_msg->gripper.cur_pose[1] = gripper_actual_pose[1];
    system_info_msg->gripper_left_exp = gripper_exp_pose[0];
    system_info_msg->gripper_right_exp = gripper_exp_pose[1];

    // 更新底盘信息
    system_info_msg->chassis.cur_task = _in.chassis.cur_task;
    system_info_msg->chassis.speed[0] = _in.chassis.speed[0];
    system_info_msg->chassis.speed[1] = _in.chassis.speed[1];
    system_info_msg->chassis.speed[2] = _in.chassis.speed[2];
    system_info_msg->chassis.pose[0] = _out.rob.x;
    system_info_msg->chassis.pose[1] = _out.rob.y;
    system_info_msg->chassis.pose[2] = _out.rob.rz;
    system_info_msg->chassis.battery = _in.chassis.battery;
    system_info_msg->chassis_ctrl.vx = _out.rob.vx_exp;
    system_info_msg->chassis_ctrl.vy = _out.rob.vy_exp;

    // 更新task信息
    system_info_msg->task.online = _in.task.online;
    system_info_msg->task.current_state = _in.task.current_state;
    system_info_msg->task.current_step = _in.task.current_step;
    system_info_msg->task.task_running = _in.task.task_running;
    system_info_msg->task.current_task = _in.task.current_task;

    // 更新remote信息
    system_info_msg->remote.online = _in.remote.online;

    // 更新系统信息
    system_info_msg->step = _out.sys.step;
    system_info_msg->msg = _out.sys.msg;
    system_info_msg->running_mode = _out.sys.running_mode;
    system_info_msg->task_running_mode = _out.sys.task_running_mode; // 直接转发给task使用
    system_info_msg->ctrl_mode = _out.sys.ctrl_mode;
    system_info_msg->enable = _in.arm.enable;
    system_info_msg->error_list.clear();
    for (const auto &err : _out.sys.error_list)
    {
        err_pair.error_code = err.first;
        err_pair.error_msg = err.second;
        system_info_msg->error_list.push_back(err_pair);
    }
    system_info_pub_->publish(*system_info_msg);
}

void SystemNode::handleSwRunningMode(
    const std::shared_ptr<swRunningModeCom::Request> request,
    std::shared_ptr<swRunningModeCom::Response> response)
{
    RCLCPP_INFO(rclcpp::get_logger("SystemNode"), "接收到运行状态切换命令:  %d", request->running_mode);
    if (_out.sys.running_mode != request->running_mode)
    {
        std::lock_guard<std::mutex> lock(data_mtx);
        _in.bridge.running_mode = request->running_mode;
    }
    else
    {
        response->success = false;
        response->message = "当前运行状态未发生改变,请勿重复切换";
        return;
    }
    if (_out.sys.ctrl_mode != SYSMAUTOMODE)
    {
        response->success = false;
        response->message = "机器人当前模式处于非自动模式,请先切换机器人至自动模式";
        return;
    }
    if (!_in.task.task_running && _in.bridge.running_mode == 1) // task模块未运行，接收到启动命令发送TaskRun请求
    {
        if (!taskTaskRunCli_->wait_for_service(std::chrono::seconds(1)))
        {
            RCLCPP_ERROR(this->get_logger(), "TaskRun 服务端不可用");
        }
    }

    rclcpp::Client<taskSwModeCom>::SharedFuture taskSwModeFuture;
    rclcpp::Client<armHoldOnCom>::SharedFuture armHoldOnFuture;
    rclcpp::Client<chassisHoldOnCom>::SharedFuture chassisHoldFuture;
    const bool need_hold = (_in.bridge.running_mode != 1);
    if (!taskSwModeCli_->wait_for_service(std::chrono::seconds(1)) &&
        !armHoldOnCli_->wait_for_service(std::chrono::seconds(1)) &&
        !chassisHoldOnCli_->wait_for_service(std::chrono::seconds(1)))
    {
        RCLCPP_ERROR(this->get_logger(), "目标服务端不可用");
        response->success = false;
        response->message = "目标服务端不可用";
        return;
    }
    auto taskSwModeRequest = std::make_shared<taskSwModeCom::Request>();
    taskSwModeRequest->mode = request->running_mode;
    taskSwModeFuture = taskSwModeCli_->async_send_request(taskSwModeRequest);
    RCLCPP_INFO(this->get_logger(), "发送 taskSwMode 请求");
    if (need_hold)
    {
        auto armHoldOnRequest = std::make_shared<armHoldOnCom::Request>();
        armHoldOnRequest->hold_on = true;
        armHoldOnFuture = armHoldOnCli_->async_send_request(armHoldOnRequest);
        RCLCPP_INFO(this->get_logger(), "发送 armHoldOn 请求");
        auto chassisHoldOnRequest = std::make_shared<chassisHoldOnCom::Request>();
        chassisHoldOnRequest->hold_on = true;
    }
    bool task_done = false, arm_done = !need_hold, chassis_done = !need_hold;
    while (rclcpp::ok() && !(task_done && arm_done //&& chassis_done
                             ))
    {
        auto taskSwModeStatus = taskSwModeFuture.wait_for(std::chrono::milliseconds(300));
        std::cout << "taskSwModeStatus: " << static_cast<int>(taskSwModeStatus) << std::endl;
        if (taskSwModeStatus == std::future_status::ready)
        {
            task_done = true;
            auto taskSwModeResponse = taskSwModeFuture.get();
            if (!taskSwModeResponse->success)
            {
                RCLCPP_ERROR(this->get_logger(), "taskSwMode 返回异常");
                response->message = "taskSwMode 返回异常";
            }
        }
        if (need_hold)
        {
            auto armHoldOnStatus = armHoldOnFuture.wait_for(std::chrono::milliseconds(300));
            std::cout << "armHoldOnStatus: " << static_cast<int>(armHoldOnStatus) << std::endl;

            if (armHoldOnStatus == std::future_status::ready)
            {
                arm_done = true;
                auto armHoldOnResponse = armHoldOnFuture.get();
                if (!armHoldOnResponse->success)
                {
                    RCLCPP_ERROR(this->get_logger(), "armHoldOn 返回异常");
                    response->message = "armHoldOn 返回异常";
                }
            }
            auto chassisHoldOnStatus = chassisHoldFuture.wait_for(std::chrono::milliseconds(300));
            if (chassisHoldOnStatus == std::future_status::ready)
            {
                chassis_done = true;
                auto chassisHoldResponse = chassisHoldFuture.get();
                if (!chassisHoldResponse->success)
                {
                    RCLCPP_ERROR(this->get_logger(), "chassisHoldOn 返回异常");
                    response->message = "chassisHoldOn 返回异常";
                }
            }
        }
    }
    response->success = _in.bridge.running_mode == _out.sys.running_mode;
    RCLCPP_INFO(this->get_logger(), "运行模式切换完成");
}

void SystemNode::handleSwCtrlMode(
    const std::shared_ptr<system_common::srv::SwCtrlMode::Request> request,
    std::shared_ptr<system_common::srv::SwCtrlMode::Response> response)
{
    RCLCPP_INFO(rclcpp::get_logger("SystemNode"), "接收到 SwCtrlMode 模式切换命令: %d", request->ctrl_mode);
    std::vector<std::pair<rclcpp::ClientBase::SharedPtr, std::string>> services = {
        {armSwModeCli_, "armSwMode"},
        {chassisSwModeCli_, "chassisSwMode"},
        {gripperSwModeCli_, "gripperSwMode"}} // {waistSwModeCli_, "waistSwMode"},
                                              // {taskTaskRunCli_, "taskTaskRun"}}
    ;
    for (const auto &[service, name] : services)
    {
        if (!service->wait_for_service(std::chrono::seconds(1)))
        {
            RCLCPP_ERROR(this->get_logger(), "%s 服务端不可用", name.c_str());
            response->success = false;
            response->message = name + " 服务端不可用";
            return;
        }
    }
    if (request->ctrl_mode == _out.sys.ctrl_mode)
    {
        response->success = false;
        response->message = "请勿重复切换模式";
        return;
    }
    bool mode = (request->ctrl_mode != KeyEnum::Auto);

    // 手臂模式切换
    auto armSwModeRequest = std::make_shared<armSwModeCom::Request>();
    armSwModeRequest->servo_mode = mode;
    armSwModeFuture = armSwModeCli_->async_send_request(armSwModeRequest);
    RCLCPP_INFO(this->get_logger(), "发送 armSwMode 请求");
    // 底盘模式切换
    auto chassisSwModeRequest = std::make_shared<chassisSwModeCom::Request>();
    chassisSwModeRequest->ctrl_mode = mode ? 2 : 1;
    chassisSwModeFuture = chassisSwModeCli_->async_send_request(chassisSwModeRequest);
    RCLCPP_INFO(this->get_logger(), "发送 chassisSwMode 请求");
    bool task_done = true,
         arm_done = false, chassis_done = false;
    while (rclcpp::ok() && !(
                               //  task_done &&
                               arm_done &&
                               chassis_done))
    {
        auto armSwModeStatus = armSwModeFuture.wait_for(std::chrono::milliseconds(300));
        if (armSwModeStatus == std::future_status::ready)
        {
            arm_done = true;
            auto armSwModeResponse = armSwModeFuture.get();
            if (!armSwModeResponse->success)
            {
                RCLCPP_ERROR(this->get_logger(), "armSwMode 返回异常");
                response->message = "armSwMode 返回异常";
            }
        }
        auto chassisSwModeStatus = chassisSwModeFuture.wait_for(std::chrono::milliseconds(300));
        if (chassisSwModeStatus == std::future_status::ready)
        {
            chassis_done = true;
            auto chassisSwModeResponse = chassisSwModeFuture.get();
            if (!chassisSwModeResponse->success)
            {
                RCLCPP_ERROR(this->get_logger(), "chassisSwMode 返回异常");
                response->message = "chassisSwMode 返回异常";
            }
        }
    }
    RCLCPP_INFO(this->get_logger(), "模式切换完成");
    // 所有请求处理成功
    response->success = true;
    response->message = "所有模块模式切换成功";
    RCLCPP_INFO(this->get_logger(), "模式切换完成: %s", response->message.c_str());
    _in.bridge.ctrl_mode = request->ctrl_mode;
}
// *********************************************************************************************************************
// 转发服务回调函数
// *********************************************************************************************************************
void SystemNode::handle_reset(
    [[maybe_unused]] const std::shared_ptr<system_common::srv::Reset::Request> request,
    std::shared_ptr<system_common::srv::Reset::Response> response)
{
    RCLCPP_INFO(rclcpp::get_logger("SystemNode"), "接收到复位命令");
    response->success = system_ptr->init(_out);
}

void SystemNode::handle_gripper_ctrl(
    const std::shared_ptr<system_common::srv::GripperCtrl::Request> request,
    std::shared_ptr<system_common::srv::GripperCtrl::Response> response)
{
    RCLCPP_INFO(rclcpp::get_logger("SystemNode"), "----------接收到夹爪控制命令----------");
    bool successful = false;
    char str_buf[256];
    if (_out.sys.ctrl_mode != KeyEnum::Manual)
    {
        successful = false;
        snprintf(str_buf, sizeof(str_buf), "夹爪控制失败: 非手动模式 (当前模式: %d)",
                 _out.sys.ctrl_mode);
    }
    else
    {
        if (!gripperCtrlCli_->service_is_ready())
        {
            snprintf(str_buf, sizeof(str_buf), "夹爪控制失败: 服务未就绪");
            RCLCPP_ERROR(this->get_logger(), "%s", str_buf);
            successful = false;
        }
        else
        {
            auto gripper_request = std::make_shared<gripper_common::srv::GripperCtrl::Request>();
            gripper_request->gripper_ctrl[0] = request->left_gripper;
            gripper_request->gripper_ctrl[1] = request->right_gripper;
            auto future = gripperCtrlCli_->async_send_request(gripper_request);
            if (rclcpp::spin_until_future_complete(this->get_node_base_interface(),
                                                   future, std::chrono::seconds(request_timeout)) == rclcpp::FutureReturnCode::SUCCESS)
            {
                auto result = future.get();
                if (result->success)
                {
                    snprintf(str_buf, sizeof(str_buf), "---夹爪控制成功: 服务调用成功");
                    RCLCPP_INFO(this->get_logger(), "%s", str_buf);
                    successful = false;
                }
                else
                {
                    snprintf(str_buf, sizeof(str_buf), "---夹爪控制失败: 服务调用返回异常");
                    RCLCPP_ERROR(this->get_logger(), "%s", str_buf);
                    successful = false;
                }
            }
            else
            {
                snprintf(str_buf, sizeof(str_buf), "---夹爪控制失败: 服务调用超时");
                RCLCPP_ERROR(this->get_logger(), "%s", str_buf);
                successful = false;
            }
        }
    }
    response->success = successful;
    response->message = str_buf;
}

void SystemNode::handle_homing(
    [[maybe_unused]] const std::shared_ptr<system_common::srv::Homing::Request> request,
    std::shared_ptr<system_common::srv::Homing::Response> response)
{
    RCLCPP_INFO(rclcpp::get_logger("SystemNode"), "----------接收到回原位命令----------");
    char str_buf[256];
    if (_out.sys.ctrl_mode != KeyEnum::Manual)
    {
        snprintf(str_buf, sizeof(str_buf), "回原位失败: 非手动模式 (当前模式: %d)",
                 _out.sys.ctrl_mode);
        RCLCPP_ERROR(this->get_logger(), "%s", str_buf);
        response->success = false;
        response->message = str_buf;
        return;
    }
    if (_in.arm.enable != true)
    {
        snprintf(str_buf, sizeof(str_buf), "回原位失败: 手臂未处于使能状态",
                 _out.sys.ctrl_mode);
        RCLCPP_ERROR(this->get_logger(), "%s", str_buf);
        response->success = false;
        response->message = str_buf;
        return;
    }
    if (!armSetJointsCli_ || !armSetJointsCli_->service_is_ready())
    {
        snprintf(str_buf, sizeof(str_buf), "回原位失败: 手臂未处于使能状态",
                 _out.sys.ctrl_mode);
        RCLCPP_ERROR(this->get_logger(), "%s", str_buf);
        response->success = false;
        response->message = str_buf;
        return;
    }
    _in.bridge.homing = true;

    snprintf(str_buf, sizeof(str_buf), "回原位请求成功");
    response->success = true;
    response->message = str_buf;
    return;
}

void SystemNode::handle_enable(
    [[maybe_unused]] const std::shared_ptr<system_common::srv::Enable::Request> request,
    std::shared_ptr<system_common::srv::Enable::Response> response)
{
    RCLCPP_INFO(rclcpp::get_logger("SystemNode"), "----------接收到使能切换命令----------");
    char str_buf[256];
    if (_out.sys.ctrl_mode != KeyEnum::Manual)
    {
        snprintf(str_buf, sizeof(str_buf), "非手动模式不允许进行使能切换 (当前模式: %d)",
                 _out.sys.ctrl_mode);
        RCLCPP_ERROR(this->get_logger(), "%s", str_buf);
        response->success = false;
        response->message = str_buf;
        return;
    }
    std::vector<std::pair<rclcpp::ClientBase::SharedPtr, std::string>> services = {
        {armSwModeCli_, "armSwMode"},
        {armSetEnableCli_, "armSetEnable"},
        {gripperSwModeCli_, "gripperSwMode"}} // {waistSwModeCli_, "waistSwMode"},
                                              // {taskTaskRunCli_, "taskTaskRun"}}
    ;
    for (const auto &[service, name] : services)
    {
        if (!service->wait_for_service(std::chrono::seconds(1)))
        {
            RCLCPP_ERROR(this->get_logger(), "%s 服务端不可用", name.c_str());
            response->success = false;
            response->message = name + " 服务端不可用";
            return;
        }
    }
    auto armSetEnableRequest = std::make_shared<armSetEnableCom::Request>();
    armSetEnableRequest->enable = request->enable;
    armSetEnableRequest->servo_mode = false;
    armSetEnableFuture = armSetEnableCli_->async_send_request(armSetEnableRequest);
    RCLCPP_INFO(this->get_logger(), "发送 armSetEnable 请求");
    auto armSwModeRequest = std::make_shared<armSwModeCom::Request>();
    armSwModeRequest->servo_mode = true;
    armSwModeFuture = armSwModeCli_->async_send_request(armSwModeRequest);
    RCLCPP_INFO(this->get_logger(), "发送 armSwMode 请求");

    bool arm_sw_done = false, arm_enable_done = false;
    while (rclcpp::ok() && !arm_sw_done && !arm_enable_done)
    {
        auto armSetEnableStatus = armSetEnableFuture.wait_for(std::chrono::milliseconds(300));
        if (armSetEnableStatus == std::future_status::ready)
        {
            arm_enable_done = true;
            auto armSetEnableResponse = armSetEnableFuture.get();
            if (!armSetEnableResponse->success)
            {
                RCLCPP_ERROR(this->get_logger(), "armSetEnable 返回异常");
                response->message = "armSetEnable 返回异常";
            }
        }
        auto armSwModeStatus = armSwModeFuture.wait_for(std::chrono::milliseconds(300));
        if (armSwModeStatus == std::future_status::ready)
        {
            arm_enable_done = true;
            auto armSwModeResponse = armSwModeFuture.get();
            if (!armSwModeResponse->success)
            {
                RCLCPP_ERROR(this->get_logger(), "armSwMode 返回异常");
                response->message = "armSwMode 返回异常";
            }
        }
    }
    RCLCPP_INFO(this->get_logger(), "模式切换完成");
    // 所有请求处理成功
    response->success = true;
    response->message = "armSetEnable 切换成功";
    RCLCPP_INFO(this->get_logger(), "armSetEnable 切换完成: %s", response->message.c_str());
}
void SystemNode::handle_load_task(
    const std::shared_ptr<system_common::srv::LoadTask::Request> request,
    std::shared_ptr<system_common::srv::LoadTask::Response> response)
{
    RCLCPP_INFO(rclcpp::get_logger("SystemNode"), "----------接收到加载任务命令----------");
    char str_buf[256];
    if (_out.sys.ctrl_mode != KeyEnum::Auto)
    {
        snprintf(str_buf, sizeof(str_buf), "任务 [%s] 加载失败: 非手动模式 (当前模式: %d)",
                 request->task_name.c_str(), _out.sys.ctrl_mode);
        RCLCPP_ERROR(this->get_logger(), "%s", str_buf);
        response->success = false;
        response->message = str_buf;
        return;
    }
    if (!taskLoadTaskCli_->service_is_ready())
    {
        snprintf(str_buf, sizeof(str_buf), "任务 [%s] 加载失败: 服务未就绪", request->task_name.c_str());
        RCLCPP_ERROR(this->get_logger(), "%s", str_buf);
        response->success = false;
        response->message = str_buf;
        return;
    }
    auto load_task_request = std::make_shared<task_common::srv::LoadTask::Request>();
    load_task_request->task_name = request->task_name;
    auto future = taskLoadTaskCli_->async_send_request(load_task_request);
    if (rclcpp::spin_until_future_complete(this->get_node_base_interface(),
                                           future, std::chrono::seconds(request_timeout)) == rclcpp::FutureReturnCode::SUCCESS)
    {
        auto result = future.get();
        if (result->success)
        {
            snprintf(str_buf, sizeof(str_buf), "---任务 [%s] 加载成功: 服务调用成功", request->task_name.c_str());
            RCLCPP_INFO(this->get_logger(), "%s", str_buf);
            response->success = true;
            response->message = str_buf;
            return;
        }
        else
        {
            snprintf(str_buf, sizeof(str_buf), "---任务 [%s] 加载失败: 服务调用返回异常", request->task_name.c_str());
            RCLCPP_ERROR(this->get_logger(), "%s", str_buf);
            response->success = false;
            response->message = str_buf;
            return;
        }
    }
    else
    {
        snprintf(str_buf, sizeof(str_buf), "---任务 [%s] 加载失败: 服务调用超时", request->task_name.c_str());
        RCLCPP_ERROR(this->get_logger(), "%s", str_buf);
        response->success = false;
        response->message = str_buf;
        return;
    }
}

int main(int argc, char **argv)
{
    try
    {
        std::cout << "[System]: start system!!!" << std::endl;
        rclcpp::init(argc, argv);
        auto system_node = std::make_shared<SystemNode>();
        system_node->initialize();
        while (rclcpp::ok())
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
    }
    catch (const std::exception &e)
    {
        std::cerr << "Exception caught: " << e.what() << std::endl;
    }
    rclcpp::shutdown();
    return 0;
}
