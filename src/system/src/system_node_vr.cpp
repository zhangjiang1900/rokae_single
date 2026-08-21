#include "system_node_vr.h"
#include "timing/period_config_provider.hpp"

#include <Eigen/Geometry>

#include <array>
#include <cerrno>
#include <cmath>
#include <cstring>
#include <pthread.h>
#include <stdexcept>
#include <string>

namespace
{
constexpr double kActionEpsilon = 1e-4;
constexpr double kDegreesToRadians = 3.14159265358979323846 / 180.0;

double clamp_unit(double value)
{
    return std::max(0.0, std::min(1.0, value));
}

bool cart_rpy_degrees_to_quat_pose(
    const double cart[6],
    std::array<double, 7> &quat_pose)
{
    for (int i = 0; i < 6; ++i)
    {
        if (!std::isfinite(cart[i]))
        {
            quat_pose.fill(0.0);
            return false;
        }
    }
    if (std::abs(cart[0]) + std::abs(cart[1]) + std::abs(cart[2]) <= 1e-9)
    {
        quat_pose.fill(0.0);
        return false;
    }

    const Eigen::Quaterniond quat(
        Eigen::AngleAxisd(cart[5] * kDegreesToRadians, Eigen::Vector3d::UnitZ()) *
        Eigen::AngleAxisd(cart[4] * kDegreesToRadians, Eigen::Vector3d::UnitY()) *
        Eigen::AngleAxisd(cart[3] * kDegreesToRadians, Eigen::Vector3d::UnitX()));

    quat_pose = {
        cart[0], cart[1], cart[2],
        quat.w(), quat.x(), quat.y(), quat.z()};
    return true;
}

Eigen::Matrix3d quat_vector_to_rotation_matrix(const Eigen::Vector4d &quat_vec)
{
    Eigen::Quaterniond q(quat_vec[0], quat_vec[1], quat_vec[2], quat_vec[3]);
    return q.normalized().toRotationMatrix();
}

Eigen::Matrix4d transform_vr_matrix(const Eigen::Matrix4d &old_tf)
{
    Eigen::Matrix3d r_change;
    r_change << 1, 0, 0,
        0, 0, -1,
        0, 1, 0;

    Eigen::Matrix4d new_tf = Eigen::Matrix4d::Identity();
    new_tf.block<3, 3>(0, 0) = r_change * old_tf.block<3, 3>(0, 0) * r_change.transpose();
    new_tf.block<3, 1>(0, 3) = r_change * old_tf.block<3, 1>(0, 3);
    return new_tf;
}

void extract_pose_block(
    const Eigen::Matrix<float, 48, 7, Eigen::RowMajor> &data_map,
    int row_offset,
    std::array<double, 3> &pos,
    std::array<double, 3> &rot_xyz,
    std::array<double, 4> &quat_wxyz)
{
    Eigen::Matrix4d transform = Eigen::Matrix4d::Identity();
    transform(0, 3) = static_cast<double>(data_map(row_offset, 0));
    transform(1, 3) = static_cast<double>(data_map(row_offset, 1));
    transform(2, 3) = static_cast<double>(data_map(row_offset, 2));

    Eigen::Vector4d quat;
    quat << static_cast<double>(data_map(row_offset, 3)),
        static_cast<double>(data_map(row_offset, 4)),
        static_cast<double>(data_map(row_offset, 5)),
        static_cast<double>(data_map(row_offset, 6));
    quat[1] *= -1.0;
    quat[2] *= -1.0;
    quat[3] *= -1.0;

    transform.block<3, 3>(0, 0) = quat_vector_to_rotation_matrix(quat);

    const Eigen::Matrix4d transformed = transform_vr_matrix(transform);
    const Eigen::Vector3d p = transformed.block<3, 1>(0, 3);
    pos = {p.x(), p.y(), p.z()};

    Eigen::Vector3d euler = transformed.block<3, 3>(0, 0).eulerAngles(0, 1, 2);
    rot_xyz = {euler.x(), euler.y(), euler.z()};

    Eigen::Quaterniond q(transformed.block<3, 3>(0, 0));
    q.normalize();
    quat_wxyz = {q.w(), q.x(), q.y(), q.z()};
}
}

SystemNodeVr::SystemNodeVr(const rclcpp::NodeOptions &options)
    : Node("system_node_vr", options),
      dc(Data::dataCenterClass::instance())
{
}

SystemNodeVr::~SystemNodeVr()
{
    is_running_ = false;

    if (publish_thread_.joinable())
    {
        publish_thread_.join();
    }

    // No subscription callback may access the Home coordinator while it is
    // being destroyed.  Keep the client executor alive until the coordinator
    // worker has finished any outstanding service response.
    if (sub_executor_)
    {
        sub_executor_->cancel();
    }
    if (sub_executor_thread_.joinable())
    {
        sub_executor_thread_.join();
    }
    cartesian_home_coordinator_.reset();

    if (publisher_executor_)
    {
        publisher_executor_->cancel();
    }
    if (server_executor_)
    {
        server_executor_->cancel();
    }
    if (client_executor_)
    {
        client_executor_->cancel();
    }

    if (publisher_executor_thread_.joinable())
    {
        publisher_executor_thread_.join();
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

void SystemNodeVr::initialize()
{
    const std::string remote_plan_type =
        this->declare_parameter<std::string>("remote_plan_type", "joint");
    const std::string requested_period_profile =
        this->declare_parameter<std::string>("period_profile", "");
    if (remote_plan_type == "cartesian" || remote_plan_type == "cas" || remote_plan_type == "remote_cas")
    {
        remote_ctrl_mode_ = 5;
    }
    else if (remote_plan_type == "rl_cart")
    {
        remote_ctrl_mode_ = 6;
    }
    else if (remote_plan_type == "joint")
    {
        remote_ctrl_mode_ = 4;
    }
    else
    {
        throw std::invalid_argument(
            "Unsupported System remote_plan_type: " + remote_plan_type);
    }
    const auto selected_period_profile =
        system_timing::configurePeriodProfile(
            requested_period_profile, remote_plan_type);
    period_profile_ =
        wheel_utils::wheel_config::PeriodConfig::profileName(
            selected_period_profile);
    system_period_s_ = system_timing::activeControlPeriodSeconds();

    publisher_callback_group_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    sub_callback_group_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    server_callback_group_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    client_callback_group_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    if (remote_ctrl_mode_ == 5)
    {
        const std::string arm_servo_service =
            system_timing::armServoServiceForProfile(selected_period_profile);
        cartesian_home_coordinator_ = std::make_unique<
            cartesian_home::CartesianServoHomeCoordinator>(
                *this,
                client_callback_group_,
                period_profile_,
                arm_servo_service);
    }

    system_info_msg_ = std::make_shared<system_common::msg::SystemInfo>();

    rclcpp::QoSInitialization qos_init(rmw_qos_profile_default.history, rmw_qos_profile_default.depth);
    rclcpp::QoS qos(qos_init, rmw_qos_profile_default);
    qos.keep_last(10);

    rclcpp::PublisherOptions pub_options;
    pub_options.callback_group = publisher_callback_group_;
    system_info_pub_ = this->create_publisher<system_common::msg::SystemInfo>(
        "/system_vr/get_info", qos, pub_options);
    auto profile_qos = rclcpp::QoS(rclcpp::KeepLast(1));
    profile_qos.reliable().transient_local();
    control_profile_pub_ =
        this->create_publisher<control_profile_common::msg::ControlProfile>(
            "/system_vr/control_profile", profile_qos, pub_options);
    vr_state_pub_ = this->create_publisher<remote_common::msg::VpControl>(
        "/system_vr/vr_state", qos, pub_options);
    vr_teleop_active_pub_ = this->create_publisher<std_msgs::msg::Bool>(
        "/vr/teleop_active", qos, pub_options);

    rclcpp::SubscriptionOptions sub_options;
    sub_options.callback_group = sub_callback_group_;
    arm_info_sub_ = this->create_subscription<arm_common::msg::ArmInfo>(
        "/arm/get_info", 10, std::bind(&SystemNodeVr::sub_arm_info, this, std::placeholders::_1), sub_options);
    effector_info_sub_ = this->create_subscription<effector_common::msg::EffectorInfo>(
        "/effector_info", 10, std::bind(&SystemNodeVr::sub_effector_info, this, std::placeholders::_1), sub_options);
    bridge_info_sub_ = this->create_subscription<bridge_common::msg::BridgeInfo>(
        "/bridge/get_info", 10, std::bind(&SystemNodeVr::sub_bridge_info, this, std::placeholders::_1), sub_options);

    reset_srv_ = this->create_service<ResetSrv>(
        "/system_vr/reset",
        std::bind(&SystemNodeVr::handle_reset, this, std::placeholders::_1, std::placeholders::_2),
        rmw_qos_profile_default,
        server_callback_group_);
    gripper_ctrl_srv_ = this->create_service<SystemGripperCtrlSrv>(
        "/system_vr/gripper_ctrl",
        std::bind(&SystemNodeVr::handle_gripper_ctrl, this, std::placeholders::_1, std::placeholders::_2),
        rmw_qos_profile_default,
        server_callback_group_);

    in_.bridge.ctrl_mode = remote_ctrl_mode_;
    in_.bridge.running_mode = 1;
    in_.chassis.online = true;

    system_ptr_ = std::make_shared<QWheelSystem>();
    system_ptr_->init(out_);

    clock_ = this->get_clock();
    is_running_ = true;
    publish_thread_ = std::thread(&SystemNodeVr::publish_thread_func, this);

    pthread_t thread_handle = publish_thread_.native_handle();
    if (!set_thread_priority(thread_handle, 90))
    {
        RCLCPP_WARN(this->get_logger(), "无法设置发布线程优先级，将使用默认值");
    }

    publisher_executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
    publisher_executor_->add_callback_group(
        publisher_callback_group_,
        this->get_node_base_interface());
    publisher_executor_thread_ = std::thread([this]()
                                             {
                                                 RCLCPP_INFO(this->get_logger(), "VR发布者执行器启动");
                                                 publisher_executor_->spin();
                                                 RCLCPP_INFO(this->get_logger(), "VR发布者执行器退出");
                                             });

    sub_executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
    sub_executor_->add_callback_group(
        sub_callback_group_,
        this->get_node_base_interface());
    sub_executor_thread_ = std::thread([this]()
                                       {
                                           RCLCPP_INFO(this->get_logger(), "VR订阅者执行器启动");
                                           sub_executor_->spin();
                                           RCLCPP_INFO(this->get_logger(), "VR订阅者执行器退出");
                                       });

    server_executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
    server_executor_->add_callback_group(
        server_callback_group_,
        this->get_node_base_interface());
    server_executor_thread_ = std::thread([this]()
                                          {
                                              RCLCPP_INFO(this->get_logger(), "VR服务执行器启动");
                                              server_executor_->spin();
                                              RCLCPP_INFO(this->get_logger(), "VR服务执行器退出");
                                          });

    client_executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
    client_executor_->add_callback_group(
        client_callback_group_,
        this->get_node_base_interface());
    client_executor_thread_ = std::thread([this]()
                                          {
                                              RCLCPP_INFO(this->get_logger(), "VR客户端执行器启动");
                                              client_executor_->spin();
                                              RCLCPP_INFO(this->get_logger(), "VR客户端执行器退出");
                                          });

    RCLCPP_INFO(
        this->get_logger(),
        "system_node_vr initialized: remote_plan_type=%s period_profile=%s ctrl_mode=%d system_period_s=%.9f",
        remote_plan_type.c_str(),
        period_profile_.c_str(),
        remote_ctrl_mode_,
        system_period_s_);
    RCLCPP_INFO(
        this->get_logger(),
        "%s",
        system_timing::periodConfig().summary().c_str());
}

void SystemNodeVr::publish_thread_func()
{
    const auto interval = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::duration<double>(system_period_s_));
    auto next_run_time = std::chrono::steady_clock::now();

    while (is_running_ && rclcpp::ok())
    {
        std::this_thread::sleep_until(next_run_time);
        publish_system_info();
        next_run_time += interval;

        const auto now = std::chrono::steady_clock::now();
        if (next_run_time < now)
        {
            RCLCPP_WARN_THROTTLE(
                this->get_logger(), *clock_, 1000,
                "VR发布线程过载, 无法维持%.9fs周期！",
                system_period_s_);
            next_run_time = now + interval;
        }
    }

    RCLCPP_INFO(this->get_logger(), "VR发布线程已退出");
}

bool SystemNodeVr::set_thread_priority(pthread_t thread, int priority)
{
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

    int policy;
    if (pthread_getschedparam(thread, &policy, &param) == 0)
    {
        RCLCPP_INFO(this->get_logger(), "线程优先级设置成功: %d (策略: %s)",
                    param.sched_priority,
                    (policy == SCHED_FIFO) ? "SCHED_FIFO" : "未知");
    }
    return true;
}

void SystemNodeVr::sub_arm_info(const std::shared_ptr<arm_common::msg::ArmInfo> msg)
{
    std::lock_guard<std::mutex> lock(data_mtx_);
    if (!msg)
    {
        RCLCPP_WARN(rclcpp::get_logger("SystemNodeVr"), "接收到空的机械臂信息消息");
        return;
    }

    in_.arm.online = msg->online;
    in_.arm.error_code.clear();
    if (msg->error_code_l != 0)
    {
        in_.arm.error_code.insert(msg->error_code_l);
    }
    if (msg->error_code_r != 0)
    {
        in_.arm.error_code.insert(msg->error_code_r);
    }
    in_.arm.enable = msg->enable;

    for (int i = 0; i < 7; ++i)
    {
        in_.arm.arm_joints_left[i] = msg->joints_left[i];
        in_.arm.arm_joints_right[i] = msg->joints_right[i];
        in_.arm.arm_pose_quat_left[i] = msg->pose_quat_left[i];
        in_.arm.arm_pose_quat_right[i] = msg->pose_quat_right[i];

        left_arm_exp_joints_[i] = msg->command_joints_left[i];
        right_arm_exp_joints_[i] = msg->command_joints_right[i];
        left_arm_exp_quat_pose_[i] = msg->command_pose_quat_left[i];
        right_arm_exp_quat_pose_[i] = msg->command_pose_quat_right[i];

        left_arm_actual_joints_[i] = msg->joints_left[i];
        right_arm_actual_joints_[i] = msg->joints_right[i];
        left_arm_actual_quat_pose_[i] = msg->pose_quat_left[i];
        right_arm_actual_quat_pose_[i] = msg->pose_quat_right[i];
    }

    for (int i = 0; i < 6; ++i)
    {
        in_.arm.arm_pose_left[i] = msg->pose_left[i];
        in_.arm.arm_pose_right[i] = msg->pose_right[i];
        left_arm_actual_pose_[i] = msg->pose_left[i];
        right_arm_actual_pose_[i] = msg->pose_right[i];
    }
}

void SystemNodeVr::sub_bridge_info(std::shared_ptr<bridge_common::msg::BridgeInfo> msg)
{
    std::lock_guard<std::mutex> lock(data_mtx_);
    if (!msg)
    {
        RCLCPP_WARN(rclcpp::get_logger("SystemNodeVr"), "接收到空的桥接信息消息");
        return;
    }

    in_.bridge.error_code = msg->error_code;
    in_.bridge.online = msg->online;
    in_.bridge.arm_mode = msg->arm_mode;
    for (int i = 0; i < 7; ++i)
    {
        in_.bridge.arm_left_joint[i] = msg->set_left_joints[i];
        in_.bridge.arm_right_joint[i] = msg->set_right_joints[i];
    }

    in_.remote.online = msg->remote.online;
    in_.remote.frame_id = msg->remote.frame_id;
    in_.remote.data = msg->remote.data;

    latest_vr_state_ = remote_common::msg::VpControl{};
    latest_vr_state_.online = msg->remote.online;
    latest_vr_state_.is_raw_data = true;

    if (msg->remote.data.size() == 48u * 7u)
    {
        Eigen::Map<const Eigen::Matrix<float, 48, 7, Eigen::RowMajor>> data_map(msg->remote.data.data());
        std::array<double, 3> left_pos{};
        std::array<double, 3> left_rot{};
        std::array<double, 4> left_quat{};
        std::array<double, 3> right_pos{};
        std::array<double, 3> right_rot{};
        std::array<double, 4> right_quat{};

        latest_vr_state_.button_a = std::abs(data_map(1, 5) - 1.0f) < kActionEpsilon;
        latest_vr_state_.button_b = std::abs(data_map(1, 1) - 1.0f) < kActionEpsilon;
        latest_vr_state_.button_x = std::abs(data_map(1, 4) - 1.0f) < kActionEpsilon;
        latest_vr_state_.button_y = std::abs(data_map(1, 6) - 1.0f) < kActionEpsilon;
        latest_vr_state_.button_lb = std::abs(data_map(1, 2) - 1.0f) < kActionEpsilon;
        latest_vr_state_.button_rb = std::abs(data_map(1, 3) - 1.0f) < kActionEpsilon;
        latest_vr_state_.button_lt = clamp_unit(data_map(1, 0));
        latest_vr_state_.button_rt = clamp_unit(data_map(2, 2));
        latest_vr_state_.joystick_left = static_cast<int>(std::lround(data_map(2, 1)));
        latest_vr_state_.joystick_right = static_cast<int>(std::lround(data_map(2, 0)));

        extract_pose_block(data_map, 0, left_pos, left_rot, left_quat);
        extract_pose_block(data_map, 24, right_pos, right_rot, right_quat);

        for (int i = 0; i < 3; ++i)
        {
            latest_vr_state_.left_pos[i] = left_pos[i];
            latest_vr_state_.left_rot[i] = left_rot[i];
            latest_vr_state_.right_pos[i] = right_pos[i];
            latest_vr_state_.right_rot[i] = right_rot[i];
            latest_vr_state_.head_pos[i] = 0.0;
            latest_vr_state_.head_rot[i] = 0.0;
        }
        for (int i = 0; i < 4; ++i)
        {
            latest_vr_state_.left_wxyz_quat[i] = left_quat[i];
            latest_vr_state_.right_wxyz_quat[i] = right_quat[i];
            latest_vr_state_.head_wxyz_quat[i] = 0.0;
        }
    }

    if (remote_ctrl_mode_ == 5 && cartesian_home_coordinator_)
    {
        cartesian_home_x_pressed_ = latest_vr_state_.button_x;
        cartesian_home_lb_pressed_ = latest_vr_state_.button_lb;
        if (cartesian_home_x_pressed_ && !cartesian_home_prev_x_)
        {
            if (cartesian_home_coordinator_->request())
            {
                cartesian_home_wait_release_ = true;
                RCLCPP_INFO(
                    this->get_logger(),
                    "[CartesianHome] X rising edge accepted; Cartesian planner suspended");
            }
            else
            {
                RCLCPP_WARN(
                    this->get_logger(),
                    "[CartesianHome] X rising edge ignored; Home already active or faulted");
            }
        }
        cartesian_home_prev_x_ = cartesian_home_x_pressed_;
    }
}

void SystemNodeVr::sub_effector_info(std::shared_ptr<effector_common::msg::EffectorInfo> msg)
{
    std::lock_guard<std::mutex> lock(data_mtx_);
    if (!msg)
    {
        RCLCPP_WARN(rclcpp::get_logger("SystemNodeVr"), "接收到空的末端执行器信息消息");
        return;
    }

    have_effector_info_ = true;
    effector_online_ = true;
    effector_error_code_ = 0;
    last_effector_info_time_ = std::chrono::steady_clock::now();

    for (const auto &err : msg->error_map)
    {
        if (err.error_code != 0)
        {
            effector_error_code_ = err.error_code;
            break;
        }
    }

    in_.gripper.online[0] = effector_online_;
    in_.gripper.online[1] = false;
    in_.gripper.error_code[0] = effector_error_code_;
    in_.gripper.error_code[1] = 0;
}

void SystemNodeVr::handle_reset(
    const std::shared_ptr<ResetSrv::Request> request,
    std::shared_ptr<ResetSrv::Response> response)
{
    std::lock_guard<std::mutex> lock(data_mtx_);
    if (!request->reset)
    {
        response->success = true;
        response->message = "reset=false";
        return;
    }

    in_.remote.data.clear();
    in_.remote.online = false;
    latest_vr_state_ = remote_common::msg::VpControl{};
    response->success = true;
    response->message = "system_vr runtime reset";
}

void SystemNodeVr::handle_gripper_ctrl(
    const std::shared_ptr<SystemGripperCtrlSrv::Request> request,
    std::shared_ptr<SystemGripperCtrlSrv::Response> response)
{
    std::lock_guard<std::mutex> lock(data_mtx_);

    dc.effectorCtrl.getFromShm();
    dc.effectorCtrl.j[0][0] = request->left_gripper ? 1.0f : 0.0f;
    dc.effectorCtrl.w[0][0] = 0.0f;
    if (dc.effectorDof > 0)
    {
        dc.effectorCtrl.j[1][0] = 0.0f;
        dc.effectorCtrl.w[1][0] = 0.0f;
    }
    dc.effectorCtrl.setToShm();

    gripper_exp_pose_[0] = dc.effectorCtrl.j[0][0];
    gripper_exp_pose_[1] = 0.0;
    gripper_actual_pose_[0] = gripper_exp_pose_[0];
    gripper_actual_pose_[1] = 0.0;
    in_.gripper.gripper_left = gripper_exp_pose_[0] > 0.5;
    in_.gripper.gripper_right = false;
    in_.gripper.gripper_pose_left = gripper_actual_pose_[0];
    in_.gripper.gripper_pose_right = 0.0;
    dc.gripperIn.gripper[0] = gripper_exp_pose_[0];
    dc.gripperIn.gripper[1] = 0.0;
    dc.shmGripperIn.set(&dc.gripperIn);
    response->success = true;
    response->message = request->left_gripper ? "left effector open cmd sent" : "left effector close cmd sent";
}

void SystemNodeVr::publish_system_info()
{
    std::lock_guard<std::mutex> lock(data_mtx_);

    in_.bridge.ctrl_mode = remote_ctrl_mode_;
    in_.bridge.running_mode = 1;
    in_.chassis.online = true;

    const bool cartesian_home_active =
        remote_ctrl_mode_ == 5 &&
        cartesian_home_coordinator_ &&
        cartesian_home_coordinator_->active();
    const bool cartesian_home_faulted =
        remote_ctrl_mode_ == 5 &&
        cartesian_home_coordinator_ &&
        cartesian_home_coordinator_->faulted();
    const bool cartesian_home_hold_for_cycle =
        cartesian_home_active ||
        cartesian_home_faulted ||
        cartesian_home_wait_release_;

    try
    {
        if (!cartesian_home_active && !cartesian_home_faulted)
        {
            QWheel::inputStruct step_input = in_;
            if (remote_ctrl_mode_ == 5)
            {
                constexpr std::size_t kButtonXRawIndex = 1u * 7u + 4u;
                if (step_input.remote.data.size() > kButtonXRawIndex)
                {
                    // X is owned by the exact-joint Home coordinator in
                    // Cartesian mode; keep the legacy SE3 Home dormant.
                    step_input.remote.data[kButtonXRawIndex] = 0.0f;
                }
                if (cartesian_home_wait_release_)
                {
                    // One or more offline cycles reset the Cas filters and VR
                    // anchor from the live TCP primed by the selected
                    // Cartesian ServoL profile.
                    step_input.remote.online = false;
                }
            }
            system_ptr_->step(step_input, out_);
        }

        if (cartesian_home_faulted)
        {
            out_.sys.msg =
                "Cartesian exact Home fault; planner held offline";
        }
        else if (cartesian_home_active)
        {
            out_.sys.msg =
                "Cartesian exact joint Home in progress";
        }
        else if (cartesian_home_wait_release_)
        {
            out_.sys.msg =
                "Cartesian Home complete; release X and LB";
        }
        gripper_exp_pose_[0] = out_.rob.gripper_pose_exp[0];
        gripper_exp_pose_[1] = out_.rob.gripper_pose_exp[1];
    }
    catch (QwheelErrorCode::QwheelError &e)
    {
        const int err_code = e.getErrorCode();
        const std::string err_msg = e.getErrorMessage();
        out_.sys.error_list[err_code] = err_msg;
    }
    catch (const std::exception &e)
    {
        RCLCPP_ERROR(this->get_logger(), "system_vr step exception: %s", e.what());
    }

    if (cartesian_home_wait_release_ &&
        !cartesian_home_active &&
        !cartesian_home_faulted &&
        !cartesian_home_x_pressed_ &&
        !cartesian_home_lb_pressed_)
    {
        // Clear only after this publish cycle has already stepped the Cas plan
        // offline once using post-Home live feedback.
        cartesian_home_wait_release_ = false;
        RCLCPP_INFO(
            this->get_logger(),
            "[CartesianHome] X/LB released; Cartesian teleoperation resumed");
    }

    if (have_effector_info_)
    {
        const auto effector_age_ms =
            std::chrono::duration_cast<std::chrono::milliseconds>(
                std::chrono::steady_clock::now() - last_effector_info_time_)
                .count();
        if (effector_age_ms > 500)
        {
            effector_online_ = false;
        }
    }

    dc.effectorCtrl.getFromShm();
    gripper_exp_pose_[0] = clamp_unit(static_cast<double>(dc.effectorCtrl.j[0][0]));
    gripper_exp_pose_[1] = 0.0;
    gripper_actual_pose_[0] = gripper_exp_pose_[0];
    gripper_actual_pose_[1] = 0.0;
    gripper_cur_mode_ = have_effector_info_;

    in_.gripper.online[0] = effector_online_;
    in_.gripper.online[1] = false;
    in_.gripper.error_code[0] = effector_error_code_;
    in_.gripper.error_code[1] = 0;
    in_.gripper.gripper_left = gripper_exp_pose_[0] > 0.5;
    in_.gripper.gripper_right = false;
    in_.gripper.gripper_pose_left = gripper_actual_pose_[0];
    in_.gripper.gripper_pose_right = 0.0;

    system_info_msg_->error_list.clear();
    if (!in_.arm.online)
    {
        err_pair_.error_code = QwheelErrorCode::ARM_DISCONNECT;
        err_pair_.error_msg = QwheelErrorCode::getMessage(QwheelErrorCode::ARM_DISCONNECT);
        system_info_msg_->error_list.push_back(err_pair_);
    }
    if (!in_.bridge.online)
    {
        err_pair_.error_code = QwheelErrorCode::BRIDGE_DISCONNECT;
        err_pair_.error_msg = QwheelErrorCode::getMessage(QwheelErrorCode::BRIDGE_DISCONNECT);
        system_info_msg_->error_list.push_back(err_pair_);
    }
    for (const auto &err : out_.sys.error_list)
    {
        err_pair_.error_code = err.first;
        err_pair_.error_msg = err.second;
        system_info_msg_->error_list.push_back(err_pair_);
    }

    system_info_msg_->arm_online = in_.arm.online;
    system_info_msg_->remote.online = in_.remote.online;
    system_info_msg_->remote.frame_id = in_.remote.frame_id;
    system_info_msg_->remote.data = in_.remote.data;

    system_info_msg_->gripper.online[0] = in_.gripper.online[0];
    system_info_msg_->gripper.online[1] = in_.gripper.online[1];
    system_info_msg_->gripper.error_code[0] = in_.gripper.error_code[0];
    system_info_msg_->gripper.error_code[1] = in_.gripper.error_code[1];
    system_info_msg_->gripper.cur_state[0] = in_.gripper.gripper_left;
    system_info_msg_->gripper.cur_state[1] = in_.gripper.gripper_right;
    system_info_msg_->gripper.cur_pose[0] = gripper_actual_pose_[0];
    system_info_msg_->gripper.cur_pose[1] = gripper_actual_pose_[1];
    system_info_msg_->gripper.exp_pose[0] = gripper_exp_pose_[0];
    system_info_msg_->gripper.exp_pose[1] = gripper_exp_pose_[1];
    system_info_msg_->gripper.cur_mode = gripper_cur_mode_;
    system_info_msg_->gripper_left_exp = gripper_exp_pose_[0];
    system_info_msg_->gripper_right_exp = 0.0;

    // Recording semantics are defined at the shared-memory boundary:
    //   state  = the feedback consumed from armOut
    //   action = the command written to armIn
    // Keep these snapshots separate from out_.rob, whose "exp" fields may be
    // a planner target rather than the post-filter command actually sent.
    Data::armStruct arm_in_snapshot{};
    Data::armStruct arm_out_snapshot{};
    dc.shmArmIn.get(&arm_in_snapshot, true);
    dc.shmArmOut.get(&arm_out_snapshot, true);

    std::array<double, 7> state_quat_pose{};
    std::array<double, 7> action_quat_pose{};
    const bool state_quat_valid = cart_rpy_degrees_to_quat_pose(
        arm_out_snapshot.left_arm_cart, state_quat_pose);
    const bool action_quat_valid =
        (remote_ctrl_mode_ == 5 || remote_ctrl_mode_ == 6) &&
        cart_rpy_degrees_to_quat_pose(
            arm_in_snapshot.left_arm_cart, action_quat_pose);

    for (int i = 0; i < 7; ++i)
    {
        system_info_msg_->arm_quat_left[i] =
            state_quat_valid ? state_quat_pose[i] : left_arm_actual_quat_pose_[i];
        system_info_msg_->arm_quat_left_exp[i] =
            action_quat_valid ? action_quat_pose[i] : left_arm_exp_quat_pose_[i];
        system_info_msg_->arm_quat_right[i] = right_arm_actual_quat_pose_[i];
        system_info_msg_->arm_quat_right_exp[i] = right_arm_exp_quat_pose_[i];

        system_info_msg_->arm_joints_left[i] = arm_out_snapshot.left_arm_joints[i];
        system_info_msg_->arm_joints_left_exp[i] = arm_in_snapshot.left_arm_joints[i];
        system_info_msg_->arm_joints_right[i] = right_arm_actual_joints_[i];
        system_info_msg_->arm_joints_right_exp[i] = arm_in_snapshot.right_arm_joints[i];
    }

    for (int i = 0; i < 6; ++i)
    {
        system_info_msg_->arm_pose_left[i] = arm_out_snapshot.left_arm_cart[i];
        system_info_msg_->arm_pose_left_exp[i] = arm_in_snapshot.left_arm_cart[i];
        system_info_msg_->arm_pose_right[i] = right_arm_actual_pose_[i];
        system_info_msg_->arm_pose_right_exp[i] = arm_in_snapshot.right_arm_cart[i];
    }
    system_info_msg_->arm_pose_left[6] = 0.0;
    system_info_msg_->arm_pose_left_exp[6] = 0.0;
    system_info_msg_->arm_pose_right[6] = 0.0;
    system_info_msg_->arm_pose_right_exp[6] = 0.0;

    system_info_msg_->step = temp_step_++;
    system_info_msg_->msg = out_.sys.msg;
    system_info_msg_->running_mode = out_.sys.running_mode;
    system_info_msg_->task_running_mode = out_.sys.task_running_mode;
    system_info_msg_->ctrl_mode = remote_ctrl_mode_;
    system_info_msg_->enable = in_.arm.enable;

    system_info_pub_->publish(*system_info_msg_);

    const auto &period_config = system_timing::periodConfig();
    control_profile_common::msg::ControlProfile control_profile_msg;
    control_profile_msg.header.stamp = this->now();
    control_profile_msg.owner = "system";
    control_profile_msg.profile = period_profile_;
    control_profile_msg.active =
        out_.sys.ctrl_mode == remote_ctrl_mode_ && out_.sys.running_mode == 1;
    control_profile_msg.mode = remote_ctrl_mode_;
    control_profile_msg.period_s = system_period_s_;
    control_profile_msg.config_revision = period_config.revision();
    control_profile_msg.config_fingerprint = period_config.fingerprint();
    control_profile_pub_->publish(control_profile_msg);
    vr_state_pub_->publish(latest_vr_state_);

    std_msgs::msg::Bool teleop_active_msg;
    teleop_active_msg.data =
        !cartesian_home_hold_for_cycle &&
        in_.remote.online &&
        latest_vr_state_.button_lb;
    vr_teleop_active_pub_->publish(teleop_active_msg);
}

int main(int argc, char **argv)
{
    try
    {
        std::cout << "[SystemVR]: start system vr!!!" << std::endl;
        rclcpp::init(argc, argv);
        auto system_node = std::make_shared<SystemNodeVr>();
        system_node->initialize();
        while (rclcpp::ok())
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
    }
    catch (const std::exception &e)
    {
        std::cerr << "Exception caught: " << e.what() << std::endl;
        rclcpp::shutdown();
        return 1;
    }

    rclcpp::shutdown();
    return 0;
}
