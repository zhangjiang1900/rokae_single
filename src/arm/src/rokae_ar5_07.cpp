#include "rokae_ar5_07.h"
#include "path_utils.h"
#include "wheel_config/period_config.hpp"

#include "unistd.h"
#include <any>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <ctime>
#include <fstream>
#include <iomanip>
#include <limits>
#include <sstream>
#include <thread>
#include <vector>

#define rad2deg(x) ((x) * 180.0 / M_PI)
#define deg2rad(x) ((x) * M_PI / 180.0)

namespace
{
// RL Cartesian ServoL diagnostic mode: keep evaluating and reporting the
// public-IK joint limits, but do not hold the Cartesian stream solely because
// the predicted target solution is outside those limits. Negative IK return
// codes and non-finite solutions remain blocking failures.
constexpr bool kCartesianJointPositionShadowMode = true;

struct RlCartesianGuardDecision
{
    bool safe{false};
    bool candidate_joint_nonfinite{false};
    bool joint_position_shadow_allowed{false};
    int ik_ret{std::numeric_limits<int>::min()};
    int limit_joint{-1};
    double limit_joint_deg{0.0};
    double command_elbow{0.0};
    std::string exception_message{};
};

timespec seconds_to_timespec(const double seconds)
{
    const auto nanoseconds = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::duration<double>(seconds)).count();
    timespec result{};
    result.tv_sec = static_cast<time_t>(nanoseconds / 1000000000LL);
    result.tv_nsec = static_cast<long>(nanoseconds % 1000000000LL);
    return result;
}

double steady_now_seconds()
{
    return std::chrono::duration<double>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
}

rokae_arm::CartesianSe3Pose cartesian_pose_from_tf(
    const std::array<double, 16> &transform)
{
    Eigen::Matrix4d matrix;
    rokae::Utils::arrayToTransMatrix_all(transform, matrix);
    return {
        matrix.block<3, 1>(0, 3),
        Eigen::Quaterniond(matrix.block<3, 3>(0, 0))};
}

std::array<double, 16> cartesian_tf_from_pose(
    const rokae_arm::CartesianSe3Pose &pose)
{
    Eigen::Matrix4d matrix = Eigen::Matrix4d::Identity();
    matrix.block<3, 3>(0, 0) =
        rokae_arm::normalizeCanonicalQuaternion(
            pose.orientation_wxyz).toRotationMatrix();
    matrix.block<3, 1>(0, 3) = pose.translation_m;
    std::array<double, 16> result{};
    rokae::Utils::transMatrixToArray_all(matrix, result);
    return result;
}

RlCartesianGuardDecision evaluate_rl_cartesian_guard(
    rokae::xMateModel<7> &ik_model,
    const std::array<double, 16> &target_tcp_tf,
    const std::array<double, 16> &tcp_to_flange_tf,
    const std::array<double, 7> &q_now,
    const bool has_fresh_q,
    const double requested_elbow,
    const bool explicit_elbow_requested)
{
    RlCartesianGuardDecision result;
    result.command_elbow = requested_elbow;
    if (!has_fresh_q) {
        return result;
    }

    Eigen::Matrix4d base_to_tcp_matrix;
    Eigen::Matrix4d tcp_to_flange_matrix;
    rokae::Utils::arrayToTransMatrix_all(
        target_tcp_tf, base_to_tcp_matrix);
    rokae::Utils::arrayToTransMatrix_all(
        tcp_to_flange_tf, tcp_to_flange_matrix);

    std::array<double, 16> target_flange_tf{};
    rokae::Utils::transMatrixToArray_all(
        base_to_tcp_matrix * tcp_to_flange_matrix,
        target_flange_tf);

    std::array<double, 7> q_candidate{};
    try {
        result.ik_ret = ik_model.getJointPos(
            target_flange_tf,
            result.command_elbow,
            q_now,
            q_candidate);
        if (result.ik_ret < 0 && explicit_elbow_requested) {
            result.command_elbow = q_now[2];
            result.ik_ret = ik_model.getJointPos(
                target_flange_tf,
                result.command_elbow,
                q_now,
                q_candidate);
        }
    } catch (const std::exception &exception) {
        result.exception_message = exception.what();
        return result;
    }

    static const std::array<double, 7> joint_min_deg{
        -178.0, -120.0, -178.0, -60.0, -178.0, -55.0, -55.0};
    static const std::array<double, 7> joint_max_deg{
        178.0, 120.0, 178.0, 145.0, 178.0, 55.0, 55.0};

    result.safe = result.ik_ret >= 0;
    if (result.safe) {
        for (int index = 0; index < 7; ++index) {
            if (!std::isfinite(q_candidate[index])) {
                result.safe = false;
                result.candidate_joint_nonfinite = true;
                result.limit_joint = index;
                break;
            }
        }
    }
    if (result.safe) {
        for (int index = 0; index < 7; ++index) {
            const double q_deg = rad2deg(q_candidate[index]);
            if (q_deg < joint_min_deg[index] || q_deg > joint_max_deg[index]) {
                result.limit_joint = index;
                result.limit_joint_deg = q_deg;
                result.joint_position_shadow_allowed =
                    kCartesianJointPositionShadowMode;
                result.safe = kCartesianJointPositionShadowMode;
                break;
            }
        }
    }
    return result;
}
}



AR5::AR5() try
    : robot_0(IP_0, HOST_IP),
      ik_model_(robot_0.model()),
      dc(Data::dataCenterClass::instance()) {

    const auto period_config =
        wheel_utils::wheel_config::PeriodConfig::LoadDefault();
    period_config_revision_ = period_config.revision();
    period_config_fingerprint_ = period_config.fingerprint();
    using Profile = wheel_utils::wheel_config::PeriodConfig::Profile;
    for (std::size_t index = 0;
        index < wheel_utils::wheel_config::PeriodConfig::kProfileCount;
        ++index) {
        servo_profiles_[index] =
            period_config.armProfile(static_cast<Profile>(index));
    }
    const auto &vr_timing = servo_profiles_[static_cast<std::size_t>(Profile::VrJoint)];
    const auto &vla_timing = servo_profiles_[static_cast<std::size_t>(Profile::VlaJoint)];
    const auto &cartesian_timing =
        servo_profiles_[static_cast<std::size_t>(Profile::CartesianLegacy)];

    servo_period_s_ = vr_timing.servo_period_s;
    servo_lookahead_s_ = vr_timing.lookahead_s;
    servo_gain_ = vr_timing.gain;
    servo_period_vla_s_ = vla_timing.servo_period_s;
    servo_lookahead_vla_s_ = vla_timing.lookahead_s;
    servo_kp_vla_ = vla_timing.gain;
    servo_period_rl_s_ = cartesian_timing.servo_period_s;
    servo_lookahead_rl_s_ = cartesian_timing.lookahead_s;
    servo_kp_rl_ = cartesian_timing.gain;
    rl_transition_period_s_ = period_config.rlTransitionPeriodSeconds();
    rt_rl_cart_interpolator_ =
        rokae_arm::RlCartesianSe3Interpolator(rl_transition_period_s_);
    const auto interpolation_toggle =
        rokae_arm::parseRlCartesianInterpolationToggle(
            std::getenv("ROKAE_RL_CART_SE3_INTERPOLATION"));
    rt_rl_cart_interpolation_enabled_ = interpolation_toggle.enabled;
    if (!interpolation_toggle.recognized) {
        std::cerr
            << "[AR5][WARN] invalid ROKAE_RL_CART_SE3_INTERPOLATION; "
            << "falling back to enabled" << std::endl;
    }
    state_receive_period_ =
        std::chrono::duration_cast<std::chrono::steady_clock::duration>(
            std::chrono::duration<double>(
                period_config.armStateReceivePeriodSeconds()));

    std::cout << "[AR5] " << period_config.summary() << std::endl;
    std::cout << "[AR5] RL Cartesian SE(3) interpolation="
              << (rt_rl_cart_interpolation_enabled_ ? "enabled" : "disabled")
              << " segment_s=" << rl_transition_period_s_
              << " env=ROKAE_RL_CART_SE3_INTERPOLATION" << std::endl;

    std::error_code ec;

    std::cout << "==========================================================" << std::endl;
    std::cout << "Arm Login" << std::endl;

    actJoint[0] = rokae::JointPosition(arm_dof, 0.0);
    cmd_joint_value_left = rokae::JointPosition(arm_dof, 0.0);
    jPos[0] = rokae::JointPosition(arm_dof, 0.0);
    cPose[0] = rokae::CartesianPosition();
    ePose[0] = rokae::CartesianPosition();
    mPose[0] = rokae::CartesianPosition();
    robot_0.setOperateMode(rokae::OperateMode::automatic, ec);
    if (ec) {
        throw std::runtime_error(std::string("setOperateMode failed: ") + ec.message());
    }
    ec.clear();

    robot_0.setMotionControlMode(rokae::MotionControlMode::NrtCommand, ec);
    if (ec) {
        throw std::runtime_error(std::string("setMotionControlMode failed: ") + ec.message());
    }
    ec.clear();

    robot_0.setPowerState(true, ec);
    if (ec) {
        throw std::runtime_error(std::string("setPowerState failed: ") + ec.message());
    }
    ec.clear();

    const auto base = robot_0.baseFrame(ec);
    if (ec) {
        throw std::runtime_error(std::string("baseFrame failed: ") + ec.message());
    }
    ec.clear();

    // 这里填 TCP 相对法兰的真实偏移，单位 m + rad
    const std::array<double, 6> tcp_in_flange = {
        0.0, 0.0, 0.0,
        0.0, 0.0, 0.0
    };

    rokae::Toolset toolset;
    toolset.end = rokae::Frame(tcp_in_flange);
    toolset.ref = rokae::Frame(base);
    robot_0.setToolset(toolset, ec);
    if (ec) {
        throw std::runtime_error(std::string("setToolset failed: ") + ec.message());
    }
    ec.clear();

    // Cache E_T_F once. ServoL sends B_T_E, but xMateModel::getJointPos()
    // accepts B_T_F. Avoid querying the Toolset from the real-time loop.
    std::array<double, 16> reference_tf{};
    std::array<double, 16> flange_to_tcp_tf{};
    rokae::Utils::toolsetCalcPos(toolset, reference_tf, flange_to_tcp_tf);
    Eigen::Matrix4d flange_to_tcp_matrix;
    Eigen::Matrix4d tcp_to_flange_matrix;
    rokae::Utils::arrayToTransMatrix_all(
        flange_to_tcp_tf, flange_to_tcp_matrix);
    tcp_to_flange_matrix = flange_to_tcp_matrix.inverse();
    rokae::Utils::transMatrixToArray_all(
        tcp_to_flange_matrix, rt_tcp_to_flange_tf_);

    const auto q_now = robot_0.jointPos(ec);
    if (ec) {
        throw std::runtime_error(std::string("jointPos failed: ") + ec.message());
    }

    std::array<double, 7> joints{};
    for (int i = 0; i < arm_dof; ++i) {
        const double q = q_now[i];
        joints[i] = q;
        actJoint[0].joints[i] = q;
        cmd_joint_value_left.joints[i] = q;
        jPos[0].joints[i] = q;
    }

    // auto model = robot_0.model();
    // ec.clear();
    // actCartEuler[0] = model.calcFk(joints, ec);
    // if (ec) {
    //     throw std::runtime_error(std::string("calcFk failed: ") + ec.message());
    // }
    // cmdCartEuler[0] = actCartEuler[0];
    ec.clear(); // 直接读取法兰相对基坐标系，避免 endInRef/TCP 语义干扰对比。
    actCartEuler[0] = robot_0.cartPosture(rokae::CoordinateType::flangeInBase, ec);
    if (ec) {
        throw std::runtime_error(std::string("cartPosture(flangeInBase) failed: ") + ec.message());
    }
    cmdCartEuler[0] = actCartEuler[0];

    rokae::Utils::eulerToMatrix(
        Eigen::Vector3d(
            actCartEuler[0].rpy[2],
            actCartEuler[0].rpy[1],
            actCartEuler[0].rpy[0]),
        actRot[0]);

    actCartQuat[0] = Eigen::Quaterniond(actRot[0]);
    cmdRot[0] = actRot[0];
    cmdCartQuat[0] = actCartQuat[0];

    login_ret = 0;
    std::cout << "Arm Login success !!!" << std::endl;
    if(!_start()){
        throw std::runtime_error("Failed to start control thread");
    }
    }catch (const rokae::Exception &e) {
        std::cerr << e.what() << std::endl;
        throw;
    }catch (const std::exception &e) {
        std::cerr << e.what() << std::endl;
        throw;
}



AR5::~AR5() {
    try{
        std::error_code ec;
        robot_0.setPowerState(false, ec);
        std::cout << "Arm Logout successs !!!" << std::endl;
    }catch (const rokae::Exception & e){
        std::cerr << e.what();
    }

}


void* AR5::threadFuncControl(void *arg){
    AR5 *ar5_driver = static_cast<AR5*>(arg);
    const double idle_period_s = std::min({
        ar5_driver->servo_period_s_,
        ar5_driver->servo_period_vla_s_,
        ar5_driver->servo_period_rl_s_});
    const timespec wait_dt = seconds_to_timespec(idle_period_s);

    while (ar5_driver->is_driver_run_left) {
        if (ar5_driver->rt_switching_.load()) {
            clock_nanosleep(CLOCK_REALTIME, 0, &wait_dt, NULL);
            continue;
        }

        if (ar5_driver->rt_cartesian_servo_active_) {
            ar5_driver->_controlThreadFunc_Cas();
            continue;
        }

        if (ar5_driver->rt_vla_servo_active_) {
            ar5_driver->_controlThreadFunc_VLA();
            continue;
        }

        if (ar5_driver->rt_joint_servo_active_) {
            ar5_driver->_controlThreadFunc_joint();
            continue;
        }

        clock_nanosleep(CLOCK_REALTIME, 0, &wait_dt, NULL);
    }

    return nullptr;
}


void *AR5::_controlThreadFunc_joint()
{
    std::cout << "控制线程启动!!! [joint ServoJ]" << std::endl;

    // 设置实时优先级
    sched_param sch;
    sch.sched_priority = 90;
    pthread_setschedparam(pthread_self(), SCHED_FIFO, &sch);

    // CPU亲和性 - 绑定到特定CPU核心
    cpu_set_t cpuset;
    CPU_ZERO(&cpuset);
    CPU_SET(0, &cpuset); // 绑定到CPU 0
    pthread_setaffinity_np(pthread_self(), sizeof(cpu_set_t), &cpuset);

    timespec next;
    clock_gettime(CLOCK_REALTIME, &next);
    const timespec control_period = seconds_to_timespec(servo_period_s_);
    while (is_driver_run_left)
    {   
        timespec cycle_start;
        clock_gettime(CLOCK_REALTIME, &cycle_start);
        if (rt_switching_.load()) {
            clock_nanosleep(CLOCK_REALTIME, 0, &control_period, NULL);
            continue;
        }
        if (rt_cartesian_servo_active_ || rt_vla_servo_active_ || !rt_joint_servo_active_) {
            return nullptr;
        }
        std::error_code ec;
        // 1. 优化状态接收 - 使用更短的超时
        //timespec recv_timeout = cycle_start;
        //recv_timeout.tv_nsec += 1000000; // 1ms超时

        //errno_t ret_recv_0 = robot_0.edg_recv(&recv_timeout);
       //robot_0.startReceiveRobotState(std::chrono::milliseconds(1), {RtSupportedFields::jointPos_m});

        // 2. 快速获取关节状态
        // if(first){
        //     std::array<double, 7> jntPose_Now = robot_0.jointPos(ec);
        //     //memcpy(dc.armOut.left_arm_joints, jntPose_Now, sizeof(jntPose_Now));
        //     for (int i = 0; i < arm_dof; ++i) {
        //         dc.armIn.left_arm_joints[i] = jntPose_Now[i];
        //         cmd_joint_value_left.joints[i] = jntPose_Now[i];
        //     }
        //     //dc.shmArmOut.set(&dc.armOut);
        //     dc.shmArmIn.set(&dc.armIn);
        //     first = false;
        // }
        

        std::array<double, 7> q_now{};
        std::array<double, 16> tcp_tf{};
        if (rt_state_receiving_.load()) {
            try {
                robot_0.updateRobotState(std::chrono::milliseconds(1));
                bool arm_out_updated = false;
                if (robot_0.getStateData(rokae::RtSupportedFields::jointPos_m, q_now) == 0) {
                    for (int i = 0; i < arm_dof; ++i) {
                        dc.armOut.left_arm_joints[i] = q_now[i];
                    }
                }

                if (robot_0.getStateData(rokae::RtSupportedFields::tcpPose_m, tcp_tf) == 0) {
                    std::array<double, 6> tcp_posture{};
                    rokae::Utils::transArrayToPosture(tcp_tf, tcp_posture);
                    dc.armOut.left_arm_cart[0] = tcp_posture[0]*1000;
                    dc.armOut.left_arm_cart[1] = tcp_posture[1]*1000;
                    dc.armOut.left_arm_cart[2] = tcp_posture[2]*1000;
                    dc.armOut.left_arm_cart[3] = rad2deg(tcp_posture[3]); //Rx
                    dc.armOut.left_arm_cart[4] = rad2deg(tcp_posture[4]); //Ry
                    dc.armOut.left_arm_cart[5] = rad2deg(tcp_posture[5]); //Rz
                    arm_out_updated = true;
                }
                if(arm_out_updated){
                    dc.shmArmOut.set(&dc.armOut);
                }

            } catch (const std::exception &e) {
                static int state_error_print_count = 0;
                if (state_error_print_count < 3 || state_error_print_count % 200 == 0) {
                    std::cerr << "update/getStateData failed: " << e.what() << std::endl;
                }
                ++state_error_print_count;
            }
        }

        

        // for (int i = 0; i < 7; i++)
        // {
        //     joint_filter_left[i].update(actJoint[0].jVal[i]);
        //     joint_filter_right[i].update(actJoint[1].jVal[i]);
        // }
        
        // 3. 共享内存更新
        //dc.shmArmOut.set(&dc.armOut);
        const bool joint_active = is_servo_mode_left && rt_servo_started_ &&
                                  rt_joint_servo_active_ && rtCon_;

        // 4. 大幅降低状态更新频率（每50个周期更新一次）
        // status_update_count++;
        // if (status_update_count >= 50)
        // {
        //     // 使用非阻塞方式快速检查状态
        //     robot_0.get_robot_status(&arm_status_left);
        //     robot_1.get_robot_status(&arm_status_right);
        //     is_motor_run_left = arm_status_left.enabled;
        //     is_motor_run_right = arm_status_right.enabled;
        //     status_update_count = 0;
        // }

        // 5. 伺服模式控制
        if (joint_active)
        {
            // 指令获取
            //dc.shmArmIn.get(&dc.armIn);
            dc.shmArmIn.get(&dc.armIn, true);

            // 快速拷贝指令(double赋值给jval)
            //memcpy(cmd_joint_value_left.joints, dc.armIn.left_arm_joints, sizeof(dc.armIn.left_arm_joints));
            if (cmd_joint_value_left.joints.size() != static_cast<size_t>(arm_dof)) {
                cmd_joint_value_left = rokae::JointPosition(arm_dof, 0.0);
            }

            std::copy_n(dc.armIn.left_arm_joints, arm_dof, cmd_joint_value_left.joints.begin());

            //memcpy(cmd_joint_value_right.joints, dc.armIn.right_arm_joints, sizeof(dc.armIn.right_arm_joints));
            
            // for (int i = 0; i < 7; i++)
            // {
            //     cmd_joint_value_left.jVal[i] = joint_filter_left[i].get();
            //     cmd_joint_value_right.jVal[i] = joint_filter_right[i].get();
            // }

            // 发送伺服指令
            //rtCon_->sendCommand(cmd_joint_value);
            try {
                rtCon_->sendCommand(cmd_joint_value_left);
            } catch (const std::exception &e) {
                std::cerr << "[joint ServoJ] sendCommand failed: " << e.what() << std::endl;
            }

            //rtCon_->sendCommand(cmd_joint_value_left);
        }

        // 6. 自适应周期控制
        timespec cycle_end;
        clock_gettime(CLOCK_REALTIME, &cycle_end);
        timespec elapsed = timespec_sub(cycle_end, cycle_start);

        // if (elapsed.tv_sec > 0 || elapsed.tv_nsec > control_period.tv_nsec)
        // {
        //     overtime_count++;
        //     if (overtime_count > 10)
        //     {                                                                           // 连续10次超时，延长周期
        //         current_dt.tv_nsec = std::min(current_dt.tv_nsec + 1000000, 20000000L); // 最大20ms
        //         std::cout << "自适应调整控制周期至: " << current_dt.tv_nsec / 1000000.0 << "ms" << std::endl;
        //         overtime_count = 0;
        //     }
        // }
        // else
        // {
        //     overtime_count = 0;
        // }

        timespec sleep_time = timespec_sub(control_period, elapsed);

        if (sleep_time.tv_sec >= 0 && sleep_time.tv_nsec >= 0)
        {
            clock_nanosleep(CLOCK_REALTIME, 0, &sleep_time, NULL);
        }

    }

    std::cerr << "Control thread quit!!!!" << std::endl;
    return nullptr;
}

void *AR5::_controlThreadFunc_VLA()
{
    std::cout << "控制线程启动!!! [VLA joint ServoJ]" << std::endl;

    sched_param sch;
    sch.sched_priority = 90;
    pthread_setschedparam(pthread_self(), SCHED_FIFO, &sch);

    cpu_set_t cpuset;
    CPU_ZERO(&cpuset);
    CPU_SET(0, &cpuset);
    pthread_setaffinity_np(pthread_self(), sizeof(cpu_set_t), &cpuset);

    const timespec control_period = seconds_to_timespec(servo_period_vla_s_);
    while (is_driver_run_left)
    {
        timespec cycle_start;
        clock_gettime(CLOCK_REALTIME, &cycle_start);
        if (rt_switching_.load()) {
            clock_nanosleep(CLOCK_REALTIME, 0, &control_period, NULL);
            continue;
        }
        if (rt_cartesian_servo_active_ || rt_joint_servo_active_ || !rt_vla_servo_active_) {
            return nullptr;
        }

        std::array<double, 7> q_now{};
        if (rt_state_receiving_.load()) {
            try {
                robot_0.updateRobotState(std::chrono::milliseconds(1));
                if (robot_0.getStateData(rokae::RtSupportedFields::jointPos_m, q_now) == 0) {
                    for (int i = 0; i < arm_dof; ++i) {
                        dc.armOut.left_arm_joints[i] = q_now[i];
                    }
                    dc.shmArmOut.set(&dc.armOut);
                }
            } catch (const std::exception &e) {
                static int state_error_print_count = 0;
                if (state_error_print_count < 3 || state_error_print_count % 200 == 0) {
                    std::cerr << "update/getStateData failed: " << e.what() << std::endl;
                }
                ++state_error_print_count;
            }
        }

        const bool vla_active = is_servo_mode_left && rt_servo_started_ &&
                                rt_vla_servo_active_ && rtCon_;

        if (vla_active)
        {
            dc.shmArmIn.get(&dc.armIn, true);

            if (cmd_joint_value_left.joints.size() != static_cast<size_t>(arm_dof)) {
                cmd_joint_value_left = rokae::JointPosition(arm_dof, 0.0);
            }

            std::copy_n(dc.armIn.left_arm_joints, arm_dof, cmd_joint_value_left.joints.begin());

            try {
                rtCon_->sendCommand(cmd_joint_value_left);
            } catch (const std::exception &e) {
                std::cerr << "[VLA joint ServoJ] sendCommand failed: " << e.what() << std::endl;
            }
        }

        timespec cycle_end;
        clock_gettime(CLOCK_REALTIME, &cycle_end);
        timespec elapsed = timespec_sub(cycle_end, cycle_start);

        timespec sleep_time = timespec_sub(control_period, elapsed);

        if (sleep_time.tv_sec >= 0 && sleep_time.tv_nsec >= 0)
        {
            clock_nanosleep(CLOCK_REALTIME, 0, &sleep_time, NULL);
        }
    }

    std::cerr << "Control thread quit!!!!" << std::endl;
    return nullptr;
}

void *AR5::_controlThreadFunc_Cas()
{
    std::cout << "控制线程启动!!! [RL Cartesian ServoL]" << std::endl;

    sched_param sch;
    sch.sched_priority = 90;
    pthread_setschedparam(pthread_self(), SCHED_FIFO, &sch);

    cpu_set_t cpuset;
    CPU_ZERO(&cpuset);
    CPU_SET(0, &cpuset);
    pthread_setaffinity_np(pthread_self(), sizeof(cpu_set_t), &cpuset);

    const timespec control_period = seconds_to_timespec(servo_period_rl_s_);
    while (is_driver_run_left)
    {
        timespec cycle_start;
        clock_gettime(CLOCK_REALTIME, &cycle_start);
        if (rt_switching_.load()) {
            clock_nanosleep(CLOCK_REALTIME, 0, &control_period, NULL);
            continue;
        }
        if (!rt_cartesian_servo_active_ || rt_joint_servo_active_ || rt_vla_servo_active_) {
            return nullptr;
        }

        std::array<double, 16> tcp_tf{};
        std::array<double, 7> q_now{};
        bool has_fresh_q = false;
        if (rt_state_receiving_.load()) {
            try {
                robot_0.updateRobotState(std::chrono::milliseconds(1));
                bool arm_out_updated = false;
                if (robot_0.getStateData(rokae::RtSupportedFields::tcpPose_m, tcp_tf) == 0) {
                    std::array<double, 6> tcp_posture{};
                    rokae::Utils::transArrayToPosture(tcp_tf, tcp_posture);
                    dc.armOut.left_arm_cart[0] = tcp_posture[0]*1000;
                    dc.armOut.left_arm_cart[1] = tcp_posture[1]*1000;
                    dc.armOut.left_arm_cart[2] = tcp_posture[2]*1000;
                    dc.armOut.left_arm_cart[3] = rad2deg(tcp_posture[3]);
                    dc.armOut.left_arm_cart[4] = rad2deg(tcp_posture[4]);
                    dc.armOut.left_arm_cart[5] = rad2deg(tcp_posture[5]);
                    arm_out_updated = true;
                }

                // Cas-only readback for the System Jacobian guard.  These
                // measured joints use existing armOut fields and are never
                // copied into a ServoJ command by this Cartesian thread.
                if (robot_0.getStateData(
                        rokae::RtSupportedFields::jointPos_m,
                        q_now) == 0) {
                    has_fresh_q = true;
                    for (int i = 0; i < arm_dof; ++i) {
                        has_fresh_q = has_fresh_q && std::isfinite(q_now[i]);
                    }
                    if (has_fresh_q) {
                        for (int i = 0; i < arm_dof; ++i) {
                            dc.armOut.left_arm_joints[i] = q_now[i];
                        }
                        arm_out_updated = true;
                    }
                }
                if (arm_out_updated) {
                    dc.shmArmOut.set(&dc.armOut);
                }
            } catch (const std::exception &e) {
                static int state_error_print_count = 0;
                if (state_error_print_count < 3 || state_error_print_count % 200 == 0) {
                    std::cerr << "update/getStateData failed: " << e.what() << std::endl;
                }
                ++state_error_print_count;
            }
        }

        const bool cartesian_active = is_servo_mode_left && rt_servo_started_ &&
                                      rt_cartesian_servo_active_ && rtCon_;

        if (cartesian_active) {
            dc.shmArmIn.get(&dc.armIn, true);

            std::array<double, 6> target_posture{};
            bool target_valid = true;
            for (int i = 0; i < 6; ++i) {
                const double value = dc.armIn.left_arm_cart[i]; //这里是mm，从VR来的 cmd 值
                target_posture[i] = value;
                target_valid = target_valid && std::isfinite(value);
            }

            if (target_valid) {
                target_posture[0] = target_posture[0] / 1000.0;
                target_posture[1] = target_posture[1] / 1000.0;
                target_posture[2] = target_posture[2] / 1000.0;
                target_posture[3] = deg2rad(target_posture[3]);
                target_posture[4] = deg2rad(target_posture[4]);
                target_posture[5] = deg2rad(target_posture[5]);

                std::array<double, 16> desired_endpoint_tf{};
                rokae::Utils::postureToTransArray(
                    target_posture, desired_endpoint_tf);

                double requested_elbow = has_fresh_q ? q_now[2] : 0.0;
                const bool home_elbow_requested =
                    has_fresh_q &&
                    dc.armIn.elbow_left_enabled &&
                    std::isfinite(dc.armIn.elbow_left);
                if (home_elbow_requested) {
                    requested_elbow = dc.armIn.elbow_left;
                }

                auto report_guard = [this, has_fresh_q](
                    const RlCartesianGuardDecision &decision,
                    const char *stage) {
                    if (decision.safe) {
                        if (decision.joint_position_shadow_allowed) {
                            ++rt_rl_cart_shadow_allow_count_;
                            if (rt_rl_cart_shadow_allow_count_ <= 3 ||
                                rt_rl_cart_shadow_allow_count_ % 200 == 0) {
                                std::cerr
                                    << "[RL Cartesian][JointGuard] SHADOW_ALLOW "
                                    << stage << ": J"
                                    << (decision.limit_joint + 1) << "="
                                    << decision.limit_joint_deg
                                    << " deg outside configured range" << std::endl;
                            }
                        }
                        return;
                    }
                    ++rt_rl_cart_ik_reject_count_;
                    if (rt_rl_cart_ik_reject_count_ <= 3 ||
                        rt_rl_cart_ik_reject_count_ % 200 == 0) {
                        std::cerr << "[RL Cartesian][JointGuard] rejected "
                                  << stage << ": ";
                        if (!decision.exception_message.empty()) {
                            std::cerr << "getJointPos failed: "
                                      << decision.exception_message;
                        } else if (!has_fresh_q) {
                            std::cerr << "no fresh jointPos_m";
                        } else if (decision.candidate_joint_nonfinite) {
                            std::cerr << "non-finite IK result at J"
                                      << (decision.limit_joint + 1);
                        } else if (decision.ik_ret < 0) {
                            std::cerr << "getJointPos ret=" << decision.ik_ret;
                        } else {
                            std::cerr << "J" << (decision.limit_joint + 1)
                                      << "=" << decision.limit_joint_deg
                                      << " deg outside configured range";
                        }
                        std::cerr << std::endl;
                    }
                };

                const double interpolation_now_s = steady_now_seconds();
                std::array<double, 16> command_tf = desired_endpoint_tf;
                double interpolation_alpha = 1.0;
                bool retargeted = false;

                if (rt_rl_cart_interpolation_enabled_) {
                    if (!rt_rl_cart_interpolator_.initialized() &&
                        rt_has_last_safe_cart_) {
                        rt_rl_cart_interpolator_.reset(
                            cartesian_pose_from_tf(rt_last_safe_cart_tf_),
                            interpolation_now_s);
                    }

                    if (rt_rl_cart_interpolator_.initialized()) {
                        const auto desired_endpoint =
                            cartesian_pose_from_tf(desired_endpoint_tf);
                        if (!rt_rl_cart_interpolator_.targetMatches(
                                desired_endpoint)) {
                            const auto endpoint_guard =
                                evaluate_rl_cartesian_guard(
                                    ik_model_,
                                    desired_endpoint_tf,
                                    rt_tcp_to_flange_tf_,
                                    q_now,
                                    has_fresh_q,
                                    requested_elbow,
                                    home_elbow_requested);
                            report_guard(endpoint_guard, "endpoint");
                            if (endpoint_guard.safe) {
                                retargeted = rt_rl_cart_interpolator_.setTarget(
                                    desired_endpoint, interpolation_now_s);
                            }
                        }
                        const auto interpolated =
                            rt_rl_cart_interpolator_.sample(
                                interpolation_now_s);
                        command_tf = cartesian_tf_from_pose(interpolated.pose);
                        interpolation_alpha = interpolated.alpha;
                    }
                }

                const auto command_guard = evaluate_rl_cartesian_guard(
                    ik_model_,
                    command_tf,
                    rt_tcp_to_flange_tf_,
                    q_now,
                    has_fresh_q,
                    requested_elbow,
                    home_elbow_requested);
                report_guard(command_guard, "interpolated_command");
                if (command_guard.safe) {
                    rt_last_safe_cart_tf_ = command_tf;
                    rt_last_safe_cart_elbow_ = command_guard.command_elbow;
                    rt_has_last_safe_cart_ = true;
                }

                // Keep ServoL packets continuous. A rejected endpoint or
                // intermediate pose holds the last accepted Cartesian command.
                if (rt_has_last_safe_cart_) {
                    rokae::CartesianPosition cmd_cart;
                    cmd_cart.pos = rt_last_safe_cart_tf_;
                    cmd_cart.hasElbow = true;
                    cmd_cart.elbow = rt_last_safe_cart_elbow_;
                    try {
                        rtCon_->sendCommand(cmd_cart);
                        ++rt_rl_cart_send_count_;
                    } catch (const std::exception &e) {
                        std::cerr << "[RL Cartesian] sendCommand failed: "
                                  << e.what() << std::endl;
                    }
                }

                if (retargeted) {
                    ++rt_rl_cart_retarget_count_;
                }
                const bool log_se3_status =
                    (retargeted &&
                     (rt_rl_cart_retarget_count_ <= 3 ||
                      rt_rl_cart_retarget_count_ % 10 == 0)) ||
                    (rt_rl_cart_send_count_ > 0 &&
                     rt_rl_cart_send_count_ % 50 == 0);
                if (log_se3_status) {
                    const auto desired_pose =
                        cartesian_pose_from_tf(desired_endpoint_tf);
                    const auto sent_pose =
                        cartesian_pose_from_tf(rt_last_safe_cart_tf_);
                    std::cout
                        << "[RL Cartesian][SE3] enabled="
                        << rt_rl_cart_interpolation_enabled_
                        << " generation="
                        << rt_rl_cart_interpolator_.generation()
                        << " retargeted=" << retargeted
                        << " alpha=" << interpolation_alpha
                        << " endpoint_mm=["
                        << desired_pose.translation_m.x() * 1000.0 << ","
                        << desired_pose.translation_m.y() * 1000.0 << ","
                        << desired_pose.translation_m.z() * 1000.0 << "]"
                        << " sent_mm=["
                        << sent_pose.translation_m.x() * 1000.0 << ","
                        << sent_pose.translation_m.y() * 1000.0 << ","
                        << sent_pose.translation_m.z() * 1000.0 << "]"
                        << " feedback_mm=["
                        << dc.armOut.left_arm_cart[0] << ","
                        << dc.armOut.left_arm_cart[1] << ","
                        << dc.armOut.left_arm_cart[2] << "]"
                        << " sends=" << rt_rl_cart_send_count_
                        << " ik_rejects=" << rt_rl_cart_ik_reject_count_
                        << " overruns=" << rt_rl_cart_cycle_overrun_count_
                        << std::endl;
                }
            } else {
                std::cerr << "[RL Cartesian] skipped non-finite left_arm_cart command" << std::endl;
            }
        }

        timespec cycle_end;
        clock_gettime(CLOCK_REALTIME, &cycle_end);
        timespec elapsed = timespec_sub(cycle_end, cycle_start);

        const double elapsed_s =
            static_cast<double>(elapsed.tv_sec) +
            static_cast<double>(elapsed.tv_nsec) * 1e-9;
        if (elapsed_s > servo_period_rl_s_) {
            ++rt_rl_cart_cycle_overrun_count_;
            if (rt_rl_cart_cycle_overrun_count_ <= 3 ||
                rt_rl_cart_cycle_overrun_count_ % 100 == 0) {
                std::cerr << "[RL Cartesian][SE3] cycle overrun elapsed_ms="
                          << elapsed_s * 1000.0
                          << " period_ms=" << servo_period_rl_s_ * 1000.0
                          << " count=" << rt_rl_cart_cycle_overrun_count_
                          << std::endl;
            }
        }

        timespec sleep_time = timespec_sub(control_period, elapsed);

        if (sleep_time.tv_sec >= 0 && sleep_time.tv_nsec >= 0)
        {
            clock_nanosleep(CLOCK_REALTIME, 0, &sleep_time, NULL);
        }

    }

    std::cerr << "Control thread quit!!!!" << std::endl;
    return nullptr;
}


bool AR5::_start() {
    if(!updateRobStatus_left()){
        return false;
    }
    int create_ret = 0;
    uid_t euid = geteuid();
    if (euid == 0){
        // root用户：创建单个控制线程并设置实时优先级
        pthread_attr_init(&attr);
        pthread_attr_setschedpolicy(&attr, SCHED_FIFO);
        param.sched_priority = 98;
        pthread_attr_setschedparam(&attr, &param);
        pthread_attr_setinheritsched(&attr, PTHREAD_EXPLICIT_SCHED);

        int create_ret = pthread_create(&_controlThreadHandle, &attr, AR5::threadFuncControl, this); // 使用新变量名
        if (create_ret != 0)
        {
            std::cerr << "创建控制线程失败 " << create_ret << std::endl;
        }
        else
        {
            std::cout << "控制线程已创建并设置优先级为98" << std::endl;
        }
        pthread_attr_destroy(&attr);
    }
    else{
        // 非root用户
        create_ret = pthread_create(&_controlThreadHandle, nullptr, AR5::threadFuncControl, this); // 使用新变量名
    }

    if (create_ret != 0) {
        std::cerr << "创建控制线程失败: " << create_ret << std::endl;
        return false;
    }

    std::cout << "控制线程已创建" << std::endl;

    return true;
}



bool AR5::updateRobStatus_left(){
   std::error_code ec;
   std::lock_guard<std::mutex> lock(mtx);
   const auto power_state = robot_0.powerState(ec);
    if (ec) {
        std::cerr << "powerState failed: " << ec.message() << std::endl;
        return false;
    }

    const auto operate_mode = robot_0.operateMode(ec);
    if (ec) {
        std::cerr << "operateMode failed: " << ec.message() << std::endl;
        return false;
    }

    arm_state_left = robot_0.operationState(ec);
    if (ec) {
        std::cerr << "operationState failed: " << ec.message() << std::endl;
        return false;
    }

    is_motor_run_left = (power_state == rokae::PowerState::on);
    is_driver_run_left = is_motor_run_left && (operate_mode == rokae::OperateMode::automatic);
    power_ret = is_motor_run_left ? 1 : 0;
    enable_ret = is_driver_run_left ? 1 : 0;
    mode_ret = is_servo_mode_left ? 2 : 1;

    return true;
}

bool AR5::enableMunip(){
    std::error_code ec;
    robot_0.setOperateMode(rokae::OperateMode::automatic,ec);
    if(ec){
        std::cerr << "left setOperateMode(automatic) failed: " << ec.message() << std::endl;
        enable_ret = 0;
        return false;
    
    }
    ec.clear();
    return true;
}


bool AR5::disableMunip(){
    std::error_code ec;
    robot_0.stop(ec);
    if(ec){
        std::cerr << "left stop before power off failed: " << ec.message() << std::endl;
        ec.clear();
    }

    robot_0.setMotionControlMode(rokae::MotionControlMode::Idle, ec);
    if(ec){
        std::cerr << "left setMotionControlMode(Idle) failed: " << ec.message() << std::endl;
        ec.clear();
    }

    robot_0.setPowerState(false, ec);
    if (ec) {
        std::cerr << "setPowerState(false) failed: " << ec.message() << std::endl;
        return false;
    }

    is_servo_mode_left = false;
    is_motor_run_left = false;
    is_driver_run_left = false;
    power_ret = 0;
    enable_ret = 0;
    mode_ret = 1;

    return true;
}

bool AR5::holdOnArm(){
    std::error_code ec;
    robot_0.stop(ec);
    if(ec){
        std::cerr << "stop failed: " << ec.message() << std::endl;
        return false;
    }
    return true;
}
bool AR5::clearError() {
    std::lock_guard<std::mutex> lock(mtx);
    std::error_code ec;

    robot_0.stop(ec);
    if (ec) {
        ec.clear();
    }

    robot_0.moveReset(ec);
    if (ec) {
        std::cerr << "moveReset failed: " << ec.message() << std::endl;
        ec.clear();
    }

    robot_0.clearServoAlarm(ec);
    if (ec) {
        std::cerr << "clearServoAlarm failed: " << ec.message() << std::endl;
        return false;
    }

    const auto power_state = robot_0.powerState(ec);
    if (ec) {
        std::cerr << "powerState failed: " << ec.message() << std::endl;
        return false;
    }

    if (power_state == rokae::PowerState::estop) {
        robot_0.recoverState(1, ec);
        if (ec) {
            std::cerr << "recoverState(1) failed: " << ec.message() << std::endl;
            return false;
        }
    } else if (power_state == rokae::PowerState::gstop) {
        std::cerr << "robot is in gstop, close guard door first" << std::endl;
        return false;
    }

    robot_0.setOperateMode(rokae::OperateMode::automatic, ec);
    if (ec) {
        std::cerr << "setOperateMode(automatic) failed: " << ec.message() << std::endl;
        return false;
    }

    robot_0.setPowerState(true, ec);
    if (ec) {
        std::cerr << "setPowerState(true) failed: " << ec.message() << std::endl;
        return false;
    }

    robot_0.setMotionControlMode(rokae::MotionControlMode::NrtCommand, ec);
    if (ec) {
        std::cerr << "setMotionControlMode(NrtCommand) failed: " << ec.message() << std::endl;
        return false;
    }

    robot_0.setDefaultZone(0, ec);
    if (ec) {
        std::cerr << "setDefaultZone(0) failed: " << ec.message() << std::endl;
        return false;
    }

    robot_0.setDefaultSpeed(200, ec);
    if (ec) {
        std::cerr << "setDefaultSpeed(200) failed: " << ec.message() << std::endl;
        return false;
    }

    // last_error_id_ = 0;
    // last_error_timestamp_.clear();
    // last_error_content_.clear();
    auto logs = robot_0.queryControllerLog(1, {rokae::LogInfo::error}, ec);
    if (!ec && !logs.empty()) {
        last_error_id_ = logs.front().id;
        last_error_timestamp_ = logs.front().timestamp;
        last_error_content_ = logs.front().content;
    } else {
        ec.clear();
        last_error_id_ = 0;
        last_error_timestamp_.clear();
        last_error_content_.clear();
    }

    return true;
}


bool AR5::setSpeed(const std::vector<float> &vel_cart, 
                   const std::vector<float> &acc_cart,
                   const std::vector<float> &vel_joint, 
                   const std::vector<float> &acc_joint){

    CartVel = vel_cart;
    JointVel = vel_joint;

    if (!vel_cart.empty()) {
        my_vel_cart[0] = vel_cart[0];
    }
    if (vel_cart.size() > 1) {
        my_vel_cart[1] = vel_cart[1];
    }
    if (!acc_cart.empty()) {
        my_acc_cart[0] = acc_cart[0];
    }
    if (acc_cart.size() > 1) {
        my_acc_cart[1] = acc_cart[1];
    }
    if (!vel_joint.empty()) {
        tol[0] = vel_joint[0];
    }
    if (!acc_joint.empty()) {
        id[0] = acc_joint[0];
    }

    std::error_code ec;
    const double target_speed = std::max(1.0, static_cast<double>(my_vel_cart[0]));
    robot_0.setDefaultSpeed(target_speed, ec);
    if (ec) {
        std::cerr << "setDefaultSpeed failed: " << ec.message() << std::endl;
        return false;
    }
    
    robot_0.setDefaultZone(0, ec);
    if (ec) {
        std::cerr << "setDefaultZone failed: " << ec.message() << std::endl;
        return false;
    }

    return true;
}


void AR5::selectVrJointProfile(const PeriodProfile profile) {
    const auto &timing = servo_profiles_.at(static_cast<std::size_t>(profile));
    servo_period_s_ = timing.servo_period_s;
    servo_lookahead_s_ = timing.lookahead_s;
    servo_gain_ = timing.gain;
    std::lock_guard<std::mutex> lock(control_profile_mtx_);
    active_servo_profile_ =
        wheel_utils::wheel_config::PeriodConfig::profileName(profile);
    active_servo_period_s_ = timing.servo_period_s;
}

void AR5::selectDirectJointProfile(const PeriodProfile profile) {
    const auto &timing = servo_profiles_.at(static_cast<std::size_t>(profile));
    servo_period_vla_s_ = timing.servo_period_s;
    servo_lookahead_vla_s_ = timing.lookahead_s;
    servo_kp_vla_ = timing.gain;
    std::lock_guard<std::mutex> lock(control_profile_mtx_);
    active_servo_profile_ =
        wheel_utils::wheel_config::PeriodConfig::profileName(profile);
    active_servo_period_s_ = timing.servo_period_s;
}

void AR5::selectCartesianProfile(const PeriodProfile profile) {
    const auto &timing = servo_profiles_.at(static_cast<std::size_t>(profile));
    servo_period_rl_s_ = timing.servo_period_s;
    servo_lookahead_rl_s_ = timing.lookahead_s;
    servo_kp_rl_ = timing.gain;
    std::lock_guard<std::mutex> lock(control_profile_mtx_);
    active_servo_profile_ =
        wheel_utils::wheel_config::PeriodConfig::profileName(profile);
    active_servo_period_s_ = timing.servo_period_s;
}

AR5::ServoProfileStatus AR5::getControlProfileStatus() const {
    std::lock_guard<std::mutex> lock(control_profile_mtx_);
    return ServoProfileStatus{
        active_servo_profile_,
        active_servo_period_s_,
        is_servo_mode_.load(),
        mode_ret.load(),
        period_config_revision_,
        period_config_fingerprint_};
}

bool AR5::switchServoMode_vr(const bool mode) {
    return switchServoModeVrJoint(mode);
}

bool AR5::switchServoMode_VLA(const bool mode) {
    return switchServoModeVlaJoint(mode);
}

bool AR5::switchServoMode_RL(const bool mode) {
    if (mode) {
        selectCartesianProfile(PeriodProfile::CartesianLegacy);
    }
    return switchServoModeCartesianImpl(mode);
}

bool AR5::switchServoModeVrJoint(const bool mode) {
    if (mode) {
        selectVrJointProfile(PeriodProfile::VrJoint);
    }
    return switchServoModeVrJointImpl(mode);
}

bool AR5::switchServoModeVrCart(const bool mode) {
    if (mode) {
        selectCartesianProfile(PeriodProfile::VrCart);
    }
    return switchServoModeCartesianImpl(mode);
}

bool AR5::switchServoModeVlaJoint(const bool mode) {
    if (mode) {
        selectDirectJointProfile(PeriodProfile::VlaJoint);
    }
    return switchServoModeDirectJointImpl(mode);
}

bool AR5::switchServoModeVlaCart(const bool mode) {
    if (mode) {
        selectCartesianProfile(PeriodProfile::VlaCart);
    }
    return switchServoModeCartesianImpl(mode);
}

bool AR5::switchServoModeRlJoint(const bool mode) {
    if (mode) {
        selectDirectJointProfile(PeriodProfile::RlJoint);
    }
    return switchServoModeDirectJointImpl(mode);
}

bool AR5::switchServoModeRlCart(const bool mode) {
    if (mode) {
        selectCartesianProfile(PeriodProfile::RlCart);
    }
    return switchServoModeCartesianImpl(mode);
}

bool AR5::switchServoModeVrJointImpl(bool mode) {
    std::error_code ec;
    //v2 control
    try {
        if (mode) {

            robot_0.setRtNetworkTolerance(20, ec);
            if (ec) {
                std::cerr << "setRtNetworkTolerance failed: " << ec.message() << std::endl;
                return false;
            }
            ec.clear();

            std::cout << "[switchServoMode_vr] stage=setOperateMode(automatic)" << std::endl;
            robot_0.setOperateMode(rokae::OperateMode::automatic, ec);
            if (ec) {
                std::cerr << "setOperateMode failed: " << ec.message() << std::endl;
                return false;
            }
            ec.clear();

            std::cout << "[switchServoMode_vr] stage=setMotionControlMode(RtCommand)" << std::endl;
            robot_0.setMotionControlMode(rokae::MotionControlMode::RtCommand, ec);
            if (ec) {
                std::cerr << "setMotionControlMode(RtCommand) failed: " << ec.message() << std::endl;
                return false;
            }
            ec.clear();

            std::cout << "[switchServoMode_vr] stage=setPowerState(true)" << std::endl;
            robot_0.setPowerState(true, ec);
            if (ec) {
                std::cerr << "setPowerState failed: " << ec.message() << std::endl;
                return false;
            }
            ec.clear();

            robot_0.startReceiveRobotState(
                state_receive_period_,
                {rokae::RtSupportedFields::tcpPose_m,
                 rokae::RtSupportedFields::jointPos_m});
            rt_state_receiving_.store(true);

            std::cout << "[switchServoMode_vr] stage=getRtMotionController" << std::endl;
            rtCon_ = robot_0.getRtMotionController().lock();
            if (!rtCon_) {
                std::cerr << "getRtMotionController failed" << std::endl;
                return false;
            }

            //while (robot.updateRobotState(std::chrono::steady_clock::duration::zero())) {}
            while (robot_0.updateRobotState(std::chrono::steady_clock::duration::zero())) {}

            robot_0.updateRobotState(std::chrono::milliseconds(1));

            std::array<double, 7> q_now{};
            if (robot_0.getStateData(rokae::RtSupportedFields::jointPos_m, q_now) != 0) {
                q_now = robot_0.jointPos(ec);
            }

            cmd_joint_value_left = rokae::JointPosition(arm_dof, 0.0);
            //第一帧同步
            Data::armStruct arm_sync{};
            for (int i = 0; i < arm_dof; ++i) {
                cmd_joint_value_left.joints[i] = q_now[i];

                arm_sync.left_arm_joints[i] = q_now[i];
                arm_sync.right_arm_joints[i] = 0.0;

                dc.armOut.left_arm_joints[i] = q_now[i];
                dc.armOut.right_arm_joints[i] = 0.0;
            }

            std::memset(arm_sync.left_arm_cart, 0, sizeof(arm_sync.left_arm_cart));
            std::memset(arm_sync.right_arm_cart, 0, sizeof(arm_sync.right_arm_cart));
            std::memset(dc.armOut.left_arm_cart, 0, sizeof(dc.armOut.left_arm_cart));
            std::memset(dc.armOut.right_arm_cart, 0, sizeof(dc.armOut.right_arm_cart));

            dc.armIn = arm_sync;
            dc.shmArmIn.set(&dc.armIn);
            dc.shmArmOut.set(&dc.armOut);

            for (int i = 0; i < arm_dof; ++i) {
                cmd_joint_value_left.joints[i] = q_now[i];
            }
            //jntPos = robot.jointPos(ec);

            // 运行至拖拽位
            // std::array<double, 7> q_drag_xm3 = {
            //     deg2rad(11.934), deg2rad(11.825), deg2rad(3.724),
            //     deg2rad(30.610), deg2rad(-0.251), deg2rad(11.078),
            //     deg2rad(0.000)
            // };

            // rtCon_->MoveJ(0.3, robot_0.jointPos(ec), q_drag_xm3);
            // sleep(2);

            std::cout << "[switchServoMode_vr] setServoJoint"
                      << " profile=" << getControlProfileStatus().profile
                      << " period_s=" << servo_period_s_
                      << " lookahead_s=" << servo_lookahead_s_
                      << " gain=" << servo_gain_ << std::endl;
            rtCon_->setServoJoint(
                servo_period_s_, servo_lookahead_s_, servo_gain_, ec);
            if (ec) {
                std::cerr << "setServoJoint failed: " << ec.message() << std::endl;
                return false;
            }
            std::cout << "[switchServoMode_vr] stage=startMove(jointPosition)" << std::endl;
            rtCon_->startMove(rokae::RtControllerMode::jointPosition);

            // 可选：立刻 prime 几帧当前关节，避免 startMove 后空窗
            rtCon_->sendCommand(cmd_joint_value_left);


            is_servo_mode_left = true;
            is_servo_mode_.store(true);
           
            rt_servo_started_ = true;
            rt_cartesian_servo_active_ = false;
            rt_vla_servo_active_ = false;
            rt_joint_servo_active_ = true;


            std::cout << "servo mode enabled (VR joint_s_line)" << std::endl;
            return true;
        }

        is_servo_mode_left = false;
        is_servo_mode_.store(false);
        servo_mode_mask_.store(0);
        rt_servo_started_ = false;
        rt_joint_servo_active_ = false;
        rt_vla_servo_active_ = false;
        rt_cartesian_servo_active_ = false;
        if (rtCon_) {
            try { rtCon_->stopMove(); } catch (...) {}
            try { rtCon_->stopServoJoint(); } catch (...) {}
        }
        try {
            robot_0.stopReceiveRobotState();
            rt_state_receiving_.store(false);
        } catch (...) {
            rt_state_receiving_.store(false);
        }
        rtCon_.reset();
        robot_0.setMotionControlMode(rokae::MotionControlMode::NrtCommand, ec);
        std::cout << "servo mode disabled (VR joint_s_line)" << std::endl;
        return true;
    } catch (const std::exception &e) {
        std::cerr << "switchServoMode_vr exception: " << e.what() << std::endl;
        return false;
    }
}

// VLA/RL joint ServoJ 共用此实现；RT 周期由当前选择的 arm profile 提供。
// Python 策略侧可以按独立推理频率更新共享内存目标。
bool AR5::switchServoModeDirectJointImpl(bool mode) {
    std::error_code ec;
    try {
        if (mode) {

            robot_0.setRtNetworkTolerance(20, ec);
            if (ec) {
                std::cerr << "setRtNetworkTolerance failed: " << ec.message() << std::endl;
                return false;
            }
            ec.clear();

            std::cout << "[switchServoMode_VLA] stage=setOperateMode(automatic)" << std::endl;
            robot_0.setOperateMode(rokae::OperateMode::automatic, ec);
            if (ec) {
                std::cerr << "setOperateMode failed: " << ec.message() << std::endl;
                return false;
            }
            ec.clear();

            std::cout << "[switchServoMode_VLA] stage=setMotionControlMode(RtCommand)" << std::endl;
            robot_0.setMotionControlMode(rokae::MotionControlMode::RtCommand, ec);
            if (ec) {
                std::cerr << "setMotionControlMode(RtCommand) failed: " << ec.message() << std::endl;
                return false;
            }
            ec.clear();

            std::cout << "[switchServoMode_VLA] stage=setPowerState(true)" << std::endl;
            robot_0.setPowerState(true, ec);
            if (ec) {
                std::cerr << "setPowerState failed: " << ec.message() << std::endl;
                return false;
            }
            ec.clear();

            robot_0.startReceiveRobotState(
                state_receive_period_,
                {rokae::RtSupportedFields::jointPos_m});
            rt_state_receiving_.store(true);

            std::cout << "[switchServoMode_VLA] stage=getRtMotionController" << std::endl;
            rtCon_ = robot_0.getRtMotionController().lock();
            if (!rtCon_) {
                std::cerr << "getRtMotionController failed" << std::endl;
                return false;
            }

            while (robot_0.updateRobotState(std::chrono::steady_clock::duration::zero())) {}

            robot_0.updateRobotState(std::chrono::milliseconds(1));

            std::array<double, 7> q_now{};
            if (robot_0.getStateData(rokae::RtSupportedFields::jointPos_m, q_now) != 0) {
                q_now = robot_0.jointPos(ec);
            }

            cmd_joint_value_left = rokae::JointPosition(arm_dof, 0.0);
            //第一帧同步
            Data::armStruct arm_sync{};
            for (int i = 0; i < arm_dof; ++i) {
                cmd_joint_value_left.joints[i] = q_now[i];

                arm_sync.left_arm_joints[i] = q_now[i];
                arm_sync.right_arm_joints[i] = 0.0;

                dc.armOut.left_arm_joints[i] = q_now[i];
                dc.armOut.right_arm_joints[i] = 0.0;
            }

            std::memset(arm_sync.left_arm_cart, 0, sizeof(arm_sync.left_arm_cart));
            std::memset(arm_sync.right_arm_cart, 0, sizeof(arm_sync.right_arm_cart));
            std::memset(dc.armOut.left_arm_cart, 0, sizeof(dc.armOut.left_arm_cart));
            std::memset(dc.armOut.right_arm_cart, 0, sizeof(dc.armOut.right_arm_cart));

            dc.armIn = arm_sync;
            dc.shmArmIn.set(&dc.armIn);
            dc.shmArmOut.set(&dc.armOut);

            for (int i = 0; i < arm_dof; ++i) {
                cmd_joint_value_left.joints[i] = q_now[i];
            }

            std::cout << "[switchServoMode_VLA] setServoJoint"
                      << " profile=" << getControlProfileStatus().profile
                      << " period_s=" << servo_period_vla_s_
                      << " lookahead_s=" << servo_lookahead_vla_s_
                      << " gain=" << servo_kp_vla_ << std::endl;
            rtCon_->setServoJoint(
                servo_period_vla_s_, servo_lookahead_vla_s_, servo_kp_vla_, ec);
            if (ec) {
                std::cerr << "setServoJoint failed: " << ec.message() << std::endl;
                return false;
            }
            std::cout << "[switchServoMode_VLA] stage=startMove(jointPosition)" << std::endl;
            rtCon_->startMove(rokae::RtControllerMode::jointPosition);

            // 立刻 prime 当前关节，避免 startMove 后空窗
            rtCon_->sendCommand(cmd_joint_value_left);

            is_servo_mode_left = true;
            is_servo_mode_.store(true);

            rt_servo_started_ = true;
            rt_joint_servo_active_ = false;
            rt_vla_servo_active_ = true;
            rt_cartesian_servo_active_ = false;

            std::cout << "servo mode enabled (VLA joint_s_line, period_s="
                      << servo_period_vla_s_ << ")" << std::endl;
            return true;
        }

        is_servo_mode_left = false;
        is_servo_mode_.store(false);
        servo_mode_mask_.store(0);
        rt_servo_started_ = false;
        rt_joint_servo_active_ = false;
        rt_vla_servo_active_ = false;
        rt_cartesian_servo_active_ = false;
        if (rtCon_) {
            try { rtCon_->stopMove(); } catch (...) {}
            try { rtCon_->stopServoJoint(); } catch (...) {}
        }
        try {
            robot_0.stopReceiveRobotState();
            rt_state_receiving_.store(false);
        } catch (...) {
            rt_state_receiving_.store(false);
        }
        rtCon_.reset();
        robot_0.setMotionControlMode(rokae::MotionControlMode::NrtCommand, ec);
        std::cout << "servo mode disabled (VLA joint_s_line)" << std::endl;
        return true;
    } catch (const std::exception &e) {
        std::cerr << "switchServoMode_VLA exception: " << e.what() << std::endl;
        return false;
    }
}

// VR/VLA/RL Cartesian profile 共用此 SDK ServoL 笛卡尔空间伺服实现。
// switch 只启动 Cartesian RT mode 并把当前 TCP prime 到 shmArmIn.left_arm_cart；
// 实时 loop 再按 shmArmIn.left_arm_cart 透传下发。
bool AR5::switchServoModeCartesianImpl(bool mode) {
    std::error_code ec;
    struct SwitchingGuard {
        AR5 *self;
        explicit SwitchingGuard(AR5 *driver) : self(driver) {
            self->rt_switching_.store(true);
        }
        ~SwitchingGuard() {
            self->rt_switching_.store(false);
        }
    } switching_guard(this);

    try {
        if (mode) {

            std::cout << "[switchServoMode_RL] stage=setRtNetworkTolerance(20)" << std::endl;
            robot_0.setRtNetworkTolerance(20, ec);
            if (ec) {
                std::cerr << "[switchServoMode_RL] setRtNetworkTolerance failed: " << ec.message() << std::endl;
                return false;
            }
            ec.clear();

            std::cout << "[switchServoMode_RL] stage=setOperateMode(automatic)" << std::endl;
            robot_0.setOperateMode(rokae::OperateMode::automatic, ec);
            if (ec) {
                std::cerr << "[switchServoMode_RL] setOperateMode failed: " << ec.message() << std::endl;
                return false;
            }
            ec.clear();

            std::cout << "[switchServoMode_RL] stage=setMotionControlMode(RtCommand)" << std::endl;
            robot_0.setMotionControlMode(rokae::MotionControlMode::RtCommand, ec);
            if (ec) {
                std::cerr << "[switchServoMode_RL] setMotionControlMode(RtCommand) failed: " << ec.message() << std::endl;
                return false;
            }
            ec.clear();

            std::cout << "[switchServoMode_RL] stage=setPowerState(true)" << std::endl;
            robot_0.setPowerState(true, ec);
            if (ec) {
                std::cerr << "[switchServoMode_RL] setPowerState failed: " << ec.message() << std::endl;
                return false;
            }
            ec.clear();

            robot_0.startReceiveRobotState(
                state_receive_period_,
                {rokae::RtSupportedFields::tcpPose_m,
                 rokae::RtSupportedFields::jointPos_m});
            rt_state_receiving_.store(true);

            std::cout << "[switchServoMode_RL] stage=getRtMotionController" << std::endl;
            rtCon_ = robot_0.getRtMotionController().lock();
            if (!rtCon_) {
                std::cerr << "[switchServoMode_RL] getRtMotionController failed" << std::endl;
                return false;
            }

            while (robot_0.updateRobotState(std::chrono::steady_clock::duration::zero())) {}

            robot_0.updateRobotState(std::chrono::milliseconds(1));

            std::array<double, 16> tcp_tf{};
            if (robot_0.getStateData(rokae::RtSupportedFields::tcpPose_m, tcp_tf) != 0) {
                const auto posture = robot_0.posture(rokae::CoordinateType::flangeInBase, ec);
                if (ec) {
                    std::cerr << "[switchServoMode_RL] posture(flangeInBase) fallback failed: "
                              << ec.message() << std::endl;
                    return false;
                }
                ec.clear();
                rokae::Utils::postureToTransArray(posture, tcp_tf);
            }

            std::array<double, 7> q_now{};
            if (robot_0.getStateData(
                    rokae::RtSupportedFields::jointPos_m,
                    q_now) != 0) {
                q_now = robot_0.jointPos(ec);
                if (ec) {
                    std::cerr << "[switchServoMode_RL] jointPos fallback failed: "
                              << ec.message() << std::endl;
                    return false;
                }
                ec.clear();
            }
            for (int i = 0; i < arm_dof; ++i) {
                dc.armOut.left_arm_joints[i] = q_now[i];
            }

            std::array<double, 6> tcp_posture{};
            rokae::Utils::transArrayToPosture(tcp_tf, tcp_posture); //这里只能是m，因为

            rokae::CartesianPosition cmd_cart;
            cmd_cart.pos = tcp_tf;
            cmd_cart.hasElbow = true;
            cmd_cart.elbow = q_now[2];
            dc.shmArmIn.get(&dc.armIn, true);
            dc.armIn.left_arm_cart[0] = tcp_posture[0] * 1000; //这里为mm。
            dc.armIn.left_arm_cart[1] = tcp_posture[1] * 1000;
            dc.armIn.left_arm_cart[2] = tcp_posture[2] * 1000;
            dc.armIn.left_arm_cart[3] = rad2deg(tcp_posture[3]);
            dc.armIn.left_arm_cart[4] = rad2deg(tcp_posture[4]);
            dc.armIn.left_arm_cart[5] = rad2deg(tcp_posture[5]);
            dc.armIn.elbow_left = q_now[2];
            dc.armIn.elbow_right = 0.0;
            dc.armIn.elbow_left_enabled = false;
            dc.armIn.elbow_right_enabled = false;
            std::copy_n(dc.armIn.left_arm_cart, 6, dc.armOut.left_arm_cart);
            dc.shmArmIn.set(&dc.armIn);
            dc.shmArmOut.set(&dc.armOut);

            std::cout << "[switchServoMode_RL] setServoJoint"
                      << " profile=" << getControlProfileStatus().profile
                      << " period_s=" << servo_period_rl_s_
                      << " lookahead_s=" << servo_lookahead_rl_s_
                      << " gain=" << servo_kp_rl_
                      << " (Cartesian ServoL)" << std::endl;
            rtCon_->setServoJoint(
                servo_period_rl_s_, servo_lookahead_rl_s_, servo_kp_rl_, ec);
            if (ec) {
                std::cerr << "[switchServoMode_RL] setServoJoint failed: " << ec.message() << std::endl;
                return false;
            }
            std::cout << "[switchServoMode_RL] stage=startMove(cartesianPosition)" << std::endl;
            rtCon_->startMove(rokae::RtControllerMode::cartesianPosition);

            // 立刻 prime 当前笛卡尔位姿，避免 startMove 后空窗或读到旧 shm 目标。
            rtCon_->sendCommand(cmd_cart);
            rt_last_safe_cart_tf_ = tcp_tf;
            rt_last_safe_cart_elbow_ = q_now[2];
            rt_has_last_safe_cart_ = true;
            rt_rl_cart_interpolator_.reset(
                cartesian_pose_from_tf(tcp_tf), steady_now_seconds());
            rt_rl_cart_send_count_ = 0;
            rt_rl_cart_retarget_count_ = 0;
            rt_rl_cart_ik_reject_count_ = 0;
            rt_rl_cart_shadow_allow_count_ = 0;
            rt_rl_cart_cycle_overrun_count_ = 0;

            is_servo_mode_left = true;
            is_servo_mode_.store(true);

            rt_servo_started_ = true;
            rt_joint_servo_active_ = false;
            rt_vla_servo_active_ = false;
            rt_cartesian_servo_active_ = true;

            std::cout << "servo mode enabled (RL Cartesian ServoL, period_s="
                      << servo_period_rl_s_
                      << ", se3_interpolation="
                      << (rt_rl_cart_interpolation_enabled_ ? "enabled" : "disabled")
                      << ", segment_s=" << rl_transition_period_s_
                      << ")" << std::endl;
            return true;
        }

        is_servo_mode_left = false;
        is_servo_mode_.store(false);
        servo_mode_mask_.store(0);
        rt_servo_started_ = false;
        rt_joint_servo_active_ = false;
        rt_vla_servo_active_ = false;
        rt_cartesian_servo_active_ = false;
        rt_has_last_safe_cart_ = false;
        if (rtCon_) {
            try { rtCon_->stopLoop(); } catch (...) {}
            try { rtCon_->stopMove(); } catch (...) {}
            try { rtCon_->stopServoJoint(); } catch (...) {}
        }
        try {
            robot_0.stopReceiveRobotState();
            rt_state_receiving_.store(false);
        } catch (...) {
            rt_state_receiving_.store(false);
        }
        rtCon_.reset();
        robot_0.setMotionControlMode(rokae::MotionControlMode::NrtCommand, ec);
        if (ec) {
            std::cerr << "[switchServoMode_RL] setMotionControlMode(NrtCommand) failed: "
                      << ec.message() << std::endl;
            return false;
        }
        std::cout << "servo mode disabled (RL Cartesian ServoL)" << std::endl;
        return true;
    } catch (const std::exception &e) {
        std::cerr << "switchServoMode_RL exception: " << e.what() << std::endl;
        return false;
    }
}


bool AR5::setJoint_left(const std::vector<float> &JointPos, bool block) {
    if (JointPos.size() != static_cast<size_t>(arm_dof)) {
        std::cerr << "setJoint_left expects " << arm_dof
                  << " joints, got " << JointPos.size() << std::endl;
        return false;
    }

    struct SwitchingGuard {
        AR5 *self;
        explicit SwitchingGuard(AR5 *driver) : self(driver) {
            self->rt_switching_.store(true);
        }
        ~SwitchingGuard() {
            self->rt_switching_.store(false);
        }
    } switching_guard(this);

    auto max_abs_diff = [](const std::array<double, 7> &a,
                           const std::array<double, 7> &b) -> double {
        double diff = 0.0;
        for (size_t i = 0; i < a.size(); ++i) {
            diff = std::max(diff, std::abs(a[i] - b[i]));
        }
        return diff;
    };

    std::error_code ec;

    auto stop_realtime_for_nrt = [&]() -> bool {
        is_servo_mode_left = false;
        is_servo_mode_.store(false);
        servo_mode_mask_.store(0);
        mode_ret = 1;
        rt_servo_started_ = false;
        rt_joint_servo_active_ = false;
        rt_vla_servo_active_ = false;
        rt_cartesian_servo_active_ = false;

        if (rtCon_) {
            try { rtCon_->stopLoop(); } catch (...) {}
            try { rtCon_->stopMove(); } catch (...) {}
            try { rtCon_->stopServoJoint(); } catch (...) {}
        }
        try {
            robot_0.stopReceiveRobotState();
            rt_state_receiving_.store(false);
        } catch (...) {
            rt_state_receiving_.store(false);
        }
        rtCon_.reset();

        ec.clear();
        robot_0.setMotionControlMode(rokae::MotionControlMode::NrtCommand, ec);
        if (ec) {
            std::cerr << "setMotionControlMode(NrtCommand) before MoveAbsJ failed: "
                      << ec.message() << std::endl;
            return false;
        }
        ec.clear();
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        return true;
    };

    if (rtCon_ || rt_servo_started_ || is_servo_mode_left ||
        rt_state_receiving_.load() || rt_joint_servo_active_ ||
        rt_vla_servo_active_ || rt_cartesian_servo_active_) {
        if (!stop_realtime_for_nrt()) {
            std::cerr << "failed to prepare NrtCommand before MoveAbsJ" << std::endl;
            return false;
        }
    }

    if (!clearError()) {
        std::cerr << "clearError before MoveAbsJ failed" << std::endl;
        return false;
    }

    std::array<double, 7> q_target{};
    jPos[0] = rokae::JointPosition(arm_dof);

    std::cout << "\nset left arm joint (deg): ";
    for (size_t j = 0; j < JointPos.size(); ++j) {
        const double q_rad = static_cast<double>(JointPos[j]);
        q_target[j] = q_rad;
        jPos[0].joints[j] = q_rad;

        std::cout << rad2deg(q_rad) << "°";
        if (j + 1 != JointPos.size()) {
            std::cout << ", ";
        }
    }
    std::cout << std::endl;

    const auto q_before = robot_0.jointPos(ec);
    if (ec) {
        std::cerr << "jointPos(before MoveAbsJ) failed: " << ec.message() << std::endl;
        return false;
    }

    const double diff_before = max_abs_diff(q_before, q_target);
    if (diff_before < 2e-3) {
        std::cout << "target already reached, skip MoveAbsJ" << std::endl;
        cmd_joint_value_left = jPos[0];
        return true;
    }

    rokae::MoveAbsJCommand cmd(jPos[0]);
    cmd.jointSpeed = 0.5;

    robot_0.executeCommand({cmd}, ec);
    if (ec) {
        std::cerr << "executeCommand(MoveAbsJ) failed: " << ec.message() << std::endl;
        return false;
    }

    cmd_joint_value_left = jPos[0];

    if (!block) {
        return true;
    }

    bool motion_started = false;
    const auto start_tp = std::chrono::steady_clock::now();
    const auto deadline = start_tp + std::chrono::seconds(10);

    while (std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(100));

        const auto q_now = robot_0.jointPos(ec);
        if (ec) {
            std::cerr << "jointPos(wait MoveAbsJ) failed: " << ec.message() << std::endl;
            return false;
        }

        const auto st = robot_0.operationState(ec);
        if (ec) {
            std::cerr << "operationState failed: " << ec.message() << std::endl;
            return false;
        }

        const double moved_from_start = max_abs_diff(q_now, q_before);
        const double remain_to_target = max_abs_diff(q_now, q_target);

        if (moved_from_start > 5e-3) {
            motion_started = true;
        }

        // 修改：小距离 MoveAbsJ 可能几乎瞬间到位，未必先满足 motion_started 阈值。
        // 只要当前离目标足够近，就直接判成功，避免“已经到位但返回 false”。
        // if (remain_to_target < 2e-3) {
        //     return true;
        // }
        if (remain_to_target < 2e-3) {
            int stable_count = 0;

            while (stable_count < 10) {
                auto q1 = robot_0.jointPos(ec);
                if (ec) return false;

                std::this_thread::sleep_for(std::chrono::milliseconds(20));

                auto q2 = robot_0.jointPos(ec);
                if (ec) return false;

                double dq = max_abs_diff(q1, q2);
                auto st = robot_0.operationState(ec);
                if (ec) return false;

                if (dq < 1e-4 && st == rokae::OperationState::idle) {
                    ++stable_count;
                } else {
                    stable_count = 0;
                }
            }

            return true;
        }


        if (!motion_started &&
            std::chrono::steady_clock::now() - start_tp > std::chrono::seconds(2) &&
            (st == rokae::OperationState::idle || st == rokae::OperationState::unknown)) {
            std::cerr << "MoveAbsJ did not start. moved_from_start="
                      << moved_from_start
                      << " rad, remain_to_target="
                      << remain_to_target
                      << " rad" << std::endl;
            return false;
        }
    }

    const auto q_final = robot_0.jointPos(ec);
    if (ec) {
        std::cerr << "jointPos(final MoveAbsJ) failed: " << ec.message() << std::endl;
        return false;
    }

    std::cerr << "MoveAbsJ timeout. moved_from_start="
              << max_abs_diff(q_final, q_before)
              << " rad, remain_to_target="
              << max_abs_diff(q_final, q_target)
              << " rad" << std::endl;
    return false;
}



bool AR5::setCartesian_left(const std::vector<float> &CartesionPos, 
                            double elbow, 
                            bool has_elbow, 
                            bool block){

    if(CartesionPos.size() != 6){
        std::cerr << "setCartesian_left expects 6 values (x,y,z,rx,ry,rz), got " << CartesionPos.size() << std::endl;
        return false;
    }

    if (arm_dof == 7 && !has_elbow) {
        std::cerr << "setCartesian_left requires has_elbow=true for 7-axis robot" << std::endl;
        return false;
    }

    std::error_code ec;
    if(!CartesionPos.empty()){
        cPose[0].trans[0] = static_cast<double>(CartesionPos[0]);
        cPose[0].trans[1] = static_cast<double>(CartesionPos[1]);
        cPose[0].trans[2] = static_cast<double>(CartesionPos[2]);
        cPose[0].rpy[0] = static_cast<double>(CartesionPos[3]);
        cPose[0].rpy[1] = static_cast<double>(CartesionPos[4]);
        cPose[0].rpy[2] = static_cast<double>(CartesionPos[5]);
        cPose[0].elbow = elbow;
         cPose[0].hasElbow = has_elbow;
    }
    rokae::MoveLCommand cmd(cPose[0]);
    robot_0.executeCommand({cmd}, ec);
    if (ec) {
        std::cerr << "executeCommand(MoveL) failed: " << ec.message() << std::endl;
        return false;
    }

    return true;
}

bool AR5::solveDeltaIkLeft(
    const std::array<double, 7> &seed_joints,
    const std::array<double, 7> &anchor_joints,
    const std::array<double, 3> &delta_pos_mm,
    const std::array<double, 9> &delta_rot,
    std::array<double, 7> &solution_joints,
    int &solver_code,
    std::string &message,
    rokae::CartesianPosition *anchor_pose_out,
    rokae::CartesianPosition *target_pose_out) {
    std::lock_guard<std::mutex> lock(mtx);
    solver_code = -999;
    message.clear();

    try {
        Eigen::Matrix4d delta_mat = Eigen::Matrix4d::Identity();
        delta_mat(0, 0) = delta_rot[0];
        delta_mat(0, 1) = delta_rot[1];
        delta_mat(0, 2) = delta_rot[2];
        delta_mat(1, 0) = delta_rot[3];
        delta_mat(1, 1) = delta_rot[4];
        delta_mat(1, 2) = delta_rot[5];
        delta_mat(2, 0) = delta_rot[6];
        delta_mat(2, 1) = delta_rot[7];
        delta_mat(2, 2) = delta_rot[8];
        delta_mat(0, 3) = delta_pos_mm[0] / 1000.0;
        delta_mat(1, 3) = delta_pos_mm[1] / 1000.0;
        delta_mat(2, 3) = delta_pos_mm[2] / 1000.0;

        const bool zero_translation =
            std::abs(delta_pos_mm[0]) < 1e-6 &&
            std::abs(delta_pos_mm[1]) < 1e-6 &&
            std::abs(delta_pos_mm[2]) < 1e-6;
        const bool identity_rotation =
            (delta_mat.block<3, 3>(0, 0) - Eigen::Matrix3d::Identity()).norm() < 1e-9;
        if (zero_translation && identity_rotation) {
            solution_joints = anchor_joints;
            solver_code = 0;
            message = "official calcFk/calcIk skipped for zero delta";
            return true;
        }

        std::error_code fk_ec;
        const rokae::CartesianPosition anchor_pose = ik_model_.calcFk(anchor_joints, fk_ec);
        if (fk_ec) {
            solver_code = fk_ec.value();
            message = std::string("official calcFk failed: ") + fk_ec.message();
            return false;
        }
        if (anchor_pose_out != nullptr) {
            *anchor_pose_out = anchor_pose;
        }

        std::array<double, 6> anchor_posture{
            anchor_pose.trans[0],
            anchor_pose.trans[1],
            anchor_pose.trans[2],
            anchor_pose.rpy[0],
            anchor_pose.rpy[1],
            anchor_pose.rpy[2]};
        std::array<double, 16> anchor_tf{};
        rokae::Utils::postureToTransArray(anchor_posture, anchor_tf);

        Eigen::Matrix4d anchor_eigen = Eigen::Matrix4d::Identity();
        rokae::Utils::arrayToTransMatrix_all(anchor_tf, anchor_eigen);

        Eigen::Matrix4d target_eigen = anchor_eigen;
        target_eigen.block<3, 3>(0, 0) =
            anchor_eigen.block<3, 3>(0, 0) * delta_mat.block<3, 3>(0, 0);
        target_eigen.block<3, 1>(0, 3) =
            anchor_eigen.block<3, 1>(0, 3) + delta_mat.block<3, 1>(0, 3);
        std::array<double, 16> target_tf{};
        rokae::Utils::transMatrixToArray_all(target_eigen, target_tf);

        std::array<double, 6> target_posture{};
        rokae::Utils::transArrayToPosture(target_tf, target_posture);
        rokae::CartesianPosition target_pose;
        target_pose.trans[0] = target_posture[0];
        target_pose.trans[1] = target_posture[1];
        target_pose.trans[2] = target_posture[2];
        target_pose.rpy[0] = target_posture[3];
        target_pose.rpy[1] = target_posture[4];
        target_pose.rpy[2] = target_posture[5];
        target_pose.pos = target_tf;
        if (target_pose_out != nullptr) {
            *target_pose_out = target_pose;
        }

        std::error_code ik_ec;
        const std::array<double, 7> q_out = ik_model_.calcIk(target_pose, ik_ec);
        if (ik_ec) {
            solver_code = ik_ec.value();
            std::ostringstream oss;
            oss << "official calcIk failed: " << ik_ec.message()
                << " code=" << ik_ec.value()
                << " delta_mm=[" << delta_pos_mm[0] << ", "
                << delta_pos_mm[1] << ", " << delta_pos_mm[2] << "]"
                << " target_xyz_m=[" << target_pose.trans[0] << ", "
                << target_pose.trans[1] << ", " << target_pose.trans[2] << "]";
            message = oss.str();
            return false;
        }

        for (const double q : q_out) {
            if (!std::isfinite(q)) {
                solver_code = -1001;
                message = "official calcIk returned non-finite joint";
                return false;
            }
        }

        solution_joints = q_out;
        double distance_sq = 0.0;
        for (size_t i = 0; i < solution_joints.size(); ++i) {
            const double d = solution_joints[i] - seed_joints[i];
            distance_sq += d * d;
        }

        solver_code = 0;
        std::ostringstream oss;
        oss << "official calcFk/calcIk success"
            << " nearest_delta_deg=" << rokae::Utils::radToDeg(std::sqrt(distance_sq))
            << " delta_mm=[" << delta_pos_mm[0] << ", "
            << delta_pos_mm[1] << ", " << delta_pos_mm[2] << "]";
        message = oss.str();
        return true;
    } catch (const std::exception &e) {
        solver_code = -1000;
        message = std::string("official IK exception: ") + e.what();
        return false;
    }
}



bool AR5::setCircularMove_left(const std::vector<float> &end_pos,double elbow, bool has_elbow, 
    const std::vector<float> &mid_pos, double mid_elbow, bool mid_has_elbow, bool is_block){
    if (end_pos.size() != 6 || mid_pos.size() != 6) {
        std::cerr << "setCircularMove_left expects 6 values for end_pos and mid_pos, got "
                  << end_pos.size() << " and " << mid_pos.size() << std::endl;
        return false;
    }

    ePose[0].trans[0] = static_cast<double>(end_pos[0]);
    ePose[0].trans[1] = static_cast<double>(end_pos[1]);
    ePose[0].trans[2] = static_cast<double>(end_pos[2]);
    ePose[0].rpy[0] = static_cast<double>(end_pos[3]);
    ePose[0].rpy[1] = static_cast<double>(end_pos[4]);
    ePose[0].rpy[2] = static_cast<double>(end_pos[5]);
    ePose[0].elbow = elbow;
    ePose[0].hasElbow = has_elbow;

    mPose[0].trans[0] = static_cast<double>(mid_pos[0]);
    mPose[0].trans[1] = static_cast<double>(mid_pos[1]);
    mPose[0].trans[2] = static_cast<double>(mid_pos[2]);
    mPose[0].rpy[0] = static_cast<double>(mid_pos[3]);
    mPose[0].rpy[1] = static_cast<double>(mid_pos[4]);
    mPose[0].rpy[2] = static_cast<double>(mid_pos[5]);
    mPose[0].elbow = mid_elbow;
    mPose[0].hasElbow = mid_has_elbow;

    std::error_code ec;
    rokae::MoveCCommand cmd(ePose[0], mPose[0]);
    robot_0.executeCommand({cmd}, ec);
    if(ec){
        std::cerr << "executeCommand(MoveC) failed: " << ec.message() << std::endl;
        return false;
    }
    
    return true;
}    


bool AR5::getMotorCommand(std::vector<float> &cmdJointVel,
                          std::vector<float> &cmdQuatVel,
                          std::error_code &ec) {
    if (cmdJointVel.size() < static_cast<size_t>(arm_dof) || cmdQuatVel.size() < 7) {
        std::cerr << "getMotorCommand output buffer too small" << std::endl;
        return false;
    }

    if (cmd_joint_value_left.joints.size() != static_cast<size_t>(arm_dof)) {
        ec.clear();
        std::lock_guard<std::mutex> lock(mtx);
        const auto q_now = robot_0.jointPos(ec);
        if (ec) {
            std::cerr << "jointPos failed in getMotorCommand: " << ec.message() << std::endl;
            return false;
        }

        cmd_joint_value_left = rokae::JointPosition(arm_dof, 0.0);
        for (int i = 0; i < arm_dof; ++i) {
            cmd_joint_value_left.joints[i] = q_now[i];
        }
    }

    std::array<double, 7> joints{};
    for (int i = 0; i < arm_dof; ++i) {
        joints[i] = cmd_joint_value_left.joints[i];
        cmdJointVel[i] = static_cast<float>(cmd_joint_value_left.joints[i]);
    }

    cmdQuatVel[0] = static_cast<float>(cmdCartEuler[0].trans[0] * 1000.0);
    cmdQuatVel[1] = static_cast<float>(cmdCartEuler[0].trans[1] * 1000.0);
    cmdQuatVel[2] = static_cast<float>(cmdCartEuler[0].trans[2] * 1000.0);
    cmdQuatVel[3] = static_cast<float>(cmdCartQuat[0].w());
    cmdQuatVel[4] = static_cast<float>(cmdCartQuat[0].x());
    cmdQuatVel[5] = static_cast<float>(cmdCartQuat[0].y());
    cmdQuatVel[6] = static_cast<float>(cmdCartQuat[0].z());

    return true;
}

bool AR5::getMotorActual(std::vector<float> &actJointVel,
                         std::vector<float> &actCartVel,
                         std::vector<float> &actQuatVel,
                         std::error_code &ec) {
    if (actJointVel.size() < static_cast<size_t>(arm_dof) ||
        actCartVel.size() < 6 ||
        actQuatVel.size() < 7) {
        std::cerr << "getMotorActual output buffer too small" << std::endl;
        return false;
    }

    ec.clear();

    // ServoJ and ServoL both receive jointPos_m + tcpPose_m in their RT loop
    // and publish the coherent measured pair through armOut.  Prefer that
    // snapshot while a servo loop is active so telemetry/recording observes
    // exactly the same TCP and joints as the controller.  Keep the SDK query
    // below as the non-servo (and invalid-startup-snapshot) fallback.
    if (isServoReadyLeft() && rt_state_receiving_.load()) {
        Data::armStruct arm_out{};
        dc.shmArmOut.get(&arm_out, true);

        bool feedback_valid = true;
        for (int i = 0; i < arm_dof; ++i) {
            feedback_valid = feedback_valid &&
                std::isfinite(arm_out.left_arm_joints[i]);
        }
        for (int i = 0; i < 6; ++i) {
            feedback_valid = feedback_valid &&
                std::isfinite(arm_out.left_arm_cart[i]);
        }
        const double translation_norm =
            std::abs(arm_out.left_arm_cart[0]) +
            std::abs(arm_out.left_arm_cart[1]) +
            std::abs(arm_out.left_arm_cart[2]);
        feedback_valid = feedback_valid && translation_norm > 1e-9;

        if (feedback_valid) {
            actJoint[0] = rokae::JointPosition(arm_dof, 0.0);
            for (int i = 0; i < arm_dof; ++i) {
                const double q = arm_out.left_arm_joints[i];
                actJoint[0].joints[i] = q;
                actJointVel[i] = static_cast<float>(q);
            }

            std::array<double, 6> tcp_posture{};
            for (int i = 0; i < 3; ++i) {
                actCartEuler[0].trans[i] = arm_out.left_arm_cart[i] * 0.001;
                actCartEuler[0].rpy[i] = deg2rad(arm_out.left_arm_cart[i + 3]);
                tcp_posture[i] = actCartEuler[0].trans[i];
                tcp_posture[i + 3] = actCartEuler[0].rpy[i];
                actCartVel[i] = static_cast<float>(arm_out.left_arm_cart[i]);
                actCartVel[i + 3] = static_cast<float>(arm_out.left_arm_cart[i + 3]);
            }

            std::array<double, 16> tcp_tf{};
            Eigen::Matrix4d tcp_matrix = Eigen::Matrix4d::Identity();
            rokae::Utils::postureToTransArray(tcp_posture, tcp_tf);
            rokae::Utils::arrayToTransMatrix_all(tcp_tf, tcp_matrix);
            actCartQuat[0] = Eigen::Quaterniond(tcp_matrix.block<3, 3>(0, 0)).normalized();

            actQuatVel[0] = static_cast<float>(arm_out.left_arm_cart[0]);
            actQuatVel[1] = static_cast<float>(arm_out.left_arm_cart[1]);
            actQuatVel[2] = static_cast<float>(arm_out.left_arm_cart[2]);
            actQuatVel[3] = static_cast<float>(actCartQuat[0].w());
            actQuatVel[4] = static_cast<float>(actCartQuat[0].x());
            actQuatVel[5] = static_cast<float>(actCartQuat[0].y());
            actQuatVel[6] = static_cast<float>(actCartQuat[0].z());
            return true;
        }
    }

    std::lock_guard<std::mutex> lock(mtx);
    const auto q_now = robot_0.jointPos(ec);
    if (ec) {
        std::cerr << "jointPos failed in getMotorActual: " << ec.message() << std::endl;
        return false;
    }

    actJoint[0] = rokae::JointPosition(arm_dof, 0.0);

    std::array<double, 7> joints{};
    for (int i = 0; i < arm_dof; ++i) {
        const double q = q_now[i];
        joints[i] = q;
        actJoint[0].joints[i] = q;
        actJointVel[i] = static_cast<float>(q);
    }

    // auto model = robot_0.model();
    // ec.clear();
    // actCartEuler[0] = model.calcFk(joints, ec);

    actCartEuler[0] = robot_0.cartPosture(rokae::CoordinateType::flangeInBase, ec);


    if (ec) {
        std::cerr << "cartPosture(flangeInBase) failed in getMotorActual: " << ec.message() << std::endl;
        return false;
    }

    rokae::Utils::eulerToMatrix(
        Eigen::Vector3d(
            actCartEuler[0].rpy[2],
            actCartEuler[0].rpy[1],
            actCartEuler[0].rpy[0]),
        actRot[0]);

    actCartQuat[0] = Eigen::Quaterniond(actRot[0]);

    actCartVel[0] = static_cast<float>(actCartEuler[0].trans[0] * 1000.0);
    actCartVel[1] = static_cast<float>(actCartEuler[0].trans[1] * 1000.0);
    actCartVel[2] = static_cast<float>(actCartEuler[0].trans[2] * 1000.0);
    actCartVel[3] = static_cast<float>(rad2deg(actCartEuler[0].rpy[0]));
    actCartVel[4] = static_cast<float>(rad2deg(actCartEuler[0].rpy[1]));
    actCartVel[5] = static_cast<float>(rad2deg(actCartEuler[0].rpy[2]));

    actQuatVel[0] = static_cast<float>(actCartEuler[0].trans[0] * 1000.0);
    actQuatVel[1] = static_cast<float>(actCartEuler[0].trans[1] * 1000.0);
    actQuatVel[2] = static_cast<float>(actCartEuler[0].trans[2] * 1000.0);
    actQuatVel[3] = static_cast<float>(actCartQuat[0].w());
    actQuatVel[4] = static_cast<float>(actCartQuat[0].x());
    actQuatVel[5] = static_cast<float>(actCartQuat[0].y());
    actQuatVel[6] = static_cast<float>(actCartQuat[0].z());

    return true;
}



bool AR5::getMotorStatus(rokae::OperationState &status_0, std::error_code &ec){
    std::lock_guard<std::mutex> lock(mtx);
    status_0 = robot_0.operationState(ec);
    //robot_0.getStateList(ec);

    if (ec ){
        std::cerr << "[Arm]: Failed to get robot status! ret_0=" << std::endl;
        return false;
    }
    // std::cout << "left Arm get_robot_state:" << status_1.enabled << std::endl;
    // std::cout << "right Arm get_robot_state:" << status_1.enabled << std::endl;
    //enable_ret = status_0.enabled && status_1.enabled;
    // power_ret = status_0.powered_on && status_1.powered_on;

    return true;
}


bool AR5::getError(int32_t &error_code_l) {
    error_code_l = 0;

    std::error_code ec;
    std::lock_guard<std::mutex> lock(mtx);
    auto logs = robot_0.queryControllerLog(10, {rokae::LogInfo::error}, ec);

    if (ec) {
        std::cerr << "[Arm] queryControllerLog failed: "
                  << ec.message() << std::endl;
        return false;
    }

    if (logs.empty()) {
        last_error_id_ = 0;
        last_error_timestamp_.clear();
        last_error_content_.clear();
        return true;
    }

    const auto &latest = logs.front();
    auto max_abs_diff_to_command = [&]() -> double {
        std::error_code joint_ec;
        const auto q_now = robot_0.jointPos(joint_ec);
        if (joint_ec) {
            return std::numeric_limits<double>::infinity();
        }

        double diff = 0.0;
        for (int i = 0; i < arm_dof; ++i) {
            diff = std::max(diff, std::abs(q_now[i] - cmd_joint_value_left.joints[i]));
        }
        return diff;
    };

    if (latest.id == 50101 && max_abs_diff_to_command() < 2e-3) {
        last_error_id_ = latest.id;
        last_error_timestamp_ = latest.timestamp;
        last_error_content_ = latest.content;
        return true;
    }

    const bool is_new_error =
        (latest.id != last_error_id_) ||
        (latest.timestamp != last_error_timestamp_) ||
        (latest.content != last_error_content_);

    if (is_new_error) {
        error_code_l = latest.id;
        std::cout << "[Arm] Left arm controller error: id=" << latest.id
                  << ", content=" << latest.content
                  << ", repair=" << latest.repair << std::endl;
        last_error_id_ = latest.id;
        last_error_timestamp_ = latest.timestamp;
        last_error_content_ = latest.content;
    }

    return true;
}


//std::pair<float, float> AR5::calJointsDistances(
float AR5::calJointsDistances(
    const std::vector<float> &currentLeft,
    const std::vector<float> &desiredLeft){

    // 计算距离
    float leftDist = 0.0f;
    float rightDist = 0.0f;

    for (size_t i = 0; i < 7; ++i)
    {
        leftDist += std::abs(currentLeft[i] - desiredLeft[i]);
        //rightDist += std::abs(currentRight[i] - desiredRight[i]);
    }

    return leftDist; //rightDist}; // 返回左右臂的距离
}
