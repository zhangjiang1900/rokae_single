#include "rokae_ar5_07.h"
#include "path_utils.h"

#include "unistd.h"
#include <any>
#include <chrono>
#include <cmath>
#include <ctime>
#include <fstream>
#include <iomanip>
#include <limits>
#include <sstream>
#include <thread>
#include <vector>

#define rad2deg(x) ((x) * 180.0 / M_PI)
#define deg2rad(x) ((x) * M_PI / 180.0)



AR5::AR5() try
    : robot_0(IP_0, HOST_IP),
      ik_model_(robot_0.model()),
      dc(Data::dataCenterClass::instance()) {

    std::error_code ec;

    std::cout << "==========================================================" << std::endl;
    std::cout << "Arm Login" << std::endl;

    actJoint[0] = rokae::JointPosition(arm_dof, 0.0);
    cmd_joint_value_left = rokae::JointPosition(arm_dof, 0.0);
    jPos[0] = rokae::JointPosition(arm_dof, 0.0);
    cPose[0] = rokae::CartesianPosition();
    ePose[0] = rokae::CartesianPosition();
    mPose[0] = rokae::CartesianPosition();
    for (auto &joint : rt_v3_last_callback_cmd_) {
        joint.store(0.0);
    }
    rt_v3_last_callback_seq_.store(0);
    for (auto &joint : rt_v4_last_callback_cmd_) {
        joint.store(0.0);
    }
    rt_v4_last_callback_seq_.store(0);
    for (auto &joint : rt_v5_last_callback_cmd_) {
        joint.store(0.0);
    }
    rt_v5_last_callback_seq_.store(0);
    for (auto &joint : rt_v6_last_callback_cmd_) {
        joint.store(0.0);
    }
    rt_v6_last_callback_seq_.store(0);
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
        rt_v5_servoj_thread_stop_.store(true);
        if (rt_v5_servoj_thread_.joinable()) {
            rt_v5_servoj_thread_.join();
        }
        std::error_code ec;
        robot_0.setPowerState(false, ec);
        std::cout << "Arm Logout successs !!!" << std::endl;
    }catch (const rokae::Exception & e){
        std::cerr << e.what();
    }

}
bool AR5::ensureServoModeByCommandFlag(bool servo_command, int robot_index, std::string & error_msg) {
    if (robot_index != -1 && robot_index != 0) {
        error_msg = "single-arm driver only supports robot_index -1 or 0";
        return false;
    }

    const bool ok = switchServoMode(servo_command);
    if (!ok) {
        error_msg = servo_command ? "failed to enable servo mode" : "failed to disable servo mode";
        return false;
    }

    is_servo_mode_.store(servo_command);
    servo_mode_mask_.store(servo_command ? 1 : 0);
    error_msg.clear();
    return true;
}


void* AR5::threadFuncControl(void *arg){
    AR5 *ar5_driver = static_cast<AR5*>(arg);
    return ar5_driver->_controlThreadFunc_v2();
}


void *AR5::_controlThreadFunc_v3()
{
    std::cout << "控制线程启动!!! " << std::endl;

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
    int count = 0;
    int status_update_count = 0;
    //bool first = true;
    while (is_driver_run_left)
    {   
        timespec cycle_start;
        clock_gettime(CLOCK_REALTIME, &cycle_start);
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
        if (rt_state_receiving_.load()) {
            try {
                robot_0.updateRobotState(std::chrono::milliseconds(1));
                if (robot_0.getStateData(rokae::RtSupportedFields::jointPos_m, q_now) == 0) {
                    for (int i = 0; i < arm_dof; ++i) {
                        dc.armOut.left_arm_joints[i] = q_now[i];
                    }
                    dc.shmArmOut.set(&dc.armOut); //把机械臂当前真实值，写真共享内存。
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
        const bool servo_ready = is_servo_mode_left && rt_joint_servo_started_ && rtCon_;
        const bool v3_active = servo_ready && rt_use_control_loop_v3_;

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
        if (v3_active){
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
            // try {
            //     rtCon_->sendCommand(cmd_joint_value_left);
            // } catch (const std::exception &e) {
            //     std::cerr << "[v4] sendCommand failed: " << e.what() << std::endl;
            // }

            //rtCon_->sendCommand(cmd_joint_value_left);

        }

        // 6. 自适应周期控制
        timespec cycle_end;
        clock_gettime(CLOCK_REALTIME, &cycle_end);
        timespec elapsed = timespec_sub(cycle_end, cycle_start);

        // 如果频繁超时，自动延长周期
        static int overtime_count = 0;
        static timespec current_dt = {0, 8000000}; // 初始8ms

        // if (elapsed.tv_sec > 0 || elapsed.tv_nsec > current_dt.tv_nsec)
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

        timespec sleep_time = timespec_sub(current_dt, elapsed);

        std::ostringstream cmd_oss;
        cmd_oss << "[";
        for (int i = 0; i < arm_dof; ++i) {
            if (i > 0) {
                cmd_oss << ", ";
            }
            cmd_oss << std::fixed << std::setprecision(3) << cmd_joint_value_left.joints[i];
        }
        cmd_oss << "]";

        const double elapsed_ms =
            static_cast<double>(elapsed.tv_sec) * 1000.0 +
            static_cast<double>(elapsed.tv_nsec) / 1000000.0;

        std::cout << "##########" << std::endl;
        std::cout << "cmd_joint_value_left=" << cmd_oss.str() << std::endl;
        std::cout << "elapsed_ms=" << std::fixed << std::setprecision(3) << elapsed_ms << std::endl;

        if (sleep_time.tv_sec >= 0 && sleep_time.tv_nsec >= 0)
        {
            clock_nanosleep(CLOCK_REALTIME, 0, &sleep_time, NULL);
        }

        count++;
    }

    std::cerr << "Control thread quit!!!!" << std::endl;
    return nullptr;
}



void *AR5::_controlThreadFunc_v2()
{
    std::cout << "控制线程启动!!! " << std::endl;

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
    int count = 0;
    int status_update_count = 0;
    bool first = true;
    while (is_driver_run_left)
    {   
        timespec cycle_start;
        clock_gettime(CLOCK_REALTIME, &cycle_start);
        if (rt_switching_.load()) {
            static timespec current_dt_switch = {0, 8000000}; // 100ms
            clock_nanosleep(CLOCK_REALTIME, 0, &current_dt_switch, NULL);
            continue;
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

        

        // for (int i = 0; i < 7; i++)
        // {
        //     joint_filter_left[i].update(actJoint[0].jVal[i]);
        //     joint_filter_right[i].update(actJoint[1].jVal[i]);
        // }
        
        // 3. 共享内存更新
        //dc.shmArmOut.set(&dc.armOut);
        const bool servo_ready = is_servo_mode_left && rt_joint_servo_started_ && rtCon_;
        const bool v4_active = servo_ready && rt_use_control_loop_v4_;
        const bool v7_active = servo_ready && rt_use_control_loop_v7_ &&
                               rt_control_loop_v7_started_ && static_cast<bool>(follow_position_v3_);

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
        if (v4_active)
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
                std::cerr << "[v4] sendCommand failed: " << e.what() << std::endl;
            }

            //rtCon_->sendCommand(cmd_joint_value_left);

        } else if (v7_active) {
            dc.shmArmIn.get(&dc.armIn, true);

            if (cmd_joint_value_left.joints.size() != static_cast<size_t>(arm_dof)) {
                cmd_joint_value_left = rokae::JointPosition(arm_dof, 0.0);
            }

            std::array<double, 7> target{};
            for (int i = 0; i < arm_dof; ++i) {
                target[i] = dc.armIn.left_arm_joints[i];
                cmd_joint_value_left.joints[i] = target[i];
                rt_v4_last_callback_cmd_[i].store(target[i]);
            }

            try {
                std::lock_guard<std::mutex> lock(mtx);
                follow_position_v3_->update(target);
                rt_v4_last_callback_seq_.fetch_add(1);
            } catch (const std::exception &e) {
                std::cerr << "[v7] FollowPosition.update failed: " << e.what() << std::endl;
            }
        }

        // 6. 自适应周期控制
        timespec cycle_end;
        clock_gettime(CLOCK_REALTIME, &cycle_end);
        timespec elapsed = timespec_sub(cycle_end, cycle_start);

        // 如果频繁超时，自动延长周期
        static int overtime_count = 0;
        // 下发周期跟随当前生效的伺服周期：默认 8ms(v4/VR 不变)，VLA 模式为 servo_period_vla_s_(40ms)。
        const double active_period_s = rt_active_servo_period_s_.load();
        timespec current_dt;
        current_dt.tv_sec = static_cast<time_t>(active_period_s);
        current_dt.tv_nsec = static_cast<long>((active_period_s - static_cast<double>(current_dt.tv_sec)) * 1e9);

        // if (elapsed.tv_sec > 0 || elapsed.tv_nsec > current_dt.tv_nsec)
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

        timespec sleep_time = timespec_sub(current_dt, elapsed);

        if (sleep_time.tv_sec >= 0 && sleep_time.tv_nsec >= 0)
        {
            clock_nanosleep(CLOCK_REALTIME, 0, &sleep_time, NULL);
        }

        count++;
    }

    std::cerr << "Control thread quit!!!!" << std::endl;
    return nullptr;
}

void *AR5::_controlThreadFunc_v4()
{
    std::cout << "控制线程启动!!! [v4 follow_position]" << std::endl;

    sched_param sch;
    sch.sched_priority = 90;
    pthread_setschedparam(pthread_self(), SCHED_FIFO, &sch);

    cpu_set_t cpuset;
    CPU_ZERO(&cpuset);
    CPU_SET(0, &cpuset);
    pthread_setaffinity_np(pthread_self(), sizeof(cpu_set_t), &cpuset);

    int count = 0;
    while (is_driver_run_left)
    {
        timespec cycle_start;
        clock_gettime(CLOCK_REALTIME, &cycle_start);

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
                    std::cerr << "[v7] update/getStateData failed: " << e.what() << std::endl;
                }
                ++state_error_print_count;
            }
        }

        const bool servo_ready = is_servo_mode_left && rt_joint_servo_started_ && rtCon_;
        const bool v7_active = servo_ready && rt_use_control_loop_v7_ &&
                               rt_control_loop_v7_started_ && static_cast<bool>(follow_position_v3_);

        if (v7_active)
        {
            dc.shmArmIn.get(&dc.armIn, true);

            if (cmd_joint_value_left.joints.size() != static_cast<size_t>(arm_dof)) {
                cmd_joint_value_left = rokae::JointPosition(arm_dof, 0.0);
            }

            std::array<double, 7> target{};
            for (int i = 0; i < arm_dof; ++i) {
                target[i] = dc.armIn.left_arm_joints[i];
                cmd_joint_value_left.joints[i] = target[i];
                rt_v4_last_callback_cmd_[i].store(target[i]);
            }

            try {
                std::lock_guard<std::mutex> lock(mtx);
                follow_position_v3_->update(target);
                rt_v4_last_callback_seq_.fetch_add(1);
            } catch (const std::exception &e) {
                static int follow_error_print_count = 0;
                if (follow_error_print_count < 3 || follow_error_print_count % 200 == 0) {
                    std::cerr << "[v7] FollowPosition.update failed: " << e.what() << std::endl;
                }
                ++follow_error_print_count;
            }
        }

        timespec cycle_end;
        clock_gettime(CLOCK_REALTIME, &cycle_end);
        timespec elapsed = timespec_sub(cycle_end, cycle_start);

        static timespec current_dt = {0, 20000000};
        timespec sleep_time = timespec_sub(current_dt, elapsed);

        if (sleep_time.tv_sec >= 0 && sleep_time.tv_nsec >= 0)
        {
            clock_nanosleep(CLOCK_REALTIME, 0, &sleep_time, NULL);
        }

        count++;
    }

    std::cerr << "Control thread quit!!!! [v4 follow_position]" << std::endl;
    return nullptr;
}



void* AR5::_controlThreadFunc() {
    std::cout << "控制线程启动!!!" << std::endl;

    sched_param sch{};
    sch.sched_priority = 90;
    pthread_setschedparam(pthread_self(), SCHED_FIFO, &sch);

    cpu_set_t cpuset;
    CPU_ZERO(&cpuset);
    CPU_SET(0, &cpuset);
    pthread_setaffinity_np(pthread_self(), sizeof(cpu_set_t), &cpuset);

    constexpr long kDefaultCycleNs = 8000000L; //8ms
    constexpr int kDebugEveryCycles = 10;
    timespec current_dt = {0, kDefaultCycleNs};
    uint64_t tick = 0;

    const std::string debug_log_path = wheel_utils::rokae_path("logs/arm_rt_debug_latest.txt");
    std::ofstream debug_log(debug_log_path,
                            std::ios::out | std::ios::trunc);
    if (debug_log.is_open()) {
        debug_log << "# arm rt debug started" << std::endl;
    } else {
        std::cerr << "failed to open " << debug_log_path << std::endl;
    }

    auto format_joint_deg = [&](const double *q) {
        std::ostringstream oss;
        oss << std::fixed << std::setprecision(3) << "[";
        for (int i = 0; i < arm_dof; ++i) {
            oss << rad2deg(q[i]);
            if (i + 1 != arm_dof) {
                oss << ", ";
            }
        }
        oss << "]";
        return oss.str();
    };

    auto format_joint_deg_array = [&](const std::array<double, 7> &q) {
        return format_joint_deg(q.data());
    };

    auto load_v3_callback_cmd = [&]() {
        std::array<double, 7> q{};
        for (int i = 0; i < arm_dof; ++i) {
            q[i] = rt_v3_last_callback_cmd_[i].load();
        }
        return q;
    };
    auto load_v4_callback_cmd = [&]() {
        std::array<double, 7> q{};
        for (int i = 0; i < arm_dof; ++i) {
            q[i] = rt_v4_last_callback_cmd_[i].load();
        }
        return q;
    };
    auto load_v5_callback_cmd = [&]() {
        std::array<double, 7> q{};
        for (int i = 0; i < arm_dof; ++i) {
            q[i] = rt_v5_last_callback_cmd_[i].load();
        }
        return q;
    };
    auto load_v6_callback_cmd = [&]() {
        std::array<double, 7> q{};
        for (int i = 0; i < arm_dof; ++i) {
            q[i] = rt_v6_last_callback_cmd_[i].load();
        }
        return q;
    };

    auto now_string = [&]() {
        const auto now = std::chrono::system_clock::now();
        const auto t = std::chrono::system_clock::to_time_t(now);
        const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                            now.time_since_epoch()) %
                        1000;
        std::tm tm_now{};
        localtime_r(&t, &tm_now);
        std::ostringstream oss;
        oss << std::put_time(&tm_now, "%F %T")
            << "." << std::setw(3) << std::setfill('0') << ms.count();
        return oss.str();
    };

    auto power_state_to_string = [](rokae::PowerState st) {
        switch (st) {
            case rokae::PowerState::on:
                return std::string("on");
            case rokae::PowerState::off:
                return std::string("off");
            case rokae::PowerState::estop:
                return std::string("estop");
            case rokae::PowerState::gstop:
                return std::string("gstop");
            case rokae::PowerState::unknown:
            default:
                return std::string("unknown");
        }
    };

    auto operation_state_to_string = [](rokae::OperationState st) {
        switch (st) {
            case rokae::OperationState::idle:
                return std::string("idle");
            case rokae::OperationState::jog:
                return std::string("jog");
            case rokae::OperationState::rtControlling:
                return std::string("rtControlling");
            case rokae::OperationState::drag:
                return std::string("drag");
            case rokae::OperationState::rlProgram:
                return std::string("rlProgram");
            case rokae::OperationState::demo:
                return std::string("demo");
            case rokae::OperationState::dynamicIdentify:
                return std::string("dynamicIdentify");
            case rokae::OperationState::frictionIdentify:
                return std::string("frictionIdentify");
            case rokae::OperationState::loadIdentify:
                return std::string("loadIdentify");
            case rokae::OperationState::moving:
                return std::string("moving");
            case rokae::OperationState::jogging:
                return std::string("jogging");
            case rokae::OperationState::unknown:
            default:
                return std::string("unknown");
        }
    };

    struct RuntimeSnapshot {
        rokae::PowerState power_state = rokae::PowerState::unknown;
        rokae::OperationState operation_state = rokae::OperationState::unknown;
        std::string power_text = "not_queried";
        std::string operation_text = "not_queried";
        int controller_error_id = 0;
        std::string controller_error_timestamp;
        std::string controller_error_content;
        std::string controller_error_repair;
        std::string controller_error_text = "not_queried";
    };

    auto query_runtime_snapshot = [&]() {
        RuntimeSnapshot snapshot;

        {
            std::lock_guard<std::mutex> lock(mtx);

            std::error_code power_ec;
            snapshot.power_state = robot_0.powerState(power_ec);
            if (power_ec) {
                snapshot.power_text = "query_failed:" + power_ec.message();
            } else {
                snapshot.power_text = power_state_to_string(snapshot.power_state);
            }

            std::error_code op_ec;
            snapshot.operation_state = robot_0.operationState(op_ec);
            if (op_ec) {
                snapshot.operation_text = "query_failed:" + op_ec.message();
            } else {
                snapshot.operation_text = operation_state_to_string(snapshot.operation_state);
            }

            std::error_code log_ec;
            auto logs = robot_0.queryControllerLog(1, {rokae::LogInfo::error}, log_ec);
            if (log_ec) {
                snapshot.controller_error_text = "query_failed:" + log_ec.message();
            } else if (logs.empty()) {
                snapshot.controller_error_text = "none";
            } else {
                const auto &latest = logs.front();
                snapshot.controller_error_id = latest.id;
                snapshot.controller_error_timestamp = latest.timestamp;
                snapshot.controller_error_content = latest.content;
                snapshot.controller_error_repair = latest.repair;

                std::ostringstream oss;
                oss << "id=" << latest.id
                    << " ts=" << latest.timestamp
                    << " content=" << latest.content;
                if (!latest.repair.empty()) {
                    oss << " repair=" << latest.repair;
                }
                snapshot.controller_error_text = oss.str();
            }
        }

        return snapshot;
    };

    auto read_joint_state = [&](std::array<double, 7> &q_now) -> bool {
        std::lock_guard<std::mutex> lock(mtx);
        try {
            if (rt_joint_servo_started_) {
                robot_0.updateRobotState(std::chrono::milliseconds(1));
                if (robot_0.getStateData(rokae::RtSupportedFields::jointPos_m, q_now) == 0) {
                    return true;
                }
            }
        } catch (const std::exception &e) {
            std::cerr << "updateRobotState/getStateData failed: " << e.what() << std::endl;
        }

        std::error_code ec;
        const auto q = robot_0.jointPos(ec);
        if (ec) {
            std::cerr << "jointPos failed: " << ec.message() << std::endl;
            return false;
        }

        std::copy_n(q.begin(), arm_dof, q_now.begin());
        return true;
    };

    auto copy_joint_state = [&](const std::array<double, 7> &q_now) {
        for (int i = 0; i < arm_dof; ++i) {
            actJoint[0].joints[i] = q_now[i];
            dc.armOut.left_arm_joints[i] = q_now[i];
        }
        std::memset(dc.armOut.right_arm_joints, 0, sizeof(dc.armOut.right_arm_joints));
        std::memset(dc.armOut.left_arm_cart, 0, sizeof(dc.armOut.left_arm_cart));
        std::memset(dc.armOut.right_arm_cart, 0, sizeof(dc.armOut.right_arm_cart));
        dc.shmArmOut.set(&dc.armOut);
    };

    uint64_t state_read_fail_count = 0;
    uint64_t send_fail_count = 0;
    bool last_servo_ready = false;
    bool last_got_state = true;
    bool have_last_snapshot = false;
    RuntimeSnapshot last_snapshot;
    std::string last_move_exec_text = "init";

    while (is_driver_run_left) {
        timespec cycle_start{};
        clock_gettime(CLOCK_REALTIME, &cycle_start);

        if (rt_switching_.load()) {
            clock_nanosleep(CLOCK_REALTIME, 0, &current_dt, nullptr);
            ++tick;
            continue;
        }

        const bool servo_ready = is_servo_mode_left && rt_joint_servo_started_ && rtCon_;
        const bool v5_active = servo_ready && rt_use_control_loop_v5_;
        const bool v6_active = servo_ready && rt_use_control_loop_v6_;
        std::array<double, 7> q_now{};
        bool got_state = false;
        if (v5_active) {
            got_state = read_joint_state(q_now);
        } else if (v6_active) {
            Data::armStruct arm_out_snapshot{};
            dc.shmArmOut.get(&arm_out_snapshot, true);
            for (int i = 0; i < arm_dof; ++i) {
                q_now[i] = arm_out_snapshot.left_arm_joints[i];
            }
            got_state = true;
        } else {
            got_state = read_joint_state(q_now);
        }
        if (got_state) {
            if (!v6_active) {
                copy_joint_state(q_now);
            }
            if (!servo_ready) {
                if (cmd_joint_value_left.joints.size() != static_cast<size_t>(arm_dof)) {
                    cmd_joint_value_left = rokae::JointPosition(arm_dof, 0.0);
                }
                for (int i = 0; i < arm_dof; ++i) {
                    cmd_joint_value_left.joints[i] = q_now[i];
                }
            }
        }

        Data::armStruct arm_in{};
        rokae::JointPosition cmd(arm_dof, 0.0);
        bool sent_cmd = false;
        std::string send_err;

        // if (servo_ready && !rt_use_control_loop_v3_ && !rt_use_control_loop_v4_) {
        //     dc.shmArmIn.get(&arm_in, true);
        //     for (int i = 0; i < arm_dof; ++i) {
        //         cmd.joints[i] = arm_in.left_arm_joints[i];
        //     }

        //     try {
        //         std::lock_guard<std::mutex> lock(mtx);
        //         rtCon_->sendCommand(cmd);
        //         cmd_joint_value_left = cmd;
        //         sent_cmd = true;
        //     } catch (const std::exception &e) {
        //         send_err = e.what();
        //         std::cerr << "sendCommand(JointPosition) failed in control thread: "
        //                   << send_err << std::endl;
        //     }
        // } 
        
        if (servo_ready && !rt_use_control_loop_v3_ && !rt_use_control_loop_v4_ &&
            !rt_use_control_loop_v5_ && !rt_use_control_loop_v6_) {
            static bool test_pose_inited = false;
            static std::array<double, 7> test_base{};
            static std::array<double, 7> test_pose_a{};
            static std::array<double, 7> test_pose_b{};
            static std::array<double, 7> test_pose_c{};
            static int test_segment = 0;
            static uint64_t test_segment_start_tick = 0;

            constexpr uint64_t kHoldTicks = 100;  // 当前周期是20ms，这里约2秒

            if (!test_pose_inited && got_state) {
                for (int i = 0; i < arm_dof; ++i) {
                    test_base[i] = q_now[i];
                    test_pose_a[i] = q_now[i];
                    test_pose_b[i] = q_now[i];
                    test_pose_c[i] = q_now[i];
                }

                // 只给 J2/J4 很小的测试增量，避免任何“目标过大”的干扰
                test_pose_b[1] += deg2rad(0.5);
                test_pose_b[3] += deg2rad(0.5);

                test_pose_c[1] -= deg2rad(0.5);
                test_pose_c[3] -= deg2rad(0.5);

                test_segment = 0;
                test_segment_start_tick = tick;
                test_pose_inited = true;

                std::cerr << "[V1 internal test] base_deg=" << format_joint_deg_array(test_base)
                          << " pose_b_deg=" << format_joint_deg_array(test_pose_b)
                          << " pose_c_deg=" << format_joint_deg_array(test_pose_c)
                          << std::endl;
            }

            if (test_pose_inited) {
                if (tick - test_segment_start_tick >= kHoldTicks) {
                    test_segment = (test_segment + 1) % 3;
                    test_segment_start_tick = tick;
                    std::cerr << "[V1 internal test] switch segment=" << test_segment
                              << " tick=" << tick << std::endl;
                }

                const std::array<double, 7>* target_ptr = &test_pose_a;
                if (test_segment == 1) {
                    target_ptr = &test_pose_b;
                } else if (test_segment == 2) {
                    target_ptr = &test_pose_c;
                }

                for (int i = 0; i < arm_dof; ++i) {
                    cmd.joints[i] = (*target_ptr)[i];
                }
            } else if (got_state) {
                for (int i = 0; i < arm_dof; ++i) {
                    cmd.joints[i] = q_now[i];
                }
            } else {
                for (int i = 0; i < arm_dof; ++i) {
                    cmd.joints[i] = cmd_joint_value_left.joints[i];
                }
            }

            try {
                std::lock_guard<std::mutex> lock(mtx);
                rtCon_->sendCommand(cmd);
                cmd_joint_value_left = cmd;
                sent_cmd = true;
            } catch (const std::exception &e) {
                send_err = e.what();
                std::cerr << "sendCommand(JointPosition) failed in control thread: "
                          << send_err << std::endl;
            }
        }
        else {
            if (rt_use_control_loop_v6_) {
                for (int i = 0; i < arm_dof; ++i) {
                    arm_in.left_arm_joints[i] = rt_v6_last_callback_cmd_[i].load();
                }
            } else {
                dc.shmArmIn.get(&arm_in, true);
            }
            if (got_state) {
                for (int i = 0; i < arm_dof; ++i) {
                    cmd.joints[i] = q_now[i];
                }
            } else if (cmd_joint_value_left.joints.size() == static_cast<size_t>(arm_dof)) {
                for (int i = 0; i < arm_dof; ++i) {
                    cmd.joints[i] = cmd_joint_value_left.joints[i];
                }
            }
        }

        if (got_state) {
            state_read_fail_count = 0;
        } else {
            ++state_read_fail_count;
        }
        if (send_err.empty()) {
            send_fail_count = 0;
        } else {
            ++send_fail_count;
        }

        std::array<double, 7> target_now{};
        for (int i = 0; i < arm_dof; ++i) {
            target_now[i] = arm_in.left_arm_joints[i];
        }
        const auto v3_callback_cmd_now = load_v3_callback_cmd();
        const uint64_t v3_callback_seq_now = rt_v3_last_callback_seq_.load();
        const auto v4_callback_cmd_now = load_v4_callback_cmd();
        const uint64_t v4_callback_seq_now = rt_v4_last_callback_seq_.load();
        const auto v5_callback_cmd_now = load_v5_callback_cmd();
        const uint64_t v5_callback_seq_now = rt_v5_last_callback_seq_.load();
        const auto v6_callback_cmd_now = load_v6_callback_cmd();
        const uint64_t v6_callback_seq_now = rt_v6_last_callback_seq_.load();

        double max_target_actual_diff_deg = 0.0;
        if (got_state) {
            for (int i = 0; i < arm_dof; ++i) {
                max_target_actual_diff_deg = std::max(
                    max_target_actual_diff_deg,
                    std::abs(rad2deg(target_now[i] - q_now[i])));
            }
        }

        std::string move_exec_text = last_move_exec_text;
        const bool should_query_move_exec =
            servo_ready &&
            ((tick % kDebugEveryCycles) == 0 || !got_state || !send_err.empty());
        if (should_query_move_exec) {
            std::error_code event_ec;
            auto info = robot_0.queryEventInfo(rokae::Event::moveExecution, event_ec);
            if (event_ec) {
                move_exec_text = "query_failed:" + event_ec.message();
            } else if (info.count(rokae::EventInfoKey::MoveExecution::Error)) {
                try {
                    const auto rt_ec = std::any_cast<std::error_code>(
                        info.at(rokae::EventInfoKey::MoveExecution::Error));
                    move_exec_text =
                        std::to_string(rt_ec.value()) + ":" + rt_ec.message();
                    const auto remark_it =
                        info.find(rokae::EventInfoKey::MoveExecution::Remark);
                    if (remark_it != info.end()) {
                        const auto remark = std::any_cast<std::string>(remark_it->second);
                        if (!remark.empty()) {
                            move_exec_text += " remark=" + remark;
                        }
                    }
                } catch (const std::exception &e) {
                    move_exec_text = std::string("parse_failed:") + e.what();
                }
            } else {
                move_exec_text = "no_error_field";
            }
        } else if (!servo_ready) {
            move_exec_text = "not_queried";
        }

        bool edge_event = false;
        std::ostringstream edge_reason;
        auto append_reason = [&](const std::string &reason) {
            if (!edge_event) {
                edge_event = true;
                edge_reason << reason;
            } else {
                edge_reason << "|" << reason;
            }
        };

        if (servo_ready != last_servo_ready) {
            append_reason(servo_ready ? "servo_ready_on" : "servo_ready_off");
        }
        if (got_state != last_got_state) {
            append_reason(got_state ? "state_read_recovered" : "state_read_lost");
        }
        if (!got_state && (state_read_fail_count == 1 || state_read_fail_count % 20 == 0)) {
            append_reason("state_read_fail_x" + std::to_string(state_read_fail_count));
        }
        if (!send_err.empty() && (send_fail_count == 1 || send_fail_count % 20 == 0)) {
            append_reason("send_fail_x" + std::to_string(send_fail_count));
        }
        if (servo_ready && move_exec_text != last_move_exec_text) {
            append_reason("moveExecution_changed");
        }

        if (debug_log.is_open() && (tick % kDebugEveryCycles == 0)) {
            debug_log << "[" << now_string() << "] tick=" << tick
                      << " servo_ready=" << (servo_ready ? 1 : 0)
                      << " got_state=" << (got_state ? 1 : 0)
                      << " sent_cmd=" << (sent_cmd ? 1 : 0)
                      << " state_read_fail_count=" << state_read_fail_count
                      << " send_fail_count=" << send_fail_count
                      << " max_target_actual_diff_deg=" << std::fixed << std::setprecision(4)
                      << max_target_actual_diff_deg << "\n";
            debug_log << "    shm_target_deg=" << format_joint_deg_array(target_now) << "\n";
            debug_log << "    sent_cmd_deg=" << format_joint_deg(cmd.joints.data()) << "\n";
            debug_log << "    v3_callback_cmd_deg=" << format_joint_deg_array(v3_callback_cmd_now)
                      << " seq=" << v3_callback_seq_now << "\n";
            debug_log << "    v4_callback_cmd_deg=" << format_joint_deg_array(v4_callback_cmd_now)
                      << " seq=" << v4_callback_seq_now << "\n";
            debug_log << "    v5_callback_cmd_deg=" << format_joint_deg_array(v5_callback_cmd_now)
                      << " seq=" << v5_callback_seq_now << "\n";
            debug_log << "    v6_callback_cmd_deg=" << format_joint_deg_array(v6_callback_cmd_now)
                      << " seq=" << v6_callback_seq_now << "\n";
            if (got_state) {
                debug_log << "    actual_deg=" << format_joint_deg_array(q_now) << "\n";
            } else {
                debug_log << "    actual_deg=[state_read_failed]" << "\n";
            }
            debug_log << "    moveExecution=" << move_exec_text << "\n";
            if (!send_err.empty()) {
                debug_log << "    send_error=" << send_err << "\n";
            }
            debug_log.flush();
        }

        RuntimeSnapshot snapshot;
        bool snapshot_valid = false;
        if (edge_event) {
            snapshot = query_runtime_snapshot();
            snapshot_valid = true;

            if (!have_last_snapshot ||
                snapshot.power_text != last_snapshot.power_text) {
                append_reason("power=" + snapshot.power_text);
            }
            if (!have_last_snapshot ||
                snapshot.operation_text != last_snapshot.operation_text) {
                append_reason("operation=" + snapshot.operation_text);
            }
            if (!have_last_snapshot ||
                snapshot.controller_error_id != last_snapshot.controller_error_id ||
                snapshot.controller_error_timestamp != last_snapshot.controller_error_timestamp ||
                snapshot.controller_error_content != last_snapshot.controller_error_content) {
                append_reason("controller_error_changed");
            }

            if (debug_log.is_open()) {
                debug_log << "[FAIL_EDGE] [" << now_string() << "] tick=" << tick
                          << " reason=" << edge_reason.str()
                          << " servo_ready=" << (servo_ready ? 1 : 0)
                          << " got_state=" << (got_state ? 1 : 0)
                          << " sent_cmd=" << (sent_cmd ? 1 : 0)
                          << " state_read_fail_count=" << state_read_fail_count
                          << " send_fail_count=" << send_fail_count
                          << " max_target_actual_diff_deg=" << std::fixed << std::setprecision(4)
                          << max_target_actual_diff_deg << "\n";
                debug_log << "    shm_target_deg=" << format_joint_deg_array(target_now) << "\n";
                debug_log << "    sent_cmd_deg=" << format_joint_deg(cmd.joints.data()) << "\n";
                debug_log << "    v3_callback_cmd_deg=" << format_joint_deg_array(v3_callback_cmd_now)
                          << " seq=" << v3_callback_seq_now << "\n";
                debug_log << "    v4_callback_cmd_deg=" << format_joint_deg_array(v4_callback_cmd_now)
                          << " seq=" << v4_callback_seq_now << "\n";
                debug_log << "    v5_callback_cmd_deg=" << format_joint_deg_array(v5_callback_cmd_now)
                          << " seq=" << v5_callback_seq_now << "\n";
                debug_log << "    v6_callback_cmd_deg=" << format_joint_deg_array(v6_callback_cmd_now)
                          << " seq=" << v6_callback_seq_now << "\n";
                if (got_state) {
                    debug_log << "    actual_deg=" << format_joint_deg_array(q_now) << "\n";
                } else {
                    debug_log << "    actual_deg=[state_read_failed]" << "\n";
                }
                debug_log << "    moveExecution=" << move_exec_text << "\n";
                debug_log << "    powerState=" << snapshot.power_text << "\n";
                debug_log << "    operationState=" << snapshot.operation_text << "\n";
                debug_log << "    controllerError=" << snapshot.controller_error_text << "\n";
                if (!send_err.empty()) {
                    debug_log << "    send_error=" << send_err << "\n";
                }
                debug_log.flush();
            }
        }

        if (snapshot_valid) {
            last_snapshot = snapshot;
            have_last_snapshot = true;
        }
        last_servo_ready = servo_ready;
        last_got_state = got_state;
        last_move_exec_text = move_exec_text;

        timespec cycle_end{};
        clock_gettime(CLOCK_REALTIME, &cycle_end);
        timespec elapsed = timespec_sub(cycle_end, cycle_start);

        timespec sleep_time = timespec_sub(current_dt, elapsed);
        if (sleep_time.tv_sec >= 0 && sleep_time.tv_nsec >= 0) {
            clock_nanosleep(CLOCK_REALTIME, 0, &sleep_time, nullptr);
        }

        ++tick;
    }

    if (debug_log.is_open()) {
        debug_log << "# arm rt debug stopped" << std::endl;
        debug_log.close();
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


bool AR5::switchServoMode(bool mode) {
    std::error_code ec;

    try {
        rt_switching_.store(true);
        auto clear_switching = [&]() {
            rt_switching_.store(false);
        };
        auto clear_v3_trace = [this]() {
            rt_v3_last_callback_seq_.store(0);
            for (auto &joint : rt_v3_last_callback_cmd_) {
                joint.store(0.0);
            }
        };
        auto clear_v4_trace = [this]() {
            rt_v4_last_callback_seq_.store(0);
            for (auto &joint : rt_v4_last_callback_cmd_) {
                joint.store(0.0);
            }
        };

        if (mode) {
            if (!clearError()) {
                clear_switching();
                return false;
            }

            // 修改：再次 enable:true 时不要复用旧 RT 会话，先停干净再重建，避免残留状态导致 32006。
            if (rtCon_ || rt_joint_servo_started_ || is_servo_mode_left) {
                is_servo_mode_left = false;
                is_servo_mode_.store(false);
                servo_mode_mask_.store(0);
                mode_ret = 1;
                // rt_use_control_loop_v2_ = false;
                // rt_control_loop_v2_started_ = false;
                // rt_use_follow_position_v3_ = false;
                rt_use_control_loop_v3_ = false;
                rt_control_loop_v3_started_ = false;
                rt_use_control_loop_v4_ = false;
                rt_control_loop_v4_started_ = false;
                rt_v2_callback_seen_.store(false);
                rt_v2_callback_count_.store(0);
                rt_v3_update_count_.store(0);
                rt_v4_update_count_.store(0);
                clear_v3_trace();
                clear_v4_trace();

                try {
                    if (follow_position_v3_) {
                        follow_position_v3_->stop();
                    }
                } catch (...) {
                }
                follow_position_v3_.reset();
                follow_model_v3_.reset();

                if (rtCon_) {
                    try { rtCon_->stopLoop(); } catch (...) {}
                    try { rtCon_->stopMove(); } catch (...) {}
                }
                try {
                    robot_0.stopReceiveRobotState();
                } catch (...) {
                }
                rtCon_.reset();
                rt_joint_servo_started_ = false;
                rt_use_control_loop_fallback_ = false;

                ec.clear();
                robot_0.setMotionControlMode(rokae::MotionControlMode::NrtCommand, ec);
                ec.clear();
            }

            // 修改：重新进入伺服前先把内部状态复位，失败时状态仍保持为非伺服
            is_servo_mode_left = false;
            rt_joint_servo_started_ = false;
            rt_use_control_loop_fallback_ = false;
            // rt_use_control_loop_v2_ = false;
            // rt_control_loop_v2_started_ = false;
            // rt_use_follow_position_v3_ = false;
            rt_use_control_loop_v3_ = false;
            rt_control_loop_v3_started_ = false;
            rt_use_control_loop_v4_ = false;
            rt_control_loop_v4_started_ = false;
            rt_v2_callback_seen_.store(false);
            rt_v2_callback_count_.store(0);
            rt_v3_update_count_.store(0);
            rt_v4_update_count_.store(0);
            clear_v3_trace();
            clear_v4_trace();
            is_servo_mode_.store(false);
            servo_mode_mask_.store(0);
            mode_ret = 1;
            rtCon_.reset();
            follow_position_v3_.reset();
            follow_model_v3_.reset();

            std::cout << "[switchServoMode] stage=setOperateMode(automatic)" << std::endl;
            {
                std::lock_guard<std::mutex> lock(mtx);
                robot_0.setOperateMode(rokae::OperateMode::automatic, ec);
            }
            if (ec) {
                std::cerr << "setOperateMode failed: " << ec.message() << std::endl;
                clear_switching();
                return false;
            }
            ec.clear();

            // 对齐 smoke / 官方 servoj_demo：先切 RtCommand，再上电。
            std::cout << "[switchServoMode] stage=setMotionControlMode(RtCommand)" << std::endl;
            {
                std::lock_guard<std::mutex> lock(mtx);
                robot_0.setMotionControlMode(rokae::MotionControlMode::RtCommand, ec);
            }
            if (ec) {
                std::cerr << "setMotionControlMode(RtCommand) failed: " << ec.message() << std::endl;
                clear_switching();
                return false;
            }
            ec.clear();

            std::cout << "[switchServoMode] stage=setPowerState(true)" << std::endl;
            {
                std::lock_guard<std::mutex> lock(mtx);
                robot_0.setPowerState(true, ec);
            }
            if (ec) {
                std::cerr << "setPowerState failed: " << ec.message() << std::endl;
                clear_switching();
                return false;
            }
            ec.clear();

            robot_0.setRtNetworkTolerance(50, ec);
            if (ec) {
                std::cerr << "setRtNetworkTolerance failed: " << ec.message() << std::endl;
                return false;
            }
            ec.clear();

            std::cout << "[switchServoMode] stage=getRtMotionController" << std::endl;
            {
                std::lock_guard<std::mutex> lock(mtx);
                rtCon_ = robot_0.getRtMotionController().lock();
            }
            if (!rtCon_) {
                std::cerr << "getRtMotionController failed" << std::endl;
                clear_switching();
                return false;
            }

            try {
                std::lock_guard<std::mutex> lock(mtx);
                robot_0.stopReceiveRobotState();
            } catch (...) {
            }

            std::cout << "[switchServoMode] stage=startReceiveRobotState(1ms,jointPos_m)" << std::endl;
            try {
                std::lock_guard<std::mutex> lock(mtx);
                robot_0.startReceiveRobotState(
                    std::chrono::milliseconds(1),
                    {rokae::RtSupportedFields::jointPos_m});
            } catch (const std::exception &e) {
                std::cerr << "startReceiveRobotState failed: " << e.what() << std::endl;
                clear_switching();
                return false;
            }

            std::array<double, 7> q_now{};
            try {
                std::lock_guard<std::mutex> lock(mtx);
                while (robot_0.updateRobotState(std::chrono::steady_clock::duration::zero())) {
                }
                robot_0.updateRobotState(std::chrono::milliseconds(1));
            } catch (const std::exception &e) {
                std::cerr << "updateRobotState before servo start failed: " << e.what() << std::endl;
            }

            // 修改：servo 第一帧必须从当前实际关节起步，不能留成全 0，否则会触发 32006 跳变拒绝。
            int state_ret = -1;
            {
                std::lock_guard<std::mutex> lock(mtx);
                state_ret = robot_0.getStateData(rokae::RtSupportedFields::jointPos_m, q_now);
            }
            if (state_ret != 0) {
                std::array<double, 7> q{};
                {
                    std::lock_guard<std::mutex> lock(mtx);
                    q = robot_0.jointPos(ec);
                }
                if (ec) {
                    std::cerr << "jointPos failed before servo start: " << ec.message() << std::endl;
                    clear_switching();
                    return false;
                }
                std::copy_n(q.begin(), arm_dof, q_now.begin());
            }

            cmd_joint_value_left = rokae::JointPosition(arm_dof, 0.0);
            for (int i = 0; i < arm_dof; ++i) {
                cmd_joint_value_left.joints[i] = q_now[i];
            }

            rt_use_control_loop_fallback_ = false;
            std::cout << "[switchServoMode] stage=setServoJoint T="
                      << servo_period_s_ << " lookahead=" << servo_lookahead_s_
                      << " kp=" << servo_kp_ << std::endl;
            {
                std::lock_guard<std::mutex> lock(mtx);
                rtCon_->setServoJoint(servo_period_s_, servo_lookahead_s_, servo_kp_, ec);
            }
            if (ec) {
                std::cerr << "setServoJoint failed: " << ec.message() << std::endl;
                clear_switching();
                return false;
            }

            std::cout << "[switchServoMode] stage=startMove(jointPosition)" << std::endl;
            try {
                std::lock_guard<std::mutex> lock(mtx);
                rtCon_->startMove(rokae::RtControllerMode::jointPosition);
            } catch (const std::exception &e) {
                std::cerr << "startMove(jointPosition) failed: " << e.what() << std::endl;
                try { rtCon_->stopServoJoint(); } catch (...) {}
                clear_switching();
                return false;
            }

            // 按官方 servoj_demo 风格，startMove 后立刻发送当前关节命令进行 prime。
            // 否则第一拍命令完全依赖控制线程调度，容易在 enable 后出现 RT 流未真正接上的空窗。
            try {
                const auto servo_period = std::chrono::duration<double>(servo_period_s_);
                auto next_prime_tick = std::chrono::steady_clock::now();
                for (int i = 0; i < 3; ++i) {
                    {
                        std::lock_guard<std::mutex> lock(mtx);
                        rtCon_->sendCommand(cmd_joint_value_left);
                    }
                    next_prime_tick += std::chrono::duration_cast<std::chrono::steady_clock::duration>(servo_period);
                    //std::this_thread::sleep_until(next_prime_tick);
                }
            } catch (const std::exception &e) {
                std::cerr << "initial sendCommand(JointPosition) prime failed: "
                          << e.what() << std::endl;
                try { rtCon_->stopMove(); } catch (...) {}
                try { rtCon_->stopServoJoint(); } catch (...) {}
                clear_switching();
                return false;
            }

            // 切入 servo 前同步当前实际关节到 shmArmIn，避免第一帧读到旧值。
            Data::armStruct arm_cmd{};
            for (int i = 0; i < arm_dof; ++i) {
                arm_cmd.left_arm_joints[i] = q_now[i];
            }
            std::memset(arm_cmd.right_arm_joints, 0, sizeof(arm_cmd.right_arm_joints));
            std::memset(arm_cmd.left_arm_cart, 0, sizeof(arm_cmd.left_arm_cart));
            std::memset(arm_cmd.right_arm_cart, 0, sizeof(arm_cmd.right_arm_cart));
            dc.shmArmIn.set(&arm_cmd);

            is_servo_mode_left = true;
            is_servo_mode_.store(true);
            servo_mode_mask_.store(1);
            rt_joint_servo_started_ = true;
            mode_ret = 2;

            clear_switching();
            std::cout << "servo mode enabled" << std::endl;
            return true;
        }

        is_servo_mode_left = false;
        is_servo_mode_.store(false);
        servo_mode_mask_.store(0);
        rt_use_control_loop_fallback_ = false;
        // rt_use_control_loop_v2_ = false;
        // rt_control_loop_v2_started_ = false;
        // rt_use_follow_position_v3_ = false;
        rt_use_control_loop_v3_ = false;
        rt_control_loop_v3_started_ = false;
        rt_use_control_loop_v4_ = false;
        rt_control_loop_v4_started_ = false;
        rt_v2_callback_seen_.store(false);
        rt_v2_callback_count_.store(0);
        rt_v3_update_count_.store(0);
        rt_v4_update_count_.store(0);
        clear_v3_trace();
        clear_v4_trace();

        try {
            if (follow_position_v3_) {
                follow_position_v3_->stop();
            }
        } catch (...) {
        }
        follow_position_v3_.reset();
        follow_model_v3_.reset();

        if (rtCon_) {
            try { rtCon_->stopLoop(); } catch (...) {}
            try { rtCon_->stopMove(); } catch (...) {}
            try { rtCon_->stopServoJoint(); } catch (...) {}
        }


        rt_joint_servo_started_ = false;

        try {
            robot_0.stopReceiveRobotState();
        } catch (...) {
        }

        rtCon_.reset();

        {
            std::lock_guard<std::mutex> lock(mtx);
            robot_0.setMotionControlMode(rokae::MotionControlMode::NrtCommand, ec);
        }
        if (ec) {
            std::cerr << "setMotionControlMode(NrtCommand) failed: " << ec.message() << std::endl;
            clear_switching();
            return false;
        }

        mode_ret = 1;
        clear_switching();
        std::cout << "servo mode disabled" << std::endl;
        return true;

    } catch (const std::exception &e) {
        rt_switching_.store(false);
        std::cerr << "switchServoMode exception: " << e.what() << std::endl;
        return false;
    }
}

bool AR5::switchServoMode_v3(bool mode) {
    std::error_code ec;
    //v3 controlloop
    try {
        if (mode) {

            robot_0.setRtNetworkTolerance(50, ec);
            if (ec) {
                std::cerr << "setRtNetworkTolerance failed: " << ec.message() << std::endl;
                return false;
            }
            ec.clear();

            std::cout << "[switchServoMode_v3] stage=setOperateMode(automatic)" << std::endl;
            robot_0.setOperateMode(rokae::OperateMode::automatic, ec);
            if (ec) {
                std::cerr << "setOperateMode failed: " << ec.message() << std::endl;
                return false;
            }
            ec.clear();

            std::cout << "[switchServoMode_v3] stage=setMotionControlMode(RtCommand)" << std::endl;
            robot_0.setMotionControlMode(rokae::MotionControlMode::RtCommand, ec);
            if (ec) {
                std::cerr << "setMotionControlMode(RtCommand) failed: " << ec.message() << std::endl;
                return false;
            }
            ec.clear();

            std::cout << "[switchServoMode_v3] stage=setPowerState(true)" << std::endl;
            robot_0.setPowerState(true, ec);
            if (ec) {
                std::cerr << "setPowerState failed: " << ec.message() << std::endl;
                return false;
            }
            ec.clear();
             std::cout << "[switchServoMode_v3] stage=getRtMotionController" << std::endl;
            rtCon_ = robot_0.getRtMotionController().lock();
            if (!rtCon_) {
                std::cerr << "getRtMotionController failed" << std::endl;
                return false;
            }
            
            robot_0.startReceiveRobotState(std::chrono::milliseconds(1), {rokae::RtSupportedFields::jointPos_m});
            rt_state_receiving_.store(true);

           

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


            // 定义回调函数
            std::function<rokae::JointPosition()> callback = [&](){
                rokae::JointPosition cmd = {{
                                        cmd_joint_value_left.joints[0], 
                                        cmd_joint_value_left.joints[1],
                                        cmd_joint_value_left.joints[2],
                                        cmd_joint_value_left.joints[3], 
                                        cmd_joint_value_left.joints[4],
                                        cmd_joint_value_left.joints[5],
                                        cmd_joint_value_left.joints[6]}};

                //   if(time > 60) {
                //     std::cout << "60over" <<std::endl;
                //     cmd.setFinished(); // 60秒后结束
                //   }
                return cmd;
            };
            // 设置回调函数
            rtCon_->setControlLoop(callback);


            std::cout << "[switchServoMode_v3] stage=startMove(jointPosition)" << std::endl;
            rtCon_->startMove(rokae::RtControllerMode::jointPosition);
            is_servo_mode_left = true;
            is_servo_mode_.store(true);
           
            rt_joint_servo_started_ = true;
            rt_use_control_loop_v3_ = true;

            std::cout << "servo mode enabled (v3 joint_s_line)" << std::endl;

            // 阻塞loop，开始运动
            rtCon_->startLoop(true);
            std::cout << "控制结束" << std::endl;

            return true;
        }

        is_servo_mode_left = false;
        is_servo_mode_.store(false);
        servo_mode_mask_.store(0);
        rt_joint_servo_started_ = false;
        rt_use_control_loop_v3_ = false;
        if (rtCon_) {
            try { rtCon_->stopMove(); } catch (...) {}
        }
        try {
            robot_0.stopReceiveRobotState();
            rt_state_receiving_.store(false);
        } catch (...) {
            rt_state_receiving_.store(false);
        }
        rtCon_.reset();
        robot_0.setMotionControlMode(rokae::MotionControlMode::Idle, ec);
        std::cout << "servo mode disabled (v3 joint_s_line)" << std::endl;
        return true;
    } catch (const std::exception &e) {
        std::cerr << "switchServoMode_v3 exception: " << e.what() << std::endl;
        return false;
    }
}


bool AR5::switchServoMode_v4(bool mode) {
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

            std::cout << "[switchServoMode_v4] stage=setOperateMode(automatic)" << std::endl;
            robot_0.setOperateMode(rokae::OperateMode::automatic, ec);
            if (ec) {
                std::cerr << "setOperateMode failed: " << ec.message() << std::endl;
                return false;
            }
            ec.clear();

            std::cout << "[switchServoMode_v4] stage=setMotionControlMode(RtCommand)" << std::endl;
            robot_0.setMotionControlMode(rokae::MotionControlMode::RtCommand, ec);
            if (ec) {
                std::cerr << "setMotionControlMode(RtCommand) failed: " << ec.message() << std::endl;
                return false;
            }
            ec.clear();

            std::cout << "[switchServoMode_v4] stage=setPowerState(true)" << std::endl;
            robot_0.setPowerState(true, ec);
            if (ec) {
                std::cerr << "setPowerState failed: " << ec.message() << std::endl;
                return false;
            }
            ec.clear();

            robot_0.startReceiveRobotState(
                std::chrono::milliseconds(1),
                {rokae::RtSupportedFields::jointPos_m});
            rt_state_receiving_.store(true);

            std::cout << "[switchServoMode_v4] stage=getRtMotionController" << std::endl;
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

            rtCon_->setServoJoint(servo_period_s_, servo_lookahead_s_, servo_kp_, ec);
            if (ec) {
                std::cerr << "setServoJoint failed: " << ec.message() << std::endl;
                return false;
            }
            std::cout << "[switchServoMode_v4] stage=startMove(jointPosition)" << std::endl;
            rtCon_->startMove(rokae::RtControllerMode::jointPosition);

            // 可选：立刻 prime 几帧当前关节，避免 startMove 后空窗
            rtCon_->sendCommand(cmd_joint_value_left);

           
            is_servo_mode_left = true;
            is_servo_mode_.store(true);
           
            rt_joint_servo_started_ = true;
            rt_use_control_loop_v4_ = true;


            std::cout << "servo mode enabled (v4 joint_s_line)" << std::endl;
            return true;
        }

        is_servo_mode_left = false;
        is_servo_mode_.store(false);
        servo_mode_mask_.store(0);
        rt_joint_servo_started_ = false;
        rt_use_control_loop_v4_ = false;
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
        std::cout << "servo mode disabled (v4 joint_s_line)" << std::endl;
        return true;
    } catch (const std::exception &e) {
        std::cerr << "switchServoMode_v4 exception: " << e.what() << std::endl;
        return false;
    }
}

// VLA 专用伺服模式：与 switchServoMode_v4 完全同款逻辑（同样复用 rt_use_control_loop_v4_
// 的下发路径，原样把 shmArmIn 透传给 sendCommand），唯一区别是 setServoJoint 使用
// servo_period_vla_s_ / servo_lookahead_vla_s_(40ms / 80ms)，并把控制线程的生效周期
// rt_active_servo_period_s_ 改为 40ms，以匹配 VLA ~33ms 的推理节拍、消除 8ms 下的 30Hz 抖动。
// 启用/禁用都只动 VLA 自己的状态，绝不影响 v4 与 VR。
bool AR5::switchServoMode_VLA(bool mode) {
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
                std::chrono::milliseconds(1),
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

            std::cout << "[switchServoMode_VLA] setServoJoint period=" << servo_period_vla_s_
                      << " lookahead=" << servo_lookahead_vla_s_ << std::endl;
            rtCon_->setServoJoint(servo_period_vla_s_, servo_lookahead_vla_s_, servo_kp_, ec);
            if (ec) {
                std::cerr << "setServoJoint failed: " << ec.message() << std::endl;
                return false;
            }
            std::cout << "[switchServoMode_VLA] stage=startMove(jointPosition)" << std::endl;
            rtCon_->startMove(rokae::RtControllerMode::jointPosition);

            // 立刻 prime 当前关节，避免 startMove 后空窗
            rtCon_->sendCommand(cmd_joint_value_left);

            // 控制线程下发节拍切到 40ms，与 setServoJoint 周期一致
            rt_active_servo_period_s_.store(servo_period_vla_s_);

            is_servo_mode_left = true;
            is_servo_mode_.store(true);

            rt_joint_servo_started_ = true;
            rt_use_control_loop_v4_ = true;  // 复用 v4 的 shmArmIn->sendCommand 透传路径

            std::cout << "servo mode enabled (VLA joint_s_line, " << servo_period_vla_s_ * 1000.0
                      << "ms)" << std::endl;
            return true;
        }

        is_servo_mode_left = false;
        is_servo_mode_.store(false);
        servo_mode_mask_.store(0);
        rt_joint_servo_started_ = false;
        rt_use_control_loop_v4_ = false;
        // 还原控制线程下发节拍为默认 8ms，避免影响后续 v4/VR
        rt_active_servo_period_s_.store(servo_period_s_);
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

// RL 专用伺服模式：暂时和 v4 完全一样(8ms)，独立出来给 RL 调试用，改它不影响 v4 / VLA / VR。
// 每一步都打 [switchServoMode_RL] stage 日志，方便定位卡在哪一步。
bool AR5::switchServoMode_RL(bool mode) {
    std::error_code ec;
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
                std::chrono::milliseconds(1),
                {rokae::RtSupportedFields::jointPos_m});
            rt_state_receiving_.store(true);

            std::cout << "[switchServoMode_RL] stage=getRtMotionController" << std::endl;
            rtCon_ = robot_0.getRtMotionController().lock();
            if (!rtCon_) {
                std::cerr << "[switchServoMode_RL] getRtMotionController failed" << std::endl;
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

            std::cout << "[switchServoMode_RL] setServoJoint period=" << servo_period_s_
                      << " lookahead=" << servo_lookahead_s_ << " (暂同 v4 8ms)" << std::endl;
            rtCon_->setServoJoint(servo_period_s_, servo_lookahead_s_, servo_kp_, ec);
            if (ec) {
                std::cerr << "[switchServoMode_RL] setServoJoint failed: " << ec.message() << std::endl;
                return false;
            }
            std::cout << "[switchServoMode_RL] stage=startMove(jointPosition)" << std::endl;
            rtCon_->startMove(rokae::RtControllerMode::jointPosition);

            // 立刻 prime 当前关节，避免 startMove 后空窗
            rtCon_->sendCommand(cmd_joint_value_left);

            // 控制线程下发节拍 = v4 的 8ms
            rt_active_servo_period_s_.store(servo_period_s_);

            is_servo_mode_left = true;
            is_servo_mode_.store(true);

            rt_joint_servo_started_ = true;
            rt_use_control_loop_v4_ = true;  // 复用 v4 的 shmArmIn->sendCommand 透传路径

            std::cout << "servo mode enabled (RL joint_s_line, " << servo_period_s_ * 1000.0
                      << "ms)" << std::endl;
            return true;
        }

        is_servo_mode_left = false;
        is_servo_mode_.store(false);
        servo_mode_mask_.store(0);
        rt_joint_servo_started_ = false;
        rt_use_control_loop_v4_ = false;
        rt_active_servo_period_s_.store(servo_period_s_);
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
        std::cout << "servo mode disabled (RL joint_s_line)" << std::endl;
        return true;
    } catch (const std::exception &e) {
        std::cerr << "switchServoMode_RL exception: " << e.what() << std::endl;
        return false;
    }
}

bool AR5::switchServoMode_v5(bool mode) {
    std::error_code ec;

    auto clear_v5_trace = [this]() {
        rt_v5_last_callback_seq_.store(0);
        for (auto &joint : rt_v5_last_callback_cmd_) {
            joint.store(0.0);
        }
    };

    auto stop_rt_session = [this, &ec, &clear_v5_trace]() {
        is_servo_mode_left = false;
        is_servo_mode_.store(false);
        servo_mode_mask_.store(0);
        mode_ret = 1;
        rt_v5_servoj_thread_stop_.store(true);
        if (rt_v5_servoj_thread_.joinable()) {
            rt_v5_servoj_thread_.join();
        }
        rt_v5_servoj_thread_running_.store(false);

        try {
            if (follow_position_v3_) {
                follow_position_v3_->stop();
            }
        } catch (...) {
        }
        follow_position_v3_.reset();
        follow_model_v3_.reset();

        if (rtCon_) {
            try { rtCon_->stopLoop(); } catch (...) {}
            try { rtCon_->stopMove(); } catch (...) {}
            try { rtCon_->stopServoJoint(); } catch (...) {}
        }
        try {
            robot_0.stopReceiveRobotState();
        } catch (...) {
        }

        rtCon_.reset();
        rt_joint_servo_started_ = false;
        rt_use_control_loop_fallback_ = false;
        rt_use_control_loop_v3_ = false;
        rt_control_loop_v3_started_ = false;
        rt_use_control_loop_v4_ = false;
        rt_control_loop_v4_started_ = false;
        rt_use_control_loop_v5_ = false;
        rt_control_loop_v5_started_ = false;
        rt_v3_update_count_.store(0);
        rt_v4_update_count_.store(0);
        rt_v5_update_count_.store(0);
        clear_v5_trace();

        ec.clear();
        robot_0.setMotionControlMode(rokae::MotionControlMode::NrtCommand, ec);
        ec.clear();
    };

    try {
        if (mode) {
            if (!clearError()) {
                return false;
            }

            if (rtCon_ || rt_joint_servo_started_ || is_servo_mode_left ||
                rt_control_loop_v3_started_ || rt_control_loop_v4_started_ ||
                rt_control_loop_v5_started_) {
                stop_rt_session();
            }

            is_servo_mode_left = false;
            is_servo_mode_.store(false);
            servo_mode_mask_.store(0);
            mode_ret = 1;
            rt_joint_servo_started_ = false;
            rt_use_control_loop_fallback_ = false;
            rt_use_control_loop_v3_ = false;
            rt_control_loop_v3_started_ = false;
            rt_use_control_loop_v4_ = false;
            rt_control_loop_v4_started_ = false;
            rt_use_control_loop_v5_ = false;
            rt_control_loop_v5_started_ = false;
            rt_v5_servoj_thread_stop_.store(true);
            if (rt_v5_servoj_thread_.joinable()) {
                rt_v5_servoj_thread_.join();
            }
            rt_v5_servoj_thread_running_.store(false);
            rt_v3_update_count_.store(0);
            rt_v4_update_count_.store(0);
            rt_v5_update_count_.store(0);
            clear_v5_trace();

            constexpr unsigned kV5RtNetworkTolerance = 50;
            std::cout << "[switchServoMode_v5] stage=setRtNetworkTolerance("
                      << kV5RtNetworkTolerance << ")" << std::endl;
            robot_0.setRtNetworkTolerance(kV5RtNetworkTolerance, ec);
            if (ec) {
                std::cerr << "setRtNetworkTolerance failed: " << ec.message() << std::endl;
                return false;
            }
            ec.clear();

            std::cout << "[switchServoMode_v5] stage=setOperateMode(automatic)" << std::endl;
            robot_0.setOperateMode(rokae::OperateMode::automatic, ec);
            if (ec) {
                std::cerr << "setOperateMode failed: " << ec.message() << std::endl;
                return false;
            }
            ec.clear();

            std::cout << "[switchServoMode_v5] stage=setMotionControlMode(RtCommand)" << std::endl;
            robot_0.setMotionControlMode(rokae::MotionControlMode::RtCommand, ec);
            if (ec) {
                std::cerr << "setMotionControlMode(RtCommand) failed: " << ec.message() << std::endl;
                return false;
            }
            ec.clear();

            std::cout << "[switchServoMode_v5] stage=setPowerState(true)" << std::endl;
            robot_0.setPowerState(true, ec);
            if (ec) {
                std::cerr << "setPowerState failed: " << ec.message() << std::endl;
                return false;
            }
            ec.clear();

            std::cout << "[switchServoMode_v5] stage=getRtMotionController" << std::endl;
            rtCon_ = robot_0.getRtMotionController().lock();
            if (!rtCon_) {
                std::cerr << "getRtMotionController failed" << std::endl;
                return false;
            }

            try {
                robot_0.stopReceiveRobotState();
            } catch (...) {
            }

            std::cout << "[switchServoMode_v5] stage=startReceiveRobotState(1ms,jointPos_m)" << std::endl;
            robot_0.startReceiveRobotState(
                std::chrono::milliseconds(1),
                {rokae::RtSupportedFields::jointPos_m});

            std::array<double, 7> q_now{};
            try {
                while (robot_0.updateRobotState(std::chrono::steady_clock::duration::zero())) {
                }
                robot_0.updateRobotState(std::chrono::milliseconds(1));
            } catch (const std::exception &e) {
                std::cerr << "updateRobotState before v5 start failed: " << e.what() << std::endl;
            }

            if (robot_0.getStateData(rokae::RtSupportedFields::jointPos_m, q_now) != 0) {
                const auto q = robot_0.jointPos(ec);
                if (ec) {
                    std::cerr << "jointPos failed before v5 start: " << ec.message() << std::endl;
                    return false;
                }
                std::copy_n(q.begin(), arm_dof, q_now.begin());
            }

            cmd_joint_value_left = rokae::JointPosition(arm_dof, 0.0);
            for (int i = 0; i < arm_dof; ++i) {
                cmd_joint_value_left.joints[i] = q_now[i];
                rt_v5_last_callback_cmd_[i].store(q_now[i]);
            }
            rt_v5_last_callback_seq_.store(0);
            rt_v5_servoj_thread_stop_.store(false);
            rt_v5_servoj_thread_running_.store(false);

            Data::armStruct arm_cmd{};
            for (int i = 0; i < arm_dof; ++i) {
                arm_cmd.left_arm_joints[i] = q_now[i];
            }
            std::memset(arm_cmd.right_arm_joints, 0, sizeof(arm_cmd.right_arm_joints));
            std::memset(arm_cmd.left_arm_cart, 0, sizeof(arm_cmd.left_arm_cart));
            std::memset(arm_cmd.right_arm_cart, 0, sizeof(arm_cmd.right_arm_cart));
            dc.shmArmIn.set(&arm_cmd);

            std::cout << "[switchServoMode_v5] stage=setServoJoint T="
                      << servo_period_s_ << " lookahead=" << servo_lookahead_s_
                      << " kp=" << servo_kp_ << std::endl;
            rtCon_->setServoJoint(servo_period_s_, servo_lookahead_s_, servo_kp_, ec);
            if (ec) {
                std::cerr << "setServoJoint failed: " << ec.message() << std::endl;
                return false;
            }
            ec.clear();

            std::cout << "[switchServoMode_v5] stage=startMove(jointPosition)" << std::endl;
            rtCon_->startMove(rokae::RtControllerMode::jointPosition);

            try {
                const auto servo_period = std::chrono::duration<double>(servo_period_s_);
                auto next_prime_tick = std::chrono::steady_clock::now();
                for (int i = 0; i < 3; ++i) {
                    {
                        std::lock_guard<std::mutex> lock(mtx);
                        rtCon_->sendCommand(cmd_joint_value_left);
                    }
                    next_prime_tick += std::chrono::duration_cast<std::chrono::steady_clock::duration>(servo_period);
                    std::this_thread::sleep_until(next_prime_tick);
                }
            } catch (const std::exception &e) {
                std::cerr << "initial sendCommand(JointPosition) prime failed: "
                          << e.what() << std::endl;
                try { rtCon_->stopMove(); } catch (...) {}
                try { rtCon_->stopServoJoint(); } catch (...) {}
                return false;
            }

            is_servo_mode_left = true;
            is_servo_mode_.store(true);
            servo_mode_mask_.store(1);
            rt_joint_servo_started_ = true;
            rt_use_control_loop_v5_ = true;
            rt_control_loop_v5_started_ = true;
            mode_ret = 2;

            rt_v5_servoj_thread_ = std::thread([this]() {
                auto fmt_joint_deg_local = [](const std::array<double, 7> &q) {
                    std::ostringstream oss;
                    oss << "[";
                    for (int i = 0; i < 7; ++i) {
                        oss << std::fixed << std::setprecision(3) << rad2deg(q[i]);
                        if (i + 1 != 7) {
                            oss << ", ";
                        }
                    }
                    oss << "]";
                    return oss.str();
                };

                rt_v5_servoj_thread_running_.store(true);
                sched_param sch{};
                sch.sched_priority = 85;
                pthread_setschedparam(pthread_self(), SCHED_FIFO, &sch);

                cpu_set_t cpuset;
                CPU_ZERO(&cpuset);
                CPU_SET(1, &cpuset);
                pthread_setaffinity_np(pthread_self(), sizeof(cpu_set_t), &cpuset);

                uint64_t tick = 0;
                const auto sleep_dt = std::chrono::duration_cast<std::chrono::nanoseconds>(
                    std::chrono::duration<double>(0.02));
                auto next_tick = std::chrono::steady_clock::now();
                bool have_last_target = false;
                std::array<double, 7> last_target{};
                std::string last_send_err;

                while (!rt_v5_servoj_thread_stop_.load()) {
                    const auto loop_begin = std::chrono::steady_clock::now();
                    Data::armStruct arm_in{};
                    dc.shmArmIn.get(&arm_in, true);
                    dc.shmArmOut.get(&dc.armOut, true);

                    std::array<double, 7> q_target{};
                    std::array<double, 7> q_actual{};
                    for (int i = 0; i < arm_dof; ++i) {
                        q_actual[i] = dc.armOut.left_arm_joints[i];
                    }

                    rokae::JointPosition cmd(arm_dof, 0.0);
                    for (int i = 0; i < arm_dof; ++i) {
                        q_target[i] = arm_in.left_arm_joints[i];
                        cmd.joints[i] = q_target[i];
                    }

                    try {
                        std::lock_guard<std::mutex> lock(mtx);
                        rtCon_->sendCommand(cmd);
                        cmd_joint_value_left = cmd;
                    } catch (const std::exception &e) {
                        const std::string send_err = e.what();
                        std::cerr << "[RT v5 servoj] sendCommand failed: " << send_err << std::endl;
                        if (send_err != last_send_err) {
                            std::cerr << "[RT v5 servoj][EDGE] tick=" << tick
                                      << " send_error_changed"
                                      << " target_deg=" << fmt_joint_deg_local(q_target)
                                      << " actual_deg=" << fmt_joint_deg_local(q_actual)
                                      << std::endl;
                            last_send_err = send_err;
                        }
                    }

                    const uint64_t seq = rt_v5_update_count_.fetch_add(1) + 1;
                    for (int i = 0; i < arm_dof; ++i) {
                        rt_v5_last_callback_cmd_[i].store(cmd.joints[i]);
                    }
                    rt_v5_last_callback_seq_.store(seq);

                    double max_target_step_deg = 0.0;
                    if (have_last_target) {
                        for (int i = 0; i < arm_dof; ++i) {
                            max_target_step_deg = std::max(
                                max_target_step_deg,
                                std::abs(rad2deg(q_target[i] - last_target[i])));
                        }
                    }

                    if (have_last_target && max_target_step_deg > 0.2) {
                        double max_diff_deg = 0.0;
                        for (int i = 0; i < arm_dof; ++i) {
                            max_diff_deg = std::max(
                                max_diff_deg,
                                std::abs(rad2deg(cmd.joints[i] - q_actual[i])));
                        }
                        std::cerr << "[RT v5 servoj][EDGE] tick=" << seq
                                  << " max_target_step_deg=" << max_target_step_deg
                                  << " max_target_actual_diff_deg=" << max_diff_deg
                                  << " target_deg=" << fmt_joint_deg_local(q_target)
                                  << " actual_deg=" << fmt_joint_deg_local(q_actual)
                                  << std::endl;
                    }

                    if (seq % 200 == 0) {
                        double max_diff_deg = 0.0;
                        for (int i = 0; i < arm_dof; ++i) {
                            max_diff_deg = std::max(
                                max_diff_deg,
                                std::abs(rad2deg(cmd.joints[i] - q_actual[i])));
                        }
                        std::cerr << "[RT v5 servoj] tick=" << seq
                                  << " target_deg=" << fmt_joint_deg_local(q_target)
                                  << " actual_deg=" << fmt_joint_deg_local(q_actual)
                                  << " max_target_actual_diff_deg=" << max_diff_deg
                                  << std::endl;
                    }

                    last_target = q_target;
                    have_last_target = true;

                    ++tick;
                    const auto elapsed = std::chrono::steady_clock::now() - loop_begin;
                    if (elapsed > sleep_dt + std::chrono::milliseconds(2)) {
                        std::cerr << "[RT v5 servoj][OVERRUN] tick=" << seq
                                  << " elapsed_ms="
                                  << std::chrono::duration<double, std::milli>(elapsed).count()
                                  << " period_ms="
                                  << std::chrono::duration<double, std::milli>(sleep_dt).count()
                                  << std::endl;
                    }
                    next_tick += sleep_dt;
                    const auto now_after_work = std::chrono::steady_clock::now();
                    if (now_after_work < next_tick) {
                        std::this_thread::sleep_until(next_tick);
                    } else {
                        next_tick = now_after_work;
                    }
                }

                rt_v5_servoj_thread_running_.store(false);
            });

            std::cout << "servo mode enabled (v5 servoj internal sender)" << std::endl;
            return true;
        }

        stop_rt_session();
        std::cout << "servo mode disabled (v5 servoj internal sender)" << std::endl;
        return true;
    } catch (const std::exception &e) {
        std::cerr << "switchServoMode_v5 exception: " << e.what() << std::endl;
        return false;
    }
}

bool AR5::switchServoMode_v6(bool mode) {
    std::error_code ec;

    auto clear_v6_trace = [this]() {
        rt_v6_last_callback_seq_.store(0);
        for (auto &joint : rt_v6_last_callback_cmd_) {
            joint.store(0.0);
        }
    };

    auto stop_rt_session = [this, &ec, &clear_v6_trace]() {
        is_servo_mode_left = false;
        is_servo_mode_.store(false);
        servo_mode_mask_.store(0);
        mode_ret = 1;

        rt_v5_servoj_thread_stop_.store(true);
        if (rt_v5_servoj_thread_.joinable()) {
            rt_v5_servoj_thread_.join();
        }
        rt_v5_servoj_thread_running_.store(false);

        try {
            if (follow_position_v3_) {
                follow_position_v3_->stop();
            }
        } catch (...) {
        }
        follow_position_v3_.reset();
        follow_model_v3_.reset();

        if (rtCon_) {
            try { rtCon_->stopLoop(); } catch (...) {}
            try { rtCon_->stopMove(); } catch (...) {}
            try { rtCon_->stopServoJoint(); } catch (...) {}
        }
        try {
            robot_0.stopReceiveRobotState();
        } catch (...) {
        }

        rtCon_.reset();
        rt_joint_servo_started_ = false;
        rt_use_control_loop_fallback_ = false;
        rt_use_control_loop_v3_ = false;
        rt_control_loop_v3_started_ = false;
        rt_use_control_loop_v4_ = false;
        rt_control_loop_v4_started_ = false;
        rt_use_control_loop_v5_ = false;
        rt_control_loop_v5_started_ = false;
        rt_use_control_loop_v6_ = false;
        rt_control_loop_v6_started_ = false;
        rt_v3_update_count_.store(0);
        rt_v4_update_count_.store(0);
        rt_v5_update_count_.store(0);
        rt_v6_update_count_.store(0);
        clear_v6_trace();

        ec.clear();
        robot_0.setMotionControlMode(rokae::MotionControlMode::NrtCommand, ec);
        ec.clear();
    };

    try {
        rt_switching_.store(true);
        auto clear_switching = [this]() {
            rt_switching_.store(false);
        };

        if (mode) {
            if (!clearError()) {
                clear_switching();
                return false;
            }

            if (rtCon_ || rt_joint_servo_started_ || is_servo_mode_left ||
                rt_control_loop_v3_started_ || rt_control_loop_v4_started_ ||
                rt_control_loop_v5_started_ || rt_control_loop_v6_started_) {
                stop_rt_session();
            }

            is_servo_mode_left = false;
            is_servo_mode_.store(false);
            servo_mode_mask_.store(0);
            mode_ret = 1;
            rt_joint_servo_started_ = false;
            rt_use_control_loop_fallback_ = false;
            rt_use_control_loop_v3_ = false;
            rt_control_loop_v3_started_ = false;
            rt_use_control_loop_v4_ = false;
            rt_control_loop_v4_started_ = false;
            rt_use_control_loop_v5_ = false;
            rt_control_loop_v5_started_ = false;
            rt_use_control_loop_v6_ = false;
            rt_control_loop_v6_started_ = false;
            rt_v5_servoj_thread_stop_.store(true);
            if (rt_v5_servoj_thread_.joinable()) {
                rt_v5_servoj_thread_.join();
            }
            rt_v5_servoj_thread_running_.store(false);
            rt_v3_update_count_.store(0);
            rt_v4_update_count_.store(0);
            rt_v5_update_count_.store(0);
            rt_v6_update_count_.store(0);
            clear_v6_trace();

            constexpr unsigned kV6RtNetworkTolerance = 50;
            std::cout << "[switchServoMode_v6] stage=setRtNetworkTolerance("
                      << kV6RtNetworkTolerance << ")" << std::endl;
            robot_0.setRtNetworkTolerance(kV6RtNetworkTolerance, ec);
            if (ec) {
                std::cerr << "setRtNetworkTolerance failed: " << ec.message() << std::endl;
                clear_switching();
                return false;
            }
            ec.clear();

            std::cout << "[switchServoMode_v6] stage=setOperateMode(automatic)" << std::endl;
            robot_0.setOperateMode(rokae::OperateMode::automatic, ec);
            if (ec) {
                std::cerr << "setOperateMode failed: " << ec.message() << std::endl;
                clear_switching();
                return false;
            }
            ec.clear();

            std::cout << "[switchServoMode_v6] stage=setMotionControlMode(RtCommand)" << std::endl;
            robot_0.setMotionControlMode(rokae::MotionControlMode::RtCommand, ec);
            if (ec) {
                std::cerr << "setMotionControlMode(RtCommand) failed: " << ec.message() << std::endl;
                clear_switching();
                return false;
            }
            ec.clear();

            std::cout << "[switchServoMode_v6] stage=setPowerState(true)" << std::endl;
            robot_0.setPowerState(true, ec);
            if (ec) {
                std::cerr << "setPowerState failed: " << ec.message() << std::endl;
                clear_switching();
                return false;
            }
            ec.clear();

            std::cout << "[switchServoMode_v6] stage=getRtMotionController" << std::endl;
            rtCon_ = robot_0.getRtMotionController().lock();
            if (!rtCon_) {
                std::cerr << "getRtMotionController failed" << std::endl;
                clear_switching();
                return false;
            }

            try {
                robot_0.stopReceiveRobotState();
            } catch (...) {
            }

            std::cout << "[switchServoMode_v6] stage=startReceiveRobotState(1ms,jointPos_m)" << std::endl;
            robot_0.startReceiveRobotState(
                std::chrono::milliseconds(1),
                {rokae::RtSupportedFields::jointPos_m});

            std::array<double, 7> q_now{};
            try {
                while (robot_0.updateRobotState(std::chrono::steady_clock::duration::zero())) {
                }
                robot_0.updateRobotState(std::chrono::milliseconds(1));
            } catch (const std::exception &e) {
                std::cerr << "updateRobotState before v6 start failed: " << e.what() << std::endl;
            }

            if (robot_0.getStateData(rokae::RtSupportedFields::jointPos_m, q_now) != 0) {
                const auto q = robot_0.jointPos(ec);
                if (ec) {
                    std::cerr << "jointPos failed before v6 start: " << ec.message() << std::endl;
                    clear_switching();
                    return false;
                }
                std::copy_n(q.begin(), arm_dof, q_now.begin());
            }

            cmd_joint_value_left = rokae::JointPosition(arm_dof, 0.0);
            Data::armStruct arm_cmd{};
            for (int i = 0; i < arm_dof; ++i) {
                cmd_joint_value_left.joints[i] = q_now[i];
                arm_cmd.left_arm_joints[i] = q_now[i];
                rt_v6_last_callback_cmd_[i].store(q_now[i]);
                actJoint[0].joints[i] = q_now[i];
                dc.armOut.left_arm_joints[i] = q_now[i];
            }
            rt_v6_last_callback_seq_.store(0);
            std::memset(arm_cmd.right_arm_joints, 0, sizeof(arm_cmd.right_arm_joints));
            std::memset(arm_cmd.left_arm_cart, 0, sizeof(arm_cmd.left_arm_cart));
            std::memset(arm_cmd.right_arm_cart, 0, sizeof(arm_cmd.right_arm_cart));
            dc.shmArmIn.set(&arm_cmd);
            std::memset(dc.armOut.right_arm_joints, 0, sizeof(dc.armOut.right_arm_joints));
            std::memset(dc.armOut.left_arm_cart, 0, sizeof(dc.armOut.left_arm_cart));
            std::memset(dc.armOut.right_arm_cart, 0, sizeof(dc.armOut.right_arm_cart));
            dc.shmArmOut.set(&dc.armOut);

            auto last_cmd = std::make_shared<std::array<double, 7>>(q_now);
            auto last_log_actual = std::make_shared<std::array<double, 7>>(q_now);
            auto fmt_joint_deg_local = [](const std::array<double, 7> &q) {
                std::ostringstream oss;
                oss << "[";
                for (int i = 0; i < 7; ++i) {
                    oss << std::fixed << std::setprecision(3) << rad2deg(q[i]);
                    if (i + 1 != 7) {
                        oss << ", ";
                    }
                }
                oss << "]";
                return oss.str();
            };

            std::cout << "[switchServoMode_v6] stage=setControlLoop(jointPosition, sdk 1ms)" << std::endl;
            rtCon_->setControlLoop<rokae::JointPosition>(
                [this, last_cmd, last_log_actual, fmt_joint_deg_local]() mutable {
                    Data::armStruct arm_in{};
                    dc.shmArmIn.get(&arm_in, true);

                    rokae::JointPosition cmd(arm_dof, 0.0);
                    for (int i = 0; i < arm_dof; ++i) {
                        cmd.joints[i] = arm_in.left_arm_joints[i];
                        (*last_cmd)[i] = cmd.joints[i];
                    }

                    std::array<double, 7> q_actual{};
                    bool got_actual = false;
                    try {
                        if (robot_0.getStateData(rokae::RtSupportedFields::jointPos_m, q_actual) == 0) {
                            got_actual = true;
                        }
                    } catch (const std::exception &e) {
                        static std::atomic<uint64_t> state_fail_count{0};
                        const auto fail_count = state_fail_count.fetch_add(1) + 1;
                        if (fail_count == 1 || fail_count % 1000 == 0) {
                            std::cerr << "[RT v6 loop] getStateData failed: "
                                      << e.what() << " count=" << fail_count << std::endl;
                        }
                    }

                    if (got_actual) {
                        for (int i = 0; i < arm_dof; ++i) {
                            (*last_log_actual)[i] = q_actual[i];
                            actJoint[0].joints[i] = q_actual[i];
                            dc.armOut.left_arm_joints[i] = q_actual[i];
                        }
                        std::memset(dc.armOut.right_arm_joints, 0, sizeof(dc.armOut.right_arm_joints));
                        std::memset(dc.armOut.left_arm_cart, 0, sizeof(dc.armOut.left_arm_cart));
                        std::memset(dc.armOut.right_arm_cart, 0, sizeof(dc.armOut.right_arm_cart));
                        dc.shmArmOut.set(&dc.armOut);
                    } else {
                        q_actual = *last_log_actual;
                    }

                    cmd_joint_value_left = cmd;
                    const uint64_t tick = rt_v6_update_count_.fetch_add(1) + 1;
                    for (int i = 0; i < arm_dof; ++i) {
                        rt_v6_last_callback_cmd_[i].store(cmd.joints[i]);
                    }
                    rt_v6_last_callback_seq_.store(tick);

                    if (tick % 1000 == 0) {
                        double max_diff_deg = 0.0;
                        for (int i = 0; i < arm_dof; ++i) {
                            max_diff_deg = std::max(
                                max_diff_deg,
                                std::abs(rad2deg(cmd.joints[i] - q_actual[i])));
                        }
                        std::cerr << "[RT v6 loop] tick=" << tick
                                  << " target_deg=" << fmt_joint_deg_local(*last_cmd)
                                  << " actual_deg=" << fmt_joint_deg_local(q_actual)
                                  << " max_target_actual_diff_deg=" << max_diff_deg
                                  << std::endl;
                    }

                    return cmd;
                },
                0,
                true);

            std::cout << "[switchServoMode_v6] stage=startMove(jointPosition)" << std::endl;
            rtCon_->startMove(rokae::RtControllerMode::jointPosition);

            std::cout << "[switchServoMode_v6] stage=startLoop(false)" << std::endl;
            rtCon_->startLoop(false);

            is_servo_mode_left = true;
            is_servo_mode_.store(true);
            servo_mode_mask_.store(1);
            rt_joint_servo_started_ = true;
            rt_use_control_loop_v6_ = true;
            rt_control_loop_v6_started_ = true;
            mode_ret = 2;

            clear_switching();
            std::cout << "servo mode enabled (v6 sdk control loop)" << std::endl;
            return true;
        }

        stop_rt_session();
        clear_switching();
        std::cout << "servo mode disabled (v6 sdk control loop)" << std::endl;
        return true;
    } catch (const std::exception &e) {
        rt_switching_.store(false);
        std::cerr << "switchServoMode_v6 exception: " << e.what() << std::endl;
        return false;
    }
}

bool AR5::switchServoMode_v7(bool mode) {
    std::error_code ec;

    auto clear_v7_trace = [this]() {
        rt_v4_last_callback_seq_.store(0);
        for (auto &joint : rt_v4_last_callback_cmd_) {
            joint.store(0.0);
        }
    };

    auto stop_rt_session = [this, &ec, &clear_v7_trace]() {
        is_servo_mode_left = false;
        is_servo_mode_.store(false);
        servo_mode_mask_.store(0);
        mode_ret = 1;

        rt_v5_servoj_thread_stop_.store(true);
        if (rt_v5_servoj_thread_.joinable()) {
            rt_v5_servoj_thread_.join();
        }
        rt_v5_servoj_thread_running_.store(false);

        try {
            if (follow_position_v3_) {
                follow_position_v3_->stop();
            }
        } catch (...) {
        }
        follow_position_v3_.reset();
        follow_model_v3_.reset();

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
        rt_joint_servo_started_ = false;
        rt_use_control_loop_fallback_ = false;
        rt_use_control_loop_v3_ = false;
        rt_control_loop_v3_started_ = false;
        rt_use_control_loop_v4_ = false;
        rt_control_loop_v4_started_ = false;
        rt_use_control_loop_v5_ = false;
        rt_control_loop_v5_started_ = false;
        rt_use_control_loop_v6_ = false;
        rt_control_loop_v6_started_ = false;
        rt_use_control_loop_v7_ = false;
        rt_control_loop_v7_started_ = false;
        rt_v3_update_count_.store(0);
        rt_v4_update_count_.store(0);
        rt_v5_update_count_.store(0);
        rt_v6_update_count_.store(0);
        clear_v7_trace();

        ec.clear();
        robot_0.setMotionControlMode(rokae::MotionControlMode::NrtCommand, ec);
        ec.clear();
    };

    try {
        rt_switching_.store(true);
        auto clear_switching = [this]() {
            rt_switching_.store(false);
        };

        if (mode) {
            if (!clearError()) {
                clear_switching();
                return false;
            }

            if (rtCon_ || rt_joint_servo_started_ || is_servo_mode_left ||
                rt_control_loop_v3_started_ || rt_control_loop_v4_started_ ||
                rt_control_loop_v5_started_ || rt_control_loop_v6_started_ ||
                rt_control_loop_v7_started_) {
                stop_rt_session();
            }

            is_servo_mode_left = false;
            is_servo_mode_.store(false);
            servo_mode_mask_.store(0);
            mode_ret = 1;
            rt_joint_servo_started_ = false;
            rt_state_receiving_.store(false);
            rt_use_control_loop_fallback_ = false;
            rt_use_control_loop_v3_ = false;
            rt_control_loop_v3_started_ = false;
            rt_use_control_loop_v4_ = false;
            rt_control_loop_v4_started_ = false;
            rt_use_control_loop_v5_ = false;
            rt_control_loop_v5_started_ = false;
            rt_use_control_loop_v6_ = false;
            rt_control_loop_v6_started_ = false;
            rt_use_control_loop_v7_ = false;
            rt_control_loop_v7_started_ = false;
            rt_v5_servoj_thread_stop_.store(true);
            if (rt_v5_servoj_thread_.joinable()) {
                rt_v5_servoj_thread_.join();
            }
            rt_v5_servoj_thread_running_.store(false);
            rt_v3_update_count_.store(0);
            rt_v4_update_count_.store(0);
            rt_v5_update_count_.store(0);
            rt_v6_update_count_.store(0);
            clear_v7_trace();

            constexpr unsigned kV7RtNetworkTolerance = 50;
            std::cout << "[switchServoMode_v7] stage=setRtNetworkTolerance("
                      << kV7RtNetworkTolerance << ")" << std::endl;
            robot_0.setRtNetworkTolerance(kV7RtNetworkTolerance, ec);
            if (ec) {
                std::cerr << "setRtNetworkTolerance failed: " << ec.message() << std::endl;
                clear_switching();
                return false;
            }
            ec.clear();

            std::cout << "[switchServoMode_v7] stage=setOperateMode(automatic)" << std::endl;
            robot_0.setOperateMode(rokae::OperateMode::automatic, ec);
            if (ec) {
                std::cerr << "setOperateMode failed: " << ec.message() << std::endl;
                clear_switching();
                return false;
            }
            ec.clear();

            std::cout << "[switchServoMode_v7] stage=setMotionControlMode(RtCommand)" << std::endl;
            robot_0.setMotionControlMode(rokae::MotionControlMode::RtCommand, ec);
            if (ec) {
                std::cerr << "setMotionControlMode(RtCommand) failed: " << ec.message() << std::endl;
                clear_switching();
                return false;
            }
            ec.clear();

            std::cout << "[switchServoMode_v7] stage=setPowerState(true)" << std::endl;
            robot_0.setPowerState(true, ec);
            if (ec) {
                std::cerr << "setPowerState failed: " << ec.message() << std::endl;
                clear_switching();
                return false;
            }
            ec.clear();

            std::cout << "[switchServoMode_v7] stage=getRtMotionController" << std::endl;
            rtCon_ = robot_0.getRtMotionController().lock();
            if (!rtCon_) {
                std::cerr << "getRtMotionController failed" << std::endl;
                clear_switching();
                return false;
            }

            try {
                robot_0.stopReceiveRobotState();
            } catch (...) {
            }

            std::cout << "[switchServoMode_v7] stage=startReceiveRobotState(1ms,jointPos_m)" << std::endl;
            robot_0.startReceiveRobotState(
                std::chrono::milliseconds(1),
                {rokae::RtSupportedFields::jointPos_m});

            std::array<double, 7> q_now{};
            try {
                while (robot_0.updateRobotState(std::chrono::steady_clock::duration::zero())) {
                }
                robot_0.updateRobotState(std::chrono::milliseconds(1));
            } catch (const std::exception &e) {
                std::cerr << "updateRobotState before v7 start failed: " << e.what() << std::endl;
            }

            if (robot_0.getStateData(rokae::RtSupportedFields::jointPos_m, q_now) != 0) {
                const auto q = robot_0.jointPos(ec);
                if (ec) {
                    std::cerr << "jointPos failed before v7 start: " << ec.message() << std::endl;
                    clear_switching();
                    return false;
                }
                std::copy_n(q.begin(), arm_dof, q_now.begin());
            }

            cmd_joint_value_left = rokae::JointPosition(arm_dof, 0.0);
            Data::armStruct arm_cmd{};
            for (int i = 0; i < arm_dof; ++i) {
                cmd_joint_value_left.joints[i] = q_now[i];
                arm_cmd.left_arm_joints[i] = q_now[i];
                rt_v4_last_callback_cmd_[i].store(q_now[i]);
                actJoint[0].joints[i] = q_now[i];
                dc.armOut.left_arm_joints[i] = q_now[i];
            }
            rt_v4_last_callback_seq_.store(0);
            std::memset(arm_cmd.right_arm_joints, 0, sizeof(arm_cmd.right_arm_joints));
            std::memset(arm_cmd.left_arm_cart, 0, sizeof(arm_cmd.left_arm_cart));
            std::memset(arm_cmd.right_arm_cart, 0, sizeof(arm_cmd.right_arm_cart));
            dc.shmArmIn.set(&arm_cmd);
            std::memset(dc.armOut.right_arm_joints, 0, sizeof(dc.armOut.right_arm_joints));
            std::memset(dc.armOut.left_arm_cart, 0, sizeof(dc.armOut.left_arm_cart));
            std::memset(dc.armOut.right_arm_cart, 0, sizeof(dc.armOut.right_arm_cart));
            dc.shmArmOut.set(&dc.armOut);

            follow_model_v3_.reset();
            std::cout << "[switchServoMode_v7] stage=FollowPosition.construct(robot_0, ik_model_)" << std::endl;
            follow_position_v3_ =
                std::make_unique<rokae::FollowPosition<7>>(robot_0, ik_model_);
            std::cout << "[switchServoMode_v7] stage=FollowPosition.setScale(1.0)" << std::endl;
            follow_position_v3_->setScale(1.0);

            std::cout << "[switchServoMode_v7] stage=FollowPosition.start(current_joint)" << std::endl;
            follow_position_v3_->start(q_now);
            std::cout << "[switchServoMode_v7] stage=FollowPosition.start(done)" << std::endl;

            is_servo_mode_left = true;
            is_servo_mode_.store(true);
            servo_mode_mask_.store(1);
            rt_joint_servo_started_ = true;
            rt_use_control_loop_v7_ = true;
            rt_control_loop_v7_started_ = true;
            rt_state_receiving_.store(true);
            mode_ret = 2;

            clear_switching();
            std::cout << "servo mode enabled (v7 FollowPosition)" << std::endl;
            return true;
        }

        stop_rt_session();
        clear_switching();
        std::cout << "servo mode disabled (v7 FollowPosition)" << std::endl;
        return true;
    } catch (const std::exception &e) {
        rt_switching_.store(false);
        std::cerr << "switchServoMode_v7 exception: " << e.what() << std::endl;
        return false;
    }
}

bool AR5::setJoint_left(const std::vector<float> &JointPos, bool block) {
    if (JointPos.size() != static_cast<size_t>(arm_dof)) {
        std::cerr << "setJoint_left expects " << arm_dof
                  << " joints, got " << JointPos.size() << std::endl;
        return false;
    }

    auto max_abs_diff = [](const std::array<double, 7> &a,
                           const std::array<double, 7> &b) -> double {
        double diff = 0.0;
        for (size_t i = 0; i < a.size(); ++i) {
            diff = std::max(diff, std::abs(a[i] - b[i]));
        }
        return diff;
    };

    std::error_code ec;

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

bool AR5::calcFkLeft(
    const std::array<double, 7> &joints,
    rokae::CartesianPosition &pose,
    int &solver_code,
    std::string &message,
    long long *fk_lock_wait_us,
    long long *fk_model_calc_us) {
    if (fk_lock_wait_us != nullptr) {
        *fk_lock_wait_us = 0;
    }
    if (fk_model_calc_us != nullptr) {
        *fk_model_calc_us = 0;
    }

    solver_code = -999;
    message.clear();

    try {
        std::error_code fk_ec;
        const auto model_calc_begin = std::chrono::steady_clock::now();
        pose = ik_model_.calcFk(joints, fk_ec);
        if (fk_model_calc_us != nullptr) {
            *fk_model_calc_us = std::chrono::duration_cast<std::chrono::microseconds>(
                std::chrono::steady_clock::now() - model_calc_begin).count();
        }
        if (fk_ec) {
            solver_code = fk_ec.value();
            message = std::string("official calcFk failed: ") + fk_ec.message();
            return false;
        }

        solver_code = 0;
        message = "official calcFk success";
        return true;
    } catch (const std::exception &e) {
        solver_code = -1000;
        message = std::string("official FK exception: ") + e.what();
        return false;
    }
}

float AR5::calCartesionDistances(
    const std::vector<float> &currentLeft,
    const std::vector<float> &desiredLeft
    ){

    if (currentLeft.size() != 3){
        throw std::invalid_argument("Current Cartesian positions must have 3 elements (x,y,z)");
    }
    //计算左臂
    float leftDist = 0.0f;
    for (size_t i = 0; i < 3; ++i) {
        leftDist += std::pow(currentLeft[i] - desiredLeft[i],2);
    }
    leftDist = std::sqrt(leftDist);

    return leftDist;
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


bool AR5::setJointServo(double *JPos_left, double *JPos_right) {
    (void)JPos_right;

    if (JPos_left == nullptr) {
        std::cerr << "setJointServo: JPos_left is null" << std::endl;
        return false;
    }

    if (!rt_joint_servo_started_ || !rtCon_) {
        std::cerr << "setJointServo: RT servo is not started" << std::endl;
        return false;
    }

    if (rt_use_control_loop_v3_ || rt_use_control_loop_v4_) {
        rokae::JointPosition cmd(arm_dof, 0.0);
        for (int i = 0; i < arm_dof; ++i) {
            cmd.joints[i] = JPos_left[i];
        }
        cmd_joint_value_left = cmd;
        return true;
    }

    if (rt_use_control_loop_v7_) {
        std::array<double, 7> target{};
        for (int i = 0; i < arm_dof; ++i) {
            target[i] = JPos_left[i];
        }

        rokae::JointPosition cmd(arm_dof, 0.0);
        for (int i = 0; i < arm_dof; ++i) {
            cmd.joints[i] = target[i];
            rt_v4_last_callback_cmd_[i].store(target[i]);
        }
        rt_v4_last_callback_seq_.fetch_add(1);
        cmd_joint_value_left = cmd;

        try {
            if (follow_position_v3_) {
                std::lock_guard<std::mutex> lock(mtx);
                follow_position_v3_->update(target);
            }
            return true;
        } catch (const std::exception &e) {
            std::cerr << "FollowPosition.update failed: " << e.what() << std::endl;
            return false;
        }
    }

    try {
        rokae::JointPosition cmd(arm_dof, 0.0);
        for (int i = 0; i < arm_dof; ++i) {
            cmd.joints[i] = JPos_left[i];
        }

        rtCon_->sendCommand(cmd);
        cmd_joint_value_left = cmd;
        return true;
    } catch (const std::exception &e) {
        std::cerr << "sendCommand(JointPosition) failed: " << e.what() << std::endl;
        return false;
    }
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
