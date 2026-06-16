#include "system.h"

QWheelSystem::QWheelSystem()
    : manager()
{
}

QWheelSystem::~QWheelSystem()
{
}

bool QWheelSystem::init(QWheel::outputStruct &out)
{
    try
    {
        out.sys.ctrl_mode = -1;
        out.sys.running_mode = 3;
        manager.init();
        // TODO 从yaml里面加载信息
        // 实例化各个模块
        init_success = true;
        std::cout << "[System]: ✅  系统初始化完成！！！" << std::endl;
        return true;
    }
    catch (const std::exception &e)
    {
        init_success = false;
        std::cerr << "[System]: 系统初始化失败！！！" << e.what() << '\n';
        return false;
    }
}

void QWheelSystem::step(QWheel::inputStruct in, QWheel::outputStruct &out)
{
    try
    {
        if (init_success)
        {
            // dc_in = in;
            manager.step(in, out);
            // std::memcpy(dc_out.rob.arm_joints_left, dc_in.arm.arm_joints_left, 7 * sizeof(double));
            // std::memcpy(dc_out.rob.arm_joints_right, dc_in.arm.arm_joints_right, 7 * sizeof(double));
            // std::memcpy(dc_out.rob.arm_pose_left, dc_in.arm.arm_pose_left, 6 * sizeof(double));
            // std::memcpy(dc_out.rob.arm_pose_right, dc_in.arm.arm_pose_right, 6 * sizeof(double));
            std::memcpy(out.rob.arm_joints_left, in.arm.arm_joints_left, 7 * sizeof(double));
            std::memcpy(out.rob.arm_joints_right, in.arm.arm_joints_right, 7 * sizeof(double));
            std::memcpy(out.rob.arm_pose_left, in.arm.arm_pose_left, 6 * sizeof(double));
            std::memcpy(out.rob.arm_pose_right, in.arm.arm_pose_right, 6 * sizeof(double));
            std::memcpy(out.rob.arm_pose_quat_left, in.arm.arm_pose_quat_left, 7 * sizeof(double));
            std::memcpy(out.rob.arm_pose_quat_right, in.arm.arm_pose_quat_right, 7 * sizeof(double));
            out.sys.error_list.clear();
        }
        else
        {
            throw QwheelErrorCode::QwheelError(QwheelErrorCode::ARM_DISCONNECT);
        }
    }
    catch (const std::exception &e)
    {
        std::cerr << e.what() << '\n';
    }
}
