#pragma once
#include "string"
#include <vector>
#include <unordered_map>
#include <unordered_set>

namespace QWheel
{
    using namespace std;

    //================传入================
    struct armInfoStruct
    {
        bool online;
        std::unordered_set<int> error_code;
        bool enable;
        double arm_joints_left[7];
        double arm_joints_right[7];
        double arm_pose_left[7];
        double arm_pose_right[7];
        double arm_pose_quat_left[7];
        double arm_pose_quat_right[7];
    };
    struct chassisInfoStruct
    {
        bool online;
        int error_code;
        double speed[3]; // 底盘当前速度 [0]:角速度 [1]:线速度x [2]:线速度y
        double pose[3];
        string cur_task;
        int ctrl_mode;
        int battery;
    };
    struct gripperInfoStruct
    {
        bool online[2];
        int error_code[2];
        bool gripper_left, gripper_right;
        double gripper_pose_left, gripper_pose_right;
    };
    struct visionInfoStruct
    {
        bool online;
        int error_code;
    };
    struct CameraStruct
    {
        bool online[3];
        int error_code;
    };
    struct ioInfo
    {
        bool online;
        bool digital_input[7];
        bool digital_output[7];
        int group_input[5];
        int group_output[5];
        double analog_input[7];
        double analog_output[7];
    };
    struct taskInfoStruct
    {
        bool online;
        int current_state; // 1:运行 2:暂停 3:停止
        int current_step;
        bool task_running;
        string current_task;
    };

    // 控制命令
    struct remoteCtrlStruct
    {
        bool online;
        std::string frame_id;
        std::vector<float> data;
    };
    // 控制命令
    struct bridgeCtrlStruct
    {
        bool online;
        int error_code;
        int ctrl_mode;    // 1:手动 2:自动
        int running_mode; // 1:启动 2:暂停 3:停止 4:复位
        bool enable;      // 使能
        int step;
        bool gripper_ctrl[2];
        double vx, vy;                                // 外部传入底盘移动期望值
        double waist[2];                              // 腰部移动期望值，0:俯仰 1:升降
        double arm_left_joint[7], arm_right_joint[7]; // 手臂移动关节期望值
        double arm_left_cart[7], arm_right_cart[7];   // 手臂移动笛卡尔期望值
        int arm_mode;                                // 0：joint 1：cart
        double gripper[2];                            // 夹爪控制
        bool homing;
    };

    //================传出================
    struct robotInfoStruct
    {
        // arm
        double arm_pose_left[6];
        double arm_pose_left_exp[6];
        double arm_pose_right[6];
        double arm_pose_right_exp[6];
        
        double arm_pose_quat_left[7];
        double arm_pose_quat_left_exp[7];
        double arm_pose_quat_right[7];
        double arm_pose_quat_right_exp[7];


        double arm_joints_left[7];
        double arm_joints_left_exp[7];
        double arm_joints_right[7];
        double arm_joints_right_exp[7];
        double gripper_pose_left[7];
        double gripper_pose_left_exp[7];
        double gripper_pose_right[7];
        double gripper_pose_right_exp[7];

        // gripper
        double gripper_pose[2];     // 夹爪开合实际值 0:左 1:右
        double gripper_pose_exp[2]; // 夹爪开合期望值 0:左 1:右

        // chassis
        double vx_exp, vy_exp; // 下发给底盘的线速度和角速度 期望值
        double x, y, rz;
        // waist
        double waist_pose[2];         // 腰部关节实际值 0:俯仰(有效值：0～60.0) 1:升降（有效值:0~400.0）
        double waist_pose_exp[2];     // 腰部关节期望值  0:俯仰(有效值：0～60.0) 1:升降（有效值:0~400.0）
        double waist_velocity[2];     // 腰部关节速度实际值 0:俯仰（单位:degree/s） 1:升降(单位：rpm)
        double waist_velocity_exp[2]; // 腰部关节速度期望值 0:俯仰（单位:degree/s） 1:升降(单位：rpm)

        // head
        double head_pose[3];
        double head_pose_exp[3];
        double head_joints[3];
        double head_joints_exp[3];
        // io
    };

    struct sysInfoStruct
    {
        int step;
        char plan_name[16];
        string msg;
        int running_mode;      // 1:启动 2:暂停 3:停止 //系统运行状态 task+自身
        int task_running_mode; // 1:启动 2:暂停 3:停止 //发布给task使用告知task切换运行状态
        int ctrl_mode;         // 1:手动 2:自动
        int error_code;
        bool enable;
        std::unordered_map<int, std::string> error_list;
    };

    //===============最终封装===============
    struct inputStruct
    {
        chassisInfoStruct chassis;
        armInfoStruct arm;
        gripperInfoStruct gripper;
        visionInfoStruct vision;
        bridgeCtrlStruct bridge;
        ioInfo io;
        taskInfoStruct task;
        remoteCtrlStruct remote;
        CameraStruct camera;
    };

    struct outputStruct
    {
        robotInfoStruct rob;
        sysInfoStruct sys;
    };

}