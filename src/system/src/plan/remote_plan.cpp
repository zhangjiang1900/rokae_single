#include "remote_plan.h"

namespace Plan
{
    RemotePlanClass::RemotePlanClass()
        : PlanBaseClass()
    {
    }

    RemotePlanClass::~RemotePlanClass()
    {
    }

    bool RemotePlanClass::hey(const QWheel::inputStruct &inRef, QWheel::outputStruct &outRef)
    {
        PlanBaseClass::hey(inRef, outRef);
        quitFlag = false;
        _state = 0;
        // 处理VR复位请求
        try
        {

            std::cout << "准备切换到remote模式 hey" << std::endl;
            hey_first_ = false;
            left_back_home = true;
            right_back_home = true;
            // =======================================================================================================================
            // 各模块切换至实时控制
            // =======================================================================================================================
            // 更新手臂位姿
            dc.shmArmOut.get(&dc.armOut); // 获取手臂当前位置
            memcpy(outRef.rob.arm_joints_left_exp, dc.armOut.left_arm_joints, sizeof(dc.armOut.left_arm_joints));
            memcpy(outRef.rob.arm_joints_right_exp, dc.armOut.right_arm_joints, sizeof(dc.armOut.right_arm_joints));
            memcpy(&dc.armIn.left_arm_joints, dc.armOut.left_arm_joints, sizeof(dc.armOut.left_arm_joints));
            memcpy(&dc.armIn.right_arm_joints, dc.armOut.right_arm_joints, sizeof(dc.armOut.left_arm_joints));

            memcpy(start_pos[0], dc.armOut.left_arm_joints, sizeof(dc.armOut.left_arm_joints));
            memcpy(start_pos[1], dc.armOut.right_arm_joints, sizeof(dc.armOut.right_arm_joints));

            dc.shmArmIn.set(&dc.armIn);
            // 更新腰部位置
            dc.shmWaistOut.get(&dc.waistOut);                                                      // 获取手臂当前位置
            memcpy(outRef.rob.waist_pose, dc.waistOut.position, sizeof(dc.waistOut.position));     // 更新 位置输出实际值
            memcpy(outRef.rob.waist_pose_exp, dc.waistOut.position, sizeof(dc.waistOut.position)); // 更新 位置输出期望值
            memcpy(dc.waistIn.position, dc.waistOut.position, sizeof(dc.waistOut.position));       // 更新 共享内存位置信息
            dc.waistOut.velocity[0] = 0;
            dc.waistOut.velocity[1] = 0;
            memcpy(outRef.rob.waist_velocity, dc.waistOut.velocity, sizeof(dc.waistOut.velocity));     // 更新 速度输出实际值
            memcpy(outRef.rob.waist_velocity_exp, dc.waistOut.velocity, sizeof(dc.waistOut.velocity)); // 更新 速度输出期望值
            memcpy(dc.waistIn.velocity, dc.waistOut.velocity, sizeof(dc.waistOut.velocity));           // 更新共享 内存速度信息
            dc.shmWaistIn.set(&dc.waistIn);                                                            // 写入共享内存
            // 更新夹爪位置
            dc.shmGripperOut.get(&dc.gripperOut);                                                           // 获取夹爪实际值 0:左 1:右
            memcpy(outRef.rob.gripper_pose_exp, dc.gripperOut.gripper, sizeof(dc.gripperOut.gripper));      // 更新 夹爪实际值 0:左 1:右
            memcpy(dc.gripperIn.gripper, outRef.rob.gripper_pose_exp, sizeof(outRef.rob.gripper_pose_exp)); // 更新 共享内存位置信息
            dc.shmGripperIn.set(&dc.gripperIn);
        }
        catch (const std::exception &e)
        {
            std::cerr << e.what() << '\n';
            return false;
        }
        return true;
    };

    bool RemotePlanClass::run(const QWheel::inputStruct &inRef, QWheel::outputStruct &outRef)
    {
        // *****************************************************************************************************************************************
        // *****************************************************************************************************************************************
        // 获取当前值
        dc.shmArmOut.get(&dc.armOut);         // 获取手臂当前位置
        // dc.shmWaistOut.get(&dc.waistOut);     // 获取腰部当前值   0:俯仰 1:升降
        // dc.shmGripperOut.get(&dc.gripperOut); // 获取夹爪当前值   0:左 1:右
        // 更新out实际值
        memcpy(outRef.rob.arm_joints_left, dc.armOut.left_arm_joints, sizeof(dc.armOut.left_arm_joints));    // 更新左臂当前位置
        memcpy(outRef.rob.arm_joints_right, dc.armOut.right_arm_joints, sizeof(dc.armOut.right_arm_joints)); // 更新右臂当前位置
        // memcpy(outRef.rob.waist_pose, dc.waistOut.position, sizeof(dc.waistOut.position));                   // 获取腰部当前值 0:俯仰(有效值：0～60.0) 1:升降（有效值:0~400.0）
        // memcpy(outRef.rob.waist_velocity, dc.waistOut.velocity, sizeof(dc.waistOut.velocity));               // 更新腰部速度 0:俯仰（单位:degree/s） 1:升降(单位：rpm)
        // memcpy(outRef.rob.gripper_pose, dc.gripperOut.gripper, sizeof(dc.gripperOut.gripper));               // 更新夹爪位置 0:左 1:右
        // 判断左右臂是否都在原位（所有关节均在范围内）
        left_arm_at_home = true;  // 左臂所有关节是否在原位
        right_arm_at_home = true; // 右臂所有关节是否在原位
        for (int i = 0; i < 7; ++i)
        {
            double diffL = std::abs(init_joint[0][i] - dc.armOut.left_arm_joints[i]);
            double diffR = std::abs(init_joint[1][i] - dc.armOut.right_arm_joints[i]);
            if (diffL >= EPSILON)
                left_arm_at_home = false;
            if (diffR >= EPSILON)
                right_arm_at_home = false;
        }
        if (first_)
        {
            first_ = false;
            // 腰部使用当前值
            // outRef.rob.waist_pose_exp[0] = dc.waistOut.position[0];
            // outRef.rob.waist_pose_exp[1] = dc.waistOut.position[1];
            //memcpy(&dc.waistIn.position, outRef.rob.waist_pose_exp, sizeof(outRef.rob.waist_pose_exp)); // 将期望值压入共享内存
            //dc.shmWaistIn.set(&dc.waistIn);
            // 首次进入回初始位姿
            std::cout << "进入 remote模式 run" << std::endl;
            dc.shmArmOut.get(&dc.armOut);                                                                      // 获取手臂当前位置
            memcpy(dc.armIn.left_arm_joints, dc.armOut.left_arm_joints, sizeof(dc.armOut.left_arm_joints));    // 更新左臂当前位置
            memcpy(dc.armIn.right_arm_joints, dc.armOut.right_arm_joints, sizeof(dc.armOut.right_arm_joints)); // 更新右臂当前位置
            // 设置滤波系数
            for (int i = 0; i < 7; ++i)
            {
                lowpass_filter_left[i].init(dc.armOut.left_arm_joints[i]);
                lowpass_filter_right[i].init(dc.armOut.right_arm_joints[i]);
                lowpass_filter_left[i].set_alpha(0.9);
                lowpass_filter_right[i].set_alpha(0.9);
                lowpass_filter_left[i].set_cur_delta(deg2rad(15));
                lowpass_filter_right[i].set_cur_delta(deg2rad(15));

            }

            lowpass_filter_left[0].set_max_delta(deg2rad(0.9)); // 单独设置0轴
            lowpass_filter_left[1].set_max_delta(deg2rad(0.9)); // 单独设置1轴
            lowpass_filter_left[2].set_max_delta(deg2rad(0.9)); // 单独设置2轴
            lowpass_filter_left[3].set_max_delta(deg2rad(0.9)); // 单独设置3轴
            lowpass_filter_left[4].set_max_delta(deg2rad(0.9)); // 单独设置4轴
            lowpass_filter_left[5].set_max_delta(deg2rad(0.9)); // 单独设置5轴
            lowpass_filter_left[6].set_max_delta(deg2rad(0.9)); // 单独设置6轴

            lowpass_filter_right[0].set_max_delta(deg2rad(0.9)); // 单独设置0轴
            lowpass_filter_right[1].set_max_delta(deg2rad(0.9)); // 单独设置1轴
            lowpass_filter_right[2].set_max_delta(deg2rad(0.9)); // 单独设置2轴
            lowpass_filter_right[3].set_max_delta(deg2rad(0.9)); // 单独设置3轴
            lowpass_filter_right[4].set_max_delta(deg2rad(0.9)); // 单独设置4轴
            lowpass_filter_right[5].set_max_delta(deg2rad(0.9)); // 单独设置5轴
            lowpass_filter_right[6].set_max_delta(deg2rad(0.9)); // 单独设置6轴
        }
        if (inRef.remote.online)
        {
            // std::cout << "------------------------------------------------------------------------------------:" << std::endl;
            vr_handler_.processRawData(inRef.remote.data, left_remote_cmd_, right_remote_cmd_);
            bool left_arm_at_home = true;  // 左臂所有关节是否在原位
            bool right_arm_at_home = true; // 右臂所有关节是否在原位
            for (int i = 0; i < 7; ++i)
            {
                double diffL = std::abs(init_joint[0][i] - dc.armOut.left_arm_joints[i]);
                double diffR = std::abs(init_joint[1][i] - dc.armOut.right_arm_joints[i]);
                // 只要有一个关节不在原位，就标记对应手臂不在原位
                if (diffL >= EPSILON)
                    left_arm_at_home = false;
                if (diffR >= EPSILON)
                    right_arm_at_home = false;
            }

            // 判断回原位请求
            if (left_remote_cmd_.init_flag == true)
            {
                left_back_home = true;
            }
            if (right_remote_cmd_.init_flag == true)
            {
                right_back_home = true;
            }

            // 执行左臂回原位，到原位之后才进行逆解
            if (left_back_home == true)
            {
                std::cout << "左臂自动回原位中!!!" << std::endl;
                qm.resetCache(1, 0);
                for (int i = 0; i < 7; ++i)
                {
                    lowpass_filter_left[i].init(dc.armOut.left_arm_joints[i]);
                    lowpass_filter_left[i].set_max_delta(deg2rad(0.7)); // 单独设置0轴
                    lowpass_filter_left[i].set_cur_delta(deg2rad(15)); // 单独设置0轴
                }
                
                if (left_arm_at_home)
                {
                    std::cout << "--------------左臂回原位成功-----------" << std::endl;
                    left_back_home = false;
                    memcpy(joints_cache_left, dc.armOut.left_arm_joints, sizeof(dc.armOut.left_arm_joints));
                    memcpy(joints_left_exp, dc.armOut.left_arm_joints, sizeof(dc.armOut.left_arm_joints));

                    lowpass_filter_left[0].set_max_delta(deg2rad(0.7)); // 单独设置0轴
                    lowpass_filter_left[1].set_max_delta(deg2rad(0.7)); // 单独设置1轴
                    lowpass_filter_left[2].set_max_delta(deg2rad(0.7)); // 单独设置2轴
                    lowpass_filter_left[3].set_max_delta(deg2rad(0.7)); // 单独设置3轴
                    lowpass_filter_left[4].set_max_delta(deg2rad(0.9)); // 单独设置4轴
                    lowpass_filter_left[5].set_max_delta(deg2rad(0.9)); // 单独设置5轴
                    lowpass_filter_left[6].set_max_delta(deg2rad(0.9)); // 单独设置6轴
                  
                        lowpass_filter_left[0].set_cur_delta(deg2rad(15));
                        lowpass_filter_left[1].set_cur_delta(deg2rad(15));
                        lowpass_filter_left[2].set_cur_delta(deg2rad(15));
                        lowpass_filter_left[3].set_cur_delta(deg2rad(15));
                        lowpass_filter_left[4].set_cur_delta(deg2rad(40));
                        lowpass_filter_left[5].set_cur_delta(deg2rad(40));
                        lowpass_filter_left[6].set_cur_delta(deg2rad(40));
                    
                }
                else
                {
                    memcpy(&outRef.rob.arm_joints_left_exp, init_joint[0], sizeof(init_joint[0]));
                }
            }
            else
            {
                // 振荡器测试用
                // outRef.rob.arm_joints_left_exp[0] = oscillator[0].get(init_joint[0][0], deg2rad(10), deg2rad(10), deg2rad(0.4));
                // outRef.rob.arm_joints_left_exp[1] = oscillator[1].get(init_joint[0][1], deg2rad(10), deg2rad(30),deg2rad(0.4));
                // outRef.rob.arm_joints_left_exp[2] = oscillator[2].get(init_joint[0][2], deg2rad(20), deg2rad(20),deg2rad(0.4));
                // outRef.rob.arm_joints_left_exp[3] = oscillator[3].get(init_joint[0][3], deg2rad(-10), deg2rad(20), deg2rad(0.5));
                // outRef.rob.arm_joints_left_exp[4] = oscillator[4].get(init_joint[0][4], deg2rad(20), deg2rad(20), deg2rad(0.8));
                // outRef.rob.arm_joints_left_exp[5] = oscillator[5].get(init_joint[0][5], deg2rad(30), deg2rad(30), deg2rad(0.8));
                // outRef.rob.arm_joints_left_exp[6] = oscillator[6].get(init_joint[0][6], deg2rad(20), deg2rad(20), deg2rad(0.8));
                // std::cout << "outRef.rob.arm_joints_left_exp[0]: " << outRef.rob.arm_joints_left_exp[0] << std::endl;
                // memcpy(&dc.armIn.left_arm_joints, outRef.rob.arm_joints_left_exp, sizeof(outRef.rob.arm_joints_left_exp));

                // memcpy(vr_delta_pose_left, inRef.remote.left_pos, sizeof(vr_delta_pose_left)); // 更新vr

                if (left_remote_cmd_.action_flag == 1)
                {
                    // memcpy(vr_delta_pose_left, left_remote_cmd_, sizeof(vr_delta_pose_left)); // 更新vr
                    vr_delta_pose_left = left_remote_cmd_;
                    qm.quatIK(vr_delta_pose_left, dc.armOut.left_arm_joints, joints_left_exp, joints_cache_left, 0);
                    memcpy(&outRef.rob.arm_joints_left_exp, joints_left_exp, sizeof(joints_left_exp));
                    flag_remote_left = true;
                }
                else
                {
                    if (!qm.isJointDiff(joints_left_exp, dc.armOut.left_arm_joints) ){
                        qm.quatIK(vr_delta_pose_left, dc.armOut.left_arm_joints, joints_left_exp, joints_cache_left, 0);
                        memcpy(&outRef.rob.arm_joints_left_exp, joints_left_exp, sizeof(joints_left_exp));
                    }else{
                        memcpy(joints_cache_left, dc.armOut.left_arm_joints, sizeof(joints_cache_left)); // 更新q_cache
                    }
                }
            }

            // 执行右臂回原位，到原位之后才进行逆解
            if (right_back_home == true)
            {
                std::cout << "右臂自动回原位中!!!" << std::endl;
                qm.resetCache(0, 1);
                for (int i = 0; i < 7; ++i)
                {
                    lowpass_filter_right[i].init(dc.armOut.right_arm_joints[i]);
                    lowpass_filter_right[i].set_max_delta(deg2rad(10)); // 单独设置0轴
                    lowpass_filter_right[i].set_cur_delta(deg2rad(15)); // 单独设置0轴
                }
                if (right_arm_at_home)
                {
                    std::cout << "--------------右臂回原位成功-----------" << std::endl;
                    right_back_home = false;
                    memcpy(joints_cache_right, dc.armOut.right_arm_joints, sizeof(dc.armOut.right_arm_joints));
                    memcpy(joints_right_exp, dc.armOut.right_arm_joints, sizeof(dc.armOut.right_arm_joints));
                    lowpass_filter_right[0].set_max_delta(deg2rad(0.7)); // 单独设置0轴
                    lowpass_filter_right[1].set_max_delta(deg2rad(0.7)); // 单独设置1轴
                    lowpass_filter_right[2].set_max_delta(deg2rad(0.7)); // 单独设置2轴
                    lowpass_filter_right[3].set_max_delta(deg2rad(0.9)); // 单独设置3轴
                    lowpass_filter_right[4].set_max_delta(deg2rad(1.2)); // 单独设置4轴
                    lowpass_filter_right[5].set_max_delta(deg2rad(1.2)); // 单独设置5轴
                    lowpass_filter_right[6].set_max_delta(deg2rad(1.2)); // 单独设置6轴

                    lowpass_filter_right[6].set_cur_delta(deg2rad(15));
                    lowpass_filter_right[6].set_cur_delta(deg2rad(15));
                    lowpass_filter_right[6].set_cur_delta(deg2rad(15));
                    lowpass_filter_right[6].set_cur_delta(deg2rad(15));
                    lowpass_filter_right[6].set_cur_delta(deg2rad(40));
                    lowpass_filter_right[6].set_cur_delta(deg2rad(40));
                    lowpass_filter_right[6].set_cur_delta(deg2rad(40));

                }
                else
                {
                    memcpy(&outRef.rob.arm_joints_right_exp, init_joint[1], sizeof(init_joint[1]));
                }
            }
            else
            {
                if (right_remote_cmd_.action_flag == 1)
                {
                    vr_delta_pose_right = right_remote_cmd_;
                    qm.quatIK(vr_delta_pose_right, dc.armOut.right_arm_joints, joints_right_exp, joints_cache_right, 1);
                    memcpy(&outRef.rob.arm_joints_right_exp, joints_right_exp, sizeof(joints_right_exp));
                    flag_remote_right = true;
                }
                else
                {
                    // if (qm.isJointDiff(joints_right_exp, dc.armOut.right_arm_joints) && flag_remote_right)
                    // {
                    //     memcpy(joints_cache_right, dc.armOut.right_arm_joints, sizeof(joints_cache_right)); // 更新q_cache
                    //     vr_delta_pose_right.pos_delta.setZero();
                    //     vr_delta_pose_right.rot_delta.setZero();
                    //     qm.quatIK(vr_delta_pose_right, dc.armOut.right_arm_joints, joints_right_exp, joints_cache_right, 1);
                    //     memcpy(&outRef.rob.arm_joints_right_exp, joints_right_exp, sizeof(joints_right_exp));
                    //     flag_remote_right = false;
                    // }
                    // else
                    // {
                    //     qm.quatIK(vr_delta_pose_right, dc.armOut.right_arm_joints, joints_right_exp, joints_cache_right, 1);
                    //     memcpy(&outRef.rob.arm_joints_right_exp, joints_right_exp, sizeof(joints_right_exp));
                    // }
                    if (!qm.isJointDiff(joints_right_exp, dc.armOut.right_arm_joints)){
                        qm.quatIK(vr_delta_pose_right, dc.armOut.right_arm_joints, joints_right_exp, joints_cache_right, 1);
                        memcpy(&outRef.rob.arm_joints_right_exp, joints_right_exp, sizeof(joints_right_exp));
                    }else{
                        memcpy(joints_cache_right, dc.armOut.right_arm_joints, sizeof(dc.armOut.right_arm_joints)); // 更新q_cache
                    }
                }
            }
            dc.shmArmOut.get(&dc.armOut);         // 获取手臂当前位置
            if(right_remote_cmd_.enable){
                std::cout << "--------------[reset] !-----------" << std::endl;
                for (int i = 0; i < 7; ++i)
                {
                outRef.rob.arm_joints_left_exp[i] = dc.armOut.left_arm_joints[i];
                outRef.rob.arm_joints_right_exp[i] = dc.armOut.right_arm_joints[i];
                lowpass_filter_left[i].init(dc.armOut.left_arm_joints[i]);
                lowpass_filter_right[i].init(dc.armOut.left_arm_joints[i]);
            }  
            memcpy(joints_cache_left, dc.armOut.left_arm_joints, sizeof(dc.armOut.left_arm_joints));
            memcpy(joints_left_exp, dc.armOut.left_arm_joints, sizeof(dc.armOut.left_arm_joints));
            memcpy(joints_cache_right, dc.armOut.right_arm_joints, sizeof(dc.armOut.right_arm_joints));
            memcpy(joints_right_exp, dc.armOut.right_arm_joints, sizeof(dc.armOut.right_arm_joints));
            }
            for (int i = 0; i < 7; ++i)
            {
                dc.armIn.left_arm_joints[i] = lowpass_filter_left[i].update(outRef.rob.arm_joints_left_exp[i],dc.armOut.left_arm_joints[i]);
                dc.armIn.right_arm_joints[i] = lowpass_filter_right[i].update(outRef.rob.arm_joints_right_exp[i], dc.armOut.right_arm_joints[i]);
            }

            // //直接下发不过滤波
            // memcpy(&dc.armIn.left_arm_joints, outRef.rob.arm_joints_left_exp, sizeof(outRef.rob.arm_joints_left_exp));
            // memcpy(&dc.armIn.right_arm_joints, outRef.rob.arm_joints_right_exp, sizeof(outRef.rob.arm_joints_right_exp));

            // printf("arm left: %g, %g, %g, %g, %g, %g, %g\n",
            //        dc.armIn.left_arm_joints[0], dc.armIn.left_arm_joints[1], dc.armIn.left_arm_joints[2], dc.armIn.left_arm_joints[3],
            //        dc.armIn.left_arm_joints[4], dc.armIn.left_arm_joints[5], dc.armIn.left_arm_joints[6]);
            // printf("arm right: %g, %g, %g, %g, %g, %g, %g\n",
            //        dc.armIn.right_arm_joints[0], dc.armIn.right_arm_joints[1], dc.armIn.right_arm_joints[2], dc.armIn.right_arm_joints[3],
            //        dc.armIn.right_arm_joints[4], dc.armIn.right_arm_joints[5], dc.armIn.right_arm_joints[6]);
            // return false;

            dc.shmArmIn.set(&dc.armIn);

            // 更新腰部期望值
            int r_joy_int = static_cast<int>(right_remote_cmd_.joystick);
            switch (r_joy_int)
            {
            case 2:
                outRef.rob.waist_pose_exp[0] += waist_offs[0];
                waist_ctrl_flag = true;
                break; // 俯仰+
            case 1:
                outRef.rob.waist_pose_exp[0] -= waist_offs[0];
                waist_ctrl_flag = true;
                break; // 俯仰-
            case 3:
                outRef.rob.waist_pose_exp[1] += waist_offs[1];
                waist_ctrl_flag = true;
                break; // 升降+
            case 4:
                outRef.rob.waist_pose_exp[1] -= waist_offs[1];
                waist_ctrl_flag = true;
                break; // 升降-
            case 0:
                if (waist_ctrl_flag)
                {
                    double delta_value = 0.0;
                    if (outRef.rob.waist_pose_exp[1] > dc.waistOut.position[1])
                    {
                        delta_value = outRef.rob.waist_pose_exp[1] - dc.waistOut.position[1];
                        if (delta_value >= 20.0)
                        {
                            outRef.rob.waist_pose_exp[1] = dc.waistOut.position[1] + 20.0;
                        }
                    }
                    else if (outRef.rob.waist_pose_exp[1] < dc.waistOut.position[1])
                    {
                        delta_value = dc.waistOut.position[1] - outRef.rob.waist_pose_exp[1];
                        if (delta_value >= 20.0)
                        {
                            outRef.rob.waist_pose_exp[1] = dc.waistOut.position[1] - 15.0;
                        }
                    }
                    waist_ctrl_flag = false;
                }
            default:
                break;
            }
            // 俯仰轴限幅：用waist_lim[0][0]（下限）和waist_lim[0][1]（上限）约束
            outRef.rob.waist_pose_exp[0] = std::clamp(
                outRef.rob.waist_pose_exp[0],
                waist_lim[0][0],
                waist_lim[0][1]);
            // 升降轴限幅：用waist_lim[1][0]（下限）和waist_lim[1][1]（上限）约束
            outRef.rob.waist_pose_exp[1] = std::clamp(
                outRef.rob.waist_pose_exp[1],
                waist_lim[1][0],
                waist_lim[1][1]);
            memcpy(&dc.waistIn.position, outRef.rob.waist_pose_exp, sizeof(outRef.rob.waist_pose_exp)); // 将期望值压入共享内存
            dc.waistIn.velocity[0] = 20;
            dc.waistIn.velocity[1] = 405;
            dc.shmWaistIn.set(&dc.waistIn);

            // 更新夹爪期望值
            outRef.rob.gripper_pose_exp[0] = left_remote_cmd_.grab;
            outRef.rob.gripper_pose_exp[1] = right_remote_cmd_.grab;
            memcpy(&dc.gripperIn.gripper, outRef.rob.gripper_pose_exp, sizeof(outRef.rob.gripper_pose_exp)); // 将期望值压入共享内存
            dc.shmGripperIn.set(&dc.gripperIn);

            // 更新底盘移动期望值
            int l_joy_int = static_cast<int>(left_remote_cmd_.joystick);
            switch (l_joy_int)
            {
            case 0:
                outRef.rob.vx_exp = 0;
                outRef.rob.vy_exp = 0;
                break;
            case 1:
                outRef.rob.vy_exp = 30;
                break; // 左转+
            case 2:
                outRef.rob.vy_exp = -30;
                break; // 右转
            case 3:
                outRef.rob.vx_exp = 0.07;
                break; // 前进+
            case 4:
                outRef.rob.vx_exp = -0.07;
                break; // 后退-

            default:
                break;
            }
        }
        else
        {
            outRef.rob.vx_exp = 0;
            outRef.rob.vy_exp = 0;
            
            if (count % 1000 == 0)
            {
                std::cout << "遥操作设备不在线-remote.online: " << inRef.remote.online << std::endl;
            }
        }
        count++;
        return quitFlag;
    };

    bool RemotePlanClass::bye(QWheel::inputStruct &inRef)
    {
        (void)inRef; // 消除未使用参数的警告
        hey_first_ = true;
        first_ = true;
        back_home = false;
        return true;
    };

    std::vector<FilterParams> RemotePlanClass::loadFilterParamsFromJSON(const std::string &filename)
    {
        std::vector<FilterParams> params;

        try
        {
            std::ifstream file(filename);
            if (!file.is_open())
            {
                throw std::runtime_error("无法打开JSON文件: " + filename);
            }

            std::stringstream buffer;
            buffer << file.rdbuf();
            std::string content = buffer.str();

            // 简单的JSON解析
            size_t jointsStart = content.find("\"joints\"");
            if (jointsStart == std::string::npos)
            {
                throw std::runtime_error("JSON文件中未找到joints数组");
            }

            size_t arrayStart = content.find('[', jointsStart);
            if (arrayStart == std::string::npos)
            {
                throw std::runtime_error("JSON文件中未找到joints数组起始");
            }

            size_t arrayEnd = content.find(']', arrayStart);
            if (arrayEnd == std::string::npos)
            {
                throw std::runtime_error("JSON文件中未找到joints数组结束");
            }

            std::string jointsArray = content.substr(arrayStart, arrayEnd - arrayStart + 1);

            // 解析每个关节对象
            size_t pos = 0;
            while (pos < jointsArray.length())
            {
                size_t objStart = jointsArray.find('{', pos);
                if (objStart == std::string::npos)
                    break;

                size_t objEnd = jointsArray.find('}', objStart);
                if (objEnd == std::string::npos)
                    break;

                std::string jointObj = jointsArray.substr(objStart, objEnd - objStart + 1);

                FilterParams param;

                // 解析各个参数
                size_t mChangePos = jointObj.find("\"m_change\"");
                if (mChangePos != std::string::npos)
                {
                    size_t colonPos = jointObj.find(':', mChangePos);
                    size_t commaPos = jointObj.find(',', colonPos);
                    std::string valueStr = jointObj.substr(colonPos + 1, commaPos - colonPos - 1);
                    param.m_change = static_cast<int>(parseJsonValue(valueStr));
                }

                size_t accLimPos = jointObj.find("\"acc_lim\"");
                if (accLimPos != std::string::npos)
                {
                    size_t colonPos = jointObj.find(':', accLimPos);
                    size_t commaPos = jointObj.find(',', colonPos);
                    std::string valueStr = jointObj.substr(colonPos + 1, commaPos - colonPos - 1);
                    param.acc_lim = parseJsonValue(valueStr);
                }

                size_t velLimPos = jointObj.find("\"vel_lim\"");
                if (velLimPos != std::string::npos)
                {
                    size_t colonPos = jointObj.find(':', velLimPos);
                    size_t commaPos = jointObj.find(',', colonPos);
                    std::string valueStr = jointObj.substr(colonPos + 1, commaPos - colonPos - 1);
                    param.vel_lim = parseJsonValue(valueStr);
                }

                size_t deltatPos = jointObj.find("\"deltat\"");
                if (deltatPos != std::string::npos)
                {
                    size_t colonPos = jointObj.find(':', deltatPos);
                    size_t commaPos = jointObj.find(',', colonPos);
                    std::string valueStr = jointObj.substr(colonPos + 1, commaPos - colonPos - 1);
                    param.deltat = parseJsonValue(valueStr);
                }

                size_t mLimPos = jointObj.find("\"m_lim\"");
                if (mLimPos != std::string::npos)
                {
                    size_t colonPos = jointObj.find(':', mLimPos);
                    size_t commaPos = jointObj.find(',', colonPos);
                    std::string valueStr = jointObj.substr(colonPos + 1, commaPos - colonPos - 1);
                    param.m_lim = parseJsonValue(valueStr);
                }

                size_t kValuePos = jointObj.find("\"k_value\"");
                if (kValuePos != std::string::npos)
                {
                    size_t colonPos = jointObj.find(':', kValuePos);
                    size_t commaPos = jointObj.find(',', colonPos);
                    std::string valueStr = jointObj.substr(colonPos + 1, commaPos - colonPos - 1);
                    param.k_value = parseJsonValue(valueStr);
                }

                size_t kmPos = jointObj.find("\"km\"");
                if (kmPos != std::string::npos)
                {
                    size_t colonPos = jointObj.find(':', kmPos);
                    size_t commaPos = jointObj.find(',', colonPos);
                    if (commaPos == std::string::npos)
                        commaPos = jointObj.find('}', colonPos);
                    std::string valueStr = jointObj.substr(colonPos + 1, commaPos - colonPos - 1);
                    param.km = parseJsonValue(valueStr);
                }

                params.push_back(param);
                pos = objEnd + 1;
            }

            std::cout << "成功从JSON文件加载滤波器参数，共 " << params.size() << " 个关节参数" << std::endl;

            // 输出加载的参数用于调试
            for (size_t i = 0; i < params.size(); ++i)
            {
                std::cout << "关节 " << i << ": m_change=" << params[i].m_change
                          << ", acc_lim=" << params[i].acc_lim
                          << ", vel_lim=" << params[i].vel_lim
                          << ", deltat=" << params[i].deltat
                          << ", m_lim=" << params[i].m_lim
                          << ", k_value=" << params[i].k_value
                          << ", km=" << params[i].km << std::endl;
            }
        }
        catch (const std::exception &e)
        {
            std::cerr << "加载JSON滤波器参数失败: " << e.what() << std::endl;
            // 提供默认参数作为后备
            std::cout << "使用默认滤波器参数" << std::endl;
            for (int i = 0; i < 7; i++)
            {
                FilterParams param;
                param.m_change = 1;
                param.acc_lim = 0.8;
                param.vel_lim = 0.2;
                param.deltat = 0.008;
                param.m_lim = 1.0;
                param.k_value = 500;
                param.km = 1.0;
                params.push_back(param);
            }
        }

        return params;
    }

} // namespace Plan