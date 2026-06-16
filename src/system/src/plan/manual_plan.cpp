#include "manual_plan.h"

namespace Plan
{
    ManualPlanClass::ManualPlanClass()
        : PlanBaseClass()
    {
    }

    ManualPlanClass::~ManualPlanClass()
    {
    }
    bool ManualPlanClass::hey(const QWheel::inputStruct &inRef, QWheel::outputStruct &outRef)
    {
        quitFlag = 0;
        std::cout << "---------MANUAL - hey ----------" << std::endl;
        // 更新手臂位姿
        dc.shmArmOut.get(&dc.armOut); // 获取手臂当前位置
        memcpy(outRef.rob.arm_joints_left_exp, dc.armOut.left_arm_joints, sizeof(dc.armOut.left_arm_joints));
        memcpy(outRef.rob.arm_joints_right_exp, dc.armOut.right_arm_joints, sizeof(dc.armOut.right_arm_joints));
        memcpy(&dc.armIn.left_arm_joints, dc.armOut.left_arm_joints, sizeof(dc.armOut.left_arm_joints));
        memcpy(&dc.armIn.right_arm_joints, dc.armOut.right_arm_joints, sizeof(dc.armOut.left_arm_joints));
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
        for (int i = 0; i < 7; ++i)
        {
            lowpass_filter_left[i].init(dc.armOut.left_arm_joints[i]);
            lowpass_filter_right[i].init(dc.armOut.right_arm_joints[i]);
        }
        return true;
    };

    bool ManualPlanClass::run(const QWheel::inputStruct &inRef, QWheel::outputStruct &outRef)
    {
        dc.shmArmOut.get(&dc.armOut);         // 获取手臂当前位置
        dc.shmWaistOut.get(&dc.waistOut);     // 获取腰部当前值   0:俯仰 1:升降
        dc.shmGripperOut.get(&dc.gripperOut); // 获取夹爪当前值   0:左 1:右
        // 更新out实际值
        memcpy(outRef.rob.arm_joints_left, dc.armOut.left_arm_joints, sizeof(dc.armOut.left_arm_joints));    // 更新左臂当前位置
        memcpy(outRef.rob.arm_joints_right, dc.armOut.right_arm_joints, sizeof(dc.armOut.right_arm_joints)); // 更新右臂当前位置
        memcpy(outRef.rob.waist_pose, dc.waistOut.position, sizeof(dc.waistOut.position));                   // 获取腰部当前值 0:俯仰(有效值：0～60.0) 1:升降（有效值:0~400.0）
        memcpy(outRef.rob.waist_velocity, dc.waistOut.velocity, sizeof(dc.waistOut.velocity));               // 更新腰部速度 0:俯仰（单位:degree/s） 1:升降(单位：rpm)
        memcpy(outRef.rob.gripper_pose, dc.gripperOut.gripper, sizeof(dc.gripperOut.gripper));               // 更新夹爪位置 0:左 1:右

        outRef.sys.running_mode = PlanBaseClass::running_state;
        dc.waistIn.position[0] = inRef.bridge.waist[0];
        dc.waistIn.position[1] = inRef.bridge.waist[1];
        dc.waistIn.velocity[0] = 10;
        dc.waistIn.velocity[1] = 500;
        // 俯仰轴限幅：用waist_lim[0][0]（下限）和waist_lim[0][1]（上限）约束
        dc.waistIn.position[0] = std::clamp(
            dc.waistIn.position[0],
            waist_lim[0][0],
            waist_lim[0][1]);
        // 升降轴限幅：用waist_lim[1][0]（下限）和waist_lim[1][1]（上限）约束
        dc.waistIn.position[1] = std::clamp(
            dc.waistIn.position[1],
            waist_lim[1][0],
            waist_lim[1][1]);
        dc.shmWaistIn.set(&dc.waistIn);
        if (inRef.bridge.arm_mode == 2)
        {
            std::cout << "inRef.bridge.arm_left_joint: ";
            for (int i = 0; i < 7; ++i)
            {
                dc.armIn.left_arm_joints[i] = lowpass_filter_left[i].update(inRef.bridge.arm_left_joint[i]);
                dc.armIn.right_arm_joints[i] = lowpass_filter_right[i].update(inRef.bridge.arm_right_joint[i]);
                std::cout << inRef.bridge.arm_left_joint[i] << ", ";
            }
            std::cout << std::endl;
        }
        dc.shmArmIn.set(&dc.armIn);
        return quitFlag;
    };

    bool ManualPlanClass::bye(QWheel::inputStruct &inRef)
    {
        PlanBaseClass::bye(inRef);
        memcpy(&dc.armIn.left_arm_joints, dc.armOut.left_arm_joints, sizeof(dc.armOut.left_arm_joints));
        memcpy(&dc.armIn.right_arm_joints, dc.armOut.right_arm_joints, sizeof(dc.armOut.left_arm_joints));
        dc.shmArmIn.set(&dc.armIn);
        std::cout << "---------MANUAL - bye ----------" << std::endl;
        return true;
    };

    std::vector<FilterParams> ManualPlanClass::loadFilterParamsFromJSON(const std::string &filename)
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

}
