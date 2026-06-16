#include "idle_plan.h"

namespace Plan
{
    IdlePlanClass::IdlePlanClass()
        : PlanBaseClass() {}
    IdlePlanClass::~IdlePlanClass() {};
    bool IdlePlanClass::hey(const QWheel::inputStruct &inRef, QWheel::outputStruct &outRef)
    {
        quitFlag = false;
        if (count % 1000 == 0)
            std::cout << "---------IDLE - hey ----------" << std::endl;
        return true;
    };
    bool IdlePlanClass::run(const QWheel::inputStruct &inRef, QWheel::outputStruct &outRef)
    {
        dc.shmArmOut.get(&dc.armOut); // 获取手臂当前位置
        memcpy(outRef.rob.arm_joints_left_exp, dc.armOut.left_arm_joints, sizeof(dc.armOut.left_arm_joints));
        memcpy(outRef.rob.arm_joints_right_exp, dc.armOut.right_arm_joints, sizeof(dc.armOut.right_arm_joints));
        // 更新腰部位置
        dc.shmWaistOut.get(&dc.waistOut);                                                      // 获取手臂当前位置
        memcpy(outRef.rob.waist_pose, dc.waistOut.position, sizeof(dc.waistOut.position));     // 更新 位置输出实际值
        memcpy(outRef.rob.waist_pose_exp, dc.waistOut.position, sizeof(dc.waistOut.position)); // 更新 位置输出期望值
        memcpy(outRef.rob.waist_velocity, dc.waistOut.velocity, sizeof(dc.waistOut.velocity));     // 更新 速度输出实际值
        memcpy(outRef.rob.waist_velocity_exp, dc.waistOut.velocity, sizeof(dc.waistOut.velocity)); // 更新 速度输出期望值
        // 更新夹爪位置
        dc.shmGripperOut.get(&dc.gripperOut);                                                           // 获取夹爪实际值 0:左 1:右
        memcpy(outRef.rob.gripper_pose_exp, dc.gripperOut.gripper, sizeof(dc.gripperOut.gripper));      // 更新 夹爪实际值 0:左 1:右
        count++;
        if (count % 1000 == 0)
            std::cout << "---------IDLE - RUN ----------" << std::endl;

        return false;
    };
    bool IdlePlanClass::bye(QWheel::inputStruct &inRef)
    {
        std::cout << "Quit idle plan" << std::endl;
        PlanBaseClass::bye(inRef);
        return true;
    };

} // namespace IdlePlanClass