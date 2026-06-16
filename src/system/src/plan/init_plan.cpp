#include "init_plan.h"
#include <rclcpp/rclcpp.hpp>

namespace Plan
{
    InitPlanClass::InitPlanClass()
        : PlanBaseClass()
    {
        plan_name = "init_plan"; // 设置计划名称
    }

    InitPlanClass::~InitPlanClass()
    {
    }

    bool InitPlanClass::hey(const QWheel::inputStruct &inRef, QWheel::outputStruct &outRef)
    {
        PlanBaseClass::hey(inRef, outRef);
        if (count % 1000 == 0)
            std::cout << "---------INIT - hey ----------" << std::endl;
        return true;
    };

    bool InitPlanClass::run(const QWheel::inputStruct &inRef, QWheel::outputStruct &outRef)
    {

        quitFlag = true;
        quitFlag = inRef.arm.online &&
                   inRef.bridge.online &&
                   inRef.chassis.online 
                //    inRef.gripper.online[0] &&
                //    inRef.gripper.online[1]
            //    &&
            //    inRef.io.online &&
            //    inRef.remote.online &&
            //    inRef.vision.online &&
            //    inRef.task.online
            ;

        if (count % 1000 == 0)
        {
            std::cout << "---------INIT - run ----------" << std::endl;
            std::cout << "inRef.arm.online: " << inRef.arm.online
                      << " \ninRef.bridge.online: " << inRef.bridge.online
                      << " \ninRef.chassis.online: " << inRef.chassis.online
                      << " \ninRef.gripper.online[0]: " << inRef.gripper.online[0]
                      << " \ninRef.gripper.online[1]: " << inRef.gripper.online[1]
                      << " \ninRef.io.online: " << inRef.io.online
                      << " \ninRef.remote.online: " << inRef.remote.online
                      << " \ninRef.task.online: " << inRef.task.online
                      << " \ninRef.vision.online: " << inRef.vision.online << std::endl;
            std::cout << "quitFlag: " << quitFlag << std::endl;
        }
        count++;
        return quitFlag;
    };

    bool InitPlanClass::bye(QWheel::inputStruct &inRef)
    {
        if (count % 1000 == 0)
            std::cout << "---------INIT - bye ----------" << std::endl;
        return true;
    };
}
