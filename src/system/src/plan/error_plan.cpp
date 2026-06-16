#include "error_plan.h"
#include <rclcpp/rclcpp.hpp>

namespace Plan
{
    ErrorPlanClass::ErrorPlanClass()
        : PlanBaseClass()

    {
    }

    ErrorPlanClass::~ErrorPlanClass()
    {
    }

    bool ErrorPlanClass::hey(const QWheel::inputStruct &inRef, QWheel::outputStruct &outRef)
    {
        PlanBaseClass::hey(inRef, outRef);
        if (count % 1000 == 0)
            std::cout << "---------ERR - hey ----------" << std::endl;
        return true;
    };

    bool ErrorPlanClass::run(const QWheel::inputStruct &inRef, QWheel::outputStruct &outRef)
    {

        count++;
        if (count % 1000 == 0)
            std::cout << "---------ERR - run ----------" << std::endl;

        return true;
    };

    bool ErrorPlanClass::bye(QWheel::inputStruct &inRef)
    {
        if (count % 1000 == 0)
            std::cout << "---------ERR - bye ----------" << std::endl;
        return true;
    };
}
