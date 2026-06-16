#include "auto_plan.h"

namespace Plan
{

    AutoPlanClass::AutoPlanClass()
        : PlanBaseClass()
    {
    }

    AutoPlanClass::~AutoPlanClass()
    {
    }

    bool AutoPlanClass::hey(const QWheel::inputStruct &inRef, QWheel::outputStruct &outRef)
    {
        quitFlag = false;
        count++;
        std::cout << "---------AUTO - hey ----------" << std::endl;
        first_ = true;
        return true;
    };

    bool AutoPlanClass::run(const QWheel::inputStruct &inRef, QWheel::outputStruct &outRef)
    {
        if (count % 1000 == 0)
            std::cout << "---------AUTO - run ----------" << std::endl;
        count++;
        return quitFlag;
    };

    bool AutoPlanClass::bye(QWheel::inputStruct &inRef)
    {
        if (bye_first_)
        {
            std::cout << "---------AUTO - bye ----------" << std::endl;
            bye_first_ = false;
        }
        return true;
    };

} // namespace Plan