#include "test_plan.h"

namespace Plan
{

    TestPlanClass::TestPlanClass()
        : PlanBaseClass()
    {
    }

    TestPlanClass::~TestPlanClass()
    {
    }
    bool TestPlanClass::hey(const QWheel::inputStruct &inRef, QWheel::outputStruct &outRef)
    {
        quitFlag = 0;
        
        return true;
    };
    bool TestPlanClass::run(const QWheel::inputStruct &inRef, QWheel::outputStruct &outRef)
    {
        return quitFlag;
    };
    bool TestPlanClass::bye(QWheel::inputStruct &inRef)
    {
        quitFlag = 1;
        return true;
    };

} // namespace Plan