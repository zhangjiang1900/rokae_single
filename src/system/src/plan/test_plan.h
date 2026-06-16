#pragma once
#include "plan.h"
#include "qwheel_data.h"


namespace Plan
{

    class TestPlanClass final: public PlanBaseClass
    {
    private:
        /* data */

    public:
        TestPlanClass();
        ~TestPlanClass();
        bool hey(const QWheel::inputStruct &inRef,QWheel::outputStruct &outRef) override;
        bool run(const QWheel::inputStruct &inRef,QWheel::outputStruct &outRef) override;
        bool bye(QWheel::inputStruct &inRef) override;
    };


}