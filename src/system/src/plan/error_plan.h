#pragma once
#include <thread>
#include <atomic>
#include "plan.h"
#include "qwheel_data.h"
#include "qwheel_error.h"


namespace Plan
{
    class ErrorPlanClass final : public PlanBaseClass
    {
    private:
        bool quitFlag;
        bool init_success;
        int count = 0;
        
    public:
        ErrorPlanClass();
        ~ErrorPlanClass() override;
        
        bool hey(const QWheel::inputStruct &inRef, QWheel::outputStruct &outRef) override;
        bool run(const QWheel::inputStruct &inRef, QWheel::outputStruct &outRef) override;
        bool bye(QWheel::inputStruct &inRef) override;
        
    };
}
    