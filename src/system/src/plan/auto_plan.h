#pragma once
#include "plan.h"
#include "qwheel_data.h"
#include <condition_variable>

namespace Plan
{
    class AutoPlanClass final : public PlanBaseClass
    {
    private:
        /* data */
        int count = 0;
        int current_step = 0;
        bool first_ = true;
        string message;
        bool bye_first_ = true;

        std::mutex response_mutex;  
    public:
        AutoPlanClass();
        ~AutoPlanClass();
        bool hey(const QWheel::inputStruct &inRef, QWheel::outputStruct &outRef) override;
        bool run(const QWheel::inputStruct &inRef, QWheel::outputStruct &outRef) override;
        bool bye(QWheel::inputStruct &inRef) override;
    };
}