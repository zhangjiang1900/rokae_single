#pragma once
#include "plan.h"
#include "qwheel_data.h"

namespace Plan
{

    class IdlePlanClass final : public PlanBaseClass
    {
    private:
        string task_name = "qiaoyin_task";
        char str_buf[256];
        bool request_success = false;
        
    public:
        IdlePlanClass();
        ~IdlePlanClass();
        int count = 0;
        bool hey(const QWheel::inputStruct &inRef, QWheel::outputStruct &outRef) override;
        bool run(const QWheel::inputStruct &inRef, QWheel::outputStruct &outRef) override;
        bool bye(QWheel::inputStruct &inRef) override;
    };

}