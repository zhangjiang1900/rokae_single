#pragma once
#include <thread>
#include <atomic>
#include "plan.h"
#include "qwheel_data.h"
#include "qwheel_error.h"


namespace Plan
{
    class InitPlanClass final : public PlanBaseClass
    {
    private:
        bool quitFlag;  //初始化正常执行退出，退出会进入idle
        int count = 0;
        
    public:
        InitPlanClass();
        ~InitPlanClass() override;
        
        bool hey(const QWheel::inputStruct &inRef, QWheel::outputStruct &outRef) override;
        bool run(const QWheel::inputStruct &inRef, QWheel::outputStruct &outRef) override;
        bool bye(QWheel::inputStruct &inRef) override;
    };
}
    