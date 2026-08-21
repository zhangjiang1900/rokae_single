#pragma once
#include "plan.h"
#include "rclcpp/rclcpp.hpp"
#include "fsm.h"
#include "init_plan.h"
#include "auto_plan.h"
#include "manual_plan.h"
#include "idle_plan.h"
#include "remote_plan_rokae.h"
#include "remote_plan_rokae_cas_test.h"
#include "remote_plan_rokae_hil_intervention.h"
#include "test_plan.h"
#include "error_plan.h"
enum KeyEnum : int
{
    init = -1,
    Manual = 1,
    Auto = 2,
    Test = 3,
    Remote = 4,
    RemoteCas = 5,
    RemoteHil = 6,
    Idle = 99,
    Err = -99
};
enum RunningEnum : int
{
    MODERUNNING = 1,
    MODEPAUSE = 2,
    MODESTOP = 3
};
namespace MNG
{
    class ManagerClass
    {
    private:
        std::shared_ptr<Plan::InitPlanClass> _free;
        std::shared_ptr<Plan::IdlePlanClass> _idle;
        std::shared_ptr<Plan::ManualPlanClass> _manual;
        std::shared_ptr<Plan::AutoPlanClass> _auto;
        std::shared_ptr<Plan::TestPlanClass> _test;
        std::shared_ptr<Plan::RemotePlanRokaeClass> _remote;
        std::shared_ptr<Plan::RemotePlanRokaeCasTestClass> _remote_cas;
        std::shared_ptr<Plan::RemotePlanRokaeHilInterventionClass> _remote_hil;
        std::shared_ptr<Plan::ErrorPlanClass> _err;
        FsmClass &fsm;

    public:
        ManagerClass();
        ~ManagerClass();

        bool init();
        void step(QWheel::inputStruct &in, QWheel::outputStruct &out);
        int error_code;
    };

} // namespace MNG
