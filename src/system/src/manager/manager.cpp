#include "manager.h"


MNG::ManagerClass::ManagerClass() : fsm(FsmClass::instance()) 
{
    // 用 make_shared 创建对象，确保被 shared_ptr 管理
    _free = std::make_shared<Plan::InitPlanClass>();
    _idle = std::make_shared<Plan::IdlePlanClass>();
    _manual = std::make_shared<Plan::ManualPlanClass>();
    _auto = std::make_shared<Plan::AutoPlanClass>();
    _test = std::make_shared<Plan::TestPlanClass>();
    _remote = std::make_shared<Plan::RemotePlanRokaeClass>();
    _remote_cas = std::make_shared<Plan::RemotePlanRokaeCasTestClass>();
    _remote_hil = std::make_shared<Plan::RemotePlanRokaeHilInterventionClass>();
    _err = std::make_shared<Plan::ErrorPlanClass>();
}
MNG::ManagerClass::~ManagerClass() {}

bool MNG::ManagerClass::init()
{
    fsm.addInit(*_free, KeyEnum::init, "Init");
    fsm.addIdle(*_idle, KeyEnum::Idle, "Idle", 0);
    fsm.addErr(*_err, KeyEnum::Err, "Err", 1);
    fsm.addCommon(*_manual, KeyEnum::Manual, "Manual", 0);
    fsm.addCommon(*_auto, KeyEnum::Auto, "Auto", 0);
    fsm.addCommon(*_remote, KeyEnum::Remote, "Remote", 0);
    fsm.addCommon(*_remote_cas, KeyEnum::RemoteCas, "RemoteCas", 0);
    fsm.addCommon(*_remote_hil, KeyEnum::RemoteHil, "RemoteHil", 0);
    fsm.addCommon(*_test, KeyEnum::Test, "Test", 1);
    fsm.init();
    return true;
}

void MNG::ManagerClass::step(QWheel::inputStruct &in, QWheel::outputStruct &out)
{
    fsm.step(in, out);
}
