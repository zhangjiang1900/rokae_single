#pragma once

#include <memory>
#include <iostream>
#include "qwheel_data.h"
#include "manager.h"
#include "plan.h"
#include "qwheel_error.h"

using namespace std;

class QWheelSystem
{
private:
    bool init_success = false;
    std::atomic<bool> step_running; 
    MNG::ManagerClass manager;
    QWheel::inputStruct dc_in;
    QWheel::outputStruct dc_out;
    std::shared_ptr<Plan::PlanBaseClass> plan; 
    int count = 0;
public:
    QWheelSystem();
    ~QWheelSystem();
    bool init(QWheel::outputStruct &out);
    void step(QWheel::inputStruct in, QWheel::outputStruct& out);
};