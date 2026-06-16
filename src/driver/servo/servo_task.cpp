/*
Copyright 2025 国家地方共建人形机器人创新中心/人形机器人（上海）有限公司, https://www.openloong.net
Unless required by applicable law or agreed to in writing, software
distributed under the License is distributed on an "AS IS" BASIS,
WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
See the License for the specific language governing permissions and
limitations under the License.
this version was revised by Lizihan and is applicable to the Wheelloong robot.
Email: lizihan@openloong.net
============ ***doc description @ lizihan*** ============
=====================================================*/

#include "servo_task.hpp"

#include <pthread.h>
#include <chrono>
#include <cstdint>
#include <cstdint>
#include <ctime>
#include <iomanip>
#include <iostream>

#include "logger/logging.hpp"

// static void * CANopen_Timer_Task_Entry(void * arg)
// {
//   (void)arg;
//   CANopen_Timer_Task();
//   return nullptr;
// }

namespace Task
{
class servoTaskClass::impClass
{
public:
  impClass();
  ~impClass();
  void init(float dt_);
  void work();
  float dt;
};

servoTaskClass::impClass::impClass() {}

servoTaskClass::impClass::~impClass() {}

void servoTaskClass::impClass::init(float dt_) {this->dt = dt_;}

void servoTaskClass::impClass::work() {}

servoTaskClass::servoTaskClass()
: imp(*new impClass()), dc(Data::dataCenterClass::instance())
{
  p_servos = get_servos();
}

servoTaskClass::~servoTaskClass()
{
  canRecvStop();
  pthread_join(can_recv_id, NULL);
  canopen_timer_task_stop();
  pthread_join(canopen_timer_id, NULL);

  if (servos_enable_thread_.joinable()) {
    servos_enable_thread_.join();
  }
  delete &imp;
}

void servoTaskClass::init(const string & name, float dt, int argc, char * argv[])
{
  // std::cout << "Servo Task init" << std::endl;
  (void)argc;
  (void)argv;
  taskName = name;
  this->dt = dt;
  imp.init(dt);

  servos_ = ServoFactory::CreateServos();
  servos_ = ServoFactory::CreateServos();

  csp_planner.configure(150, 100, 2000, 0.02, dt);

  // 选择使用can0或can1
  // socketCanInit(0);
#ifdef BULTER
  socketCan0Init();
  socketCan1Init();
#endif

#ifdef WHEELLOONG
  socketCanInit(0);
#endif
  socketCanRecvTaskStart();
  canopen_timer_task_start();
  // pthread_create(
  //   &tid_canopen_timer, NULL, CANopen_Timer_Task_Entry,
  //   NULL);  // 创建canopen定时器线程

#ifdef WHEELLOONG
  MasterNode_Init();
  stopSYNC(&Kinco_Ctrl_Data);
  stopSYNC(&ZeroErr_Ctrl_Data);
  stopSYNC(&EYou0_Ctrl_Data);
  stopSYNC(&EYou1_Ctrl_Data);

  setState(&EYou0_Ctrl_Data, Initialisation);
  setState(&EYou0_Ctrl_Data, Pre_operational);
  setState(&EYou0_Ctrl_Data, Operational);

  masterSendNMTstateChange(&EYou0_Ctrl_Data, EYOU0_NODE_ID, NMT_Stop_Node);
  masterSendNMTstateChange(&EYou0_Ctrl_Data, EYOU0_NODE_ID, NMT_Reset_Comunication);
  usleep(200000);

  masterSendNMTstateChange(&EYou0_Ctrl_Data, EYOU0_NODE_ID, NMT_Enter_PreOperational);
  usleep(50000);

  setState(&EYou1_Ctrl_Data, Initialisation);
  setState(&EYou1_Ctrl_Data, Pre_operational);
  setState(&EYou1_Ctrl_Data, Operational);

  masterSendNMTstateChange(&EYou1_Ctrl_Data, EYOU1_NODE_ID, NMT_Stop_Node);
  masterSendNMTstateChange(&EYou1_Ctrl_Data, EYOU1_NODE_ID, NMT_Reset_Comunication);
  usleep(200000);

  masterSendNMTstateChange(&EYou1_Ctrl_Data, EYOU1_NODE_ID, NMT_Enter_PreOperational);
  usleep(50000);

  for (int i = 0; i < SERVO_NUM; i++) {
    servos_[i]->ClearFault();
    servos_[i]->DisableSDO();
    if (servos_[i]->Init() == false) {
      p_servos[i].inited_ok = false;
      WHEEL_LOG_INFO("[Servo]:servos_{} inited failed", i);
    }
  }

  masterSendNMTstateChange(&Kinco_Ctrl_Data, KINCO_NODE_ID, NMT_Start_Node);
  masterSendNMTstateChange(&ZeroErr_Ctrl_Data, ZEROERR_NODE_ID, NMT_Start_Node);
  masterSendNMTstateChange(&EYou0_Ctrl_Data, EYOU0_NODE_ID, NMT_Start_Node);
  masterSendNMTstateChange(&EYou1_Ctrl_Data, EYOU1_NODE_ID, NMT_Start_Node);

  Master_Send_Sync();
  usleep(5000);

  dc.jntSens.getFromShm();
  dc.jntSens.j[0] = servos_[0]->GetRealPosActual();  // EYou0 头部俯仰角度
  dc.jntSens.j[1] = servos_[1]->GetRealPosActual();  // EYou1 头部转动角度
  dc.jntSens.j[2] = servos_[2]->GetRealPosActual();  // ZeroErr 腰部转动角度
  dc.jntSens.j[3] = servos_[3]->GetRealPosActual();  // Kinco 腰部升降
  // std::cout << "dc.jntSens set:" << dc.jntSens.j[0] << " " << dc.jntSens.j[1] << " "
  //           << dc.jntSens.j[2] << " " << dc.jntSens.j[3] << std::endl;

  dc.jntSens.setToShm();
  WHEEL_LOG_INFO("[Servo]:update dc.jntSens share memory.");

  dc.jntCtrl.getFromShm();
  // 重置jntCtrl关节值
  for (int i = 0; i < SERVO_NUM; i++) {
    dc.jntCtrl.j[i] = dc.jntSens.j[i];
  }
  dc.jntCtrl.setToShm();
  WHEEL_LOG_INFO("[Servo]:update dc.jntCtrl share memory.");
#endif
#ifdef BULTER

  for(int i = 0; i < 4; i++)
  {
    servos_[i]->BindCANPort();
    servos_[i]->MasterInit();
  }

  dc.jntSens.getFromShm();
  for (int i = 0; i < 4; i++) {
    servos_[i]->ClearFault();
    servos_[i]->DisableSDO();
    if (servos_[i]->Init() == false) {
      WHEEL_LOG_INFO("[Servo]:servos_{} inited failed", i);
      p_servos[i].inited_ok = false;
    }
    servos_[0]->MasterSendSync();

    // 等待5ms，获取返回报文，更新电机当前位置值
    usleep(5000);

    std::cout << "servos_" << i << " actual_pos:" << servos_[i]->GetRealPosActual() << std::endl;
    dc.jntSens.j[i] = servos_[i]->GetRealPosActual();  // Leadshine 头部俯仰角度
  }
  
  // std::cout << "dc.jntSens set:" << dc.jntSens.j[0] << " " << dc.jntSens.j[1] << " "
  //           << dc.jntSens.j[2] << " " << dc.jntSens.j[3] << std::endl;

  dc.jntSens.setToShm();
  WHEEL_LOG_INFO("[Servo]:update dc.jntSens share memory.");

  dc.jntCtrl.getFromShm();
  // 重置jntCtrl关节值
  for (int i = 0; i < SERVO_NUM; i++) {
    dc.jntCtrl.j[i] = dc.jntSens.j[i];
  }
  dc.jntCtrl.setToShm();
  WHEEL_LOG_INFO("[Servo]:update dc.jntCtrl share memory.");

#endif

  // for(auto & servo : servos_)
  // {
  //   servo->ClearFault();
  //   servo->DisableSDO();
  //   servo->Init();
  // }

  // 等待500ms创建servos_enable_thread_
  usleep(500000);

  start_timer();

  WHEEL_LOG_INFO("[Servo]:servo task init completed");

  is_servos_inited = true;

  // 创建电机使能控制线程
  servos_enable_thread_ = std::thread(&servoTaskClass::servos_enable_func, this);


  // 获取 pthread 句柄
  pthread_t thread_handle = servos_enable_thread_.native_handle();
  // 设置调度策略 + 优先级
  sched_param sch_params;
  sch_params.sched_priority = 80;  // 1~99（实时线程）

  if (pthread_setschedparam(thread_handle, SCHED_FIFO, &sch_params)) {
    WHEEL_LOG_INFO("[Servo]:servos enable ctrl thread set prioirty failed");
  }
}

bool servoTaskClass::step()
{
  dc.jntCtrl.getFromShm();
  dc.driverCtrl.getFromShm();

#ifdef WHEELLOONG
  for (int i = 0; i < SERVO_NUM; i++) {
    (dc.driverCtrl.jnt_enable[i] == 1) ? (servos_[i]->SetCtrlEnable()) :
    (servos_[i]->ResetCtrlEnable());
  }

  // 腰部俯仰ZeroErr运动控制
  if (servos_[2]->GetEnableStatus() && dc.driverCtrl.jnt_enable[2]) {
    servos_[2]->MovPos(servos_[2]->PosShm2Dec(dc.jntCtrl.j[2]));
  }

  // 腰部升降Kinco运动控制
  if (servos_[3]->GetEnableStatus() && dc.driverCtrl.jnt_enable[3]) {
    float waist_lift_update_tgt_pos =
        csp_planner.update(dc.jntCtrl.j[3], servos_[3]->GetRealPosActual());
    servos_[3]->MovPos(servos_[3]->PosShm2Dec(waist_lift_update_tgt_pos));
    // servos_[3]->MovPos(servos_[3]->PosShm2Dec(dc.jntCtrl.j[3]));
  }

  // 头部转动EYou0运动控制
  if (servos_[1]->GetEnableStatus() && dc.driverCtrl.jnt_enable[1]) {
    servos_[1]->MovPos(servos_[1]->PosShm2Dec(dc.jntCtrl.j[1]));
  }

  // 头部俯仰EYou1运动控制
  if (servos_[0]->GetEnableStatus() && dc.driverCtrl.jnt_enable[0]) {
    servos_[0]->MovPos(servos_[0]->PosShm2Dec(dc.jntCtrl.j[0]));
  }

  Master_Send_Sync();

  dc.jntSens.getFromShm();
  for (int i = 0; i < SERVO_NUM; i++) {
    dc.jntSens.j[i] = servos_[i]->GetRealPosActual();
    dc.jntSens.w[i] = servos_[i]->GetRealVelActual();
    dc.jntSens.t[i] = servos_[i]->GetRealTorActual();
    dc.jntSens.c[i] = servos_[i]->GetRealCurrActual();
    dc.jntSens.enable[i] = servos_[i]->GetEnableStatus();
    dc.jntSens.state[i] = servos_[i]->GetStatusWord();
    dc.jntSens.state[i] = servos_[i]->GetErrorCode();
  }

  dc.jntSens.setToShm();
#endif
#ifdef BULTER

  for (int i = 0; i < 4; i++) {
    (dc.driverCtrl.jnt_enable[i] == 1) ? (servos_[i]->SetCtrlEnable())
                                       : (servos_[i]->ResetCtrlEnable());
  }
  // 头部俯仰LS_HP_Servo运动控制
  if (servos_[0]->GetEnableStatus() && dc.driverCtrl.jnt_enable[0]) {
    servos_[0]->MovPos(servos_[0]->PosShm2Dec(dc.jntCtrl.j[0]));
  }

  // 头部转动LS_HR_Servo运动控制
  if (servos_[1]->GetEnableStatus() && dc.driverCtrl.jnt_enable[1]) {
    servos_[1]->MovPos(servos_[1]->PosShm2Dec(dc.jntCtrl.j[1]));
  }

  // 腰部俯仰LS_WP_Servo运动控制
  if (servos_[2]->GetEnableStatus() && dc.driverCtrl.jnt_enable[2]) {
    servos_[2]->MovPos(servos_[2]->PosShm2Dec(dc.jntCtrl.j[2]));
  }

  // 腰部升降LS_WL_Servo运动控制
  if (servos_[3]->GetEnableStatus() && dc.driverCtrl.jnt_enable[3]) {
    servos_[3]->MovPos(servos_[3]->PosShm2Dec(dc.jntCtrl.j[3]));
  }
  // CSP模式发送同步帧
  servos_[0]->MasterSendSync();

  dc.jntSens.getFromShm();
  for (int i = 0; i < 4; i++) {
    dc.jntSens.j[i] = servos_[i]->GetRealPosActual();
    dc.jntSens.w[i] = servos_[i]->GetRealVelActual();
    dc.jntSens.t[i] = servos_[i]->GetRealTorActual();
    dc.jntSens.c[i] = servos_[i]->GetRealCurrActual();
    dc.jntSens.enable[i] = servos_[i]->GetEnableStatus();
    dc.jntSens.state[i] = servos_[i]->GetStatusWord();
    dc.jntSens.state[i] = servos_[i]->GetErrorCode();
  }

  dc.jntSens.setToShm();
#endif
  return running;
}

bool servoTaskClass::is_running() {return running;}

void servoTaskClass::canopen_timer_task_stop() {CANopen_Timer_Stop();}

void servoTaskClass::servos_enable_func()
{
    const int32_t period_ns = 50 * 1000 * 1000;  // 50ms

    timespec next_time;
    clock_gettime(CLOCK_MONOTONIC, &next_time);

    while (true) {
    while (true) {
      next_time.tv_nsec += period_ns;

      while (next_time.tv_nsec >= 1000000000) {
        next_time.tv_nsec -= 1000000000;
        next_time.tv_sec += 1;
      }

    #ifdef WHEELLOONG
        for (int i = 0; i < SERVO_NUM; i++) {
          if (servos_[i]->GetStatus() != OPERATION_ENABLED) {
            servos_[i]->ResetEnableStatus();
            // 下使能 -> 上使能
            if (servos_[i]->GetCtrlEnable() == 1) {
              WHEEL_LOG_INFO("[Servo]:servos_{} enable... ", i);
              // 上使能操作
              for (int j = 0; j < 10; j++) {
                if (servos_[i]->Enable() == true) {
                  // 上使能成功，退出
                  servos_[i]->SetEnableStatus();
                  p_servos[i].enable_ok = true;  // 上使能成功记录
                  WHEEL_LOG_INFO("[Servo]:servos_{} enabled", i);
                  break;
                }
              }

              // 上使能失败
              if (servos_[i]->GetStatus() != OPERATION_ENABLED) {
                WHEEL_LOG_INFO("[Servo]:servos_{} enable failed", i);
                p_servos[i].enable_ok = false;  // 上使能失败记录
              }
            }
          } else {
            servos_[i]->SetEnableStatus();
            // 上使能 -> 下使能
            if (servos_[i]->GetCtrlEnable() == 0) {
              WHEEL_LOG_INFO("[Servo]:servos_{} disable... ", i);
              // 下使能操作
              for (int j = 0; j < 10; j++) {
                if (servos_[i]->Disable() == true) {
                  // 下使能成功，退出
                  servos_[i]->ResetEnableStatus();
                  WHEEL_LOG_INFO("[Servo]:servos_{} disabled", i);
                  p_servos[i].disable_ok = true;  // 下使能成功记录
                  break;
                }
              }

              // 下使能失败
              if (servos_[i]->GetStatus() != SWITCH_ON_DISABLED) {
                WHEEL_LOG_INFO("[Servo]:servos_{} disable failed", i);
                p_servos[i].disable_ok = false;  // 下使能失败记录
              }
            }
          }

          // 监控电机ErrorCode
          p_servos[i].error_code = servos_[i]->GetErrorCode();
        }
    #endif
    #ifdef BULTER
        for (int i = 0; i < 4; i++) {
          if (servos_[i]->GetStatus() != OPERATION_ENABLED) {
            servos_[i]->ResetEnableStatus();
            // 下使能 -> 上使能
            if (servos_[i]->GetCtrlEnable() == 1) {
              WHEEL_LOG_INFO("[Servo]:servos_{} enable... ", i);
              // 上使能操作
              for (int j = 0; j < 5; j++) {
                if (servos_[i]->Enable() == true) {
                  // 上使能成功，退出
                  servos_[i]->SetEnableStatus();
                  p_servos[i].enable_ok = true;  // 上使能成功记录
                  WHEEL_LOG_INFO("[Servo]:servos_{} enabled", i);
                  break;
                }
              }

              // 上使能失败
              if (servos_[i]->GetStatus() != OPERATION_ENABLED) {
                WHEEL_LOG_INFO("[Servo]:servos_{} enable failed", i);
                p_servos[i].enable_ok = false;  // 上使能失败记录
              }
            }
          } else {
            servos_[i]->SetEnableStatus();
            // 上使能 -> 下使能
            if (servos_[i]->GetCtrlEnable() == 0) {
              WHEEL_LOG_INFO("[Servo]:servos_{} disable... ", i);
              // 下使能操作
              for (int j = 0; j < 5; j++) {
                if (servos_[i]->Disable() == true) {
                  // 下使能成功，退出
                  servos_[i]->ResetEnableStatus();
                  p_servos[i].disable_ok = true;  // 下使能成功记录
                  WHEEL_LOG_INFO("[Servo]:servos_{} disabled", i);
                  break;
                }
              }

              // 下使能失败
              if (servos_[i]->GetStatus() != SWITCH_ON_DISABLED) {
                WHEEL_LOG_INFO("[Servo]:servos_{} disable failed", i);
                p_servos[i].disable_ok = false;  // 下使能失败记录
              }
            }
          }

          // 监控电机ErrorCode
          p_servos[i].error_code = servos_[i]->GetErrorCode();
        }
    #endif
        clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next_time, NULL);
      }
    }
  }
}  // namespace Task
