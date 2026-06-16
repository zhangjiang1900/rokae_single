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

#pragma once
#include <pthread.h>
#include <sched.h>

#include <cmath>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "eyou_servo.hpp"
#include "kinco_servo.hpp"
#include "servo_base.hpp"
#include "servo_factory.hpp"
#include "share_memory/data_center.h"
#include "task_base/task_base.h"
#include "zeroerr_servo.hpp"
#include "arm_vel_planner.hpp"

extern "C" {
#include "check_timer.h"
#include "motors.h"
#include "socketCan.h"
#include "leadshine_drv.h"
}

#define PI_F 3.1415926f

// constexpr uint8_t SERVO_EN_DIS_NUM = 10;
// constexpr uint8_t SERVOS_NUM = 4;

namespace Task
{

class servoTaskClass : public periodicTaskClass
{
private:
  servoTaskClass(const servoTaskClass &) = delete;
  servoTaskClass & operator=(const servoTaskClass &) = delete;

  class impClass;
  impClass & imp;

  Data::dataCenterClass & dc;

  servo_node_t * p_servos = nullptr;
  std::vector<std::shared_ptr<ServoBase>> servos_;
  std::thread servos_enable_thread_;
  void servos_enable_func();

  ArmVelPlanner csp_planner = {};

public:
  servoTaskClass();
  ~servoTaskClass();

  void init(const std::string & name, float dt, int argc, char * argv[]) final;
  bool step() final;
  bool is_running();
  void canopen_timer_task_stop();
  bool is_servos_inited = false;
};
}  // namespace Task
