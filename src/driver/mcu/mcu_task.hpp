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
#include <unistd.h>

#include <chrono>
#include <memory>
#include <string>

#include "can_driver.hpp"
#include "logger/logging.hpp"
#include "share_memory/data_center.h"
#include "task_base/task_base.h"

namespace Task
{

typedef struct
{
  uint8_t estop_bits[5];
  uint8_t led_state;
  uint8_t led_r, led_g, led_b;
  uint32_t light_sensor;
  uint16_t angle_adc_val;
  uint16_t mot_adc_val;
  float pcb_temp, ch1_temp, ch2_temp;
  bool relay_state[10];    // 继电器输出
  uint8_t motor_state[2];  // 电推杆输出

  uint8_t relay_ctrl;
  uint8_t relay_val;
  uint8_t motor_ctrl;
  bool mcu_online;
} mcu_info_t;

class McuTaskClass : public periodicTaskClass
{
private:
  McuTaskClass(const McuTaskClass &) = delete;
  McuTaskClass & operator=(const McuTaskClass &) = delete;

  class impClass;
  impClass & imp;

  Data::dataCenterClass & dc;

  CanDriver can;
  std::chrono::steady_clock::time_point last_heartbeat_time_;
  mcu_info_t mcu_info;

  uint8_t last_send_relay_ctrl = 0;
  uint8_t last_send_relay_val = 0;
  uint8_t last_send_motor_ctrl = 0;

public:
  McuTaskClass();
  ~McuTaskClass();

  void init(const std::string & name, float dt, int argc, char * argv[]) final;
  bool step() final;
  bool is_running();
  void recv_parsed(can_frame & recv_frame);
  mcu_info_t * acquire_mcu_info() {return &mcu_info;}
};
}  // namespace Task
