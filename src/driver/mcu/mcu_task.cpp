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

#include "mcu_task.hpp"

#include <iostream>

namespace Task
{
class McuTaskClass::impClass
{
public:
  impClass();
  ~impClass();
  void init(float dt_);
  void work();
  float dt;
};

McuTaskClass::impClass::impClass() {}

McuTaskClass::impClass::~impClass() {}

void McuTaskClass::impClass::init(float dt_) {this->dt = dt_;}

void McuTaskClass::impClass::work() {}

McuTaskClass::McuTaskClass()
: imp(*new impClass()), dc(Data::dataCenterClass::instance()) {}

McuTaskClass::~McuTaskClass() {delete &imp;}

void McuTaskClass::init(const string & name, float dt, int argc, char * argv[])
{
  (void)argc;
  (void)argv;
  taskName = name;
  this->dt = dt;
  imp.init(dt);

  struct sched_param task_param;
  task_param.sched_priority = 80;
  sched_setscheduler(0, SCHED_FIFO, &task_param);

  can.init("can1");

  mcu_info.mcu_online = true;
}

bool McuTaskClass::step()
{
  if (!can.is_ok()) {
    usleep(100000);
    return running;
  }

  dc.shmIoCtrl.get(&dc.ioCtrl);
  bool relay_ctrl_enable = dc.ioCtrl.do_enable;
  mcu_info.relay_ctrl = static_cast<uint8_t>(dc.ioCtrl.do_index);
  mcu_info.relay_val = static_cast<uint8_t>(dc.ioCtrl.do_value);

  uint8_t go_index = static_cast<uint8_t>(dc.ioCtrl.go_index);
  bool motor_ctrl_enable = dc.ioCtrl.go_enable;
  mcu_info.motor_ctrl = static_cast<uint8_t>(dc.ioCtrl.go_value);


  auto now = std::chrono::steady_clock::now();

  if ((mcu_info.relay_ctrl <= 5) && (relay_ctrl_enable == true)) {  // 可控制IO板8路继电器
    if (mcu_info.relay_val == 0 || mcu_info.relay_val == 1) {
      if ((mcu_info.relay_ctrl != last_send_relay_ctrl) ||
        (mcu_info.relay_val != last_send_relay_val))
      {
        WHEEL_LOG_INFO("[MCU]:set RLY{} : {}", mcu_info.relay_ctrl, mcu_info.relay_val);
        uint8_t tx_data[8] = {0};
        tx_data[0] = mcu_info.relay_ctrl;
        tx_data[1] = mcu_info.relay_val;
        can.send(0x101, tx_data, 8);
        last_send_relay_ctrl = mcu_info.relay_ctrl;
        last_send_relay_val = mcu_info.relay_val;
      }
    }
  }

  if ((go_index == 0) && (motor_ctrl_enable == true)) {
    if ((mcu_info.motor_ctrl == 0) || (mcu_info.motor_ctrl == 1) || (mcu_info.motor_ctrl == 2)) {
      if (mcu_info.motor_ctrl != last_send_motor_ctrl) {
        WHEEL_LOG_INFO("[MCU]:set LIFT: {}", mcu_info.motor_ctrl);
        uint8_t tx_data[8] = {0};
        tx_data[0] = mcu_info.motor_ctrl;
        can.send(0x103, tx_data, 8);
        last_send_motor_ctrl = mcu_info.motor_ctrl;
      }
    }
  }

  // if (mcu_info.relay_ctrl != 0xFF) {
  //   uint8_t tx_data[8] = {0};
  //   tx_data[0] = mcu_info.relay_ctrl;
  //   tx_data[1] = mcu_info.relay_val;
  //   can.send(0x101, tx_data, 8);
  //   mcu_info.relay_ctrl = 0xFF;
  // }

  // if (mcu_info.motor_ctrl != 0xFF) {
  //   uint8_t tx_data[8] = {0};
  //   tx_data[0] = mcu_info.motor_ctrl;
  //   can.send(0x103, tx_data, 8);
  //   mcu_info.motor_ctrl = 0xFF;
  // }

  struct can_frame recv_frame;
  int recv_cnt = 0;
  while (can.recv(recv_frame) && recv_cnt < 50) {
    // std::cout << "Recv id:" << std::hex << recv_frame.can_id << ", dlc:" << std::dec
    //             << (int)recv_frame.can_dlc << std::endl;
    recv_parsed(recv_frame);
    recv_cnt++;
  }

  if (
    std::chrono::duration_cast<std::chrono::milliseconds>(now - last_heartbeat_time_).count() >
    500)
  {
    // if (mcu_info.mcu_online == false) {
    //   WHEEL_LOG_ERROR("[MCU]:mcu heartbeat lost,mcu offline");
    // }
    mcu_info.mcu_online = false;
    return running;
  }

  dc.shmIoSense.get(&dc.ioSense);
  for (int i = 0; i < 10; i++) {
    // 继电器状态
    dc.ioSense.do_values[i] = mcu_info.relay_state[i];
  }

  for (int i = 0; i < 5; i++) {
    dc.ioSense.gi[i] = mcu_info.estop_bits[i];
  }

  dc.ioSense.go[0] = mcu_info.motor_state[0];
  dc.ioSense.go[1] = mcu_info.motor_state[1];
  dc.ioSense.go[2] = 0;
  dc.ioSense.go[3] = 0;
  dc.ioSense.go[4] = 0;

  dc.ioSense.ai[0] = mcu_info.ch1_temp;
  dc.ioSense.ai[1] = mcu_info.ch2_temp;
  dc.ioSense.ai[2] = mcu_info.pcb_temp;
  dc.ioSense.ai[3] = static_cast<float>(mcu_info.angle_adc_val);
  dc.ioSense.ai[4] = static_cast<float>(mcu_info.mot_adc_val);
  dc.ioSense.ai[5] = static_cast<float>(mcu_info.light_sensor);
  dc.ioSense.ai[6] = 0.0f;

  for (int i = 0; i < 7; i++) {
    dc.ioSense.ao[i] = 0.0f;
  }

  dc.shmIoSense.set(&dc.ioSense);

  return running;
}

void McuTaskClass::recv_parsed(can_frame & recv_frame)
{
  uint32_t id = recv_frame.can_id & CAN_EFF_MASK;
  //   printf("recv id:0x%x\n", id);
  switch (id) {
    case 0x201:  // STOPS，LED状态RGB
      {
        // 5路急停输入
        for (int i = 0; i < 5; i++) {
          mcu_info.estop_bits[i] = (recv_frame.data[0] >> i) & 0x01;
        }
        mcu_info.led_state = recv_frame.data[1];
        mcu_info.led_r = recv_frame.data[2];
        mcu_info.led_g = recv_frame.data[3];
        mcu_info.led_b = recv_frame.data[4];
        break;
      }
    case 0x202:  // 光照传感器，继电器状态
      {
        // 光强传感器
        mcu_info.light_sensor = static_cast<uint32_t>(
          recv_frame.data[3] << 24 | (recv_frame.data[2] << 16) | (recv_frame.data[1] << 8) |
            recv_frame.data[0]);
        // 10路继电器
        for (int i = 0; i < 8; i++) {
          mcu_info.relay_state[i] = ((recv_frame.data[4] >> i) & 0x01) == 1 ? true : false;
        }

        mcu_info.relay_state[8] = ((recv_frame.data[5] >> 0) & 0x01) == 1 ? true : false;
        mcu_info.relay_state[9] = ((recv_frame.data[5] >> 1) & 0x01) == 1 ? true : false;
        mcu_info.motor_state[0] = (recv_frame.data[5] >> 2) & 0x01;
        mcu_info.motor_state[1] = (recv_frame.data[5] >> 3) & 0x01;
        break;
      }
    case 0x203:
      {
        memcpy(&mcu_info.angle_adc_val, &recv_frame.data[0], 2);
        memcpy(&mcu_info.mot_adc_val, &recv_frame.data[2], 2);
        memcpy(&mcu_info.pcb_temp, &recv_frame.data[4], 4);
        //   std::cout << "angle_adc_val:" << mcu_info.angle_adc_val
        //             << " mot_adc_val:" << mcu_info.mot_adc_val
        //             << " pcb_temp:" << mcu_info.pcb_temp
        //             << std::endl;
        break;
      }
    case 0x204:
      {
        memcpy(&mcu_info.ch1_temp, &recv_frame.data[0], 4);
        memcpy(&mcu_info.ch2_temp, &recv_frame.data[4], 4);
        //   std::cout << "ch1_temp:" << mcu_info.ch1_temp << " ch2_temp:" << mcu_info.ch2_temp
        //             << std::endl;
        break;
      }
    case 0x300:
      {
        if (mcu_info.mcu_online == false) {
          WHEEL_LOG_INFO("[mcu]:mcu online");
        }
        last_heartbeat_time_ = std::chrono::steady_clock::now();
        mcu_info.mcu_online = true;
        break;
      }
    default:
      break;
  }
}

bool McuTaskClass::is_running() {return running;}
}  // namespace Task
