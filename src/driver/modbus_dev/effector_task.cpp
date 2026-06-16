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

#include "effector_task.hpp"

#include <iostream>

#include "logger/logging.hpp"

namespace Task
{
namespace
{
double clamp_binary_gripper(double value)
{
  return value >= 0.5 ? 1.0 : 0.0;
}
}

class effectorTaskClass::impClass
{
public:
  impClass();
  ~impClass();
  void init(float dt_);
  void work();
  float dt;
};

effectorTaskClass::impClass::impClass() {}

effectorTaskClass::impClass::~impClass() {}

void effectorTaskClass::impClass::init(float dt_) {this->dt = dt_;}

void effectorTaskClass::impClass::work() {}

effectorTaskClass::effectorTaskClass()
: imp(*new impClass()), dc(Data::dataCenterClass::instance())
{
}

effectorTaskClass::~effectorTaskClass() {delete &imp;}

void effectorTaskClass::init(const string & name, float dt, int argc, char * argv[])
{
  (void)argc;
  (void)argv;
  // std::cout << "Effectors control task init" << std::endl;
  taskName = name;
  this->dt = dt;
  imp.init(dt);

  struct sched_param task_param;
  task_param.sched_priority = 80;
  sched_setscheduler(0, SCHED_FIFO, &task_param);
  if (effector_init() == true) {
    // std::cout << "Effector control port connect successfully" << std::endl;
    WHEEL_LOG_INFO("[Effector]:effector init successfully");
    dc.gripperOut.gripper[0] = 0.0;
    dc.gripperOut.gripper[1] = 0.0;
    dc.shmGripperOut.set(&dc.gripperOut);
    is_init_end = true;
  } else {
    // std::cout << "Effector control port connect failed!" << std::endl;
    WHEEL_LOG_ERROR("[Effector]:effector init failed!");
  }
}

bool effectorTaskClass::step()
{
  dc.shmGripperIn.get(&dc.gripperIn, true);
  left_target_pos_ = clamp_binary_gripper(dc.gripperIn.gripper[0]) * ctrl_to_tgt; // *90

  if (left_target_pos_ != left_cmd_pos_) {
    left_cmd_pos_ = left_target_pos_;
    left_cmd_changed_ = true;
  } else {
    left_cmd_changed_ = false;
  }

  right_cmd_changed_ = false;

  // std::cout << "left_cmd_pos_: " << left_cmd_pos_ << " left_target_pos_:" << left_target_pos_
  //           << " right_cmd_pos_:" << right_cmd_pos_ << " right_target_pos_:" << right_target_pos_
  //           << " left_cmd_changed_:" << left_cmd_changed_
  //           << " right_cmd_changed_:" << right_cmd_changed_ << std::endl;

  // 发送左夹爪控制命令
  if (left_cmd_changed_ == true) {
    effector_mov(LEFT_SIDE, left_cmd_pos_);
    //   usleep(10000);
  }

  // 100ms周期读取状态
  if (++timer_100ms_ >= 100) {
    timer_100ms_ = 0;
    effector_acquire_status(LEFT_SIDE);
  }

  if (++timer_500ms_ >= 500) {
    timer_500ms_ = 0;
    effector_acquire_error_info(LEFT_SIDE);
  }

  dc.gripperOut.gripper[0] = left_cmd_pos_ > 0.0 ? 1.0 : 0.0;
  dc.gripperOut.gripper[1] = 0.0;
  dc.shmGripperOut.set(&dc.gripperOut);

  return running;
}

bool effectorTaskClass::is_running() {return running;}
}  // namespace Task
