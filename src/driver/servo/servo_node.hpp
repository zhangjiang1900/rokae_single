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
#include <sched.h>
#include <signal.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <iostream>
#include <memory>
#include <string>

#include "logger/logging.hpp"
#include "rclcpp/qos.hpp"
#include "rclcpp/rclcpp.hpp"
#include "servo_driver/check_timer.h"
#include "servo_common/msg/servo_info.hpp"
#include "servo_task.hpp"
#include "share_memory/data_center.h"
#include "task_base/trace.h"
#include "task_common/msg/task_info.hpp"
#include "utils_common/msg/error_pair.hpp"
#include "wheel_error_code/error_code_manager.hpp"
#include "wheel_error_code/error_code_types.hpp"

using wheel_error_code::DriverErrorCode;
using wheel_error_code::ErrorCodeManager;
using wheel_error_code::ErrorObject;
using wheel_error_code::WheelLoongError;

class ServoNode : public rclcpp::Node
{
public:
  explicit ServoNode(const rclcpp::NodeOptions & operations = rclcpp::NodeOptions());
  ~ServoNode();

  bool initialize();
  void start(int argc, char * argv[]);
  static void sig_handle(int sig);

private:
  std::shared_ptr<Task::servoTaskClass> servoTask;
  std::thread publish_thread_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Clock::SharedPtr clock_;
  std::atomic<bool> running_{true};

  Data::dataCenterClass & dc;
  int _heartbeat = 0;
  int _core_id, last_core_;
  ErrorCodeManager * error_mgr_;

  const char * servo_name[4] = {"ZeroErr", "Kinco", "EYou0", "EYou1"};
  servo_node_t * p_servos = nullptr;

  utils_common::msg::ErrorPair err_pair;

  rclcpp::Publisher<servo_common::msg::ServoInfo>::SharedPtr servo_info_pub_;

  bool set_thread_priority(pthread_t thread, int priority);
  void publish_thread_func();
  void publish_servo_info();
};

// global signal handler
static void sig_handle_wrapper(int sig) {ServoNode::sig_handle(sig);}
