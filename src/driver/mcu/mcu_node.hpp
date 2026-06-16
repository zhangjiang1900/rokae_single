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

#include <iostream>
#include <memory>
#include <string>

#include "io_common/msg/io_info.hpp"
#include "logger/logging.hpp"
#include "mcu_task.hpp"
#include "rclcpp/qos.hpp"
#include "rclcpp/rclcpp.hpp"
#include "task_base/trace.h"
#include "task_common/msg/task_info.h"
#include "utils_common/msg/error_pair.hpp"
#include "wheel_error_code/error_code_manager.hpp"
#include "wheel_error_code/error_code_types.hpp"

using wheel_error_code::DriverErrorCode;
using wheel_error_code::ErrorCodeManager;
using wheel_error_code::ErrorObject;
using wheel_error_code::WheelLoongError;

class McuNode : public rclcpp::Node
{
public:
  explicit McuNode(const rclcpp::NodeOptions & operations = rclcpp::NodeOptions());
  ~McuNode();

  bool initialize();
  void start(int argc, char * argv[]);
  static void sig_handler(int sig);

private:
  std::shared_ptr<Task::McuTaskClass> mcuTask;
  Task::mcu_info_t * p_mcuInfo = nullptr;
  std::thread publish_thread_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Clock::SharedPtr clock_;

  Data::dataCenterClass & dc;
  int _heartbeat = 0;
  int _core_id, last_core_;
  ErrorCodeManager * error_mgr_;

  utils_common::msg::ErrorPair err_pair;

  rclcpp::Publisher<io_common::msg::IoInfo>::SharedPtr io_info_pub_;

  bool set_thread_priority(pthread_t thread, int priority);
  void publish_thread_func();
  void publish_io_info();
};

// global signal handler
static void sig_handle_wrapper(int sig) {McuNode::sig_handler(sig);}
