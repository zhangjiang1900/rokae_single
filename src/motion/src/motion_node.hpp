/*
Copyright 2025 国家地方共建人形机器人创新中心/人形机器人(上海)有限公司, https://www.openloong.net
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
#include <atomic>
#include <memory>
#include <string>

#include "manipulation.hpp"
#include "motion_common/msg/motion_info.hpp"
#include "rclcpp/qos.hpp"
#include "rclcpp/rclcpp.hpp"
#include "task_base/trace.h"
#include "utils_common/msg/error_pair.hpp"

class MotionNode : public rclcpp::Node
{
public:
  explicit MotionNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~MotionNode();
  rclcpp::CallbackGroup::SharedPtr get_server_callback_group() const {return my_callback_group_;}

  void start(int argc, char * argv[]);

private:
  std::shared_timed_mutex data_mutex_;
  rclcpp::CallbackGroup::SharedPtr my_callback_group_;
  rclcpp::TimerBase::SharedPtr timer_;
  int heartbeat_ = 0;
  // topic
  void publish_motion_info_callback();
  rclcpp::Publisher<motion_common::msg::MotionInfo>::SharedPtr motion_info_pub_;
  std::shared_ptr<motion_common::msg::MotionInfo> motion_info_msg;
  // TODO(lizihan): 提供读取motion_config中motion_config.yaml的服务,更新tool
};
