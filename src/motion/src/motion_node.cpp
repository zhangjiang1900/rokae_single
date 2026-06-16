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
#include "motion_node.hpp"

#include "ament_index_cpp/get_package_share_directory.hpp"

MotionNode::MotionNode(const rclcpp::NodeOptions & options)
: Node("motion_node", options)
{
  try {
    // 创建发布器和服务
    motion_info_pub_ =
      this->create_publisher<motion_common::msg::MotionInfo>("motion/get_info", 10);
    motion_info_msg = std::make_shared<motion_common::msg::MotionInfo>();

    auto publish_freq = this->declare_parameter("publish_frequency", 20.0);
    my_callback_group_ = this->create_callback_group(rclcpp::CallbackGroupType::Reentrant);

    timer_ = this->create_wall_timer(
      std::chrono::milliseconds(static_cast<int>(1000.0 / publish_freq)),
      std::bind(&MotionNode::publish_motion_info_callback, this), my_callback_group_);
  } catch (const std::exception & e) {
    RCLCPP_ERROR(this->get_logger(), "Constructor error: %s", e.what());
    rclcpp::shutdown();
    throw;
  }
}

MotionNode::~MotionNode() {}

namespace
{
std::unique_ptr<Task::maniTaskClass> g_mani_task;
}  // namespace

void MotionNode::start(int argc, char * argv[])
{
  signal(SIGSEGV, doTrace);
  std::string threadIniPath =
    ament_index_cpp::get_package_share_directory("wheel_utils") + "/config/thread.ini";
  Ini::iniClass iniThread(threadIniPath);
  const int priority = iniThread.getVal("maniTask", "priority");
  const int cpu = iniThread.getVal("maniTask", "cpu");
  const float dt = iniThread.getVal("maniTask", "dt");
  g_mani_task = std::make_unique<Task::maniTaskClass>();
  g_mani_task->init("mani", dt, argc, argv);
  g_mani_task->start(priority, cpu);
}

void MotionNode::publish_motion_info_callback()
{
  try {
    motion_info_msg->heartbeat = heartbeat_++;
    motion_info_msg->error_map.clear();
    // motion_info_msg->ref_coordinate = 0;

    // 发布消息
    motion_info_pub_->publish(*motion_info_msg);
  } catch (const std::exception & e) {
    WHEEL_LOG_ERROR("Error in publish_motion_info_callback: {}", e.what());
  }
}

int main([[maybe_unused]] int argc, char ** argv)
{
  try {
    std::cout << "[Motion]: motion start!!!" << std::endl;
    rclcpp::init(argc, argv);
    auto motion_node = std::make_shared<MotionNode>();
    motion_node->start(argc, argv);
    rclcpp::spin(motion_node);
  } catch (const std::exception & e) {
    WHEEL_LOG_ERROR("Motion 主循环异常结束: {}", e.what());
  }
  if (g_mani_task != nullptr) {
    g_mani_task->stop();
    g_mani_task->join();
    g_mani_task.reset();
  }
  rclcpp::shutdown();
  return 0;
}
