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

#include "mcu_node.hpp"

#include <sys/resource.h>

#include <ament_index_cpp/get_package_share_directory.hpp>

static McuNode * p_mcu_node = nullptr;

McuNode::McuNode(const rclcpp::NodeOptions & options)
: Node("mcu_node", options), dc(Data::dataCenterClass::instance())
{
  _core_id = 1;
  last_core_ = -1;
  _heartbeat = 0;
  p_mcu_node = this;
}

McuNode::~McuNode()
{
  WHEEL_LOG_INFO("[mcu]:Destructor");
  if (mcuTask) {
    mcuTask->stop();
    mcuTask.reset();
  }

  if (publish_thread_.joinable()) {
    publish_thread_.join();
  }
}

bool McuNode::initialize()
{
  rclcpp::QoSInitialization qos_init(
    rmw_qos_profile_default.history, rmw_qos_profile_default.depth);

  rclcpp::QoS qos(qos_init, rmw_qos_profile_default);
  qos.keep_last(10);

  clock_ = this->get_clock();

  io_info_pub_ = this->create_publisher<io_common::msg::IoInfo>("io_info", qos);

  publish_thread_ = std::thread(&McuNode::publish_thread_func, this);
  pthread_t thread_handle = publish_thread_.native_handle();

  if (!set_thread_priority(thread_handle, 80)) {
    RCLCPP_WARN(this->get_logger(), "Unable set puiblish thread priority, set default value");
  }

  error_mgr_ = &ErrorCodeManager::GetInstance();
  error_mgr_->LoadConfig();

  return true;
}

void McuNode::publish_thread_func()
{
  std::this_thread::sleep_for(std::chrono::seconds(1));  // 延迟1秒
  const auto interval =
    std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::milliseconds(8));
  auto next_run_time = std::chrono::steady_clock::now();
  while (rclcpp::ok()) {
    std::this_thread::sleep_until(next_run_time);
    publish_io_info();
    next_run_time += interval;

    auto now = std::chrono::steady_clock::now();
    if (next_run_time < now) {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *clock_, 1000, "mcu publish thread overload, cann't keep 8ms period!");
      next_run_time = now + interval;
    }
  }

  RCLCPP_INFO(this->get_logger(), "Publish thread exited");
}

void McuNode::publish_io_info()
{
  if (p_mcuInfo == nullptr || error_mgr_ == nullptr) {
    return;
  }
  try {
    io_common::msg::IoInfo msg;
    ErrorObject error_obj;
    if (p_mcuInfo->mcu_online == false) {
      error_obj = error_mgr_->GetErrorByEnum(DriverErrorCode::kMcuOffline);
      err_pair.error_msg = "mcu offline";
      err_pair.error_code = error_obj.error_code;
      msg.heartbeat = _heartbeat;
      msg.error_map.push_back(err_pair);
      io_info_pub_->publish(msg);
      WHEEL_LOG_ERROR("[mcu]:mcu dev offline");
      return;
    }

    err_pair.error_msg = "";
    err_pair.error_code = 0;

    _heartbeat++;
    msg.heartbeat = _heartbeat;
    msg.error_map.push_back(err_pair);
    io_info_pub_->publish(msg);
  } catch (const std::exception & e) {
  }
}

bool McuNode::set_thread_priority(pthread_t thread, int priority)
{
  if (priority < 1 || priority > 99) {
    RCLCPP_ERROR(
      this->get_logger(), "mcu publish thread priority should set between 1~99, current value:%d",
      priority);
    return false;
  }

  struct sched_param param;
  param.sched_priority = priority;
  if (pthread_setschedparam(thread, SCHED_FIFO, &param) != 0) {
    RCLCPP_ERROR(this->get_logger(), "Set thread priority failed:%s", strerror(errno));
    RCLCPP_WARN(this->get_logger(), "Runtime priority need root authority");
    return false;
  }

  int policy;
  if (pthread_getschedparam(thread, &policy, &param) == 0) {
    RCLCPP_INFO(
      this->get_logger(), "Thread priority set successfully:%d (policy: %s)", param.sched_priority,
      (policy == SCHED_FIFO) ? "SCHED_FIFO" : "Unknown");
  }
  return true;
}

void McuNode::sig_handler(int sig)
{
  (void)sig;
  WHEEL_LOG_INFO("[mcu node]:signal received, shutdown ROS2 mcu node...");

  if (p_mcu_node && p_mcu_node->mcuTask) {
    p_mcu_node->mcuTask->stop();
    usleep(10000);
  }

  rclcpp::shutdown();
}

void McuNode::start(int argc, char * argv[])
{
  signal(SIGINT, sig_handle_wrapper);
  signal(SIGTERM, sig_handle_wrapper);
  // signal(SIGSEGV, doTrace);

  std::string package_share_directory = ament_index_cpp::get_package_share_directory("wheel_utils");
  std::string thread_config_path = package_share_directory + "/config/thread.ini";
  Ini::iniClass iniThread(thread_config_path);
  int priority = iniThread.getVal("mcuTask", "priority");
  int cpu = iniThread.getVal("mcuTask", "cpu");
  float dt = iniThread.getVal("mcuTask", "dt");

  mcuTask = std::make_shared<Task::McuTaskClass>();
  mcuTask->init("mcu", dt, argc, argv);
  mcuTask->start(priority, cpu);
  p_mcuInfo = mcuTask->acquire_mcu_info();

  WHEEL_LOG_INFO("[mcu]:mcu task started");
}

int main(int argc, char ** argv)
{
  wheel_utils::common::SpdlogHelper log_helper{};
  log_helper.SetLogPath("driver", "mcu_log");
  wheel_utils::common::InitializeWheelLogger(&log_helper);

  struct rlimit core_limit;
  core_limit.rlim_cur = RLIM_INFINITY;
  core_limit.rlim_max = RLIM_INFINITY;
  setrlimit(RLIMIT_CORE, &core_limit);
  WHEEL_LOG_INFO("[mcu]:Start mcu node...");

  try {
    rclcpp::init(argc, argv);
    auto mcu_node = std::make_shared<McuNode>();

    if (!mcu_node->initialize()) {
      // std::cout << "McuNode initialize failed" << std::endl;
      WHEEL_LOG_ERROR("[mcu]:McuNode initialize failed");
      rclcpp::shutdown();
      return 1;
    }

    WHEEL_LOG_INFO("[mcu]:mcu node initialized successfully");
    mcu_node->start(argc, argv);

    rclcpp::executors::MultiThreadedExecutor exec;
    exec.add_node(mcu_node);
    exec.spin();
  } catch (const std::exception & e) {
    std::cerr << "McuNode exception" << e.what() << std::endl;
    return 1;
  }

  WHEEL_LOG_INFO("[mcu]:mcu node shutdown...");
  rclcpp::shutdown();
  return 0;
}
