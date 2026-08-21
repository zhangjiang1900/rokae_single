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

#include "effector_node.hpp"

#include <sys/resource.h>

#include <filesystem>
#include <ament_index_cpp/get_package_share_directory.hpp>

static EffectorNode * p_effector_node = nullptr;

namespace
{
std::string describe_left_effector_error(uint16_t error_info)
{
  std::string desc;
  auto add = [&desc](const char * name) {
      if (!desc.empty()) {
        desc += "|";
      }
      desc += name;
    };
  if (error_info & 0x0001) {add("min_position_limit");}
  if (error_info & 0x0002) {add("max_position_limit");}
  if (error_info & 0x0004) {add("trajectory_overshoot");}
  if (error_info & 0x0008) {add("overspeed");}
  if (error_info & 0x0010) {add("overcurrent");}
  if (error_info & 0x0020) {add("overvoltage");}
  if (error_info & 0x0040) {add("undervoltage");}
  if (error_info & 0x0080) {add("overtemperature");}
  if (error_info & 0x0100) {add("undertemperature");}
  if (error_info & 0x0200) {add("hardware_fault");}
  if (error_info & 0x0400) {add("not_calibrated");}
  if (error_info & 0x0800) {add("spi_comm_fault");}
  if (desc.empty()) {
    desc = "unknown";
  }
  return desc;
}
}  // namespace

EffectorNode::EffectorNode(const rclcpp::NodeOptions & options)
: Node("effector_node", options), dc(Data::dataCenterClass::instance())
{
  _core_id = 1;
  last_core_ = -1;
  _heartbeat = 0;

  p_left_status = acquire_effectorStatus_ptr(LEFT_SIDE);
  if (!p_left_status) {
    WHEEL_LOG_ERROR("[Effector]:left effector status struct acquire failed");
  }

  p_effector_node = this;
}

EffectorNode::~EffectorNode()
{
  std::cout << "[EffectorNode] Destructor" << std::endl;
  if (effectorTask) {
    effectorTask->stop();
    effectorTask.reset();
  }

  if (publish_thread_.joinable()) {
    publish_thread_.join();
    usleep(10000);
  }
}

bool EffectorNode::initialize()
{
  // 读取effector_config.yaml配置文件
  wheel_utils::wheel_config::WheelConfig effector_config(
      "/home/zj/rokae_single/src/config/effector_config/effector_config.yaml");
  // 读取但个字段
  cfg_type = effector_config.require<std::string>("effector_setup[1].type");
  cfg_driver = effector_config.require<std::string>("effector_setup[1].driver");
  cfg_enable = effector_config.require<bool>("effector_setup[1].enable");
  WHEEL_LOG_INFO("[Effector]:effector_config type:{}", cfg_type);
  WHEEL_LOG_INFO("[Effector]:effector_config driver:{}", cfg_driver);
  WHEEL_LOG_INFO("[Effector]:effector_config enable:{}", cfg_enable);

  if (cfg_enable == true) 
  {
    rclcpp::QoSInitialization qos_init(rmw_qos_profile_default.history,
                                       rmw_qos_profile_default.depth);

    rclcpp::QoS qos(qos_init, rmw_qos_profile_default);
    qos.keep_last(10);

    clock_ = this->get_clock();

    effector_info_pub_ =
        this->create_publisher<effector_common::msg::EffectorInfo>("effector_info", qos);

    publish_thread_ = std::thread(&EffectorNode::publish_thread_func, this);
    pthread_t thread_handle = publish_thread_.native_handle();
    if (!set_thread_priority(thread_handle, 90)) {
      RCLCPP_WARN(this->get_logger(), "Unable set puiblish thread priority, set default value");
    }

    error_mgr_ = &ErrorCodeManager::GetInstance();
    error_mgr_->LoadConfig();
  }

  return true;
}

void EffectorNode::publish_thread_func()
{
  const auto interval =
    std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::milliseconds(8));
  auto next_run_time = std::chrono::steady_clock::now();

  while (rclcpp::ok()) {
    std::this_thread::sleep_until(next_run_time);
    publish_effector_info();
    next_run_time += interval;

    auto now = std::chrono::steady_clock::now();
    if (next_run_time < now) {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *clock_, 1000,
        "Effector publish thread overload, cann't keep 8ms period!");
      next_run_time = now + interval;
    }
  }

  RCLCPP_INFO(this->get_logger(), "Publish thread exited");
}

void EffectorNode::publish_effector_info()
{
  try {
    if ((error_mgr_ == nullptr) || (p_left_status == nullptr)) {
      return;
    }

    if (effectorTask && (effectorTask->is_init_end == false)) {
      return;
    }

    effector_common::msg::EffectorInfo msg;
    if (p_left_status->is_online == true) {
      _heartbeat++;
    }

    ErrorObject error_obj;

    err_pair.error_code = 0;
    if (p_left_status->is_online == false) {
      error_obj = error_mgr_->GetErrorByEnum(DriverErrorCode::kLeftEffectorOffline);
      err_pair.error_code = error_obj.error_code;
      err_pair.error_msg = "Left effector offline.";
      WHEEL_LOG_ERROR("[Effector]:left effector offline.");
      msg.error_map.push_back(err_pair);
    }

    if (p_left_status->error_info != 0) {
      error_obj = error_mgr_->GetErrorByEnum(DriverErrorCode::kLeftEffectorFault);
      err_pair.error_code = error_obj.error_code;
      err_pair.error_msg = "Left effectors in error.";
      static uint16_t last_logged_left_error = 0;
      static auto last_left_error_log_time = std::chrono::steady_clock::time_point{};
      const auto now = std::chrono::steady_clock::now();
      const bool error_changed = p_left_status->error_info != last_logged_left_error;
      const bool log_due =
        now - last_left_error_log_time >= std::chrono::milliseconds(1000);
      if (error_changed || log_due) {
        last_logged_left_error = p_left_status->error_info;
        last_left_error_log_time = now;
        WHEEL_LOG_ERROR(
          "[Effector]:left effector in error state, error_info=0x{:04X} bits={}",
          p_left_status->error_info,
          describe_left_effector_error(p_left_status->error_info));
      }
      msg.error_map.push_back(err_pair);
    }

    if (err_pair.error_code == 0) {
      err_pair.error_msg = " ";
      msg.error_map.push_back(err_pair);
    }

    msg.heartbeat = _heartbeat;
    effector_info_pub_->publish(msg);
    // printf("[EffectorNode Publisher]");
  } catch (const std::exception & e) {
  }
}

bool EffectorNode::set_thread_priority(pthread_t thread, int priority)
{
  if (priority < 1 || priority > 99) {
    RCLCPP_ERROR(
      this->get_logger(), "Servo publish thread priority should set between 1~99, current value:%d",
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

void EffectorNode::sig_handler(int sig)
{
  (void)sig;
  std::cout << "[EffectorNode] Signal received, shutdown ROS2 EffectorNode..." << std::endl;

  if (p_effector_node && p_effector_node->effectorTask) {
    p_effector_node->effectorTask->stop();
    usleep(10000);
  }
  rclcpp::shutdown();
}

void EffectorNode::start(int argc, char * argv[])
{
  signal(SIGINT, sig_handle_wrapper);
  signal(SIGTERM, sig_handle_wrapper);
  // signal(SIGSEGV, doTrace);

  std::string package_share_directory = ament_index_cpp::get_package_share_directory("wheel_utils");
  std::string thread_config_path = package_share_directory + "/config/thread.ini";
  Ini::iniClass iniThread(thread_config_path);
  int priority = iniThread.getVal("effectorTask", "priority");
  int cpu = iniThread.getVal("effectorTask", "cpu");
  float dt = iniThread.getVal("effectorTask", "dt");

  if(cfg_enable == true)
  {
    effectorTask = std::make_shared<Task::effectorTaskClass>();
    effectorTask->init("effector", dt, argc, argv);
    effectorTask->start(priority, cpu);
    WHEEL_LOG_INFO("[Effector]:effector task started");
  }
  else
  {
    WHEEL_LOG_INFO("[Effector]:effectors were controlled by arms, return");
  }
}

int main(int argc, char ** argv)
{
  wheel_utils::common::SpdlogHelper log_helper{};
  log_helper.SetLogPath("/home/zj/rokae_single/logs/driver", "effector_log");
  wheel_utils::common::InitializeWheelLogger(&log_helper);

  struct rlimit core_limit;
  core_limit.rlim_cur = RLIM_INFINITY;
  core_limit.rlim_max = RLIM_INFINITY;
  setrlimit(RLIMIT_CORE, &core_limit);
  WHEEL_LOG_INFO("[Effector]:Start effector node...");

  try {
    rclcpp::init(argc, argv);
    auto effector_node = std::make_shared<EffectorNode>();

    if (!effector_node->initialize()) {
      RCLCPP_FATAL(effector_node->get_logger(), "EffectorNode initialize failed");
      WHEEL_LOG_ERROR("[Effector]:EffectorNode initialize failed");
      rclcpp::shutdown();
      return 1;
    }

    WHEEL_LOG_INFO("[Effector]:effector node initialized successfully");
    effector_node->start(argc, argv);

    while (rclcpp::ok()) {
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }

    WHEEL_LOG_INFO("[Effector]:effector node shutdown.");
  } catch (const std::exception & e) {
    std::cerr << "EffectorNode exception" << e.what() << std::endl;
    return 1;
  }

  rclcpp::shutdown();
  return 0;
}
