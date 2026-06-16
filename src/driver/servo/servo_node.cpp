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

#include "servo_node.hpp"

#include <sched.h>
#include <sys/resource.h>

#include <ament_index_cpp/get_package_share_directory.hpp>

static ServoNode * g_node = nullptr;

ServoNode::ServoNode(const rclcpp::NodeOptions & options)
: Node("servo_node", options), dc(Data::dataCenterClass::instance())
{
  _core_id = 1;
  last_core_ = -1;
  _heartbeat = 0;

  g_node = this;

  p_servos = get_servos();
  if (p_servos == nullptr) {
    std::cout << "p_servos is nullptr" << std::endl;
  }
}

ServoNode::~ServoNode()
{
  std::cout << "[ServoNode] Destructor" << std::endl;

  running_ = false;

  if (publish_thread_.joinable()) {
    publish_thread_.join();
  }

  if (servoTask) {
    servoTask->stop();
    servoTask.reset();
  }
}

bool ServoNode::initialize()
{
  rclcpp::QoSInitialization qos_init(
    rmw_qos_profile_default.history, rmw_qos_profile_default.depth);

  rclcpp::QoS qos(qos_init, rmw_qos_profile_default);
  qos.keep_last(10);

  clock_ = this->get_clock();

  servo_info_pub_ = this->create_publisher<servo_common::msg::ServoInfo>("servo_info", qos);
  publish_thread_ = std::thread(&ServoNode::publish_thread_func, this);
  pthread_t thread_handle = publish_thread_.native_handle();
  if (!set_thread_priority(thread_handle, 90)) {
    RCLCPP_WARN(this->get_logger(), "Unable set puiblish thread priority, set default value");
    return false;
  }

  servos_online_init();

  error_mgr_ = &ErrorCodeManager::GetInstance();
  error_mgr_->LoadConfig();

  return true;
}

void ServoNode::publish_thread_func()
{
  const auto interval =
    std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::milliseconds(8));
  auto next_run_time = std::chrono::steady_clock::now();

  while (rclcpp::ok() && running_) {
    std::this_thread::sleep_until(next_run_time);
    publish_servo_info();
    next_run_time += interval;

    auto now = std::chrono::steady_clock::now();
    if (next_run_time < now) {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *clock_, 1000,
        "Servo publish thread overload, cann't keep 8ms period!");
      next_run_time = now + interval;
    }
  }

  RCLCPP_INFO(this->get_logger(), "Publish thread exited");
}

void ServoNode::publish_servo_info()
{
  try {
    servo_common::msg::ServoInfo msg;
    err_pair.error_msg = " ";
    err_pair.error_code = 0;
    if (error_mgr_ == nullptr) {
      return;
    }

    if (servoTask) {
      if (servoTask->is_servos_inited == false) {
        _heartbeat++;
        err_pair.error_msg = " ";
        err_pair.error_code = 0;
        msg.heartbeat = _heartbeat;
        msg.error_map.push_back(err_pair);
        servo_info_pub_->publish(msg);
        return;
      }
    }

    ErrorObject error_obj;
    if (p_servos[0].online == false) {
      error_obj = error_mgr_->GetErrorByEnum(DriverErrorCode::kHeadPitchServoOfflineError);
      err_pair.error_code = error_obj.error_code;
      err_pair.error_msg = "Head pitch servo offline";
      msg.error_map.push_back(err_pair);
      WHEEL_LOG_WARNING("[Servo]:Head pitch servo offline.");
    } else if (p_servos[0].inited_ok == false) {
      error_obj = error_mgr_->GetErrorByEnum(DriverErrorCode::kHeadPitchServoInitFailed);
      err_pair.error_code = error_obj.error_code;
      err_pair.error_msg = "Head pitch servo inited failed";
      msg.error_map.push_back(err_pair);
      WHEEL_LOG_WARNING("[Servo]:Head pitch servo inited failed.");
    } else if (p_servos[0].enable_ok == false) {
      error_obj = error_mgr_->GetErrorByEnum(DriverErrorCode::kHeadPitchServoEnabledError);
      err_pair.error_code = error_obj.error_code;
      err_pair.error_msg = "Head pitch servo enabled failed,error:" + std::to_string(
        p_servos[0].error_code);
      msg.error_map.push_back(err_pair);
      WHEEL_LOG_ERROR("[Servo]:Head pitch servo enabled failed,error:{}", p_servos[0].error_code);
    } else if (p_servos[0].disable_ok == false) {
      error_obj = error_mgr_->GetErrorByEnum(DriverErrorCode::kHeadPitchServoDisabledError);
      err_pair.error_code = error_obj.error_code;
      err_pair.error_msg = "Head pitch servo disabled failed,error:" + std::to_string(
        p_servos[0].error_code);
      msg.error_map.push_back(err_pair);
      WHEEL_LOG_ERROR("[Servo]:Head pitch servo disabled failed,error:{}", p_servos[0].error_code);
    } else if (p_servos[0].error_code != 0) {
      error_obj = error_mgr_->GetErrorByEnum(DriverErrorCode::kHeadPitchServoFault);
      err_pair.error_code = error_obj.error_code;
      err_pair.error_msg = "Head pitch servo fault,error:" + std::to_string(p_servos[0].error_code);
      msg.error_map.push_back(err_pair);
      WHEEL_LOG_ERROR("[Servo]:Head pitch servo fault,error:{}", p_servos[0].error_code);
    }

    if (p_servos[1].online == false) {
      error_obj = error_mgr_->GetErrorByEnum(DriverErrorCode::kHeadRotateServoOfflineError);
      err_pair.error_code = error_obj.error_code;
      err_pair.error_msg = "Head rotate servo offline";
      msg.error_map.push_back(err_pair);
      WHEEL_LOG_WARNING("[Servo]:Head rotate servo offline.");
    } else if (p_servos[1].inited_ok == false) {
      error_obj = error_mgr_->GetErrorByEnum(DriverErrorCode::kHeadRotateServoInitFailed);
      err_pair.error_code = error_obj.error_code;
      err_pair.error_msg = "Head rotate servo inited failed";
      msg.error_map.push_back(err_pair);
      WHEEL_LOG_WARNING("[Servo]:Head rotate servo inited failed.");
    } else if (p_servos[1].enable_ok == false) {
      error_obj = error_mgr_->GetErrorByEnum(DriverErrorCode::kHeadRotateServoEnabledError);
      err_pair.error_code = error_obj.error_code;
      err_pair.error_msg = "Head rotate servo enabled failed,error:" + std::to_string(
        p_servos[1].error_code);
      msg.error_map.push_back(err_pair);
      WHEEL_LOG_ERROR("[Servo]:Head rotate servo enabled failed,error:{}", p_servos[1].error_code);
    } else if (p_servos[1].disable_ok == false) {
      error_obj = error_mgr_->GetErrorByEnum(DriverErrorCode::kHeadRotateServoDisabledError);
      err_pair.error_code = error_obj.error_code;
      err_pair.error_msg = "Head rotate servo disabled failed,error:" + std::to_string(
        p_servos[1].error_code);
      msg.error_map.push_back(err_pair);
      WHEEL_LOG_ERROR("[Servo]:Head rotate servo disabled failed,error:{}", p_servos[1].error_code);
    } else if (p_servos[1].error_code != 0) {
      error_obj = error_mgr_->GetErrorByEnum(DriverErrorCode::kHeadRotateServoFault);
      err_pair.error_code = error_obj.error_code;
      err_pair.error_msg = "Head rotate servo fault,error:" +
        std::to_string(p_servos[1].error_code);
      msg.error_map.push_back(err_pair);
      WHEEL_LOG_ERROR("[Servo]:Head rotate servo fault,error:{}", p_servos[1].error_code);
    }

    if (p_servos[2].online == false) {
      error_obj = error_mgr_->GetErrorByEnum(DriverErrorCode::kWaistPitchServoOfflineError);
      err_pair.error_code = error_obj.error_code;
      err_pair.error_msg = "Waist pitch servo offline";
      msg.error_map.push_back(err_pair);
      WHEEL_LOG_WARNING("[Servo]:Waist pitch servo offline.");
    } else if (p_servos[2].inited_ok == false) {
      error_obj = error_mgr_->GetErrorByEnum(DriverErrorCode::kWaistPitchServoInitFailed);
      err_pair.error_code = error_obj.error_code;
      err_pair.error_msg = "Waist pitch servo inited failed";
      msg.error_map.push_back(err_pair);
      WHEEL_LOG_WARNING("[Servo]:Waist pitch servo inited failed.");
    } else if (p_servos[2].enable_ok == false) {
      error_obj = error_mgr_->GetErrorByEnum(DriverErrorCode::kWaistPitchServoEnabledError);
      err_pair.error_code = error_obj.error_code;
      err_pair.error_msg = "Waist pitch servo enabled failed,error:" + std::to_string(
        p_servos[2].error_code);
      msg.error_map.push_back(err_pair);
      WHEEL_LOG_ERROR("[Servo]:Waist pitch servo enabled failed,error:{}", p_servos[2].error_code);
    } else if (p_servos[2].disable_ok == false) {
      error_obj = error_mgr_->GetErrorByEnum(DriverErrorCode::kWaistPitchServoDisabledError);
      err_pair.error_code = error_obj.error_code;
      err_pair.error_msg =
        "Waist pitch servo disabled failed,error:" + std::to_string(p_servos[2].error_code);
      msg.error_map.push_back(err_pair);
      WHEEL_LOG_ERROR("[Servo]:Waist pitch servo disabled failed,error:{}", p_servos[2].error_code);
    } else if (p_servos[2].error_code != 0) {
      error_obj = error_mgr_->GetErrorByEnum(DriverErrorCode::kWaistPitchServoFault);
      err_pair.error_code = error_obj.error_code;
      err_pair.error_msg = "Waist pitch servo fault,error:" +
        std::to_string(p_servos[2].error_code);
      msg.error_map.push_back(err_pair);
      WHEEL_LOG_ERROR("[Servo]:waist pitch servo fault,error:{}", p_servos[2].error_code);
    }

    if (p_servos[3].online == false) {
      error_obj = error_mgr_->GetErrorByEnum(DriverErrorCode::kWaistLiftServoOfflineError);
      err_pair.error_code = error_obj.error_code;
      err_pair.error_msg = "Waist lift servo offline";
      msg.error_map.push_back(err_pair);
      WHEEL_LOG_WARNING("[Servo]:Waist lift servo offline.");
    } else if (p_servos[3].inited_ok == false) {
      error_obj = error_mgr_->GetErrorByEnum(DriverErrorCode::kWaistLiftServoInitFailed);
      err_pair.error_code = error_obj.error_code;
      err_pair.error_msg = "Waist lift servo inited failed";
      msg.error_map.push_back(err_pair);
      WHEEL_LOG_WARNING("[Servo]:Waist lift servo inited failed.");
    } else if (p_servos[3].enable_ok == false) {
      error_obj = error_mgr_->GetErrorByEnum(DriverErrorCode::kWaistLiftServoEnabledError);
      err_pair.error_code = error_obj.error_code;
      err_pair.error_msg = "Waist lift servo enabled failed,error:" + std::to_string(
        p_servos[3].error_code);
      msg.error_map.push_back(err_pair);
      WHEEL_LOG_ERROR("[Servo]:Waist lift servo enabled failed,error:{}", p_servos[3].error_code);
    } else if (p_servos[3].disable_ok == false) {
      error_obj = error_mgr_->GetErrorByEnum(DriverErrorCode::kWaistLiftServoDisabledError);
      err_pair.error_code = error_obj.error_code;
      err_pair.error_msg = "Waist lift servo disabled failed,error:" + std::to_string(
        p_servos[3].error_code);
      msg.error_map.push_back(err_pair);
      WHEEL_LOG_ERROR("[Servo]:Waist lift servo disabled failed,error:{}", p_servos[3].error_code);
    } else if (p_servos[3].error_code != 0) {
      error_obj = error_mgr_->GetErrorByEnum(DriverErrorCode::kWaistLiftServoFault);
      err_pair.error_code = error_obj.error_code;
      err_pair.error_msg = "Waist lift servo fault,error:" + std::to_string(p_servos[3].error_code);
      msg.error_map.push_back(err_pair);
      WHEEL_LOG_ERROR("[Servo]:Waist lift servo fault,error:{}", p_servos[3].error_code);
    }

    if (err_pair.error_code == 0) {
      _heartbeat++;
      err_pair.error_msg = " ";
      msg.error_map.push_back(err_pair);
    }

    msg.heartbeat = _heartbeat;
    servo_info_pub_->publish(msg);
  } catch (const std::exception & e) {
  }
}

bool ServoNode::set_thread_priority(pthread_t thread, int priority)
{
  // std::cout << "ServoNode set_thread_priority" << std::endl;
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

void ServoNode::sig_handle(int sig)
{
  (void)sig;
  if (g_node) {
    g_node->running_ = false;
    WHEEL_LOG_INFO("[Servo]:Signal received, shutdown ROS2 ServoNode...");
  }

  if (g_node->servoTask) {
    g_node->servoTask->stop();
    g_node->servoTask.reset();
  }
  g_node->servoTask = nullptr;

  usleep(10000);

  rclcpp::shutdown();
}

void ServoNode::start(int argc, char * argv[])
{
  signal(SIGINT, sig_handle_wrapper);
  signal(SIGTERM, sig_handle_wrapper);
  signal(SIGSEGV, doTrace);

  std::string package_share_directory = ament_index_cpp::get_package_share_directory("wheel_utils");
  std::string thread_config_path = package_share_directory + "/config/thread.ini";
  Ini::iniClass iniThread(thread_config_path);
  int priority = iniThread.getVal("servoTask", "priority");
  int cpu = iniThread.getVal("servoTask", "cpu");
  float dt = iniThread.getVal("servoTask", "dt");

  servoTask = std::make_shared<Task::servoTaskClass>();
  servoTask->init("servo", dt, argc, argv);
  servoTask->start(priority, cpu);
  WHEEL_LOG_INFO("[Servo]:servo task started");
}

int main(int argc, char ** argv)
{
  wheel_utils::common::SpdlogHelper log_helper{};
  log_helper.SetLogPath("driver", "servo_log");
  wheel_utils::common::InitializeWheelLogger(&log_helper);

  struct rlimit core_limit;
  core_limit.rlim_cur = RLIM_INFINITY;
  core_limit.rlim_max = RLIM_INFINITY;
  setrlimit(RLIMIT_CORE, &core_limit);
  WHEEL_LOG_INFO("[Servo]:Start servo node...");

  try {
    rclcpp::init(argc, argv);
    auto servo_node = std::make_shared<ServoNode>();

    if (!servo_node->initialize()) {
      RCLCPP_FATAL(servo_node->get_logger(), "ServoNode initialize failed");
      WHEEL_LOG_ERROR("[Servo]:ServoNode initialize failed,exit...");
      rclcpp::shutdown();
      return 1;
    }

    WHEEL_LOG_INFO("[Servo]:servo node initialized successfully");
    servo_node->start(argc, argv);

    rclcpp::spin(servo_node);
    WHEEL_LOG_INFO("[Servo]:servo node shutdown.");
  } catch (const std::exception & e) {
    std::cerr << "ServoNode exception" << e.what() << std::endl;
    return 1;
  }

  rclcpp::shutdown();
  // WHEEL_LOG_INFO("[Servo]:servo node closed.");
  return 0;
}
