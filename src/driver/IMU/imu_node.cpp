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

#include "imu_node.hpp"

#include <sys/resource.h>

#include <ament_index_cpp/get_package_share_directory.hpp>

static IMUNode * p_imu_node = nullptr;

IMUNode::IMUNode(const rclcpp::NodeOptions & options)
: Node("IMU_node", options), dc(Data::dataCenterClass::instance())
{
  _core_id = 1;
  last_core_ = -1;
  _heartbeat = 0;
  p_parsed_data = imu_get_data();
  p_imu_node = this;
}

IMUNode::~IMUNode()
{
  WHEEL_LOG_INFO("[IMU]:Destructor");
  if (IMUTask) {
    IMUTask->stop();
    IMUTask.reset();
  }

  if (publish_thread_.joinable()) {
    publish_thread_.join();
  }
}

bool IMUNode::initialize()
{
  rclcpp::QoSInitialization qos_init(
    rmw_qos_profile_default.history, rmw_qos_profile_default.depth);

  rclcpp::QoS qos(qos_init, rmw_qos_profile_default);
  qos.keep_last(10);

  clock_ = this->get_clock();

  imu_info_pub_ = this->create_publisher<imu_common::msg::IMUInfo>("imu_info", qos);

  imu_data_pub_ = this->create_publisher<sensor_msgs::msg::Imu>("imu_data", 10);

  publish_thread_ = std::thread(&IMUNode::publish_thread_func, this);
  // publish_imu_thread_ = std::thread(&IMUNode::publish_imu_info, this);
  pthread_t thread_handle = publish_thread_.native_handle();

  if (!set_thread_priority(thread_handle, 90)) {
    RCLCPP_WARN(this->get_logger(), "Unable set puiblish thread priority, set default value");
  }

  imu_online_ = true;

  error_mgr_ = &ErrorCodeManager::GetInstance();
  error_mgr_->LoadConfig();

  return true;
}

void IMUNode::publish_thread_func()
{
  const auto interval =
    std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::milliseconds(10));
  auto next_run_time = std::chrono::steady_clock::now();

  while (rclcpp::ok()) {
    std::this_thread::sleep_until(next_run_time);
    publish_imu_data();
    publish_imu_info();
    next_run_time += interval;

    auto now = std::chrono::steady_clock::now();
    if (next_run_time < now) {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *clock_, 1000, "IMU publish thread overload, cann't keep 8ms period!");
      next_run_time = now + interval;
    }
  }

  RCLCPP_INFO(this->get_logger(), "Publish thread exited");
}

void IMUNode::publish_imu_data()
{
  sensor_msgs::msg::Imu imu_msg;
  imu_msg.header.stamp = rclcpp::Time(p_parsed_data->timestamp);
  imu_msg.header.frame_id = "imu_data";

  imu_msg.linear_acceleration.x = p_parsed_data->ax;
  imu_msg.linear_acceleration.y = p_parsed_data->ay;
  imu_msg.linear_acceleration.z = p_parsed_data->az;

  imu_msg.angular_velocity.x = p_parsed_data->gx;
  imu_msg.angular_velocity.y = p_parsed_data->gy;
  imu_msg.angular_velocity.z = p_parsed_data->gz;

  imu_msg.orientation.x = p_parsed_data->e0;
  imu_msg.orientation.y = p_parsed_data->e1;
  imu_msg.orientation.z = p_parsed_data->e2;
  imu_msg.orientation.w = p_parsed_data->e3;

  imu_data_pub_->publish(imu_msg);
}

void IMUNode::publish_imu_info()
{
  try {
    if (error_mgr_ == nullptr) {
      return;
    }

    imu_common::msg::IMUInfo msg;
    imu_online_chk_cnt_++;
    if (imu_online_chk_cnt_ == 25) {
      imu_online_chk_cnt_ = 0;
      if (last_timestamp_ == p_parsed_data->timestamp) {
        imu_online_ = false;
      } else {
        imu_online_ = true;
        last_timestamp_ = p_parsed_data->timestamp;
      }
    }

    ErrorObject error_obj;

    if (imu_online_) {
      _heartbeat++;
      err_pair.error_code = 0;
      err_pair.error_msg = "";
      msg.error_map.push_back(err_pair);
    } else {
      // err_pair.error_code = 3001;
      // err_pair.error_msg = "IMU offline";
      error_obj = error_mgr_->GetErrorByEnum(DriverErrorCode::kImuOffline);
      err_pair.error_code = error_obj.error_code;
      err_pair.error_msg = "IMU offline";
      msg.error_map.push_back(err_pair);
      WHEEL_LOG_ERROR("[IMU]:imu dev offline");
    }

    msg.heartbeat = _heartbeat;
    imu_info_pub_->publish(msg);
  } catch (const std::exception & e) {
  }
}

bool IMUNode::set_thread_priority(pthread_t thread, int priority)
{
  if (priority < 1 || priority > 99) {
    RCLCPP_ERROR(
      this->get_logger(), "IMU publish thread priority should set between 1~99, current value:%d",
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

void IMUNode::sig_handler(int sig)
{
  (void)sig;
  WHEEL_LOG_INFO("[IMU]:signal received, shutdown ROS2 imu node...");

  if (p_imu_node && p_imu_node->IMUTask) {
    p_imu_node->IMUTask->stop();
    usleep(10000);
  }

  rclcpp::shutdown();
}

void IMUNode::start(int argc, char * argv[])
{
  signal(SIGINT, sig_handle_wrapper);
  signal(SIGTERM, sig_handle_wrapper);
  // signal(SIGSEGV, doTrace);

  std::string package_share_directory = ament_index_cpp::get_package_share_directory("wheel_utils");
  std::string thread_config_path = package_share_directory + "/config/thread.ini";
  Ini::iniClass iniThread(thread_config_path);
  int priority = iniThread.getVal("IMUTask", "priority");
  int cpu = iniThread.getVal("IMUTask", "cpu");
  float dt = iniThread.getVal("IMUTask", "dt");

  IMUTask = std::make_shared<Task::IMUTaskClass>();
  IMUTask->init("IMU", dt, argc, argv);
  IMUTask->start(priority, cpu);
  WHEEL_LOG_INFO("[IMU]:imu task started");
}

int main(int argc, char ** argv)
{
  wheel_utils::common::SpdlogHelper log_helper{};
  log_helper.SetLogPath("driver", "imu_log");
  wheel_utils::common::InitializeWheelLogger(&log_helper);

  struct rlimit core_limit;
  core_limit.rlim_cur = RLIM_INFINITY;
  core_limit.rlim_max = RLIM_INFINITY;
  setrlimit(RLIMIT_CORE, &core_limit);
  WHEEL_LOG_INFO("[IMU]:Start imu node...");

  try {
    rclcpp::init(argc, argv);
    auto IMU_node = std::make_shared<IMUNode>();

    if (!IMU_node->initialize()) {
      // std::cout << "IMUNode initialize failed" << std::endl;
      WHEEL_LOG_ERROR("[IMU]:IMUNode initialize failed");
      rclcpp::shutdown();
      return 1;
    }

    WHEEL_LOG_INFO("[IMU]:imu node initialized successfully");
    IMU_node->start(argc, argv);

    while (rclcpp::ok()) {
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }

    WHEEL_LOG_INFO("[IMU]:imu node shutdown...");
  } catch (const std::exception & e) {
    std::cerr << "IMUNode exception" << e.what() << std::endl;
    return 1;
  }

  rclcpp::shutdown();
  return 0;
}
