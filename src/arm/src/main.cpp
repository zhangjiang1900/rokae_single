#include "rclcpp/rclcpp.hpp"
#include "rokae_arm_driver_node_ar5.h"
#include "rclcpp/executors/multi_threaded_executor.hpp"
#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <thread>

using namespace std::chrono_literals;


std::atomic<bool> g_stop_requested{false};

template<typename ServiceT>
std::shared_ptr<typename ServiceT::Response> call_service(
  const rclcpp::Node::SharedPtr & node, 
  const std::string & service_name,
  const std::shared_ptr<typename ServiceT::Request> & request,
  const std::chrono::milliseconds wait_timeout = 30000ms,
  const std::chrono::milliseconds call_timeout = 15000ms){

  auto client = node->create_client<ServiceT>(service_name);
  if (!client->wait_for_service(wait_timeout)) {
    RCLCPP_ERROR(node->get_logger(), "service unavailable: %s", service_name.c_str());
    return nullptr;
  }

  auto future = client->async_send_request(request);
  const auto ret = rclcpp::spin_until_future_complete(node, future, call_timeout);

  if (ret != rclcpp::FutureReturnCode::SUCCESS) {
    RCLCPP_ERROR(node->get_logger(), "service timeout/failure: %s", service_name.c_str());
    return nullptr;
  }
  return future.get();
}


bool wait_required_services(const rclcpp::Node::SharedPtr & node){
   const std::vector<std::string> required = {
    "/arm/set_joint",
    "/arm/set_enable",
    "/arm/clear_error",
    "/servo_move_enable"
  };

  auto has_service = [&](const std::string & name) -> bool {
      const auto services = node->get_service_names_and_types();
      return services.find(name) != services.end();
    };

  const auto deadline = std::chrono::steady_clock::now() + 30s;
  while (std::chrono::steady_clock::now() < deadline) {
    bool ok = true;
    for (const auto & s : required) {
      if (!has_service(s)) {
        ok = false;
        break;
      }
    }
    if (ok) {
      return true;
    }
    rclcpp::sleep_for(200ms);
  }

  RCLCPP_ERROR(node->get_logger(), "required services are not ready after 30s");
  const auto services = node->get_service_names_and_types();
  RCLCPP_ERROR(node->get_logger(), "currently discovered services:");
  for (const auto & it : services) {
    RCLCPP_ERROR(node->get_logger(), "  %s", it.first.c_str());
  }
  return false;
}


bool prep_robot(const rclcpp::Node::SharedPtr & node){
    auto req = std::make_shared<arm_common::srv::SetEnable::Request>();
    req->enable = true;
    req->servo_mode = false;
    auto res = call_service<arm_common::srv::SetEnable>(node, "/arm/set_enable", req); // 发送空请求以启用机械臂
    return res && res->success;
}

// bool set_servo(const rclcpp::Node::SharedPtr & node, bool enable)
// {
//   auto req = std::make_shared<arm_common::srv::ServoMoveEnable::Request>();
//   req->enable = enable;
//   req->robot_index = 0;
//   auto res = call_service<arm_common::srv::ServoMoveEnable>(node, "/servo_move_enable", req);
//   return res && res->error_code == 0;
// }
bool set_servo(const rclcpp::Node::SharedPtr & node, bool enable)
{
  // 修改：这里走 /servo_move_enable，而不是旧的 /arm/switch_servo
  auto req = std::make_shared<arm_common::srv::ServoMoveEnable::Request>();
  req->enable = enable;
  req->robot_index = 0;

  auto res = call_service<arm_common::srv::ServoMoveEnable>(node, "/servo_move_enable", req);
  return res && res->error_code == 0;
}


// void write_servo_joint_targets(
//   const std::array<float, 7> & left_targets, const std::array<float, 7> & right_targets)
// {
//   auto & dc = Data::dataCenterClass::instance();
//   //dc.armCtrl.getFromShm(true);

//   const auto joint_count_left = std::min<std::size_t>(dc.armIn.left_arm_joints.size(), static_cast<std::size_t>(7));
// //   const auto joint_count_right =
// //     std::min<std::size_t>(dc.armCtrl.j[1].size(), static_cast<std::size_t>(7));

//   for (std::size_t joint = 0; joint < joint_count_left; ++joint) {
//     dc.armIn.left_arm_joints[joint] = left_targets[joint];
//   }
// //   for (std::size_t joint = 0; joint < joint_count_right; ++joint) {
// //     dc.armCtrl.j[1][joint] = right_targets[joint];
// //   }

//   dc.armIn.setToShm();
// }
void write_servo_joint_targets(
  const std::array<double, 7> & left_targets,
  const std::array<double, 7> & right_targets)
{
  auto & dc = Data::dataCenterClass::instance();

  // 修改：armStruct 是 plain struct，写共享内存要走 shmArmIn.set(&arm_cmd)
  Data::armStruct arm_cmd{};

  for (std::size_t i = 0; i < 7; ++i) {
    arm_cmd.left_arm_joints[i] = left_targets[i];
    arm_cmd.right_arm_joints[i] = right_targets[i];
  }

  for (std::size_t i = 0; i < 6; ++i) {
    arm_cmd.left_arm_cart[i] = 0.0;
    arm_cmd.right_arm_cart[i] = 0.0;
  }

  dc.shmArmIn.set(&arm_cmd);
}


bool run_servo_j(const rclcpp::Node::SharedPtr & node) {
    RCLCPP_INFO(node->get_logger(), "[servo_j] step1: switch to non-servo mode");
    if (!set_servo(node, false)) {
        RCLCPP_ERROR(node->get_logger(), "[servo_j] failed to switch non-servo mode");
        return false;
    }

    RCLCPP_INFO(node->get_logger(), "[servo_j] step2: joint_move to fixed base pose");
    {
        // 修改：SetJoints 要用 Request，且右臂字段名是 joints_right，不是 pose_right
        auto req = std::make_shared<arm_common::srv::SetJoints::Request>();
        req->key = 0;
        req->start = true;
       // 修改：伺服前先走到当前实测标准姿态，后续只允许关节1变化
        req->joints_left = {
            0.20929530, 0.20637915, 0.06499980, 0.53424764,
        -0.00437856, 0.19334798, 0.00000431
        };

        req->joints_right = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
        req->zone = 0.0;

        auto res = call_service<arm_common::srv::SetJoints>(node, "/arm/set_joint", req);
        if (!res || !res->success) {
            RCLCPP_ERROR(node->get_logger(), "[servo_j] joint_move to base pose failed");
            return false;
        }
    }

    RCLCPP_INFO(node->get_logger(), "[servo_j] step3: switch to servo mode");
    if (!set_servo(node, true)) {
        RCLCPP_ERROR(node->get_logger(), "[servo_j] failed to switch servo mode");
        return false;
    }

    std::this_thread::sleep_for(200ms);

    auto & dc = Data::dataCenterClass::instance();
    constexpr double kJoint0AmpRad = 0.01;
    constexpr double kDeltaLimitRad = 0.001;
    constexpr double kThetaDiv = 180.0;

    // 修改：伺服基准姿态按当前实测值固定，只有关节1允许变化
    std::array<double, 7> base_left = {
        0.20929530, 0.20637915, 0.06499980, 0.53424764,
    -0.00437856, 0.19334798, 0.00000431
    };


    const std::array<double, 7> base_right = {
        0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0
    };

    write_servo_joint_targets(base_left, base_right);

    RCLCPP_INFO(
        node->get_logger(),
        "[servo_j] step4: enter servo loop (only joint1 moves, other joints stay fixed)");

    int i = 0;
    while (rclcpp::ok() && !g_stop_requested.load()) {
        const double theta = static_cast<double>(i) / kThetaDiv;

        std::array<double, 7> target_left = base_left;
        std::array<double, 7> target_right = base_right;
        target_left[0] = base_left[0] + kJoint0AmpRad * std::sin(theta);

        // 修改：共享内存里只对关节1做小步限幅，其它关节维持基准值不变
        Data::armStruct arm_now{};
        dc.shmArmIn.get(&arm_now);
        const double left_lower = arm_now.left_arm_joints[0] - kDeltaLimitRad;
        const double left_upper = arm_now.left_arm_joints[0] + kDeltaLimitRad;
        target_left[0] = std::clamp(target_left[0], left_lower, left_upper);

        write_servo_joint_targets(target_left, target_right);

        if (i % 50 == 0) {
            RCLCPP_INFO(
                node->get_logger(),
                "[servo_j] step=%d joint1 target=%.6f base=(%.6f, %.6f, %.6f, %.6f, %.6f, %.6f, %.6f)",
                i,
                target_left[0],
                base_left[0], base_left[1], base_left[2], base_left[3],
                base_left[4], base_left[5], base_left[6]);
        }

        ++i;
        std::this_thread::sleep_for(4ms);
    }

    return true;
}

// bool run_servo_j(const rclcpp::Node::SharedPtr & node){

//     RCLCPP_INFO(node->get_logger(), "[servo_j] step1: switch to non-servo mode");
//     if (!set_servo(node, false)) {
//         RCLCPP_ERROR(node->get_logger(), "[servo_j] failed to switch non-servo mode");
//         return false;
//     }

//     RCLCPP_INFO(node->get_logger(), "[servo_j] step2: joint_move to fixed base pose");
//     {
//         auto req = std::make_shared<arm_common::srv::SetJoints::Request>();

//         req->key = 0;
//         req->start = true;

//         req->joints_left = {0.17453293, 0.17453293, 0.0, 0.34906585, 0.0, 0.17453293, 0.0};
    
//         req->pose_right = {0.00f, 0.15f, -0.20f, 0.00f, 0.00f, 0.00f, 0.00f};
//         req->zone = 0;
    
//         auto res = call_service<arm_common::srv::SetJoints>(node, "/arm/set_joint", req);
//         if (!res || !res->success) {
//             RCLCPP_ERROR(node->get_logger(), "[servo_j] joint_move to base pose failed");
//             return false;
//         }
//     }

//     RCLCPP_INFO(node->get_logger(), "[servo_j] step3: switch to servo mode");

//     if (!set_servo(node, true)) {
//         RCLCPP_ERROR(node->get_logger(), "[servo_j] failed to switch servo mode");
//         return false;
//     }

//     std::this_thread::sleep_for(200ms);

//     auto & dc = Data::dataCenterClass::instance();
//     // if (dc.armIn.left_arm_joints.size() < 7 || dc.armIn.right_arm_joints.size() < 7) {
//     //     RCLCPP_ERROR(node->get_logger(), "[servo_j] armIn shm size invalid");
//     //     return false;
//     // }

//     constexpr std::array<float, 7> kAmpRad = {0.3f, 0.3f, 0.3f, 0.3f, 0.3f, 0.3f, 0.3f};
//     constexpr std::array<float, 7> kPhase = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
//     constexpr float kDeltaLimitRad = 0.00500f;
//     constexpr double kThetaDiv = 70.0;

//     //std::array<float, 7> base_left = {0.00f, -0.15f, 0.20f, 0.00f, 0.00f, 0.00f, 0.00f};
//     const std::array<double, 7> base_left = {
//         1.1984224905356572e-06, 0.52361854956939269, 0.0,
//         1.0472093756318377, 8.9881686790174287e-07,
//         1.5708220928784431, 4.4940843395087144e-06
//     };

//     std::array<float, 7> base_right = {0.00f, 0.15f, -0.20f, 0.00f, 0.00f, 0.00f, 0.00f};
//     write_servo_joint_targets(base_left, base_right); //写进内存了？？？

//     RCLCPP_INFO(
//         node->get_logger(),
//         "[servo_j] step4: enter servo loop (single path: write absolute joint targets to shm)");
    
//     int i = 0;
//     while (rclcpp::ok() && !g_stop_requested.load()) {
//         const double theta = static_cast<double>(i) / kThetaDiv;

//         // 4.1 生成往复绝对目标（共享内存中的 armCtrl.j 也按绝对关节位置解释）
//         std::array<float, 7> target_left = base_left;
//         std::array<float, 7> target_right = base_right;

//         for (int j = 0; j < 7; ++j) {
//             const float offset = static_cast<float>(kAmpRad[j] * std::sin(theta + kPhase[j]));
//             target_left[j] = base_left[j] + offset;
//             target_right[j] = base_right[j] + offset;
//         }

//         // 4.2 对第一关节做绝对目标限幅，避免单周期目标变化过大
//         // for (int j = 0; j < 7; ++j) {
//         //     const float left_lower = dc.armIn.left_arm_joints[j] - kDeltaLimitRad;
//         //     const float left_upper = dc.armIn.left_arm_joints[j] + kDeltaLimitRad;
//         //     // const float right_lower = dc.armCtrl.j[1][j] - kDeltaLimitRad;
//         //     // const float right_upper = dc.armCtrl.j[1][j] + kDeltaLimitRad;
//         //     target_left[j] = std::clamp(target_left[j], left_lower, left_upper);
//         //     //target_right[j] = std::clamp(target_right[j], right_lower, right_upper);
//         // }

//           // 修改：共享内存读取也要通过 shmArmIn.get(&struct)
//         Data::armStruct arm_now{};
//         dc.shmArmIn.get(&arm_now);

//         for (int j = 0; j < 7; ++j) {
//             const double left_lower = arm_now.left_arm_joints[j] - kDeltaLimitRad;
//             const double left_upper = arm_now.left_arm_joints[j] + kDeltaLimitRad;
//             target_left[j] = std::clamp(target_left[j], left_lower, left_upper);
//         }

//         // 4.3 将绝对关节目标整帧写入共享内存
//         write_servo_joint_targets(target_left, target_right);

//         // 4.4 读回共享内存用于调试观测
//         dc.armIn.getFromShm(true);

//         if (i % 50 == 0) {
//         RCLCPP_INFO(
//             node->get_logger(),
//             "[servo_j] step=%d shm_abs(j0L,j0R)=(%.6f,%.6f) target(j0L,j0R)=(%.6f,%.6f)", i,
//             static_cast<float>(dc.armIn.left_arm_joints[0]), static_cast<float>(dc.armIn.right_arm_joints[0]),
//             target_left[0], target_right[0]);
//         }

//         ++i;
//         std::this_thread::sleep_for(4ms);
//     }

//     return true;
// }



// int main(int argc, char *argv[]) {
//     try{
//         rclcpp::init(argc, argv);
//         auto node = std::make_shared<rclcpp::Node>("ar5_arm_driver_node");
//         rclcpp::spin(node);

//         if (argc <2){
//             RCLCPP_ERROR(
//                 node->get_logger(),
//                 "usage: ros2 run arm_driver arm_driver_demo_node -- "
//                 "[joint_move | linear_move | servo_j |servo_p ]");
//             rclcpp::shutdown();
//             return 2;
//         }

//         const std::string mode = argv[1];
//         RCLCPP_INFO(node->get_logger(), "demo mode: %s", mode.c_str());

//         if (!wait_required_services(node)) {
//             rclcpp::shutdown();
//             return 1;
//         }

//         if(!prep_robot(node)){
//             RCLCPP_ERROR(node->get_logger(), "failed to prepare robot");
//             rclcpp::shutdown();
//             return 1;
//         }

//         bool ok = false;
//         if(mode == "servo_j"){
//             ok = run_servo_j(node);
//         }
//         else{
//             RCLCPP_ERROR(node->get_logger(), "unknown demo mode: %s", mode.c_str());
//             rclcpp::shutdown();
//             return 2;
//         }

//         reclcpp::shutdown();
//         return ok ? 0 : 1;


//     }
//     catch (const std::exception &e) {
//         RCLCPP_ERROR(rclcpp::get_logger("main"), "Exception in main: %s", e.what());
//     }
//     rclcpp::shutdown();
//     return 0;
// }
int main(int argc, char *argv[]) {
    try {
        rclcpp::init(argc, argv);

        // 修改：node-only 模式只启动驱动节点，方便单独测服务
        if (argc < 2 || std::string(argv[1]) == "node-only") {
            auto driver_node = std::make_shared<RokaeArmDriverNode>();
            RCLCPP_INFO(
                driver_node->get_logger(),
                "Node is running. You can call /arm/set_joint from another terminal.");
            rclcpp::spin(driver_node);
            rclcpp::shutdown();
            return 0;
        }

        const std::string mode = argv[1];

        auto driver_node = std::make_shared<RokaeArmDriverNode>();
        auto client_node = std::make_shared<rclcpp::Node>("ar5_arm_demo_client");

        // 修改：不要一上来 spin(client_node)，否则后面的 demo 逻辑永远走不到
        rclcpp::executors::MultiThreadedExecutor executor;
        executor.add_node(driver_node);

        std::thread spin_thread([&executor]() {
            executor.spin();
        });

        bool ok = false;

        if (!wait_required_services(client_node)) {
            ok = false;
        } else if (!prep_robot(client_node)) {
            RCLCPP_ERROR(client_node->get_logger(), "failed to prepare robot");
            ok = false;
        } else if (mode == "servo_j") {
            ok = run_servo_j(client_node);
        } else {
            RCLCPP_ERROR(client_node->get_logger(), "unknown demo mode: %s", mode.c_str());
            ok = false;
        }

        g_stop_requested.store(true);
        executor.cancel();
        if (spin_thread.joinable()) {
            spin_thread.join();
        }

        rclcpp::shutdown();
        return ok ? 0 : 1;
    }
    catch (const std::exception &e) {
        RCLCPP_ERROR(rclcpp::get_logger("main"), "Exception in main: %s", e.what());
        rclcpp::shutdown();
        return 1;
    }
}
