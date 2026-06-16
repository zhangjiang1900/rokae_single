

## wheel_config

`package.xml`

```xml
<depend>wheel_utils</depend>
```

`CMakeLists.txt`

```Cmake
find_package(wheel_utils REQUIRED)

add_executable(example src/example.cpp)
target_include_directories(example PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(example
  wheel_utils::wheel_config
)
```

使用方法代码参考: `src/wheel_utils/src/wheel_config/example.cpp`

```cpp
/*
 * Copyright (c) WheelLoong - All Rights Reserved
 * Unauthorized copying of this file, via any medium is strictly prohibited
 * Proprietary and confidential
 * Author: Min.Wu <wumin@openloong.net>, 2026/03/12
 */

#include <iostream>
#include <string>
#include <vector>

#include "wheel_config/config.hpp"

using wheel_utils::wheel_config::ConfigPathError;
using wheel_utils::wheel_config::WheelConfig;

template<typename T>
void PrintVector(const std::string & name, const std::vector<T> & values)
{
  std::cout << name << ": [";
  for (std::size_t index = 0; index < values.size(); ++index) {
    if (index != 0) {
      std::cout << ", ";
    }
    std::cout << values[index];
  }
  std::cout << "]" << std::endl;
}

int main()
{
  // 访问不存在的配置文件会抛异常
  WheelConfig config("test_config/test_config.yaml");

  const std::string ip = config.require<std::string>("ip_1");
  std::cout << "ip_1: " << ip << std::endl;

  // 需要注意的是：
  // 如果yaml中的value被定义成string，但是内容全都是数字，如相机的序列化"243322070725"
  // 则需要用int64_t来读取，如果用std::string来读取会抛异常
  const std::int64_t dof = config.require<std::int64_t>("dof");
  std::cout << "dof: " << dof << std::endl;

  const double traj_vel_max = config.require<double>("traj_vel_max");
  std::cout << "traj_vel_max: " << traj_vel_max << std::endl;

  const std::string dh_convention = config.require<std::string>("dh_convention");
  std::cout << "dh_convention: " << dh_convention << std::endl;

  const auto tf_row_0 = config.require<std::vector<double>>("tf_cameraLeft_flangeLeft[0]");
  const auto tf_row_1 = config.require<std::vector<double>>("tf_cameraLeft_flangeLeft[1]");
  const auto tf_row_2 = config.require<std::vector<double>>("tf_cameraLeft_flangeLeft[2]");
  const auto tf_row_3 = config.require<std::vector<double>>("tf_cameraLeft_flangeLeft[3]");
  PrintVector("tf_row_0", tf_row_0);
  PrintVector("tf_row_1", tf_row_1);
  PrintVector("tf_row_2", tf_row_2);
  PrintVector("tf_row_3", tf_row_3);
  std::cout << "tf_0_0: " << tf_row_0[0] << std::endl;
  std::cout << "tf_0_1: " << tf_row_0[1] << std::endl;
  const double tf_0_0 = config.require<double>("tf_cameraLeft_flangeLeft[0][0]");
  const double tf_0_1 = config.require<double>("tf_cameraLeft_flangeLeft[0][1]");
  std::cout << "tf_0_0: " << tf_0_0 << std::endl;
  std::cout << "tf_0_1: " << tf_0_1 << std::endl;

  const auto e_arm_r_grasp = config.require<std::vector<double>>("e_armR_grasp");
  PrintVector("e_armR_grasp", e_arm_r_grasp);

  const auto home_car_left = config.require<std::vector<std::string>>("home_carLeft");
  PrintVector("home_carLeft", home_car_left);

  const double joint_1_joint_pos_min =
    config.require<double>("joint_parameters.joint_1.joint_pos_min");
  const double joint_1_d = config.require<double>("joint_parameters.joint_1.d");
  std::cout << "joint_1.joint_pos_min: " << joint_1_joint_pos_min << std::endl;
  std::cout << "joint_1.d: " << joint_1_d << std::endl;

  try {
    // 访问不存在的path值，会抛异常
    // 可以使用get方法提供默认值，避免抛异常
    static_cast<void>(config.require<std::string>("non_existent_path"));
  } catch (const ConfigPathError & error) {
    std::cout << "Error: " << error.what() << std::endl;
  }

  config.set("ip_1", std::string("192.168.1.1"));
  config.set("joint_parameters.joint_1.d", 220.0);
  config.set("e_armR_grasp", std::vector<double>{1.1, 2.2, 3.3, 4.4, 5.5, 6.6});
  config.set("tf_cameraLeft_flangeLeft[0]", std::vector<double>{1.1, 2.2, 3.3, 4.4});
  config.set("tf_cameraLeft_flangeLeft[1]", std::vector<double>{-1.1, -2.2, -3.3, -4.4});
  config.set("tf_cameraLeft_flangeLeft[2]", std::vector<double>{5.5, 6.6, 7.7, 8.8});
  config.set("tf_cameraLeft_flangeLeft[3]", std::vector<double>{0.0, 0.0, 0.0, 1.0});
  config.set(
    "home_carLeft",
    std::vector<std::string>{"home", "backward", "forward"});
  config.save();

  std::cout << "Updated ip_1: " << config.require<std::string>("ip_1") << std::endl;
  std::cout << "Updated joint_1.d: "
            << config.require<double>("joint_parameters.joint_1.d") << std::endl;

  try {
    // 设置不存在的path值，会抛异常
    config.set("non_existent_path", 1);
  } catch (const ConfigPathError & error) {
    std::cout << "Error: " << error.what() << std::endl;
  }
}

```
