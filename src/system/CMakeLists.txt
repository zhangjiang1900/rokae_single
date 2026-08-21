cmake_minimum_required(VERSION 3.8)
project(system)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Wno-deprecated-copy")

# 实时节点必须开优化：默认无 CMAKE_BUILD_TYPE 时 colcon 走 -O0，
# 此时 Eigen 极慢，迭代法 IK 单次约 5ms，撑爆 8ms 周期导致过载/抖动；
# -O2 + NDEBUG 后同一求解约 47us。无条件强制，避免被空 build_type/缓存绕过。
add_compile_options(-O2)
add_compile_definitions(NDEBUG)

# set(CMAKE_BUILD_TYPE "Debug")
# set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -fsanitize=address -g")

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    add_compile_options(-Wno-deprecated-enum-enum-conversion)
    add_compile_options(-Wno-return-type)
endif()

set(EIGEN3_INCLUDE_DIR ${CMAKE_CURRENT_SOURCE_DIR}/lib)
include_directories(
    ${EIGEN3_INCLUDE_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}
)
# find dependencies
include_directories(
    include
    include/${PROJECT_NAME}
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/src
    ${CMAKE_CURRENT_SOURCE_DIR}/src/cmd
    ${CMAKE_CURRENT_SOURCE_DIR}/src/manager
    ${CMAKE_CURRENT_SOURCE_DIR}/src/plan
    ${CMAKE_CURRENT_SOURCE_DIR}/src/motion
    ${CMAKE_CURRENT_SOURCE_DIR}/src/common
    ${CMAKE_CURRENT_SOURCE_DIR}/src/vr_processing
)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(rosidl_default_runtime REQUIRED)
find_package(sensor_msgs REQUIRED) 
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(arm_common REQUIRED)
find_package(chassis_common REQUIRED)
find_package(effector_common REQUIRED)
find_package(gripper_common REQUIRED)
find_package(system_common REQUIRED)
find_package(bridge_common REQUIRED)
find_package(vision_common REQUIRED)
find_package(io_common REQUIRED)
find_package(task_common REQUIRED)
find_package(remote_common REQUIRED)
find_package(waist_common REQUIRED)
find_package(camera_common REQUIRED)
find_package(control_profile_common REQUIRED)
find_package(wheel_utils REQUIRED COMPONENTS share_memory)
find_package(yaml-cpp REQUIRED)
# ament_export_dependencies(rclcpp rosidl_default_runtime sensor_msgs geometry_msgs motion)
file(GLOB_RECURSE SYSTEM_CORE_SOURCES CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/src/*.cpp")
list(REMOVE_ITEM SYSTEM_CORE_SOURCES
  "${CMAKE_CURRENT_SOURCE_DIR}/src/system_node.cpp"
  "${CMAKE_CURRENT_SOURCE_DIR}/src/system_node_vr.cpp"
  "${CMAKE_CURRENT_SOURCE_DIR}/src/plan/cartesian_servo_home_coordinator.cpp"
  "${CMAKE_CURRENT_SOURCE_DIR}/src/arm_driver_node.cpp"
  "${CMAKE_CURRENT_SOURCE_DIR}/src/motion/lowpass_filter_s.cpp"
  "${CMAKE_CURRENT_SOURCE_DIR}/src/motion/robot_kinematic copy.cpp"
  "${CMAKE_CURRENT_SOURCE_DIR}/src/motion/robot_kinematic_pure.cpp")

function(configure_system_target target_name)
  ament_target_dependencies(${target_name}
    rclcpp
    rclcpp_action
    rosidl_default_runtime
    std_msgs
    arm_common
    chassis_common
    effector_common
    gripper_common
    system_common
    bridge_common
    vision_common
    io_common
    task_common
    remote_common
    waist_common
    camera_common
    control_profile_common
    wheel_utils
  )

  target_link_libraries(${target_name}
    ${rosidl_typesupport_cpp_LIBRARIES}
    ${YAML_CPP_LIBRARIES}
    wheel_utils::share_memory
    wheel_utils::wheel_config)
endfunction()

add_executable(system_node
  src/system_node.cpp
  ${SYSTEM_CORE_SOURCES}
)
configure_system_target(system_node)

add_executable(system_node_vr
  src/system_node_vr.cpp
  src/plan/cartesian_servo_home_coordinator.cpp
  ${SYSTEM_CORE_SOURCES}
)
configure_system_target(system_node_vr)

install(TARGETS system_node system_node_vr
  DESTINATION lib/${PROJECT_NAME})
  ament_export_dependencies(rosidl_default_runtime 
  std_msgs
  arm_common
  chassis_common 
  gripper_common 
  system_common 
  io_common 
  remote_common
  waist_common
  camera_common)

  # 安装launch文件
install(
  FILES
      launch/system_launch.launch
  DESTINATION share/${PROJECT_NAME}/launch
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_system_period_config
    test/test_period_config_provider.cpp
    src/timing/period_config_provider.cpp)
  if(TARGET test_system_period_config)
    target_include_directories(test_system_period_config PRIVATE
      ${CMAKE_CURRENT_SOURCE_DIR}/src)
    target_link_libraries(test_system_period_config wheel_utils::wheel_config)
  endif()
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
