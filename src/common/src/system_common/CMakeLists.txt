cmake_minimum_required(VERSION 3.8)
project(system_common)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(rosidl_default_generators REQUIRED)
find_package(arm_common REQUIRED)
find_package(chassis_common REQUIRED)
find_package(gripper_common REQUIRED)
find_package(vision_common REQUIRED)
find_package(bridge_common REQUIRED)
find_package(io_common REQUIRED)
find_package(task_common REQUIRED)
find_package(remote_common REQUIRED)
find_package(camera_common REQUIRED)


rosidl_generate_interfaces(${PROJECT_NAME}
"msg/SystemInfo.msg"
"msg/ErrorPair.msg"
"srv/SwRunningMode.srv"
"srv/SwCtrlMode.srv"
"srv/GripperCtrl.srv"
"srv/Reset.srv"
"srv/Enable.srv"
"srv/Homing.srv"
"srv/Jacking.srv"
"srv/ManualConnect.srv"
"srv/LoadTask.srv"

DEPENDENCIES arm_common chassis_common gripper_common vision_common bridge_common io_common task_common remote_common camera_common

)
ament_export_dependencies(rosidl_default_runtime)

if(BUILD_TESTING)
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
