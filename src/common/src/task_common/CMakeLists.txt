cmake_minimum_required(VERSION 3.8)
project(task_common)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()


# find dependencies
find_package(ament_cmake REQUIRED)
find_package(action_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)

set(msg_files
  "msg/TaskInfo.msg"
)

set(action_files
  "action/AutoTask.action"
  # 若有其他 action，继续添加在这里
)

rosidl_generate_interfaces(${PROJECT_NAME}
${msg_files}
${action_files}
"srv/LoadTask.srv"
"srv/ModeSwitcher.srv"
"srv/TaskRun.srv"
"srv/TaskStop.srv"

DEPENDENCIES action_msgs std_msgs geometry_msgs sensor_msgs 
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
