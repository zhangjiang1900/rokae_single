cmake_minimum_required(VERSION 3.8)
project(driver)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
enable_language(C)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Debug)
endif()

add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(task_common REQUIRED)
find_package(effector_common REQUIRED)
find_package(wheel_utils REQUIRED)
find_package(wheel_error_code REQUIRED)
find_package(PkgConfig REQUIRED)
pkg_check_modules(MODBUS REQUIRED libmodbus)

set_source_files_properties(modbus_dev/effector.c PROPERTIES LANGUAGE C)

add_executable(effector_node
  modbus_dev/effector_node.cpp
  modbus_dev/effector_task.cpp
  modbus_dev/effector.c
)

add_executable(effector_test
  modbus_dev/effector_test.cpp
)

target_include_directories(effector_node PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR}/modbus_dev
  ${CMAKE_CURRENT_SOURCE_DIR}
)

target_include_directories(effector_test PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR}/modbus_dev
  ${CMAKE_CURRENT_SOURCE_DIR}
)

target_link_libraries(effector_node ${MODBUS_LIBRARIES})

ament_target_dependencies(effector_node
  ament_index_cpp
  rclcpp
  std_msgs
  sensor_msgs
  geometry_msgs
  task_common
  effector_common
  wheel_utils
  wheel_error_code
)

ament_target_dependencies(effector_test
  rclcpp
  wheel_utils
)

install(TARGETS
  effector_node
  effector_test
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
