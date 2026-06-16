cmake_minimum_required(VERSION 3.8)
project(sampler_bag_server)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Wno-deprecated-copy")  # 兼容原项目编译选项

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(rosbag2_cpp REQUIRED)
find_package(wheel_utils REQUIRED)

# nlohmann/json.hpp is header-only; locate the header manually to avoid pulling
# in Anaconda's entire include tree (which would expose fmt v9 headers and clash
# with the system libfmt v8 that wheel_utils::log links against).
find_path(NLOHMANN_JSON_INCLUDE_DIR
  NAMES nlohmann/json.hpp
  PATHS /usr/include                        # system install (nlohmann-json3-dev)
        /home/zj/anaconda3/include          # Anaconda fallback
  DOC "Path to nlohmann/json.hpp"
)
if(NOT NLOHMANN_JSON_INCLUDE_DIR)
  message(FATAL_ERROR "Could not find nlohmann/json.hpp. "
    "Install nlohmann-json3-dev or ensure Anaconda is present.")
endif()

rosidl_generate_interfaces(${PROJECT_NAME}
  "srv/StartStorage.srv"
  "srv/StopStorage.srv"
)
rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} "rosidl_typesupport_cpp")

add_executable(bag_server src/bag_server.cpp)
ament_target_dependencies(bag_server
  rclcpp
  rosbag2_cpp
  rosidl_default_runtime
)
install(TARGETS bag_server DESTINATION lib/${PROJECT_NAME})
target_link_libraries(bag_server "${cpp_typesupport_target}" wheel_utils::log)

add_executable(tcp_bag_server src/tcp_bag_server.cpp)
target_include_directories(tcp_bag_server PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
# /usr/include must appear BEFORE NLOHMANN_JSON_INCLUDE_DIR so the system
# fmt v8 headers are found first (Anaconda exposes fmt v9 which clashes with
# the system libfmt.so.8 that wheel_utils::log links against).
target_include_directories(tcp_bag_server BEFORE PRIVATE
  /usr/include
  ${NLOHMANN_JSON_INCLUDE_DIR}
)
ament_target_dependencies(tcp_bag_server
  rclcpp
  rosbag2_cpp
  rosidl_default_runtime
)
install(TARGETS tcp_bag_server DESTINATION lib/${PROJECT_NAME})
target_link_libraries(tcp_bag_server "${cpp_typesupport_target}")


install(DIRECTORY srv
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
