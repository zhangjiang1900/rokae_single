cmake_minimum_required(VERSION 3.8)
project(motion)
# set(CMAKE_BUILD_TYPE Debug) #打开调试
# set(CMAKE_CXX_FLAGS_DEBUG "-g -O0") #打开调试优化
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wno-deprecated-enum-enum-conversion)
  add_compile_options(-Wno-return-type)
endif()

set(COMMON_AMENT_DEPENDENCIES
  ament_index_cpp
  rclcpp
  rosidl_default_runtime
  utils_common
  wheel_utils
  motion_common
  sensor_msgs
  geometry_msgs
)

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(rosidl_default_runtime REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(utils_common REQUIRED)
find_package(motion_common REQUIRED)
find_package(wheel_utils REQUIRED)
find_package(yaml-cpp REQUIRED)
set(WHEEL_UTILS_INSTALL_INC ${wheel_utils_PREFIX}/include)

# 公共链接库(提取原有重复链接库，定义为变量)
set(COMMON_LINK_LIBRARIES
  ${rosidl_typesupport_cpp_LIBRARIES}
  ${YAML_CPP_LIBRARIES}
  wheel_utils::share_memory
  wheel_utils::loong_utility
  wheel_utils::task_base
)
set(COMMON_INCLUDE_DIRS
  ${CMAKE_CURRENT_SOURCE_DIR}
  ${CMAKE_CURRENT_SOURCE_DIR}/src
  ${CMAKE_CURRENT_SOURCE_DIR}/src/arm_kinematics
  ${CMAKE_CURRENT_SOURCE_DIR}/src/arm_kinematics/*

  ${WHEEL_UTILS_INSTALL_INC}/eigen3
)

# 递归收集所有src下的.cpp文件(注意：GLOB_RECURSE不推荐用于核心源码，后续添加文件需重新执行cmake)
file(GLOB_RECURSE SRC_FILES CONFIGURE_DEPENDS
  "${CMAKE_CURRENT_SOURCE_DIR}/src/*.cpp"
  "${CMAKE_CURRENT_SOURCE_DIR}/src/*/*.cpp"
# "${CMAKE_CURRENT_SOURCE_DIR}/src/rokae/*.cpp"
)
# 移除两个节点的入口文件(入口文件单独编译，避免重复链接)
list(REMOVE_ITEM SRC_FILES
  "${CMAKE_CURRENT_SOURCE_DIR}/src/motion_node.cpp"
  "${CMAKE_CURRENT_SOURCE_DIR}/src/arm_kinematics/jaka/vfa7_kinematic_solver_test.cpp"
)

add_executable(motion_node
  src/motion_node.cpp
  ${SRC_FILES}
)
# 目标级包含目录(复用公共变量)
target_include_directories(motion_node
  PUBLIC
  ${COMMON_INCLUDE_DIRS}
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  ${wheel_utils_INCLUDE_DIRS}
  $<INSTALL_INTERFACE:include>
)
# 链接ROS 2依赖(复用公共变量)
ament_target_dependencies(motion_node
  ${COMMON_AMENT_DEPENDENCIES}
)
# 链接第三方库(复用公共变量)
target_link_libraries(motion_node
  ${COMMON_LINK_LIBRARIES}
  wheel_utils::log
  wheel_utils::wheel_config
)

install(TARGETS
  motion_node
  DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/right_arm_teleop_trace.py
  DESTINATION lib/${PROJECT_NAME}
)


if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # set(ament_cmake_uncrustify_FOUND TRUE)  #忽略格式
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  # set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
