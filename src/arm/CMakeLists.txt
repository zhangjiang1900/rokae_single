cmake_minimum_required(VERSION 3.16)
project(rokae_arm VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(Threads REQUIRED)
find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(rosidl_default_runtime REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rosidl_typesupport_cpp REQUIRED)
find_package(bridge_common REQUIRED)
find_package(control_profile_common REQUIRED)
find_package(wheel_utils REQUIRED)

option(ENABLE_ROKAE_MINC_TOOLS "Build optional Minc adapter tools" OFF)
option(ENABLE_ROKAE_LEGACY_IK_TOOL
  "Build rokae_Ik, a legacy SDK diagnostic tool that uses removed v0.5.1 IK APIs"
  OFF)

if(ENABLE_ROKAE_MINC_TOOLS)
  set(MINC_BUILD_TESTS OFF CACHE BOOL "" FORCE)
  add_subdirectory(${CMAKE_CURRENT_SOURCE_DIR}/../../third/Minc
    ${CMAKE_CURRENT_BINARY_DIR}/third/Minc)

  foreach(_mujoco_target IN ITEMS mujoco actuator sdf_plugin elasticity sensor)
    if(TARGET ${_mujoco_target})
      target_compile_options(${_mujoco_target} PRIVATE -Wno-error)
    endif()
  endforeach()
endif()

# arm_common is a ROS2 package. Keep find_package(), but it must be available
# from the current ROS workspace or an installed prefix in CMAKE_PREFIX_PATH.
# set(ARM_COMMON_INSTALL_HINT "${CMAKE_CURRENT_SOURCE_DIR}/../common/install" CACHE PATH
#     "Optional install prefix that contains the arm_common ROS package")
# if(EXISTS "${ARM_COMMON_INSTALL_HINT}/arm_common/share/arm_common/cmake")
#   list(APPEND CMAKE_PREFIX_PATH "${ARM_COMMON_INSTALL_HINT}")
# endif()
# find_package(arm_common REQUIRED)
set(ARM_COMMON_INSTALL_HINT "${CMAKE_CURRENT_SOURCE_DIR}/../common/install" CACHE PATH
    "Optional install prefix that contains the arm_common ROS package")

find_package(arm_common QUIET)

if(NOT arm_common_FOUND AND EXISTS "${ARM_COMMON_INSTALL_HINT}/arm_common/share/arm_common/cmake")
  list(PREPEND CMAKE_PREFIX_PATH "${ARM_COMMON_INSTALL_HINT}")
  find_package(arm_common REQUIRED)
elseif(NOT arm_common_FOUND)
  find_package(arm_common REQUIRED)
endif()


set(WHEEL_UTILS_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../wheel_utils" CACHE PATH
    "Path to wheel_utils root")
set(WHEEL_UTILS_INCLUDE_DIR "${WHEEL_UTILS_ROOT}/include")
set(WHEEL_UTILS_EIGEN3_INCLUDE_DIR "${WHEEL_UTILS_INCLUDE_DIR}/eigen3")
set(ROKAE_ARM_SHM_BACKEND_SRCS
  "${WHEEL_UTILS_ROOT}/src/share_memory/data_base.cpp"
  "${WHEEL_UTILS_ROOT}/src/share_memory/data_center.cpp"
  "${WHEEL_UTILS_ROOT}/src/share_memory/share_mem.cpp"
  "${WHEEL_UTILS_ROOT}/src/loong_utility/ini.cpp"
  "${CMAKE_CURRENT_SOURCE_DIR}/src/share_memory/wheel_shm_bridge.cpp"
)
set(ROKAE_ARM_SHM_ADAPTER_SRCS
  "${CMAKE_CURRENT_SOURCE_DIR}/src/share_memory/data_center.cpp"
)

#set(XCORE_SDK_ROOT "${CMAKE_CURRENT_SOURCE_DIR}" CACHE PATH "Path to xCore SDK root")
set(XCORE_SDK_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../xCoreSDK-v0.7.1.ar_5" CACHE PATH "Path to xCore SDK root")
set(XCORE_SDK_INCLUDE_DIR "${XCORE_SDK_ROOT}/include")
set(XCORE_SDK_EXTERNAL_DIR "${XCORE_SDK_ROOT}/external")
set(XCORE_SDK_LIB_DIR "${XCORE_SDK_ROOT}/lib/Linux/x86_64")

set(XCORE_SDK_SHARED_LIB "${XCORE_SDK_LIB_DIR}/libxCoreSDK.so.0.7.1")
set(XCORE_SDK_SHARED_SONAME_LIB "${XCORE_SDK_LIB_DIR}/libxCoreSDK.so.0")
set(XCORE_XMATE_MODEL_LIB "${XCORE_SDK_LIB_DIR}/libxMateModel.a")
set(XCORE_G3LOG_LIB "${XCORE_SDK_EXTERNAL_DIR}/g3log/lib/x86_64/libg3log.a")
set(XCORE_KDL_LIB "${XCORE_SDK_EXTERNAL_DIR}/kdl/lib/x86_64/liborocos-kdl.a")

if(UNIX AND EXISTS "${XCORE_SDK_SHARED_LIB}" AND NOT EXISTS "${XCORE_SDK_SHARED_SONAME_LIB}")
  file(CREATE_LINK "libxCoreSDK.so.0.7.1" "${XCORE_SDK_SHARED_SONAME_LIB}" SYMBOLIC)
endif()

foreach(required_path
    ${WHEEL_UTILS_INCLUDE_DIR}
    ${WHEEL_UTILS_EIGEN3_INCLUDE_DIR}
    ${XCORE_SDK_SHARED_LIB}
    ${XCORE_SDK_SHARED_SONAME_LIB}
    ${XCORE_XMATE_MODEL_LIB}
    ${XCORE_G3LOG_LIB}
    ${XCORE_KDL_LIB}
    ${ROKAE_ARM_SHM_BACKEND_SRCS}
    ${ROKAE_ARM_SHM_ADAPTER_SRCS})
  if(NOT EXISTS "${required_path}")
    message(FATAL_ERROR "Missing dependency: ${required_path}")
  endif()
endforeach()

add_library(rokae_arm_wheel_shm_backend STATIC
  ${ROKAE_ARM_SHM_BACKEND_SRCS}
)

target_include_directories(rokae_arm_wheel_shm_backend
  PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src
    ${WHEEL_UTILS_INCLUDE_DIR}
    ${WHEEL_UTILS_EIGEN3_INCLUDE_DIR}
)

target_compile_definitions(rokae_arm_wheel_shm_backend
  PRIVATE
    Data=WheelData
)

ament_target_dependencies(rokae_arm_wheel_shm_backend
  ament_index_cpp
)

add_library(rokae_arm_shm_adapter STATIC
  ${ROKAE_ARM_SHM_ADAPTER_SRCS}
)

target_include_directories(rokae_arm_shm_adapter
  PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
)

target_link_libraries(rokae_arm_shm_adapter
  PRIVATE
    rokae_arm_wheel_shm_backend
)

add_library(rokae_arm_driver STATIC
  src/rokae_ar5_07.cpp
  include/timespec.cpp
)

target_include_directories(rokae_arm_driver
  PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${CMAKE_CURRENT_SOURCE_DIR}/include/rokae
    ${CMAKE_CURRENT_SOURCE_DIR}/src
    ${WHEEL_UTILS_INCLUDE_DIR}
    ${XCORE_SDK_INCLUDE_DIR}
    ${XCORE_SDK_EXTERNAL_DIR}
    ${XCORE_SDK_EXTERNAL_DIR}/g3log/include
    ${XCORE_SDK_EXTERNAL_DIR}/kdl/include
)

target_compile_definitions(rokae_arm_driver
  PUBLIC
    XMATEMODEL_LIB_SUPPORTED
)

target_link_libraries(rokae_arm_driver
  PUBLIC
    Threads::Threads
  PRIVATE
    rokae_arm_shm_adapter
    wheel_utils::wheel_config
    ${XCORE_SDK_SHARED_LIB}
    ${XCORE_XMATE_MODEL_LIB}
    ${XCORE_G3LOG_LIB}
    ${XCORE_KDL_LIB}
)

add_executable(rokae_arm_driver_node_ar5
  src/main.cpp
  src/rokae_arm_driver_node_ar5.cpp
  src/rokae_kinematic_solver.cpp
  ../system/src/vr_processing/vr_handler.cpp
  ../system/src/motion/algorithms.cpp
)

add_executable(arm_shm_two_joint_writer
  ../tools/arm_shm_two_joint_writer.cpp
)

add_executable(arm_write_test1
  ../tools/arm_write_test1.cpp
)

add_executable(arm_write_test2
  ../tools/arm_write_test2.cpp
)

add_executable(arm_write_test
  ../tools/arm_write_test.cpp
)

add_executable(arm_shm_v6_step_test
  ../tools/arm_shm_v6_step_test.cpp
)

add_executable(rokae_servoj_smoke
  ../tools/rokae_servoj_smoke.cpp
)

add_executable(rokae_servoj_demo_7
  ../tools/rokae_servoj_demo_7.cpp
)

add_executable(rokae_s_line
  ../tools/rokae_s_line.cpp
)

add_executable(rokae_joint_position_control
  ../tools/rokae_joint_position_control.cpp
)

add_executable(rokae_follow_joint_position
  ../tools/rokae_follow_joint_position.cpp
)

if(ENABLE_ROKAE_LEGACY_IK_TOOL)
  add_executable(rokae_Ik
    ../tools/rokae_Ik.cpp
  )
endif()

if(ENABLE_ROKAE_MINC_TOOLS)
  add_executable(rokae_minc_adapter_test
    ../tools/rokae_minc_adapter_test.cpp
    mink/rokae_minc_left_arm_adapter.cpp
  )
endif()

add_executable(test_fk
  ../tools/test_fk.cpp
  ../system/src/motion/rokae_kinematic_solver.cpp
  ../system/src/motion/rokae_kinematic_solver_iter.cpp
)

target_include_directories(test_fk
  PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${CMAKE_CURRENT_SOURCE_DIR}/src
    ${CMAKE_CURRENT_SOURCE_DIR}/external
    ${CMAKE_CURRENT_SOURCE_DIR}/../system/src/motion
    ${CMAKE_CURRENT_SOURCE_DIR}/../system/lib
)

target_compile_definitions(test_fk
  PRIVATE
    XMATEMODEL_LIB_SUPPORTED
)

option(ENABLE_ROKAE_KINEMATICS_VERIFY "Build rokae_kinematics_verify experimental tool" OFF)

if(ENABLE_ROKAE_KINEMATICS_VERIFY)
  add_executable(rokae_kinematics_verify
    ../tools/rokae_kinematics_verify.cpp
    ../system/src/motion/robot_kinematic_pure.cpp
  )

  set_target_properties(rokae_kinematics_verify PROPERTIES
    CXX_STANDARD 17
    CXX_STANDARD_REQUIRED ON
  )
endif()

# 迭代法（mink 端口）IK 自检：用几何法 FK/IK 做基准验证，仅依赖 Eigen。
option(ENABLE_ROKAE_ITER_IK_VERIFY "Build rokae_iter_ik_verify (iterative IK self-check)" OFF)

if(ENABLE_ROKAE_ITER_IK_VERIFY)
  add_executable(rokae_iter_ik_verify
    ../tools/rokae_iter_ik_verify.cpp
    src/rokae_kinematic_solver.cpp
    src/rokae_kinematic_solver_iterative.cpp
  )

  set_target_properties(rokae_iter_ik_verify PROPERTIES
    CXX_STANDARD 17
    CXX_STANDARD_REQUIRED ON
  )

  target_include_directories(rokae_iter_ik_verify
    PRIVATE
      ${CMAKE_CURRENT_SOURCE_DIR}/src
      ${WHEEL_UTILS_EIGEN3_INCLUDE_DIR}
  )
endif()

# add_executable(lowpass_filter_s
#   ../tools/lowpass_filter_s.cpp
# )

target_include_directories(rokae_arm_driver_node_ar5
  PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/src
    ${CMAKE_CURRENT_SOURCE_DIR}/../system/src
)

target_include_directories(arm_shm_two_joint_writer
  PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${CMAKE_CURRENT_SOURCE_DIR}/include/rokae
    ${WHEEL_UTILS_INCLUDE_DIR}
    ${XCORE_SDK_INCLUDE_DIR}
    ${XCORE_SDK_EXTERNAL_DIR}
    ${XCORE_SDK_EXTERNAL_DIR}/g3log/include
    ${XCORE_SDK_EXTERNAL_DIR}/kdl/include
)

target_include_directories(arm_write_test1
  PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${WHEEL_UTILS_INCLUDE_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/../system/src
)

target_include_directories(arm_write_test2
  PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${WHEEL_UTILS_INCLUDE_DIR}
)

target_include_directories(arm_write_test
  PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${CMAKE_CURRENT_SOURCE_DIR}/include/rokae
    ${WHEEL_UTILS_INCLUDE_DIR}
    ${XCORE_SDK_INCLUDE_DIR}
    ${XCORE_SDK_EXTERNAL_DIR}
    ${XCORE_SDK_EXTERNAL_DIR}/g3log/include
    ${XCORE_SDK_EXTERNAL_DIR}/kdl/include
)

target_include_directories(arm_shm_v6_step_test
  PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${CMAKE_CURRENT_SOURCE_DIR}/include/rokae
    ${WHEEL_UTILS_INCLUDE_DIR}
)

target_include_directories(rokae_servoj_smoke
  PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${CMAKE_CURRENT_SOURCE_DIR}/include/rokae
    ${XCORE_SDK_INCLUDE_DIR}
    ${XCORE_SDK_EXTERNAL_DIR}
    ${XCORE_SDK_EXTERNAL_DIR}/g3log/include
    ${XCORE_SDK_EXTERNAL_DIR}/kdl/include
)

target_include_directories(rokae_servoj_demo_7
  PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${CMAKE_CURRENT_SOURCE_DIR}/include/rokae
    ${XCORE_SDK_INCLUDE_DIR}
    ${XCORE_SDK_EXTERNAL_DIR}
    ${XCORE_SDK_EXTERNAL_DIR}/g3log/include
    ${XCORE_SDK_EXTERNAL_DIR}/kdl/include
)

target_include_directories(rokae_s_line
  PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${CMAKE_CURRENT_SOURCE_DIR}/include/rokae
    ${XCORE_SDK_INCLUDE_DIR}
    ${XCORE_SDK_ROOT}/example
    ${XCORE_SDK_EXTERNAL_DIR}
    ${XCORE_SDK_EXTERNAL_DIR}/g3log/include
    ${XCORE_SDK_EXTERNAL_DIR}/kdl/include
)

target_include_directories(rokae_joint_position_control
  PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${CMAKE_CURRENT_SOURCE_DIR}/include/rokae
    ${XCORE_SDK_INCLUDE_DIR}
    ${XCORE_SDK_ROOT}/example
    ${XCORE_SDK_EXTERNAL_DIR}
    ${XCORE_SDK_EXTERNAL_DIR}/g3log/include
    ${XCORE_SDK_EXTERNAL_DIR}/kdl/include
)

target_include_directories(rokae_follow_joint_position
  PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${CMAKE_CURRENT_SOURCE_DIR}/include/rokae
    ${XCORE_SDK_INCLUDE_DIR}
    ${XCORE_SDK_EXTERNAL_DIR}
    ${XCORE_SDK_EXTERNAL_DIR}/g3log/include
    ${XCORE_SDK_EXTERNAL_DIR}/kdl/include
)

if(ENABLE_ROKAE_LEGACY_IK_TOOL)
  target_include_directories(rokae_Ik
    PRIVATE
      ${CMAKE_CURRENT_SOURCE_DIR}/include
      ${CMAKE_CURRENT_SOURCE_DIR}/include/rokae
      ${XCORE_SDK_INCLUDE_DIR}
      ${XCORE_SDK_EXTERNAL_DIR}
      ${XCORE_SDK_EXTERNAL_DIR}/g3log/include
      ${XCORE_SDK_EXTERNAL_DIR}/kdl/include
  )
endif()

if(ENABLE_ROKAE_MINC_TOOLS)
  target_include_directories(rokae_minc_adapter_test
    PRIVATE
      ${CMAKE_CURRENT_SOURCE_DIR}
      ${WHEEL_UTILS_INCLUDE_DIR}
  )
endif()

if(ENABLE_ROKAE_KINEMATICS_VERIFY)
  target_include_directories(rokae_kinematics_verify
    PRIVATE
      ${CMAKE_CURRENT_SOURCE_DIR}/../system/lib
      ${CMAKE_CURRENT_SOURCE_DIR}/../system/src/motion
  )
endif()

target_compile_definitions(arm_shm_two_joint_writer
  PRIVATE
    XMATEMODEL_LIB_SUPPORTED
)

target_link_libraries(arm_write_test1
  PRIVATE
    rokae_arm_shm_adapter
    Threads::Threads
)

target_compile_definitions(arm_write_test
  PRIVATE
    XMATEMODEL_LIB_SUPPORTED
)

target_link_libraries(arm_write_test
  PRIVATE
    rokae_arm_shm_adapter
    Threads::Threads
    ${XCORE_SDK_SHARED_LIB}
    ${XCORE_XMATE_MODEL_LIB}
    ${XCORE_G3LOG_LIB}
    ${XCORE_KDL_LIB}
)

target_compile_definitions(arm_shm_v6_step_test
  PRIVATE
    XMATEMODEL_LIB_SUPPORTED
)

target_compile_definitions(rokae_servoj_smoke
  PRIVATE
    XMATEMODEL_LIB_SUPPORTED
)

target_compile_definitions(rokae_servoj_demo_7
  PRIVATE
    XMATEMODEL_LIB_SUPPORTED
)

target_compile_definitions(rokae_s_line
  PRIVATE
    XMATEMODEL_LIB_SUPPORTED
)

target_compile_definitions(rokae_joint_position_control
  PRIVATE
    XMATEMODEL_LIB_SUPPORTED
)

target_compile_definitions(rokae_follow_joint_position
  PRIVATE
    XMATEMODEL_LIB_SUPPORTED
)

if(ENABLE_ROKAE_LEGACY_IK_TOOL)
  target_compile_definitions(rokae_Ik
    PRIVATE
      XMATEMODEL_LIB_SUPPORTED
  )
endif()

set_target_properties(rokae_arm_driver_node_ar5 PROPERTIES
  CXX_STANDARD 20
  CXX_STANDARD_REQUIRED ON
)

if(ENABLE_ROKAE_MINC_TOOLS)
  set_target_properties(rokae_minc_adapter_test PROPERTIES
    CXX_STANDARD 20
    CXX_STANDARD_REQUIRED ON
  )
endif()

if(ENABLE_ROKAE_KINEMATICS_VERIFY)
  target_compile_definitions(rokae_kinematics_verify
    PRIVATE
      XMATEMODEL_LIB_SUPPORTED
  )
endif()

if(ENABLE_ROKAE_KINEMATICS_VERIFY)
  target_compile_options(rokae_kinematics_verify
    PRIVATE
      -Wno-deprecated-copy
      -Wno-deprecated-enum-enum-conversion
      -Wno-unused-variable
      -Wno-sign-compare
  )
endif()

target_link_libraries(arm_shm_two_joint_writer
  PRIVATE
    rokae_arm_shm_adapter
    Threads::Threads
    ${XCORE_SDK_SHARED_LIB}
    ${XCORE_XMATE_MODEL_LIB}
    ${XCORE_G3LOG_LIB}
    ${XCORE_KDL_LIB}
)

target_link_libraries(arm_shm_v6_step_test
  PRIVATE
    rokae_arm_shm_adapter
    Threads::Threads
)

target_link_libraries(arm_write_test2
  PRIVATE
    rokae_arm_shm_adapter
)

target_link_libraries(rokae_servoj_smoke
  PRIVATE
    Threads::Threads
    ${XCORE_SDK_SHARED_LIB}
    ${XCORE_XMATE_MODEL_LIB}
    ${XCORE_G3LOG_LIB}
    ${XCORE_KDL_LIB}
)

target_link_libraries(rokae_servoj_demo_7
  PRIVATE
    Threads::Threads
    ${XCORE_SDK_SHARED_LIB}
    ${XCORE_XMATE_MODEL_LIB}
    ${XCORE_G3LOG_LIB}
    ${XCORE_KDL_LIB}
)

target_link_libraries(rokae_s_line
  PRIVATE
    Threads::Threads
    ${XCORE_SDK_SHARED_LIB}
    ${XCORE_XMATE_MODEL_LIB}
    ${XCORE_G3LOG_LIB}
    ${XCORE_KDL_LIB}
)

target_link_libraries(rokae_joint_position_control
  PRIVATE
    Threads::Threads
    ${XCORE_SDK_SHARED_LIB}
    ${XCORE_XMATE_MODEL_LIB}
    ${XCORE_G3LOG_LIB}
    ${XCORE_KDL_LIB}
)

target_link_libraries(rokae_follow_joint_position
  PRIVATE
    Threads::Threads
    ${XCORE_SDK_SHARED_LIB}
    ${XCORE_XMATE_MODEL_LIB}
    ${XCORE_G3LOG_LIB}
    ${XCORE_KDL_LIB}
)

if(ENABLE_ROKAE_LEGACY_IK_TOOL)
  target_link_libraries(rokae_Ik
    PRIVATE
      Threads::Threads
      ${XCORE_SDK_SHARED_LIB}
      ${XCORE_XMATE_MODEL_LIB}
      ${XCORE_G3LOG_LIB}
      ${XCORE_KDL_LIB}
  )
endif()

if(ENABLE_ROKAE_MINC_TOOLS)
  target_link_libraries(rokae_minc_adapter_test
    PRIVATE
      minc
  )
endif()

if(ENABLE_ROKAE_KINEMATICS_VERIFY)
  target_link_libraries(rokae_kinematics_verify
    PRIVATE
      Threads::Threads
  )
endif()

ament_target_dependencies(rokae_arm_driver_node_ar5
  rclcpp
  sensor_msgs
  geometry_msgs
  arm_common
  bridge_common
  control_profile_common
)

target_link_libraries(rokae_arm_driver_node_ar5
  rokae_arm_driver
)

set(_xcore_runtime_targets
  rokae_arm_driver_node_ar5
  arm_shm_two_joint_writer
  arm_write_test1
  arm_write_test
  arm_shm_v6_step_test
  rokae_servoj_smoke
  rokae_servoj_demo_7
  rokae_s_line
  rokae_joint_position_control
  rokae_follow_joint_position
)

if(ENABLE_ROKAE_LEGACY_IK_TOOL)
  list(APPEND _xcore_runtime_targets rokae_Ik)
endif()

if(ENABLE_ROKAE_MINC_TOOLS)
  list(APPEND _xcore_runtime_targets rokae_minc_adapter_test)
endif()

if(ENABLE_ROKAE_KINEMATICS_VERIFY)
  list(APPEND _xcore_runtime_targets rokae_kinematics_verify)
endif()

foreach(_target IN LISTS _xcore_runtime_targets)
  set_target_properties(${_target} PROPERTIES
    BUILD_RPATH "${XCORE_SDK_LIB_DIR}"
    INSTALL_RPATH "${XCORE_SDK_LIB_DIR}"
  )
endforeach()

install(TARGETS rokae_arm_wheel_shm_backend rokae_arm_shm_adapter rokae_arm_driver rokae_arm_driver_node_ar5 arm_shm_two_joint_writer arm_write_test1 arm_write_test2 arm_write_test arm_shm_v6_step_test rokae_servoj_smoke rokae_servoj_demo_7 rokae_s_line rokae_joint_position_control rokae_follow_joint_position
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

if(ENABLE_ROKAE_LEGACY_IK_TOOL)
  install(TARGETS rokae_Ik
    ARCHIVE DESTINATION lib
    LIBRARY DESTINATION lib
    RUNTIME DESTINATION lib/${PROJECT_NAME}
  )
endif()

if(ENABLE_ROKAE_MINC_TOOLS)
  install(TARGETS rokae_minc_adapter_test
    ARCHIVE DESTINATION lib
    LIBRARY DESTINATION lib
    RUNTIME DESTINATION lib/${PROJECT_NAME}
  )
endif()

if(ENABLE_ROKAE_KINEMATICS_VERIFY)
  install(TARGETS rokae_kinematics_verify
    ARCHIVE DESTINATION lib
    LIBRARY DESTINATION lib
    RUNTIME DESTINATION lib/${PROJECT_NAME}
  )
endif()

install(FILES package.xml
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  ../tools/vis_filter.py
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  add_executable(test_rl_cartesian_se3_interpolator
    test/test_rl_cartesian_se3_interpolator.cpp
  )
  target_include_directories(test_rl_cartesian_se3_interpolator
    PRIVATE
      ${CMAKE_CURRENT_SOURCE_DIR}/include
      ${WHEEL_UTILS_EIGEN3_INCLUDE_DIR}
  )
  add_test(
    NAME test_rl_cartesian_se3_interpolator
    COMMAND test_rl_cartesian_se3_interpolator
  )
endif()

ament_package()
