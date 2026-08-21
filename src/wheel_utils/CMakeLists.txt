cmake_minimum_required(VERSION 3.8)
project(wheel_utils)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Wno-deprecated-copy") # 兼容原项目编译选项

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
set(WHEEL_UTILS_EIGEN3_INC ${CMAKE_CURRENT_SOURCE_DIR}/include/eigen3)

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclcpp REQUIRED)
find_package(spdlog REQUIRED)
find_package(std_msgs REQUIRED)
find_package(example_interfaces REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(yaml-cpp REQUIRED)

# ========== 警告抑制 ==========
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} \
  -Wall -Wextra -Wpedantic \
  -Wno-sign-compare \
  -Wno-class-memaccess")

include_directories(
  ${CMAKE_CURRENT_SOURCE_DIR}/include # 业务头文件目录
  ${LOCAL_EIGEN3_INCLUDE_DIR} # 核心：让编译器找到<Eigen/Dense>
  ${ament_index_cpp_INCLUDE_DIRS}
)
#
# loong_utility 库
#
file(GLOB_RECURSE LOONG_UTILITY_HEADERS include/loong_utility/*.h)
file(GLOB_RECURSE LOONG_UTILITY_SOURCES src/loong_utility/*.cpp)
add_library(loong_utility SHARED ${LOONG_UTILITY_HEADERS} ${LOONG_UTILITY_SOURCES})
target_include_directories(loong_utility PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<BUILD_INTERFACE:${WHEEL_UTILS_EIGEN3_INC}>
  $<INSTALL_INTERFACE:include>
)
#
# share_memory 库
#
file(GLOB_RECURSE SHARE_MEMORY_HEADERS include/share_memory/*.h)
file(GLOB_RECURSE SHARE_MEMORY_SOURCES src/share_memory/*.cpp)
list(REMOVE_ITEM SHARE_MEMORY_SOURCES
  ${CMAKE_CURRENT_SOURCE_DIR}/src/share_memory/shm_manual_set.cpp
  ${CMAKE_CURRENT_SOURCE_DIR}/src/share_memory/shm_manual_get.cpp
  ${CMAKE_CURRENT_SOURCE_DIR}/src/share_memory/executable/manual_shm.cpp
  ${CMAKE_CURRENT_SOURCE_DIR}/src/share_memory/executable/test_shm.cpp
)
add_library(share_memory SHARED ${SHARE_MEMORY_HEADERS} ${SHARE_MEMORY_SOURCES})
target_include_directories(share_memory PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<BUILD_INTERFACE:${WHEEL_UTILS_EIGEN3_INC}>
  $<INSTALL_INTERFACE:include>
)

target_link_libraries(share_memory
  loong_utility  # resolve Ini::iniClass symbols
)

ament_target_dependencies(share_memory
  rclcpp
  ament_index_cpp
)
#
# task_base 库
#
file(GLOB_RECURSE TASK_BASE_HEADERS include/task_base/*.h)
file(GLOB_RECURSE TASK_BASE_SOURCES src/task_base/*.cpp)
add_library(task_base SHARED ${TASK_BASE_HEADERS} ${TASK_BASE_SOURCES})
target_include_directories(task_base PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<BUILD_INTERFACE:${WHEEL_UTILS_EIGEN3_INC}>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(task_base
  ament_index_cpp
)
target_link_libraries(task_base
  share_memory # 依赖 share_memory，间接拿到 ament_index_cpp
)
#
# nabo_data 库
#
file(GLOB_RECURSE NABADATA_HEADERS include/nabo_data/*.h)
add_library(nabo_data INTERFACE)
# target_sources(nabo_data INTERFACE ${NABADATA_HEADERS})
target_include_directories(nabo_data INTERFACE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<BUILD_INTERFACE:${WHEEL_UTILS_EIGEN3_INC}>
  $<INSTALL_INTERFACE:include>
)
#
# log 库
#
add_library(log SHARED src/logger/logging.cpp include/logger/logging.hpp)
target_include_directories(log PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(log PUBLIC spdlog::spdlog)
add_executable(log_example src/logger/log_example.cpp)
target_include_directories(log_example PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(log_example log)

#
# wheel_config 库
#
file(GLOB_RECURSE WHEEL_CONFIG_HEADERS include/wheel_config/*.hpp)
file(GLOB_RECURSE WHEEL_CONFIG_SOURCES src/wheel_config/*.cpp)
add_library(wheel_config SHARED ${WHEEL_CONFIG_HEADERS} ${WHEEL_CONFIG_SOURCES})
target_include_directories(wheel_config PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(wheel_config PUBLIC yaml-cpp)

add_executable(wheel_config_example src/wheel_config/example.cpp)
target_include_directories(wheel_config_example PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(wheel_config_example PRIVATE wheel_config)

add_executable(period_config_check src/period_config_check.cpp)
target_include_directories(period_config_check PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(period_config_check PRIVATE wheel_config)

add_executable(shm_manual_set src/share_memory/shm_manual_set.cpp)
target_include_directories(shm_manual_set PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(shm_manual_set PRIVATE share_memory)

add_executable(shm_manual_get src/share_memory/shm_manual_get.cpp)
target_include_directories(shm_manual_get PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(shm_manual_get PRIVATE share_memory)

#
# install
#
install(
  DIRECTORY ${WHEEL_UTILS_EIGEN3_INC}/
  DESTINATION include/eigen3 # 安装到 install/wheel_utils/include/eigen3
  FILES_MATCHING PATTERN "*.h" PATTERN "*.hpp" # 仅安装头文件
)

install(DIRECTORY include/loong_utility/ DESTINATION include/loong_utility)
install(DIRECTORY include/share_memory/ DESTINATION include/share_memory)
install(DIRECTORY include/task_base/ DESTINATION include/task_base)
install(DIRECTORY include/nabo_data/ DESTINATION include/nabo_data)
install(DIRECTORY include/logger DESTINATION include)
install(DIRECTORY include/wheel_config DESTINATION include)
install(
  TARGETS share_memory log task_base loong_utility nabo_data wheel_config
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(DIRECTORY config/ # 源目录：wheel_utils/config
  DESTINATION share/${PROJECT_NAME}/config # 安装到：install/wheel_utils/share/wheel_utils/config
)


install(TARGETS log_example wheel_config_example period_config_check
  shm_manual_set shm_manual_get
  DESTINATION lib/${PROJECT_NAME}
)


#
# 放在install之后, ament_package之前
#
ament_python_install_package(shm_py_tools PACKAGE_DIR tools/shm_py_tools)

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(spdlog
  rclcpp
  ament_index_cpp
  yaml-cpp)
# ========== 导出 Eigen3 路径 + 库，让依赖包继承 ==========
ament_export_include_directories(include) # 导出根头路径
ament_export_include_directories(${WHEEL_UTILS_EIGEN3_INC}) # 导出 Eigen3 路径
# note(min.wu): 通过上面的install(Targets EXPORT export_${PROJECT_NAME})
# 和 ament_export_dependencies
# 以下这个ament_export_libraries不是必须的
ament_export_libraries(loong_utility share_memory task_base) # 导出所有库
ament_export_targets(export_${PROJECT_NAME})


#
# testing
#

if(BUILD_TESTING)

  #
  # gtest
  #
  find_package(ament_cmake_gtest REQUIRED)


  ament_add_gtest(test_publisher
    test/examples/test_publisher.cpp
    src/utest_examples/minimal_publisher.cpp
    src/utest_examples/minimal_subscriber.cpp
  )
  target_include_directories(test_publisher PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
  )
  # ros2包用ament_target_dependencies
  ament_target_dependencies(test_publisher rclcpp std_msgs)
  # target_link_libraries(test_publisher name_of_local_library)

  ament_add_gtest(test_server
    test/examples/test_server.cpp
    src/utest_examples/minimal_server.cpp
    src/utest_examples/minimal_client.cpp
    TIMEOUT 10
  )
  target_include_directories(test_server PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
  )
  ament_target_dependencies(test_server rclcpp example_interfaces)

  ament_add_gtest(test_wheel_config
    test/wheel_config/test_wheel_config.cpp
  )
  target_include_directories(test_wheel_config PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
  )
  target_link_libraries(test_wheel_config wheel_config)

  ament_add_gtest(test_period_config
    test/wheel_config/test_period_config.cpp
  )
  target_include_directories(test_period_config PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
  )
  target_link_libraries(test_period_config wheel_config)

  ament_add_gtest(test_share_memory
    test/share_memory/test_share_memory.cpp
  )
  target_include_directories(test_share_memory PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
  )
  ament_target_dependencies(test_share_memory ament_index_cpp)
  target_link_libraries(test_share_memory share_memory)

  ament_add_gtest(test_eigen
    test/loong_utility/test_eigen.cpp
  )
  target_include_directories(test_eigen PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<BUILD_INTERFACE:${WHEEL_UTILS_EIGEN3_INC}>
    $<INSTALL_INTERFACE:include>
  )
  target_link_libraries(test_eigen loong_utility)

  ament_add_gtest(test_utils
    test/loong_utility/test_utils.cpp
  )
  target_include_directories(test_utils PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
  )

  #
  # linting
  #

  # NOTE: [min.wu] 当一个ros package直接放了第三方的包，如/eigen3等，简单屏蔽文件夹没有用
  # 测试发现包内其他地方include了这些屏蔽的文件夹下的文件，lint工具依然会报错
  # 当前做法是屏蔽整个包的cpp相关检查(但是xml/python等依然进行检查)
  # 同时用上面的add_test添加自定义的检查

  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  find_package(ament_cmake_pytest REQUIRED)
  add_test(
    NAME code_style_checks
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/scripts/check_code_styles.py
  )

  ament_add_pytest_test(test_share_memory_tools_py
    ${CMAKE_CURRENT_SOURCE_DIR}/tools/tests
    # APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/tools:$ENV{PYTHONPATH}
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
  )

  # 跨package include经过测试没问题
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cppcheck_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  set(ament_cmake_uncrustify_FOUND TRUE)
  set(ament_cmake_lint_cmake_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
