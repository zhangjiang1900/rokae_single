cmake_minimum_required(VERSION 3.8)
project(wheel_error_code)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Wno-deprecated-copy")  # 兼容原项目编译选项

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()


find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(Python3 REQUIRED)
find_package(yaml-cpp REQUIRED)


#
# wheel_error_code 库
#
set(ERROR_YAML_SOURCE "${CMAKE_CURRENT_SOURCE_DIR}/config/error_code.yaml")
set(GEN_SCRIPT "${CMAKE_CURRENT_SOURCE_DIR}/scripts/generate_errors.py")
set(GEN_HPP_FILE "${CMAKE_CURRENT_SOURCE_DIR}/include/wheel_error_code/error_code_types.hpp")
set(GEN_PY_FILE "${CMAKE_CURRENT_SOURCE_DIR}/python/wheel_error_code/error_code_types.py")

add_custom_command(
    OUTPUT "${GEN_HPP_FILE}" "${GEN_PY_FILE}"
    COMMAND Python3::Interpreter "${GEN_SCRIPT}"
    DEPENDS "${ERROR_YAML_SOURCE}" "${GEN_SCRIPT}"
    COMMENT "Generating ErrorCode files from errors.yaml..."
    VERBATIM
)

add_custom_target(generate_error_codes ALL DEPENDS "${GEN_HPP_FILE}" "${GEN_PY_FILE}")

add_library(wheel_error_code SHARED src/wheel_error_code/error_code_manager.cpp)
target_include_directories(wheel_error_code PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
# ros2 依赖
ament_target_dependencies(wheel_error_code ament_index_cpp)
# 普通第三方库
target_link_libraries(wheel_error_code yaml-cpp)
# 指定构建顺序
add_dependencies(wheel_error_code generate_error_codes)

install(DIRECTORY include/ DESTINATION include)

install(
  TARGETS wheel_error_code
  EXPORT export_${PROJECT_NAME}
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
)

install(DIRECTORY config/
  DESTINATION share/${PROJECT_NAME}/config
)

#
# example 可执行文件
#
add_executable(wheel_error_code_example src/wheel_error_code/example.cpp)
target_include_directories(wheel_error_code_example PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(wheel_error_code_example wheel_error_code)
install(TARGETS wheel_error_code_example
  DESTINATION lib/${PROJECT_NAME}
)

#
#
#
ament_python_install_package(${PROJECT_NAME} PACKAGE_DIR python/${PROJECT_NAME})

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(yaml-cpp ament_index_cpp)


if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_error_code test/test_error_code.cpp)
  target_include_directories(test_error_code PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
  )
  target_link_libraries(test_error_code wheel_error_code)

  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_error_code_py
    test/test_error_code.py
  )

  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(AMENT_LINT_AUTO_FILE_EXCLUDE
    "${CMAKE_CURRENT_SOURCE_DIR}/test/*"
  )
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
