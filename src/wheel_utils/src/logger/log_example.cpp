/*
 * Copyright (c) WheelLoong - All Rights Reserved
 * Unauthorized copying of this file, via any medium is strictly prohibited
 * Proprietary and confidential
 * Author: Min.Wu <wumin@openloong.net>, 2026/01/21
 */

#include "logger/logging.hpp"

int main([[maybe_unused]] int argc, [[maybe_unused]] char ** argv)
{
  // ===================================================
  // 初始化日志库
  // ===================================================
  wheel_utils::common::SpdlogHelper log_helper{};
  // 设置日志保存路径和日志文件前缀名:
  // ${WHEELLOONG_LOG_ROOT}/wheel_utils/log_example.xxx.log
  log_helper.SetLogPath("wheel_utils", "log_example");
  wheel_utils::common::InitializeWheelLogger(&log_helper);

  // ===================================================
  // 使用宏打印日志
  // ===================================================
  WHEEL_LOG_INFO("Welcome to use Wheel Utils logging example!");

  WHEEL_LOG_INFO("Positional args are {1} {0}..", "too", "supported");
  WHEEL_LOG_INFO("{:<30}", "left aligned");
  WHEEL_LOG_INFO("Support for floats {:03.2f}", 1.23456);
  WHEEL_LOG_INFO("Support for int: {0:d};  hex: {0:x};  oct: {0:o}; bin: {0:b}", 42);

  WHEEL_LOG_WARN("Easy padding in numbers like {:08d}", 12);

  WHEEL_LOG_ERROR("Some error message with arg: {}", 1);

  return 0;
}
