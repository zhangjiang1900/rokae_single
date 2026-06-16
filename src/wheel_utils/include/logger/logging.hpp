/*
 * Copyright (c) WheelLoong - All Rights Reserved
 * Unauthorized copying of this file, via any medium is strictly prohibited
 * Proprietary and confidential
 * Author: Min.Wu <wumin@openloong.net>, 2026/01/07
 */

#pragma once

#include <spdlog/spdlog.h>

#include <filesystem>
#include <memory>
#include <string>

namespace wheel_utils::common
{

class SpdlogHelper;

void InitializeWheelLogger(SpdlogHelper * helper);

/// @brief 便利宏：用于日志输出
/// @details 使用示例：WHEEL_LOG_INFO("message {}", value);
#define WHEEL_LOG_TRACE(fmt, ...) \
  if (::wheel_utils::common::g_wheel_logger) \
  SPDLOG_LOGGER_TRACE(::wheel_utils::common::g_wheel_logger.get(), fmt, ## __VA_ARGS__)
#define WHEEL_LOG_DEBUG(fmt, ...) \
  if (::wheel_utils::common::g_wheel_logger) \
  SPDLOG_LOGGER_DEBUG(::wheel_utils::common::g_wheel_logger.get(), fmt, ## __VA_ARGS__)
#define WHEEL_LOG_INFO(fmt, ...) \
  if (::wheel_utils::common::g_wheel_logger) \
  SPDLOG_LOGGER_INFO(::wheel_utils::common::g_wheel_logger.get(), fmt, ## __VA_ARGS__)
#define WHEEL_LOG_WARN(fmt, ...) \
  if (::wheel_utils::common::g_wheel_logger) \
  SPDLOG_LOGGER_WARN(::wheel_utils::common::g_wheel_logger.get(), fmt, ## __VA_ARGS__)
#define WHEEL_LOG_WARNING(fmt, ...) \
  if (::wheel_utils::common::g_wheel_logger) \
  SPDLOG_LOGGER_WARN(::wheel_utils::common::g_wheel_logger.get(), fmt, ## __VA_ARGS__)
#define WHEEL_LOG_ERROR(fmt, ...) \
  if (::wheel_utils::common::g_wheel_logger) \
  SPDLOG_LOGGER_ERROR(::wheel_utils::common::g_wheel_logger.get(), fmt, ## __VA_ARGS__)
#define WHEEL_LOG_CRITICAL(fmt, ...) \
  if (::wheel_utils::common::g_wheel_logger) \
  SPDLOG_LOGGER_CRITICAL(::wheel_utils::common::g_wheel_logger.get(), fmt, ## __VA_ARGS__)

class SpdlogHelper
{
public:
  /// @brief
  /// @param max_file_size_mb 单个日志文件最大大小(MB)
  /// @param max_log_files 最大保留的日志文件数量
  explicit SpdlogHelper(size_t max_file_size_mb = 200, size_t max_log_files = 3);
  ~SpdlogHelper();

  /// @brief 设置日志路径和文件名
  /// @param log_dir 日志目录(支持 ~ 展开；相对路径会拼接 WHEELLOONG_LOG_ROOT)
  /// @param log_file_name 日志文件名(不包含后缀)
  void SetLogPath(
    const std::filesystem::path & log_dir = "~/wheelloong_logs",
    const std::string & log_file_name = "log");

  /// @brief 获取全局 logger 对象
  std::shared_ptr<spdlog::logger> GetLogger() const;

private:
  /// @brief 生成带时间戳的日志文件名
  std::string GenerateLogFilename(
    const std::filesystem::path & log_dir, const std::string & log_file_name);

  /// @brief 展开路径中的 ~ 符号
  std::filesystem::path ExpandPath(std::filesystem::path path);

  /// @brief 解析日志目录：绝对路径直接使用，相对路径拼接 WHEELLOONG_LOG_ROOT
  std::filesystem::path ResolveLogDirectory(const std::filesystem::path & log_dir);

private:
  // NOLINT
  std::shared_ptr<spdlog::logger> logger_;
  size_t max_log_files_ = 3;
  size_t max_file_size_mb_ = 200;  // MB
};

/// @brief 全局 logger 实例声明(实现在 logging.cpp)
extern std::shared_ptr<spdlog::logger> g_wheel_logger;

}  // namespace wheel_utils::common
