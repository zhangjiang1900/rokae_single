/*
 * Copyright (c) WheelLoong - All Rights Reserved
 * Unauthorized copying of this file, via any medium is strictly prohibited
 * Proprietary and confidential
 */

#pragma once

#include <memory>
#include <string>
#include <unordered_map>
#include <utility>

namespace wheel_error_code
{

/// @brief 静态错误信息，和errors.yaml中定义的错误信息一一对应
struct ErrorObject
{
  int error_code = 0;
  std::string key;

  std::string title_zh;
  std::string title_en;
  std::string desc_zh;
  std::string desc_en;
  std::string sol_zh;
  std::string sol_en;
};

/// @brief WheelLoong 错误封装类，用于函数返回值等情况
class WheelLoongError
{
public:
  WheelLoongError()
  : error_code_(0), extra_msg_(nullptr) {}

  template<typename EnumT, std::enable_if_t<std::is_enum<EnumT>::value, int> = 0>
  explicit WheelLoongError(EnumT error_code, std::string extra_msg = "")
  : error_code_(static_cast<uint32_t>(error_code)), extra_msg_(nullptr)
  {
    if (error_code_ != 0 && !extra_msg.empty()) {
      extra_msg_ = std::make_unique<std::string>(std::move(extra_msg));
    }
  }

  // 禁用拷贝
  // 如需深拷贝，需要clone方法
  WheelLoongError(const WheelLoongError &) = delete;
  WheelLoongError & operator=(const WheelLoongError &) = delete;

  // 允许移动
  WheelLoongError(WheelLoongError &&) noexcept = default;
  WheelLoongError & operator=(WheelLoongError &&) noexcept = default;

  bool ok() const {return error_code_ == 0;}
  uint32_t error_code() const {return error_code_;}

  const std::string & extra_msg() const noexcept
  {
    static const std::string kEmpty = "";
    return extra_msg_ ? *extra_msg_ : kEmpty;
  }

  static WheelLoongError Success() {return WheelLoongError();}

private:
  uint32_t error_code_;
  std::unique_ptr<std::string> extra_msg_;
};

class ErrorCodeManager
{
public:
  static ErrorCodeManager & GetInstance()
  {
    static ErrorCodeManager instance;
    return instance;
  }

  ErrorCodeManager(const ErrorCodeManager &) = delete;
  ErrorCodeManager & operator=(const ErrorCodeManager &) = delete;

  /// @brief 加载配置文件，只需要加载一次，建议在程序启动阶段调用
  /// @return
  bool LoadConfig();

  ErrorObject GetErrorById(uint32_t error_code) const;

  template<typename EnumT, std::enable_if_t<std::is_enum<EnumT>::value, int> = 0>
  ErrorObject GetErrorByEnum(EnumT error_enum) const
  {
    return GetErrorById(static_cast<uint32_t>(error_enum));
  }

private:
  ErrorCodeManager() = default;
  ~ErrorCodeManager() = default;

  /**
   * @brief 初始化管理器，加载 YAML 配置文件
   * @note 建议在程序启动阶段（如 main 函数开始处）调用一次
   */
  bool LoadAndParse(const std::string & yaml_path);
  std::unordered_map<uint32_t, ErrorObject> error_map_;
  bool initialized_ = false;
};

}  // namespace wheel_error_code
