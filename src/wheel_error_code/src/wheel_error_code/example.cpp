/*
 * Copyright (c) WheelLoong - All Rights Reserved
 * Unauthorized copying of this file, via any medium is strictly prohibited
 * Proprietary and confidential
 * Author: Min.Wu <wumin@openloong.net>, 2026/02/27
 */

#include <iostream>
#include "wheel_error_code/error_code_manager.hpp"
#include "wheel_error_code/error_code_types.hpp"


using wheel_error_code::ErrorCodeManager;
using wheel_error_code::ErrorObject;
using wheel_error_code::WheelLoongError;
// 和yaml中定义的错误码枚举一一对应，方便用户使用
using wheel_error_code::ArmDriverErrorCode;
using wheel_error_code::BridgeErrorCode;
using wheel_error_code::SystemErrorCode;
using wheel_error_code::UserDefinedErrorCode;

void print_error_object(const ErrorObject & error_obj)
{
  std::cout << "Error Code: " << error_obj.error_code << std::endl;
  std::cout << "Key: " << error_obj.key << std::endl;
  std::cout << "Title (ZH): " << error_obj.title_zh << std::endl;
  std::cout << "Title (EN): " << error_obj.title_en << std::endl;
  std::cout << "Description (ZH): " << error_obj.desc_zh << std::endl;
  std::cout << "Description (EN): " << error_obj.desc_en << std::endl;
  std::cout << "Solution (ZH): " << error_obj.sol_zh << std::endl;
  std::cout << "Solution (EN): " << error_obj.sol_en << std::endl;
}

WheelLoongError function_template()
{
  // 需要传递额外信息时，可以使用WheelLoongError作为返回值

  return WheelLoongError(SystemErrorCode::kHeartbeatError, "extra message: system crashed");
  // return WheelLoongError(
  //   BridgeErrorCode::kUnknownError,
  //   "extra message: maybe bridge is disconnected");
  // return WheelLoongError::Success();
}

int main([[maybe_unused]] int argc, [[maybe_unused]] char ** argv)
{
  // 初始化（只需执行一次，会加载 yaml，请放在程序入口处）
  ErrorCodeManager & error_code_manager = ErrorCodeManager::GetInstance();
  error_code_manager.LoadConfig();  // 会加载yaml

  // a.cpp: 使用预定义好的错误码枚举获取错误信息
  // ErrorCodeManager & error_code_manager = ErrorCodeManager::GetInstance();
  ErrorObject error_obj = error_code_manager.GetErrorByEnum(SystemErrorCode::kHeartbeatError);
  // ErrorObject error_obj = error_code_manager.GetErrorByEnum(SystemErrorCode::kSuccess);
  // ErrorObject error_obj = error_code_manager.GetErrorByEnum(BridgeErrorCode::kHeartbeatError);
  print_error_object(error_obj);
  std::cout << "---" << std::endl;

  uint32_t error_code = 10001;
  error_obj = error_code_manager.GetErrorById(error_code);
  print_error_object(error_obj);
  std::cout << "---" << std::endl;

  // b.cpp: 使用WheelLoongError封装函数返回值，可以传递额外的错误信息
  // ErrorCodeManager & error_code_manager = ErrorCodeManager::GetInstance();
  WheelLoongError result = function_template();
  if (!result.ok()) {
    std::cout << "error code: " << result.error_code() << std::endl;
    std::cout << "extra message: " << result.extra_msg() << std::endl;
    auto error_obj = error_code_manager.GetErrorById(result.error_code());
    print_error_object(error_obj);
  } else {
    std::cout << "Function succeeded!" << std::endl;
  }

  return 0;
}
