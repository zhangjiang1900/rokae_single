# Copyright (c) WheelLoong - All Rights Reserved.
#
# Unauthorized copying of this file, via any medium is strictly prohibited
# Proprietary and confidential
# Author: Min.Wu <wumin@openloong.net>, 2026/02/28

"""Python equivalent of example.cpp — demonstrates ErrorCodeManager usage."""

from wheel_error_code.error_code_manager import (
    ErrorCodeManager,
    ErrorObject,
    WheelLoongError,
)
from wheel_error_code.error_code_types import (
    # ArmDriverErrorCode,
    # BridgeErrorCode,
    SystemErrorCode,
    # UserDefinedErrorCode,
)


def print_error_object(error_obj: ErrorObject) -> None:
    """Print all fields of an ErrorObject."""
    print(f"Error Code: {error_obj.error_code}")
    print(f"Key: {error_obj.key}")
    print(f"Title (ZH): {error_obj.title_zh}")
    print(f"Title (EN): {error_obj.title_en}")
    print(f"Description (ZH): {error_obj.desc_zh}")
    print(f"Description (EN): {error_obj.desc_en}")
    print(f"Solution (ZH): {error_obj.sol_zh}")
    print(f"Solution (EN): {error_obj.sol_en}")


def function_template() -> WheelLoongError:
    """
    Python function template that returns a WheelLoongError.

    Returns a WheelLoongError to carry both the error code and an optional
    extra message to the caller.
    """
    return WheelLoongError(
        SystemErrorCode.HEARTBEAT_ERROR,
        "extra message: system crashed",
    )
    # return WheelLoongError(BridgeErrorCode.UNKNOWN_ERROR,
    #                        "extra message: maybe bridge is disconnected")
    # return WheelLoongError.success()


def main():
    # 初始化（只需执行一次，会加载 yaml，请放在程序入口处）
    manager = ErrorCodeManager()
    manager.load_config()  # 会加载 error_code.yaml

    # a.py
    # manager = ErrorCodeManager()
    error_obj = manager.get_error_by_enum(SystemErrorCode.HEARTBEAT_ERROR)
    # error_obj = manager.get_error_by_enum(SystemErrorCode.SUCCESS)
    # error_obj = manager.get_error_by_enum(BridgeErrorCode.HEARTBEAT_ERROR)
    print_error_object(error_obj)
    print("---")

    error_code = 10001
    error_obj = manager.get_error_by_id(error_code)
    print_error_object(error_obj)
    print("---")

    # b.py: 用 WheelLoongError 封装函数返回值，携带额外错误信息
    # manager = ErrorCodeManager()
    result = function_template()
    if not result.ok():
        print(f"error code: {result.error_code}")
        print(f"extra message: {result.extra_msg}")
        err_obj = manager.get_error_by_id(result.error_code)
        print_error_object(err_obj)
    else:
        print("Function succeeded!")


if __name__ == "__main__":
    main()
