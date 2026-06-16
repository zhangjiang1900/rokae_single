# Copyright (c) WheelLoong - All Rights Reserved.
#
# Unauthorized copying of this file, via any medium is strictly prohibited
# Proprietary and confidential
# Author: Min.Wu <wumin@openloong.net>, 2026/01/08

from wheel_utils_py.logger.spdlog import logger, set_log_path

if __name__ == "__main__":
    # 设置日志保存路径和日志文件前缀名
    # ${WHEELLOONG_LOG_ROOT}/py_log_example/log_example.xxx.log
    set_log_path("py_log_example", "log_example")

    logger.info("This is an info log message.")
    logger.info("This is a formatted info log message: {}".format("Hello, World!"))
    logger.info("This is a formatted info log message with args: {} and {}".format("test", 42))
    logger.warning("This is a warning log message.")
    logger.error("This is an error log message.")
