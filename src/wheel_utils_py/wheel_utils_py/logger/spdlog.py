# Copyright (c) WheelLoong - All Rights Reserved.
#
# Unauthorized copying of this file, via any medium is strictly prohibited
# Proprietary and confidential
# Author: Min.Wu <wumin@openloong.net>, 2026/01/08

import datetime
import logging
import logging.handlers
import os
import sys

"""A simple spdlog-style logging wrapper"""

WHEEL_LOG_ROOT_ENV = "WHEELLOONG_LOG_ROOT"


def format_message(record):
    try:
        record_message = '%s' % (record.msg % record.args)
    except TypeError:
        record_message = record.msg
    return record_message


class GlogColorFormatter(logging.Formatter):
    LEVEL_MAP = {
        logging.FATAL: 'fatal',  # FATAL is alias of CRITICAL
        logging.ERROR: 'error',
        logging.WARN: 'warning',
        logging.INFO: 'info',
        logging.DEBUG: 'debug'
    }

    GREY = "\x1b[38;21m"
    YELLOW = "\x1b[33;21m"
    GREEN = "\x1b[32;21m"
    RED = "\x1b[31;21m"
    BOLD_RED = "\x1b[31;1m"
    RESET = "\x1b[0m"

    COLOR_MAP = {
        logging.DEBUG: GREY,
        logging.INFO: GREEN,
        logging.WARNING: YELLOW,
        logging.ERROR: RED,
        logging.CRITICAL: BOLD_RED,
    }

    def __init__(self, use_color=True):
        logging.Formatter.__init__(self)
        self.use_color = use_color

    def format(self, record):
        try:
            level = GlogColorFormatter.LEVEL_MAP[record.levelno]
        except KeyError:
            level = '?'

        # 格式化时间为 YYYY-MM-DD HH:MM:SS.mmmmmm
        date = datetime.datetime.fromtimestamp(record.created)
        microseconds = int((record.created - int(record.created)) * 1e6)
        date_str = date.strftime('%Y-%m-%d %H:%M:%S')

        if self.use_color:
            record_message = '[%s.%06d %s:%d %s%s%s] %s' % (
                date_str,
                microseconds,
                record.filename,
                record.lineno,
                GlogColorFormatter.COLOR_MAP[record.levelno],
                level,
                GlogColorFormatter.RESET,
                format_message(record))
        else:
            record_message = '[%s.%06d %s:%d %s] %s' % (
                date_str,
                microseconds,
                record.filename,
                record.lineno,
                level,
                format_message(record))

        record.getMessage = lambda: record_message
        return logging.Formatter.format(self, record)


logger = logging.getLogger()
handler = logging.StreamHandler(sys.stdout)
handler.flush = sys.stdout.flush
file_handler = None


def _resolve_log_folder(folder_path):
    expanded_folder_path = os.path.expanduser(folder_path)
    if os.path.isabs(expanded_folder_path):
        return expanded_folder_path

    log_root = os.environ.get(WHEEL_LOG_ROOT_ENV)
    if not log_root:
        raise RuntimeError(
            "{} is not set. Use an absolute log path or set it to the log root "
            "directory.".format(WHEEL_LOG_ROOT_ENV))

    expanded_log_root = os.path.expanduser(log_root)
    if not os.path.isabs(expanded_log_root):
        raise RuntimeError(
            "{} must be an absolute path: {}".format(
                WHEEL_LOG_ROOT_ENV, expanded_log_root))

    return os.path.join(expanded_log_root, expanded_folder_path)


def set_level(new_level):
    logger.setLevel(new_level)
    logger.debug('Log level set to %s', new_level)


def set_log_path(folder_path=os.path.join(os.path.expanduser("~"),
                                          "wheelloong_logs"),
                 file_prefix="py_log",
                 max_bytes=200 * 1024 * 1024,
                 backup_count=3):
    """
    Set log save path with rotating file handler.

    :param folder_path: folder path to save logs. Relative paths are resolved
        under WHEELLOONG_LOG_ROOT.
    :param file_prefix: prefix of log file name
    :param max_bytes: max bytes per log file (default: 200MB)
    :param backup_count: number of backup files to keep (default: 3)
    """
    # Try to remove old file handler
    global file_handler
    try:
        if file_handler is not None:
            logger.removeHandler(file_handler)
            file_handler.close()
    except Exception:
        pass

    resolved_folder_path = _resolve_log_folder(folder_path)
    if not os.path.exists(resolved_folder_path):
        os.makedirs(resolved_folder_path)

    now = datetime.datetime.now().strftime("%Y%m%d-%H%M%S.%f")
    log_filename = os.path.join(
        resolved_folder_path,
        "{}.{}.log".format(file_prefix, now))

    # Use RotatingFileHandler for log rotation
    file_handler = logging.handlers.RotatingFileHandler(
        filename=log_filename,
        maxBytes=max_bytes,
        backupCount=backup_count)
    file_handler.setFormatter(GlogColorFormatter(use_color=False))
    logger.addHandler(file_handler)


set_level(logging.INFO)

debug = logging.debug
info = logging.info
warning = logging.warning
warn = logging.warning
error = logging.error
exception = logging.exception
fatal = logging.fatal
log = logging.log

DEBUG = logging.DEBUG
INFO = logging.INFO
WARNING = logging.WARNING
WARN = logging.WARN
ERROR = logging.ERROR
FATAL = logging.FATAL

_level_names = {
    DEBUG: 'DEBUG',
    INFO: 'INFO',
    WARN: 'WARN',
    ERROR: 'ERROR',
    FATAL: 'FATAL'
}

_level_letters = [name[0] for name in _level_names.values()]

# 正则表达式用于解析日志格式：[YYYY-MM-DD HH:MM:SS.mmmmmm file:line level] msg
SPDLOG_PREFIX_REGEX = (r"""
                        (?x) ^
                        \[
                        (?P<year>\d{4})-(?P<month>\d{2})-(?P<day>\d{2})\s
                        (?P<hour>\d{2}):(?P<minute>\d{2}):(?P<second>\d{2})
                        \.(?P<microsecond>\d{6})\s
                        (?P<filename>[a-zA-Z<_][\w._<>-]+):(?P<line>\d+)\s
                        (?P<level>[a-z]+)
                        \]\s
                        """)
"""Regex you can use to parse spdlog line prefixes."""
handler.setFormatter(GlogColorFormatter())
logger.addHandler(handler)
