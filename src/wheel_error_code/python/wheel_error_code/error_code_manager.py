"""WheelLoong error code utilities for Python."""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
import os
from typing import Dict, Optional, Union

from ament_index_python.packages import get_package_share_directory


import yaml

ErrorCodeLike = Union[int, Enum]


@dataclass(frozen=True)
class ErrorObject:
    """Structured error information from errors.yaml."""

    error_code: int = 0
    key: str = ""
    title_zh: str = ""
    title_en: str = ""
    desc_zh: str = ""
    desc_en: str = ""
    sol_zh: str = ""
    sol_en: str = ""


class WheelLoongError:
    """Lightweight error wrapper for return values."""

    def __init__(
        self,
        error_code: ErrorCodeLike = 0,
        extra_msg: str = "",
    ) -> None:
        self._error_code = int(error_code)
        self._extra_msg = (
            extra_msg if (self._error_code != 0 and extra_msg) else ""
        )

    @property
    def error_code(self) -> int:
        return self._error_code

    @property
    def extra_msg(self) -> str:
        return self._extra_msg

    def ok(self) -> bool:
        return self._error_code == 0

    @staticmethod
    def success() -> "WheelLoongError":
        return WheelLoongError()


class ErrorCodeManager:
    """Singleton manager for loading and querying error metadata."""

    _instance: Optional["ErrorCodeManager"] = None

    def __new__(cls) -> "ErrorCodeManager":
        if cls._instance is None:
            cls._instance = super().__new__(cls)
            cls._instance._initialized = False
            cls._instance._error_map = {}
        return cls._instance

    def load_config(self) -> bool:
        """
        加载配置文件，只需要加载一次，建议在程序启动阶段调用.

        :param yaml_path: 无需设置，采用默认路径即可
        :return: True if the configuration was loaded successfully, False otherwise.
        :rtype: bool
        """
        if self._initialized:
            return True
        path = self._default_yaml_path()
        return self._load_and_parse(path)

    def get_error_by_id(self, error_code: int) -> ErrorObject:
        if error_code == 0:
            return ErrorObject(
                error_code=0,
                title_zh="无错误",
                title_en="No Error",
                desc_zh="操作成功，没有错误发生。",
                desc_en="The operation completed successfully with no errors.",
            )
        return self._error_map.get(
            error_code,
            ErrorObject(
                error_code=error_code,
                title_zh="未知错误码",
                title_en="Unknown Error",
                desc_zh="该错误码未在errors.yaml中预定义。",
                desc_en="The error code is not defined in errors.yaml.",
            ),
        )

    def get_error_by_enum(self, error_enum: ErrorCodeLike) -> ErrorObject:
        return self.get_error_by_id(int(error_enum))

    def _default_yaml_path(self) -> str:
        package_share = get_package_share_directory("wheel_error_code")
        return os.path.join(package_share, "config", "error_code.yaml")

    def _load_and_parse(self, yaml_path: str) -> bool:
        try:
            with open(yaml_path, "r", encoding="utf-8") as file:
                data = yaml.safe_load(file) or {}
        except Exception:
            return False

        error_map: Dict[int, ErrorObject] = {}
        for mod_key, content in data.items():
            mod_key_str = str(mod_key)
            if "_" not in mod_key_str:
                continue
            mod_id_str, mod_name = mod_key_str.split("_", 1)
            try:
                mod_id = int(mod_id_str)
            except ValueError:
                continue

            errors = (content or {}).get("errors") or {}
            for err_id, err_info in errors.items():
                try:
                    err_code = mod_id * 10000 + int(err_id)
                except ValueError:
                    continue
                error_map[err_code] = ErrorObject(
                    error_code=err_code,
                    key=str(err_info.get("key", "")),
                    title_zh=str(err_info.get("title_zh", "")),
                    title_en=str(err_info.get("title_en", "")),
                    desc_zh=str(err_info.get("description_zh", "")),
                    desc_en=str(err_info.get("description_en", "")),
                    sol_zh=str(err_info.get("solution_zh", "")),
                    sol_en=str(err_info.get("solution_en", "")),
                )

        self._error_map = error_map
        self._initialized = True
        return True
