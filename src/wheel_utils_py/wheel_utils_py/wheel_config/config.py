from __future__ import annotations

import json
import os
from pathlib import Path
from typing import Any, Callable, Dict, List, Union

import yaml

PathToken = Union[str, int]
Serializer = Callable[[Any], str]

WHEEL_CONFIG_ROOT_ENV = "WHEELLOONG_CONFIG_ROOT"


class _NoAliasSafeDumper(yaml.SafeDumper):
    """Safe dumper that always expands repeated Python objects."""

    def ignore_aliases(self, data: Any) -> bool:  # noqa: D401
        return True


def _dump_json(value: Any) -> str:
    return json.dumps(value, ensure_ascii=False, indent=2)


def _dump_yaml(value: Any) -> str:
    return yaml.dump(
        value,
        Dumper=_NoAliasSafeDumper,
        allow_unicode=True,
        sort_keys=False,
    )


FORMAT_HANDLERS: Dict[str, Dict[str, Callable[..., Any]]] = {
    "json": {
        "load": json.load,
        "dump": _dump_json,
    },
    "yaml": {
        "load": yaml.safe_load,
        "dump": _dump_yaml,
    },
}


def _resolve_config_path(file_path: str | Path) -> Path:
    expanded_file_path = Path(file_path).expanduser()
    if expanded_file_path.is_absolute():
        return expanded_file_path

    config_root = os.environ.get(WHEEL_CONFIG_ROOT_ENV)
    if not config_root:
        raise ConfigError(
            f"{WHEEL_CONFIG_ROOT_ENV} is not set. Use an absolute config path "
            "or set it to the config root directory."
        )

    expanded_config_root = Path(config_root).expanduser()
    if not expanded_config_root.is_absolute():
        raise ConfigError(
            f"{WHEEL_CONFIG_ROOT_ENV} must be an absolute path: "
            f"{expanded_config_root}"
        )

    return expanded_config_root / expanded_file_path


class ConfigError(Exception):
    """Base config exception."""


class ConfigPathError(ConfigError):
    """Raised when a path is invalid or not found."""


class WheelConfig:
    """
    Unified YAML/JSON config accessor.

    YAML and JSON are handled through the same in-memory tree model:
    dict, list, string, number, bool, and null/None. Once loaded, callers
    interact with the same API regardless of the original file format.

    Stable APIs:
    - load()
    - get(path, default=None)
    - require(path)
    - set(path, value)  # only for existing paths
    - exists(path)
    - get_root() / set_root(value)
    - append(path, value)
    - save()

    Path syntax examples:
    - "a.b.c"
    - "a.list[0].name"
    - "[0].digital_output" (root is a list)
    """

    def __init__(self, file_path: str, encoding: str = "utf-8") -> None:
        self.file_path = _resolve_config_path(file_path)
        self.encoding = encoding
        self._fmt = self._detect_format(self.file_path)
        self._data: Any = None
        self.load()

    @property
    def data(self) -> Any:
        """Return the current root object for direct inspection."""
        return self._data

    @property
    def format(self) -> str:
        """Return the detected config format name."""
        return self._fmt

    def load(self) -> "WheelConfig":
        """Load the file contents into the in-memory tree."""
        if not self.file_path.exists():
            raise ConfigError(f"Config file not found: {self.file_path}")

        with self.file_path.open("r", encoding=self.encoding) as f:
            loader = FORMAT_HANDLERS[self._fmt]["load"]
            self._data = loader(f)

        if self._data is None:
            self._data = {}
        return self

    def save(self, file_path: str | None = None) -> None:
        """Persist the current tree using an atomic replace."""
        target = _resolve_config_path(file_path) if file_path else self.file_path
        fmt = self._detect_format(target)
        self._validate_value(self._data)

        if target.parent and not target.parent.exists():
            target.parent.mkdir(parents=True, exist_ok=True)

        tmp_path = target.with_suffix(target.suffix + ".tmp")
        with tmp_path.open("w", encoding=self.encoding) as f:
            dumper: Serializer = FORMAT_HANDLERS[fmt]["dump"]
            f.write(dumper(self._data))

        os.replace(tmp_path, target)

    def get(self, path: str, default: Any = None) -> Any:
        """Read a path and return default when it is missing."""
        try:
            return self._read(path)
        except ConfigPathError:
            return default

    def require(self, path: str) -> Any:
        """Read a path and raise when it is missing or invalid."""
        return self._read(path)

    def exists(self, path: str) -> bool:
        """Return whether a path exists in the current tree."""
        try:
            self._read(path)
            return True
        except ConfigPathError:
            return False

    def get_root(self) -> Any:
        """
        Return the root node.

        This is clearer than using an empty path when the config root itself is
        the object of interest, especially for root lists.
        """
        return self._data

    def set_root(self, value: Any) -> None:
        """Replace the entire config tree."""
        self._validate_value(value)
        self._data = value

    def set(self, path: str, value: Any) -> None:
        """
        Replace the node at path with value.

        The path must already exist. This method updates an existing scalar,
        list, dict, or root node, but it does not create missing parents.
        """
        self._validate_value(value)
        tokens = _parse_path(path)
        if not tokens:
            self.set_root(value)
            return

        parent = self._data
        # e.g., path = "a.list[0].name" --> tokens = ["a", "list", 0, "name"]
        for token in tokens[:-1]:
            if isinstance(token, str):
                if not isinstance(parent, dict) or token not in parent:
                    raise ConfigPathError(f"Path not found: {path}")
                parent = parent[token]
                continue

            if not isinstance(parent, list):
                raise ConfigPathError(
                    f"Path is not a list for index access: {path}"
                )
            if token < 0 or token >= len(parent):
                raise ConfigPathError(
                    f"List index out of range at path: {path}"
                )
            parent = parent[token]

        last = tokens[-1]
        # 最后一个是字符串，说明parent必须是 dict，且必须包含这个 key
        if isinstance(last, str):
            if not isinstance(parent, dict) or last not in parent:
                raise ConfigPathError(
                    f"Path not found: {path}"
                )
            parent[last] = value
            return

        # 最后一个 token 是整数, e.g., "tf_body_head[0][3]"
        # 此时要做的是 list 元素覆盖。parent 必须是 list，且索引必须在范围内
        if not isinstance(parent, list):
            raise ConfigPathError(
                f"Cannot set index [{last}] on non-list node"
            )

        if last < 0:
            raise ConfigPathError("Negative list index is not supported")

        if last >= len(parent):
            raise ConfigPathError(f"List index out of range: [{last}]")

        parent[last] = value

    def append(self, path: str, value: Any) -> None:
        """
        Append a value to the list at path.

        Use an empty path or get_root()/set_root() when the root object itself
        is a list.
        """
        self._validate_value(value)
        target = self._read(path) if _parse_path(path) else self._data
        if not isinstance(target, list):
            raise ConfigPathError(f"Path is not a list for append: {path}")
        target.append(value)

    def _read(self, path: str) -> Any:
        """Resolve a path against the current tree and return the node."""
        # path = "a.list[0].name"
        # ["a", "list", 0, "name"]

        tokens = _parse_path(path)
        node = self._data

        for token in tokens:
            # 如果 token 是字符串，说明当前要按字典 key 访问
            if isinstance(token, str):
                if not isinstance(node, dict) or token not in node:
                    raise ConfigPathError(f"Path not found: {path}")
                node = node[token]
                continue

            # 如果 token 是整数，说明当前要按列表索引访问
            if not isinstance(node, list):
                raise ConfigPathError(
                    f"Path is not a list for index access: {path}"
                )
            if token < 0 or token >= len(node):
                raise ConfigPathError(
                    f"List index out of range at path: {path}"
                )
            node = node[token]

        return node

    @classmethod
    def _validate_value(cls, value: Any) -> None:
        """Ensure a value can be serialized back to YAML/JSON safely."""
        if value is None or isinstance(value, (bool, int, float, str)):
            return

        if isinstance(value, list):
            for item in value:
                cls._validate_value(item)
            return

        if isinstance(value, dict):
            for key, item in value.items():
                if not isinstance(key, str):
                    raise ConfigError("Config object keys must be strings")
                cls._validate_value(item)
            return

        raise ConfigError(
            f"Unsupported config value type: {type(value).__name__}"
        )

    @staticmethod
    def _detect_format(path: Path) -> str:
        ext = path.suffix.lower()
        if ext == ".json":
            return "json"
        if ext in (".yaml", ".yml"):
            return "yaml"
        raise ConfigError(f"Unsupported config extension: {ext}")


def _parse_path(path: str) -> List[PathToken]:
    """
    Parse a dotted/indexed path into string and integer tokens.

    "a.list[0].name" --> ["a", "list", 0, "name"]
    "[2].value" --> [2, "value"]

    能处理：
        多个连续 []
        根节点 list
        dict 后面接 list
        list 后面再接 list

    不能处理：
        负索引：[-1]
        非数字索引：[foo]
        引号 key：["name"]
        key 里带 . 或 [] 的复杂转义语法
    """
    if path is None:
        raise ConfigPathError("Path cannot be None")

    s = path.strip()
    if s == "":
        return []

    tokens: List[PathToken] = []
    i = 0
    n = len(s)

    while i < n:
        if s[i] == '.':
            i += 1
            continue

        if s[i] == '[':
            j = s.find(']', i)
            if j == -1:
                raise ConfigPathError(f"Invalid path, missing ']': {path}")
            idx_txt = s[i + 1:j].strip()
            if not idx_txt.isdigit():
                raise ConfigPathError(
                    f"Invalid list index '{idx_txt}' in path: {path}"
                )
            tokens.append(int(idx_txt))
            i = j + 1
            continue

        j = i
        while j < n and s[j] not in '.[':
            j += 1
        key = s[i:j].strip()
        if not key:
            raise ConfigPathError(f"Invalid path near position {i}: {path}")
        tokens.append(key)
        i = j

    return tokens
