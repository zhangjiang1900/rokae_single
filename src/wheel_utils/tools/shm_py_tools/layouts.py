# Copyright (c) WheelLoong - All Rights Reserved.
#
# Unauthorized copying of this file, via any medium is strictly prohibited
# Proprietary and confidential
# Author: Min.Wu <wumin@openloong.net>, 2026/03/18

from __future__ import annotations

import configparser
import math
import struct
from collections import Counter, OrderedDict
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Iterable, Sequence

from ament_index_python.packages import get_package_share_directory

from shm_py_tools.sysv_shm import (
    ReadResult,
    SegmentReadResult,
    SysVSharedMemory,
)


def _item_struct(fmt: str) -> struct.Struct:
    """
    用来指定数据格式.

    f: 4字节浮点数
    d: 8字节浮点数
    I: 4字节无符号整数
    i: 4字节整数
    H: 2字节无符号整数
    h: 2字节整数
    b: 1字节整数
    B: 1字节无符号整数
    ?: 1字节布尔值
    q: 8字节整数
    Q: 8字节无符号整数
    """
    return struct.Struct("<" + fmt)


def _flat_count(shape: tuple[int, ...]) -> int:
    """
    计算给定形状的总元素数量.

    :param shape: 形状，例如 (2, 3) 表示一个 2 行 3 列的矩阵
    :return: 形状中元素的总数，例如 (2, 3) 的总数是 6

    Example:
    -------
    _flat_count(()) -> 1, 表示不是数组，就是单个值
    _flat_count((3,)) -> 3, 表示一个长度为3的一维数组
    _flat_count((2, 3)) -> 6, 表示一个2行3列的二维数组，总共有6个元素

    """
    if not shape:
        return 1
    return math.prod(shape)


def _flatten_numeric(value: Any) -> list[Any]:
    # [[1, 2], [3, 4]] -> [1, 2, 3, 4]
    if isinstance(value, (list, tuple)):
        flattened: list[Any] = []
        for item in value:
            flattened.extend(_flatten_numeric(item))
        return flattened
    return [value]


def _reshape_numeric(values: Sequence[Any], shape: tuple[int, ...]) -> Any:
    """
    Reshape a flat list of values into the specified shape.

    :param values: 扁平化的数值列表，例如 [1, 2, 3, 4]
    :param shape: 目标形状，例如 (2, 2)
    :return: 根据目标形状重塑后的数值，例如 [[1, 2], [3, 4]]
    """
    if not shape:
        return values[0]
    if len(shape) == 1:
        return list(values)

    step = math.prod(shape[1:])
    return [
        _reshape_numeric(values[index * step: (index + 1) * step], shape[1:])
        for index in range(shape[0])
    ]


@dataclass(frozen=True)
class NumericField:
    """
    Data field that represents numeric values in the shared memory layout.

    e.g.,

    NumericField("rpy", "f", (3,))
    represents a field named "rpy" that contains 3 consecutive 4-byte floats.

    NumericField("ctrl_mode", "i", ())
    represents a field named "ctrl_mode" that contains a single 4-byte integer.

    NumericField("state", "i", (2,3))
    represents a field named "state" that contains a 2x3 matrix of
    4-byte integers.
    """

    name: str
    fmt: str
    shape: tuple[int, ...] = ()

    @property
    def item_size(self) -> int:
        return _item_struct(self.fmt).size

    @property
    def count(self) -> int:
        return _flat_count(self.shape)

    @property
    def byte_size(self) -> int:
        return self.item_size * self.count

    def encode(self, value: Any) -> bytes:
        """
        Python 数值 -> C 风格的 bytes.

        :param value: 输入的数值，可以是单个值，也可以是嵌套的列表/元组，具体取决于字段的形状
        :return: 编码后的字节串，长度取决于字段的形状

        例如，对于 NumericField("rpy", "f", (3,))，输入
        [1.0, 2.0, 3.0] 会被编码成 12 字节的连续浮点数。
        """
        values = _flatten_numeric(value)
        if len(values) != self.count:
            raise ValueError(
                f"field {self.name} expects {self.count} values, "
                f"got {len(values)}"
            )
        return struct.pack("<" + self.fmt * self.count, *values)

    def decode(self, payload: bytes) -> Any:
        """
        C 风格的 bytes -> Python 数值.

        :param payload: 输入的字节串，长度应该与字段的 byte_size 匹配
        :return: 解码后的数值，类型和结构取决于字段的形状

        例如，对于 NumericField("rpy", "f", (3,))，输入 12 字节的连续
        浮点数会被解码成 [1.0, 2.0, 3.0]。
        """
        values = list(struct.unpack("<" + self.fmt * self.count, payload))
        return _reshape_numeric(values, self.shape)


@dataclass(frozen=True)
class StringField:
    """
    Data field that represents a fixed-length string in the shared memory layout.

    StringField("planName", 16)
    represents a field named "planName" that contains a string of up to 16 bytes.
    需要和 C++ 端的共享内存的内存布局一致
    """

    name: str
    size: int
    encoding: str = "utf-8"

    @property
    def byte_size(self) -> int:
        return self.size

    def encode(self, value: str) -> bytes:
        r"""
        Python 字符串 -> 固定长度 C 风格字节串.

        :param value: 输入的字符串，可以小于16bit
        :return: 长度固定为16的bytes，末尾用\0填充
         如果输入字符串超过16字节，应该被截断以适应大小限制。
        """
        encoded = value.encode(self.encoding)
        if len(encoded) >= self.size:
            encoded = encoded[: self.size - 1]
        return encoded + b"\0" * (self.size - len(encoded))

    def decode(self, payload: bytes) -> str:
        """固定长度 C 风格字节串 -> Python 字符串."""
        return payload.split(b"\0", 1)[0].decode(self.encoding)


@dataclass(frozen=True)
class PaddingField:
    name: str
    size: int

    @property
    def byte_size(self) -> int:
        return self.size

    def encode(self, value: Any = None) -> bytes:
        del value
        return b"\0" * self.size

    def decode(self, payload: bytes) -> None:
        del payload
        return None


# 语义上，这2个是被用到连续内存布局中
# 类似于 C++ struct中的基本类型字段
# 在ContiguousLayout中被用到
Field = NumericField | StringField | PaddingField


@dataclass(frozen=True)
class ContiguousLayout:
    """
    这是一块连续布局的数据.

    Example:
    -------
    ContiguousLayout(
        "imuStruct",
        (
            NumericField("rpy", "f", (3,)),
            NumericField("gyr", "f", (3,)),
            NumericField("acc", "f", (3,)),
        ),
    )
    represents a layout named "imuStruct" that contains 3 fields:
    - "rpy": 3 consecutive 4-byte floats
    - "gyr": 3 consecutive 4-byte floats
    - "acc": 3 consecutive 4-byte floats

    """

    name: str
    fields: tuple[Field, ...]

    @property
    def payload_size(self) -> int:
        return sum(field.byte_size for field in self.fields)

    def encode(self, values: dict[str, Any]) -> bytes:
        """
        Python 字典 -> 连续的 C 风格字节串.

        输入:
        {
            "rpy": [1, 2, 3],
            "gyr": [4, 5, 6],
            "acc": [7, 8, 9],
        }
        输出：输出是一整块连续 bytes
        """
        chunks = []
        for field in self.fields:
            if isinstance(field, PaddingField):
                chunks.append(field.encode())
                continue
            if field.name not in values:
                raise KeyError(
                    f"missing field {field.name} for layout {self.name}"
                )
            chunks.append(field.encode(values[field.name]))
        return b"".join(chunks)

    def decode(self, payload: bytes) -> dict[str, Any]:
        if len(payload) != self.payload_size:
            raise ValueError(
                f"layout {self.name} expects {self.payload_size} bytes, "
                f"got {len(payload)}"
            )

        result: dict[str, Any] = {}
        cursor = 0
        for field in self.fields:
            chunk = payload[cursor: cursor + field.byte_size]
            if not isinstance(field, PaddingField):
                result[field.name] = field.decode(chunk)
            cursor += field.byte_size
        return result


@dataclass(frozen=True)
class SegmentField:
    """
    在SegmentedLayout中被用到的字段类型，表示一个独立的内存段.

    SegmentField("j", "f", 4)
    represents a segment named "j" that contains 4 consecutive 4-byte floats.

    compared to NumericField,
    SegmentField does not enforce a specific shape on the values
    """

    name: str
    fmt: str
    count: int

    @property
    def item_size(self) -> int:
        return _item_struct(self.fmt).size

    @property
    def byte_size(self) -> int:
        return self.item_size * self.count

    def encode(self, value: Any) -> bytes:
        values = _flatten_numeric(value)
        if len(values) != self.count:
            raise ValueError(
                f"segment {self.name} expects {self.count} values, "
                f"got {len(values)}"
            )
        return struct.pack("<" + self.fmt * self.count, *values)

    def decode(self, payload: bytes) -> list[Any]:
        return list(struct.unpack("<" + self.fmt * self.count, payload))


@dataclass(frozen=True)
class SegmentedLayout:
    """
    用于描述分段布局的数据.

    这块共享内存虽然底层还是一整块 payload
    但逻辑上要按多个 segment 来编码和解码”

    也就是它做的不是：
    一整块 struct 一次性编码成一个 bytes
    而是：
    先拆成很多段
    每一段单独编码成一个 bytes
    最后返回 list[bytes]

    Example:
    -------
    SegmentedLayout(
        "jntCtrl",
        (
            SegmentField("j", "f", 4),
            SegmentField("j", "f", 4),  # 可以2个一样的name，不过也可以用left_j, right_j
            SegmentField("kd", "f", 4),
        ),
    )
    represents a layout named "jntCtrl" that contains 2 segments:
    - "j": 4 consecutive 4-byte floats
    - "kd": 4 consecutive 4-byte floats
    后面的4是配置文件读取出来的，不是“一开始”就固定的

    """

    name: str
    fields: tuple[SegmentField, ...]

    @property
    def segment_sizes(self) -> list[int]:
        return [field.byte_size for field in self.fields]

    @property
    def payload_size(self) -> int:
        return sum(self.segment_sizes)

    def encode_segments(self, values: dict[str, Any]) -> list[bytes]:
        """
        Encode a dictionary of values into multiple segments.

        :param values: 输入的数值字典，key应该是字段名，value可以是单个值或者列表，具体取决于字段的定义
        :return: 每个 segment 对应一块 bytes
        """
        repeats = Counter(field.name for field in self.fields)
        occurrence_index: dict[str, int] = Counter()
        encoded: list[bytes] = []

        for field in self.fields:
            if field.name not in values:
                raise KeyError(
                    f"missing field {field.name} for layout {self.name}"
                )
            index = occurrence_index[field.name]
            occurrence_index[field.name] += 1
            raw_value = values[field.name]
            if repeats[field.name] > 1:
                if (
                    not isinstance(raw_value, (list, tuple))
                    or len(raw_value) != repeats[field.name]
                ):
                    raise ValueError(
                        f"field {field.name} expects {repeats[field.name]} "
                        f"banks for layout {self.name}"
                    )
                raw_value = raw_value[index]
            encoded.append(field.encode(raw_value))

        return encoded

    def decode_segments(self, chunks: Sequence[bytes]) -> dict[str, Any]:
        if len(chunks) != len(self.fields):
            raise ValueError(
                f"layout {self.name} expects {len(self.fields)} chunks, "
                f"got {len(chunks)}"
            )

        repeats = Counter(field.name for field in self.fields)
        result: dict[str, Any] = {}
        for field, chunk in zip(self.fields, chunks):
            decoded = field.decode(chunk)
            if repeats[field.name] == 1:
                result[field.name] = decoded
            else:
                result.setdefault(field.name, []).append(decoded)
        return result


Layout = ContiguousLayout | SegmentedLayout


@dataclass(frozen=True)
class SharedMemorySpec:
    name: str
    mark: int
    layout: Layout

    @property
    def payload_size(self) -> int:
        return self.layout.payload_size


@dataclass(frozen=True)
class DriverConfig:
    arm_dof: int
    effector_dof: int
    neck_dof: int
    lumbar_dof: int


@dataclass(frozen=True)
class DecodedReadResult:
    value: Any | None
    updated: bool
    heartbeat: int
    slot: int
    read_count: int


class SharedMemoryBinding:
    def __init__(
        self,
        spec: SharedMemorySpec,
        *,
        token_path: str = "/home",
        zero_on_create: bool = True,
    ) -> None:
        self.spec = spec
        self._shm = SysVSharedMemory(
            spec.name,
            spec.mark,
            spec.payload_size,
            token_path=token_path,
            zero_on_create=zero_on_create,
        )

    def close(self) -> None:
        """Detach from the shared memory segment."""
        self._shm.close()

    def destroy_like_dc(self) -> None:
        """Detach from the shared memory segment, and remove it if no process remains attached."""
        self._shm.destroy_like_dc()

    def remove(self) -> None:
        """
        Remove the shared memory segment.

        会强制删除共享内存段，不管还有没有其他进程附加着它。
        """
        self._shm.remove()

    def write(self, value: dict[str, Any]) -> int:
        if isinstance(self.spec.layout, ContiguousLayout):
            return self._shm.write(self.spec.layout.encode(value))
        return self._shm.write_segments(
            self.spec.layout.encode_segments(value)
        )

    def read(self, enforce: bool = False) -> DecodedReadResult:
        if isinstance(self.spec.layout, ContiguousLayout):
            result = self._shm.read(enforce=enforce)
            return self._decode_contiguous(result)

        result = self._shm.read_segments(
            self.spec.layout.segment_sizes,
            enforce=enforce,
        )
        return self._decode_segmented(result)

    def read_current(self) -> dict[str, Any]:
        payload = self._shm.read_current()
        if isinstance(self.spec.layout, ContiguousLayout):
            return self.spec.layout.decode(payload)

        chunks = []
        cursor = 0
        for size in self.spec.layout.segment_sizes:
            chunks.append(payload[cursor: cursor + size])
            cursor += size
        return self.spec.layout.decode_segments(chunks)

    def _decode_contiguous(self, result: ReadResult) -> DecodedReadResult:
        value = None
        if result.payload is not None:
            value = self.spec.layout.decode(result.payload)
        return DecodedReadResult(
            value=value,
            updated=result.updated,
            heartbeat=result.heartbeat,
            slot=result.slot,
            read_count=result.read_count,
        )

    def _decode_segmented(
        self,
        result: SegmentReadResult,
    ) -> DecodedReadResult:
        value = None
        if result.segments is not None:
            value = self.spec.layout.decode_segments(result.segments)
        return DecodedReadResult(
            value=value,
            updated=result.updated,
            heartbeat=result.heartbeat,
            slot=result.slot,
            read_count=result.read_count,
        )


def load_driver_config() -> DriverConfig:
    pkg_share_dir = get_package_share_directory("wheel_utils")
    config_file = pkg_share_dir + "/config/driver.ini"
    content = Path(config_file).read_text(encoding="utf-8")
    parser = configparser.ConfigParser(inline_comment_prefixes=(";", "#"))
    # NOTE(min.wu): driver.ini里面没有[section]，这里手动加一个默认section来解析它
    parser.read_string("[default]\n" + content)
    section = parser["default"]
    # NOTE(min.wu): 需要和 C++ 端的共享内存绑定的配置保持一致
    return DriverConfig(
        arm_dof=section.getint("armDof"),
        effector_dof=section.getint("effectorDof"),
        neck_dof=section.getint("neckDof"),
        lumbar_dof=section.getint("lumbarDof"),
    )


# 批量生成“同样格式、同样长度、只是重复多次”的 SegmentField
def _repeated_fields(
    name: str,
    fmt: str,
    count: int,
    banks: int,
) -> Iterable[SegmentField]:
    for _ in range(banks):
        yield SegmentField(name, fmt, count)


def build_supported_specs(
    config: DriverConfig,
    *,
    base_mark: int = 2178,
) -> "OrderedDict[str, SharedMemorySpec]":
    joint_count = config.neck_dof + config.lumbar_dof
    mark = base_mark
    specs: "OrderedDict[str, SharedMemorySpec]" = OrderedDict()

    def register(name: str, layout: Layout) -> None:
        nonlocal mark
        specs[name] = SharedMemorySpec(name=name, mark=mark, layout=layout)
        mark += 1

    # 腰部+头部
    register(
        "jntSens",
        SegmentedLayout(
            "jntSens",
            (
                SegmentField("j", "f", joint_count),
                SegmentField("w", "f", joint_count),
                SegmentField("t", "f", joint_count),
                SegmentField("c", "f", joint_count),
                SegmentField("enable", "h", joint_count),
                SegmentField("state", "h", joint_count),
                SegmentField("errCode", "h", joint_count),
                SegmentField("temperature", "h", joint_count),
            ),
        ),
    )
    register(
        "jntCtrl",
        SegmentedLayout(
            "jntCtrl",
            (
                SegmentField("j", "f", joint_count),
                SegmentField("w", "f", joint_count),
                SegmentField("t", "f", joint_count),
                SegmentField("kp", "f", joint_count),
                SegmentField("kd", "f", joint_count),
                SegmentField("maxTorFwd", "f", joint_count),
            ),
        ),
    )
    # 手臂
    register(
        "armSens",
        SegmentedLayout(
            "armSens",
            tuple(
                list(_repeated_fields("j", "f", config.arm_dof, 2))
                + list(_repeated_fields("w", "f", config.arm_dof, 2))
                + list(_repeated_fields("t", "f", config.arm_dof, 2))
                + list(_repeated_fields("enable", "h", config.arm_dof, 2))
                + list(_repeated_fields("state", "h", config.arm_dof, 2))
                + list(_repeated_fields("errCode", "h", config.arm_dof, 2))
                + list(_repeated_fields("temperature", "h", config.arm_dof, 2))
            ),
        ),
    )
    register(
        "armCtrl",
        SegmentedLayout(
            "armCtrl",
            tuple(
                list(_repeated_fields("j", "f", config.arm_dof, 2))
                + list(_repeated_fields("w", "f", config.arm_dof, 2))
                + list(_repeated_fields("t", "f", config.arm_dof, 2))
                + list(_repeated_fields("kp", "f", config.arm_dof, 2))
                + list(_repeated_fields("kd", "f", config.arm_dof, 2))
                + list(_repeated_fields("maxTorFwd", "f", config.arm_dof, 2))
            ),
        ),
    )
    # 夹爪
    register(
        "effectorSens",
        SegmentedLayout(
            "effectorSens",
            tuple(
                list(_repeated_fields("j", "f", config.effector_dof, 2))
                + list(_repeated_fields("w", "f", config.effector_dof, 2))
            ),
        ),
    )
    register(
        "effectorCtrl",
        SegmentedLayout(
            "effectorCtrl",
            tuple(
                list(_repeated_fields("j", "f", config.effector_dof, 2))
                + list(_repeated_fields("w", "f", config.effector_dof, 2))
            ),
        ),
    )
    register(
        "driverCtrl",
        SegmentedLayout(
            "driverCtrl",
            tuple(
                list(_repeated_fields("arm_enable", "h", config.arm_dof, 2))
                + list(_repeated_fields("arm_mode", "h", config.arm_dof, 2))
                + [
                    SegmentField("jnt_enable", "h", joint_count),
                    SegmentField("jnt_mode", "h", joint_count),
                ]
                + list(_repeated_fields("effector_enable", "h", config.effector_dof, 2))
                + list(_repeated_fields("effector_mode", "h", config.effector_dof, 2))
            ),
        ),
    )
    register(
        "shmImu",
        ContiguousLayout(
            "imuStruct",
            (
                NumericField("rpy", "f", (3,)),
                NumericField("gyr", "f", (3,)),
                NumericField("acc", "f", (3,)),
            ),
        ),
    )
    register(
        "shmChassisInfo",
        ContiguousLayout(
            "chassisInfoStruct",
            (
                NumericField("fbGear", "i"),
                NumericField("fbXLinear", "f"),
                NumericField("fbYLinear", "f"),
                NumericField("fbZAngular", "f"),
                NumericField("fbChargeState", "b"),
                PaddingField("_pad0", 3),
                NumericField("fbRemainingCapacity", "f"),
                NumericField("fbEStop", "b"),
                PaddingField("_pad1", 3),
            ),
        ),
    )
    register(
        "shmChassisCtrl",
        ContiguousLayout(
            "chassisCtrlStruct",
            (
                NumericField("cmdGear", "i"),
                NumericField("cmdXLinear", "f"),
                NumericField("cmdYLinear", "f"),
                NumericField("cmdZAngular", "f"),
            ),
        ),
    )
    register(
        "shmManiInfo",
        ContiguousLayout(
            "maniInfoStruct",
            (
                NumericField("planKey", "i"),
                StringField("planName", 16),
                NumericField("state", "h", (2,)),
                NumericField("refCoordinate", "i"),
                NumericField("realEffector", "f", (2, 7)),
                NumericField("expEffector", "f", (2, 7)),
                NumericField("errorNeck", "f", (2,)),
                NumericField("errorLumbar", "f", (2,)),
                NumericField("errorChassis", "f", (2,)),
            ),
        ),
    )
    register(
        "shmManiCtrl",
        ContiguousLayout(
            "maniCtrlStruct",
            (
                # NOTE(min.wu): 真实 C++ 内存布局 和 python 不一致
                # 基本发生在奇数个short和其他类型切换的地方
                NumericField("filtLevel", "h"),
                PaddingField("_pad0", 2),
                NumericField("useCoordinate", "i"),
                StringField("armBasePosUsed", 16),
                StringField("armBasePosDisplay", 16),
                StringField("toolLocalPosUsed", 16),
                StringField("toolLocalPosDisplay", 16),
                NumericField("armMode", "h", (2,)),
                NumericField("neckMode", "h"),
                NumericField("lumbarMode", "h"),
                NumericField("chassisMode", "h"),
                PaddingField("_pad1", 2),
                NumericField("armCmd", "f", (2, 7)),
                NumericField("armFM", "f", (2, 6)),
                NumericField("neckCmd", "f", (2,)),
                NumericField("lumbarCmd", "f", (2,)),
                NumericField("effectorCmd", "f", (2,)),
                NumericField("armAngleCmd", "f", (2,)),
                NumericField("chassisCmd", "f", (3,)),
            ),
        ),
    )
    register(
        "shmIoCtrl",
        ContiguousLayout(
            "IoCtrlStruct",
            (
                NumericField("do_enable", "b"),
                PaddingField("_pad0", 3),
                NumericField("do_index", "i"),
                NumericField("do_value", "i"),
                NumericField("go_enable", "b"),
                PaddingField("_pad1", 3),
                NumericField("go_index", "i"),
                NumericField("go_value", "i"),
            ),
        ),
    )
    register(
        "shmIoSense",
        ContiguousLayout(
            "IoSenseStruct",
            (
                # 用?也行，但是为了方便前端显示成1或0，这里统一成b了
                # 用0/1来统一
                NumericField("di_values", "b", (10,)),
                NumericField("do_values", "b", (10,)),
                NumericField("gi", "B", (5,)),
                NumericField("go", "B", (5,)),
                PaddingField("_pad0", 2),
                NumericField("ai", "f", (7,)),
                NumericField("ao", "f", (7,)),
            ),
        ),
    )

    return specs


def open_supported_bindings(
    base_mark: int = 2178,
    token_path: str = "/home",
) -> "OrderedDict[str, SharedMemoryBinding]":
    driver_config = load_driver_config()
    specs = build_supported_specs(driver_config, base_mark=base_mark)
    return OrderedDict(
        (name, SharedMemoryBinding(spec, token_path=token_path))
        for name, spec in specs.items()
    )
