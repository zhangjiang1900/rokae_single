# Copyright (c) WheelLoong - All Rights Reserved.
#
# Unauthorized copying of this file, via any medium is strictly prohibited
# Proprietary and confidential
# Author: Min.Wu <wumin@openloong.net>, 2026/03/18

from __future__ import annotations

import struct
import warnings
from dataclasses import dataclass
from pathlib import Path
from typing import Sequence

import sysv_ipc


warnings.filterwarnings(
    "ignore",
    message=r"Use of ftok\(\) is not recommended.*",
)

"""
C++
| pos(4) | heartBeat(4) | slot0 | slot1 | slot2 |
"""

# 和c++中的shmid = shmget(key, shmSize, 0666 | IPC_CREAT);对齐
DEFAULT_MODE = 0o666
HEADER_SIZE = 8
# slot_count和c++中的3个缓冲是对齐的
SLOT_COUNT = 3
MIN_GET_COUNT = -1_000_000
INT32 = struct.Struct("=i")


class SysVSharedMemoryError(RuntimeError):
    pass


@dataclass(frozen=True)
class ReadResult:
    # 真正读到的数据
    payload: bytes | None
    updated: bool
    heartbeat: int
    slot: int
    read_count: int


@dataclass(frozen=True)
class SegmentReadResult:
    segments: list[bytes] | None
    updated: bool
    heartbeat: int
    slot: int
    read_count: int


class SysVSharedMemory:
    def __init__(
        self,
        name: str,
        mark: int,
        payload_size: int,
        *,
        token_path: str = "/home",
        mode: int = DEFAULT_MODE,
        slot_count: int = SLOT_COUNT,
        zero_on_create: bool = True,
    ) -> None:
        """
        Create or attach to one SysV shared memory segment.

        :param name: Name for this shared memory segment, only used for logging.
        :param mark: Project id passed to ``ftok(token_path, mark)``.
            This must match the C++ side to locate the same shm segment.
        :param payload_size: Size of one data slot in bytes.
            单个slot大小，必须与C++端一致。
            这是指真正存放业务数据的大小，不包括shm的头部，
            真正的shm大小是``8 + slot_count * payload_size``，
            因为前8字节存储了``pos``和``heartBeat``。
            This is only the actual business data size, not the whole shm
            size. The real shm size is ``8 + slot_count * payload_size``
            because the first 8 bytes store ``pos`` and ``heartBeat``.
        :param token_path: Existing filesystem path used by ``ftok``.
            The default ``/home`` matches the current C++ implementation.
        :param mode: Permission bits used when creating/attaching the shm.
            The default ``0o666`` matches
            ``shmget(..., 0666 | IPC_CREAT)``.
        :param slot_count: Number of rotating payload slots after the
            8-byte header.
            The current C++ implementation uses 3 slots.
        :param zero_on_create: Whether to clear the shm to zero when this
            process is the first one attached to the segment.
            不需要清零，这个由c++来控制，或者python手动写入

        Note:
        ----
            The ``*`` in the parameter list means everything after it must be
            passed by keyword, for example ``token_path="/home"``.

        """
        if payload_size <= 0:
            raise ValueError("payload_size must be positive")
        if slot_count <= 0:
            raise ValueError("slot_count must be positive")

        token = Path(token_path)
        if not token.exists():
            raise FileNotFoundError(
                f"ftok token path does not exist: {token_path}"
            )

        self.name = name
        self.mark = int(mark)
        self.payload_size = int(payload_size)
        self.token_path = str(token)
        self.mode = int(mode)
        self.slot_count = int(slot_count)
        self.shm_size = HEADER_SIZE + self.payload_size * self.slot_count
        self.created = False
        self._attached = False
        self._shmid = -1
        self._shm: sysv_ipc.SharedMemory | None = None
        self._last_heartbeat = 0
        # 这个变量是为了和c++端代码对齐
        self._get_count = -10000

        self._attach(zero_on_create=zero_on_create)

    def __del__(self) -> None:
        try:
            self.destroy_like_dc()
        except Exception:
            pass

    @property
    def shmid(self) -> int:
        return self._shmid

    def close(self) -> None:
        """Detach from the shared memory segment."""
        if not self._attached:
            return
        if self._shm is None:
            return
        # 当前进程不再映射这块 shm
        # 只是 detach 掉这块 shm，但不删除它，其他进程如果还 attach 着它，它仍然存在
        self._shm.detach()
        self._attached = False
        self._shm = None

    def destroy_like_dc(self) -> None:
        """
        Detach first, then remove only when no process remains attached.

        模拟cpp版本的destroy，先detach在remove
        """
        if not self._attached:
            return
        if self._shm is None:
            return

        shm = self._shm
        shm.detach()
        self._attached = False
        self._shm = None

        if shm.number_attached == 0:
            print(f"remove {self.name} because this is the last attached process")
            shm.remove()

    def remove(self) -> None:
        # 类似cpp中的：shmctl(shmid, IPC_RMID, 0)
        # 执行强制删除，不管还有没有其他进程附加着它
        if self._shm is None:
            return
        self._shm.remove()

    def write(self, payload: bytes) -> int:
        self._ensure_open()
        if len(payload) != self.payload_size:
            raise ValueError(
                "payload size mismatch: expected "
                f"{self.payload_size}, got {len(payload)}"
            )

        current_slot = self._read_int(0)
        next_slot = (current_slot + 1) % self.slot_count
        self._write_bytes(self._payload_offset(next_slot), payload)
        self._write_int(0, next_slot)
        heartbeat = self._read_int(4) + 1
        self._write_int(4, heartbeat)
        return heartbeat

    def write_segments(self, chunks: Sequence[bytes]) -> int:
        """
        Write multiple segments atomically.

        pos = b"..."
        vel = b"..."
        tor = b"..."
        shm.write_segments([pos, vel, tor])

        比以下方式更方便和安全:
        payload = pos + vel + tor
        shm.write(payload)
        """
        payload = b"".join(chunks)
        if len(payload) != self.payload_size:
            raise ValueError(
                "segment payload size mismatch: expected "
                f"{self.payload_size}, got {len(payload)}"
            )
        return self.write(payload)

    def read_current(self) -> bytes:
        self._ensure_open()
        slot = self._read_int(0)
        return self._read_bytes(self._payload_offset(slot), self.payload_size)

    def read(self, enforce: bool = False) -> ReadResult:
        self._ensure_open()
        heartbeat = self._read_int(4)
        slot = self._read_int(0)
        updated = heartbeat != self._last_heartbeat
        payload: bytes | None = None

        if updated:
            payload = self._read_bytes(
                self._payload_offset(slot), self.payload_size
            )
            self._get_count = 1
            self._last_heartbeat = heartbeat
        elif enforce:
            payload = self._read_bytes(
                self._payload_offset(slot), self.payload_size
            )

        if self._get_count > MIN_GET_COUNT:
            self._get_count -= 1

        return ReadResult(
            payload=payload,
            updated=updated,
            heartbeat=heartbeat,
            slot=slot,
            read_count=self._get_count,
        )

    def read_segments(
        self,
        segment_sizes: Sequence[int],
        enforce: bool = False,
    ) -> SegmentReadResult:
        if sum(segment_sizes) != self.payload_size:
            raise ValueError(
                "segment sizes must sum to payload size "
                f"{self.payload_size}, got {sum(segment_sizes)}"
            )
        result = self.read(enforce=enforce)
        segments = None
        if result.payload is not None:
            segments = []
            cursor = 0
            for size in segment_sizes:
                segments.append(result.payload[cursor: cursor + size])
                cursor += size

        return SegmentReadResult(
            segments=segments,
            updated=result.updated,
            heartbeat=result.heartbeat,
            slot=result.slot,
            read_count=result.read_count,
        )

    def _attach(self, *, zero_on_create: bool) -> None:
        try:
            key = sysv_ipc.ftok(self.token_path, self.mark)
        except Exception as exc:
            raise SysVSharedMemoryError(f"ftok failed: {exc}") from exc

        # 以下逻辑直接对齐 C++:
        # shmid = shmget(key, shmSize, 0666 | IPC_CREAT);
        # 有就拿已有的 shmid, 没有就创建新的
        try:
            shm = sysv_ipc.SharedMemory(
                key,
                flags=sysv_ipc.IPC_CREAT,
                mode=self.mode,
                size=self.shm_size,
            )
        except Exception as exc:
            raise SysVSharedMemoryError(
                f"SharedMemory open failed: {exc}"
            ) from exc

        self._shm = shm
        self._shmid = shm.id
        self._attached = True
        # 单步 IPC_CREAT 拿不到“是否刚创建”的精确信息，
        # 这里只保留“当前是否第一个 attach 上来”的近似语义。
        self.created = shm.number_attached == 1

        if zero_on_create and shm.number_attached == 1:
            print(f"reset {self.name} to zero because this is the first attached process")
            shm.write(b"\0" * self.shm_size, offset=0)

        self._last_heartbeat = self._read_int(4)

    def _ensure_open(self) -> None:
        if not self._attached or self._shm is None:
            raise SysVSharedMemoryError("shared memory is not attached")

    def _payload_offset(self, slot: int) -> int:
        if slot < 0 or slot >= self.slot_count:
            raise SysVSharedMemoryError(f"invalid slot index {slot}")
        return HEADER_SIZE + self.payload_size * slot

    def _read_int(self, offset: int) -> int:
        self._ensure_open()
        return INT32.unpack(self._shm.read(INT32.size, offset=offset))[0]

    def _write_int(self, offset: int, value: int) -> None:
        self._ensure_open()
        self._shm.write(INT32.pack(int(value)), offset=offset)

    def _read_bytes(self, offset: int, size: int) -> bytes:
        self._ensure_open()
        return self._shm.read(size, offset=offset)

    def _write_bytes(self, offset: int, payload: bytes) -> None:
        self._ensure_open()
        self._shm.write(payload, offset=offset)
