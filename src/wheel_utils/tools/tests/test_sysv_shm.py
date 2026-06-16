import struct

from shm_py_tools.sysv_shm import SysVSharedMemory

import pytest


def _token_path(tmp_path):
    # return "/home"
    token = tmp_path / "ftok.token"
    token.write_text("wheel_utils_shm", encoding="utf-8")
    return str(token)


def test_raw_roundtrip_and_get_count(tmp_path):
    token_path = _token_path(tmp_path)
    writer = SysVSharedMemory("abc", 101, 4, token_path=token_path)
    reader = SysVSharedMemory("abc", 101, 4, token_path=token_path)

    try:
        # "i" 是4字节整数的格式，"<" 表示小端字节序
        heartbeat = writer.write(struct.pack("<i", 123))
        assert heartbeat == 1

        first = reader.read()
        assert first.updated is True
        assert first.heartbeat == 1
        assert struct.unpack("<i", first.payload)[0] == 123
        assert first.read_count == 0

        second = reader.read()
        assert second.updated is False
        assert second.heartbeat == 1
        assert second.payload is None
        assert second.read_count == -1

        enforced = reader.read(enforce=True)
        assert enforced.updated is False
        assert enforced.heartbeat == 1
        assert struct.unpack("<i", enforced.payload)[0] == 123
        assert enforced.read_count == -2
    finally:
        reader.destroy_like_dc()
        writer.destroy_like_dc()


def test_segment_roundtrip(tmp_path):
    token_path = _token_path(tmp_path)
    writer = SysVSharedMemory("def", 102, 12, token_path=token_path)
    reader = SysVSharedMemory("def", 102, 12, token_path=token_path)

    try:
        # "ii" 是两个连续的4字节整数的格式，"<f" 是一个4字节浮点数的格式
        heartbeat = writer.write_segments(
            [struct.pack("<ii", 1, 2), struct.pack("<f", 3.5)]
        )
        assert heartbeat == 1
        result = reader.read_segments([8, 4])
        assert result.updated is True
        assert result.heartbeat == 1
        assert struct.unpack("<ii", result.segments[0]) == (1, 2)
        assert struct.unpack("<f", result.segments[1]) == (3.5,)
    finally:
        reader.destroy_like_dc()
        writer.destroy_like_dc()


def test_heartbeat_increases_with_each_write(tmp_path):
    token_path = _token_path(tmp_path)
    writer = SysVSharedMemory("ghi", 103, 4, token_path=token_path)
    reader = SysVSharedMemory("ghi", 103, 4, token_path=token_path)

    try:
        first_heartbeat = writer.write(struct.pack("<i", 10))
        assert first_heartbeat == 1

        first = reader.read()
        assert first.updated is True
        assert first.heartbeat == 1
        assert struct.unpack("<i", first.payload)[0] == 10

        # write一次，heartbeat应该增加1
        second_heartbeat = writer.write(struct.pack("<i", 20))
        assert second_heartbeat == 2

        second = reader.read()
        assert second.updated is True
        assert second.heartbeat == 2
        assert struct.unpack("<i", second.payload)[0] == 20

        latest = reader.read(enforce=True)
        assert latest.updated is False
        assert latest.heartbeat == 2
        assert struct.unpack("<i", latest.payload)[0] == 20
    finally:
        reader.destroy_like_dc()
        writer.destroy_like_dc()


if __name__ == "__main__":
    pytest.main([__file__, "-v", "-s"])
