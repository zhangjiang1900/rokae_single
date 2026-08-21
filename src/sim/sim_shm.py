"""
Shared-memory helper for the Isaac Lab sim bridge — same triple-buffer protocol and marks as the
real robot's C++ shareMemClass, so rokae_single code (RokaeEnv / execute_openpi_rokae / monitor_arm_shm)
talks to the SIM exactly as it talks to the real driver. The ONLY addition vs the RL-side copy is a
`create=True` flag: in sim there is no C++ driver, so the BRIDGE creates the segments (IPC_CREAT).

Self-contained on purpose (sim is fully isolated; touches nothing else). Marks:
armIn=2192, armOut=2193, gripperIn=2196, gripperOut=2197 (ftok "/home"). Layout [pos:i32][hb:i32][data×3].
"""

import ctypes
import time

SHM_FTOK_PATH = b"/home"
MARK_ARM_IN = 2192
MARK_ARM_OUT = 2193
MARK_GRIPPER_IN = 2196
MARK_GRIPPER_OUT = 2197
# sim camera image IPC: Isaac bridge WRITES rendered RGB here, sim_camera_publisher READS + publishes.
# Kept in shm (not ROS) so the Isaac-python side never imports rclpy (avoids the warp/rclpy segfault).
MARK_CAM_HEAD = 2201
MARK_CAM_LEFT = 2202
MARK_CAM_RIGHT = 2203
IMG_W, IMG_H = 640, 480   # sim camera resolution (matches the real rs_camera_node / data spec)
_IPC_CREAT = 0o1000  # <sys/ipc.h> IPC_CREAT

_libc = ctypes.CDLL("libc.so.6", use_errno=True)
_libc.ftok.argtypes = [ctypes.c_char_p, ctypes.c_int]
_libc.ftok.restype = ctypes.c_int
_libc.shmget.argtypes = [ctypes.c_int, ctypes.c_size_t, ctypes.c_int]
_libc.shmget.restype = ctypes.c_int
_libc.shmat.argtypes = [ctypes.c_int, ctypes.c_void_p, ctypes.c_int]
_libc.shmat.restype = ctypes.c_void_p
_libc.shmdt.argtypes = [ctypes.c_void_p]


class ArmStruct(ctypes.Structure):
    _fields_ = [
        ("left_arm_joints", ctypes.c_double * 7),
        ("right_arm_joints", ctypes.c_double * 7),
        ("left_arm_cart", ctypes.c_double * 6),
        ("right_arm_cart", ctypes.c_double * 6),
        ("elbow_left", ctypes.c_double),
        ("elbow_right", ctypes.c_double),
        ("elbow_left_enabled", ctypes.c_bool),
        ("elbow_right_enabled", ctypes.c_bool),
    ]


class GripperStruct(ctypes.Structure):
    _fields_ = [("gripper", ctypes.c_double * 2)]


class ShmChannel:
    """read() = latest slot; set() = write next slot then publish. create=True -> shmget IPC_CREAT."""

    def __init__(self, proj_id: int, data_cls, create: bool = False, wait_sec: float = 0.0):
        self.data_cls = data_cls
        self.data_size = ctypes.sizeof(data_cls)
        shm_size = 8 + self.data_size * 3
        key = _libc.ftok(SHM_FTOK_PATH, proj_id)
        if key == -1:
            raise OSError(ctypes.get_errno(), f"ftok failed proj_id={proj_id}")
        flags = 0o666 | (_IPC_CREAT if create else 0)
        deadline = time.monotonic() + max(0.0, float(wait_sec))
        shmid = -1
        while True:
            shmid = _libc.shmget(key, shm_size, flags)
            if shmid != -1 or create or time.monotonic() >= deadline:
                break
            time.sleep(0.2)
        if shmid == -1:
            raise OSError(ctypes.get_errno(),
                          f"shmget failed proj_id={proj_id} (create={create}); "
                          f"{'cannot create' if create else 'is the peer running?'}")
        addr = _libc.shmat(shmid, None, 0)
        if not addr or addr == ctypes.c_void_p(-1).value:
            raise OSError(ctypes.get_errno(), f"shmat failed proj_id={proj_id}")
        self.addr = int(addr)
        if create:
            # zero the header so pos/heartbeat start clean
            ctypes.memset(self.addr, 0, 8)

    def read(self):
        slot = ctypes.c_int.from_address(self.addr).value % 3
        raw = ctypes.string_at(self.addr + 8 + self.data_size * slot, self.data_size)
        return self.data_cls.from_buffer_copy(raw)

    def set(self, data) -> None:
        pos_ptr = ctypes.c_int.from_address(self.addr)
        hb_ptr = ctypes.c_int.from_address(self.addr + 4)
        nxt = (pos_ptr.value + 1) % 3
        ctypes.memmove(self.addr + 8 + self.data_size * nxt, ctypes.addressof(data), self.data_size)
        pos_ptr.value = nxt
        hb_ptr.value = hb_ptr.value + 1

    def close(self):
        if getattr(self, "addr", None):
            _libc.shmdt(ctypes.c_void_p(self.addr))
            self.addr = None


class _ImgHeader(ctypes.Structure):
    _fields_ = [("seq", ctypes.c_int64), ("w", ctypes.c_int32),
                ("h", ctypes.c_int32), ("fmt", ctypes.c_int32)]   # fmt 0 = rgb8


class ImageChannel:
    """Single-slot raw-RGB image over System-V shm (header + rgb8 bytes).

    Writer = Isaac bridge (`write_rgb`), reader = sim_camera_publisher (`read_rgb`). New-frame
    detection via the monotonically increasing `seq` (bumped AFTER the pixel copy). One slot only —
    an occasional torn frame is harmless for previews/training and keeps it dead simple. Deliberately
    ROS-free so the Isaac-python process never imports rclpy.
    """

    def __init__(self, proj_id: int, max_bytes: int = IMG_W * IMG_H * 3, create: bool = False):
        self.hdr_size = ctypes.sizeof(_ImgHeader)
        self.max_bytes = int(max_bytes)
        shm_size = self.hdr_size + self.max_bytes
        key = _libc.ftok(SHM_FTOK_PATH, proj_id)
        if key == -1:
            raise OSError(ctypes.get_errno(), f"ftok failed proj_id={proj_id}")
        flags = 0o666 | (_IPC_CREAT if create else 0)
        shmid = _libc.shmget(key, shm_size, flags)
        if shmid == -1:
            raise OSError(ctypes.get_errno(),
                          f"shmget(image) failed proj_id={proj_id} (create={create}); "
                          f"{'cannot create' if create else 'is the Isaac bridge running with --cameras?'}")
        addr = _libc.shmat(shmid, None, 0)
        if not addr or addr == ctypes.c_void_p(-1).value:
            raise OSError(ctypes.get_errno(), f"shmat(image) failed proj_id={proj_id}")
        self.addr = int(addr)
        if create:
            ctypes.memset(self.addr, 0, self.hdr_size)

    def write_rgb(self, rgb) -> None:
        import numpy as np
        rgb = np.ascontiguousarray(rgb, dtype=np.uint8)
        h, w = int(rgb.shape[0]), int(rgb.shape[1])
        n = min(w * h * 3, self.max_bytes)
        ctypes.memmove(self.addr + self.hdr_size, rgb.ctypes.data, n)
        hdr = _ImgHeader.from_address(self.addr)
        hdr.w, hdr.h, hdr.fmt = w, h, 0
        hdr.seq = hdr.seq + 1                      # publish AFTER the copy

    def read_rgb(self):
        """Return (rgb HxWx3 uint8, seq) or (None, 0) if no frame written yet."""
        import numpy as np
        hdr = _ImgHeader.from_address(self.addr)
        seq, w, h = int(hdr.seq), int(hdr.w), int(hdr.h)
        if seq == 0 or w <= 0 or h <= 0:
            return None, 0
        n = min(w * h * 3, self.max_bytes)
        raw = ctypes.string_at(self.addr + self.hdr_size, n)
        return np.frombuffer(raw, np.uint8)[:w * h * 3].reshape(h, w, 3).copy(), seq

    def close(self):
        if getattr(self, "addr", None):
            _libc.shmdt(ctypes.c_void_p(self.addr))
            self.addr = None
