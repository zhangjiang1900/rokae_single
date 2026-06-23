"""
Shared-memory helper for the Isaac Lab sim bridge — same triple-buffer protocol and marks as the
real robot's C++ shareMemClass, so rokae_single code (RokaeEnv / execute_openpi_rokae / monitor_arm_shm)
talks to the SIM exactly as it talks to the real driver. The ONLY addition vs the RL-side copy is a
`create=True` flag: in sim there is no C++ driver, so the BRIDGE creates the segments (IPC_CREAT).

Self-contained on purpose (sim is fully isolated; touches nothing else). Marks:
armIn=2192, armOut=2193, gripperIn=2196, gripperOut=2197 (ftok "/home"). Layout [pos:i32][hb:i32][data×3].
"""

import ctypes

SHM_FTOK_PATH = b"/home"
MARK_ARM_IN = 2192
MARK_ARM_OUT = 2193
MARK_GRIPPER_IN = 2196
MARK_GRIPPER_OUT = 2197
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
    ]


class GripperStruct(ctypes.Structure):
    _fields_ = [("gripper", ctypes.c_double * 2)]


class ShmChannel:
    """read() = latest slot; set() = write next slot then publish. create=True -> shmget IPC_CREAT."""

    def __init__(self, proj_id: int, data_cls, create: bool = False):
        self.data_cls = data_cls
        self.data_size = ctypes.sizeof(data_cls)
        shm_size = 8 + self.data_size * 3
        key = _libc.ftok(SHM_FTOK_PATH, proj_id)
        if key == -1:
            raise OSError(ctypes.get_errno(), f"ftok failed proj_id={proj_id}")
        flags = 0o666 | (_IPC_CREAT if create else 0)
        shmid = _libc.shmget(key, shm_size, flags)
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
