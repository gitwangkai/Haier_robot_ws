"""ctypes 包装 libaidlux_arm_shm.so — 单块 14 槽关节目标共享内存。

写端（遥操 IK 模块）:
    shm = AidluxArmShm(create=True)
    shm.open()
    shm.write(data14, valid_mask)   # valid_mask: bit0=left, bit1=right

只读监听:
    shm = AidluxArmShm()            # 默认块 /arm_joint_target、只读、14 槽
    shm.open()
    data, mask = shm.read()
"""

import os
import sys
import ctypes
from pathlib import Path

VALID_LEFT = 1
VALID_RIGHT = 2
_DEFAULT_NAME = '/arm_joint_target'
_DATA_COUNT = 14
_LIB = None

__all__ = ['AidluxArmShm', 'VALID_LEFT', 'VALID_RIGHT']


def _b(s):
    if isinstance(s, str):
        return s.encode('utf-8')
    return s


def _candidate_libraries():
    env_lib = os.environ.get('AIDLUX_ARM_SHM_LIB')
    if env_lib:
        yield env_lib
    try:
        from ament_index_python.packages import get_package_prefix
        prefix = get_package_prefix('haier_opt_driver')
        yield os.path.join(prefix, 'lib', 'libaidlux_arm_shm.so')
    except Exception:
        pass
    yield 'libaidlux_arm_shm.so'


def _load_library():
    global _LIB
    if _LIB is not None:
        return _LIB

    tried = []
    for cand in _candidate_libraries():
        if not cand:
            continue
        tried.append(cand)
        try:
            lib = ctypes.CDLL(cand)
            lib.aidlux_arm_shm_open.argtypes = []
            lib.aidlux_arm_shm_open.restype = ctypes.c_void_p

            if hasattr(lib, 'aidlux_arm_shm_open_ex'):
                lib.aidlux_arm_shm_open_ex.argtypes = [ctypes.c_char_p, ctypes.c_bool, ctypes.c_size_t]
                lib.aidlux_arm_shm_open_ex.restype = ctypes.c_void_p

            lib.aidlux_arm_shm_close.argtypes = [ctypes.c_void_p]
            lib.aidlux_arm_shm_close.restype = None

            lib.aidlux_arm_shm_read.argtypes = [ctypes.c_void_p, ctypes.POINTER(ctypes.c_double), ctypes.POINTER(ctypes.c_int)]
            lib.aidlux_arm_shm_read.restype = ctypes.c_int

            if hasattr(lib, 'aidlux_arm_shm_write'):
                lib.aidlux_arm_shm_write.argtypes = [ctypes.c_void_p, ctypes.POINTER(ctypes.c_double), ctypes.c_int]
                lib.aidlux_arm_shm_write.restype = ctypes.c_int

            if hasattr(lib, 'aidlux_arm_shm_unlink'):
                lib.aidlux_arm_shm_unlink.argtypes = [ctypes.c_void_p]
                lib.aidlux_arm_shm_unlink.restype = None

            _LIB = lib
            return _LIB
        except OSError:
            continue

    raise RuntimeError(
        f"libaidlux_arm_shm.so not found. Build and source the ROS2 workspace first, "
        f"or set AIDLUX_ARM_SHM_LIB. Tried: {', '.join(tried)}"
    )


def _lib():
    return _load_library()


class AidluxArmShm:
    """ctypes 包装 libaidlux_arm_shm.so（单块 14 槽）。"""

    def __init__(self, name: str = _DEFAULT_NAME, create: bool = False, data_count: int = _DATA_COUNT):
        self._name = name
        self._create = create
        self._data_count = data_count
        self._handle = None

    def open(self) -> bool:
        lib = _lib()
        if hasattr(lib, 'aidlux_arm_shm_open_ex'):
            handle = lib.aidlux_arm_shm_open_ex(_b(self._name), self._create, self._data_count)
        else:
            handle = lib.aidlux_arm_shm_open()
        if handle:
            self._handle = handle
            return True
        return False

    def write(self, data, valid_mask: int = 0) -> bool:
        if self._handle is None:
            return False
        lib = _lib()
        if not hasattr(lib, 'aidlux_arm_shm_write'):
            return False
        arr = (ctypes.c_double * len(data))(*data)
        ret = lib.aidlux_arm_shm_write(self._handle, arr, valid_mask)
        return ret >= 0

    def read(self):
        if self._handle is None:
            return None, 0
        lib = _lib()
        out = (ctypes.c_double * self._data_count)()
        mask = ctypes.c_int(0)
        ret = lib.aidlux_arm_shm_read(self._handle, out, ctypes.byref(mask))
        if ret < 0:
            return None, 0
        return list(out), mask.value

    def unlink(self):
        if self._handle is not None:
            lib = _lib()
            if hasattr(lib, 'aidlux_arm_shm_unlink'):
                lib.aidlux_arm_shm_unlink(self._handle)

    def close(self):
        if self._handle is not None:
            lib = _lib()
            lib.aidlux_arm_shm_close(self._handle)
            self._handle = None

    def __del__(self):
        self.close()
