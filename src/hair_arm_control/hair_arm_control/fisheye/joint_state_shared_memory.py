import ctypes
import ctypes.util
import os
from pathlib import Path


_PREFIX_DEFAULT = "arm_joint_target"
_DATA_COUNT = 8


def _candidate_libraries():
    env_path = os.environ.get("HAIER_JOINT_STATE_SHM_LIB")
    if env_path:
        yield Path(env_path)

    try:
        from ament_index_python.packages import get_package_prefix

        prefix = Path(get_package_prefix("haier_opt_driver"))
        yield prefix / "lib" / "libhaier_joint_state_shm.so"
    except Exception:
        pass

    here = Path(__file__).resolve()
    for parent in here.parents:
        if (parent / "src" / "haier_opt_driver").is_dir():
            # colcon build (build directory, same for both layouts)
            yield parent / "build" / "haier_opt_driver" / "libhaier_joint_state_shm.so"
            # colcon build --isolated (default)
            yield (
                parent
                / "install"
                / "haier_opt_driver"
                / "lib"
                / "libhaier_joint_state_shm.so"
            )
            # colcon build --merge-install
            yield parent / "install" / "lib" / "libhaier_joint_state_shm.so"

    found = ctypes.util.find_library("haier_joint_state_shm")
    if found:
        yield Path(found)


def _load_library():
    errors = []
    for candidate in _candidate_libraries():
        try:
            lib = ctypes.CDLL(str(candidate))
            lib.haier_joint_state_shm_open.argtypes = [
                ctypes.c_char_p,
                ctypes.c_int,
                ctypes.c_char_p,
            ]
            lib.haier_joint_state_shm_open.restype = ctypes.c_void_p

            lib.haier_joint_state_shm_close.argtypes = [ctypes.c_void_p]
            lib.haier_joint_state_shm_close.restype = None

            lib.haier_joint_state_shm_write.argtypes = [
                ctypes.c_void_p,
                ctypes.POINTER(ctypes.c_double),
                ctypes.c_size_t,
            ]
            lib.haier_joint_state_shm_write.restype = ctypes.c_int

            lib.haier_joint_state_shm_read.argtypes = [
                ctypes.c_void_p,
                ctypes.POINTER(ctypes.c_double),
                ctypes.c_size_t,
                ctypes.POINTER(ctypes.c_uint64),
                ctypes.POINTER(ctypes.c_int),
            ]
            lib.haier_joint_state_shm_read.restype = ctypes.c_int

            lib.haier_joint_state_shm_unlink.argtypes = [
                ctypes.c_char_p,
                ctypes.c_char_p,
            ]
            lib.haier_joint_state_shm_unlink.restype = ctypes.c_int
            return lib
        except OSError as exc:
            errors.append(f"{candidate}: {exc}")

    raise RuntimeError(
        "libhaier_joint_state_shm.so not found. Build and source the ROS2 "
        "workspace first, or set HAIER_JOINT_STATE_SHM_LIB. Tried: "
        + "; ".join(errors)
    )


_LIB = None


def _lib():
    global _LIB
    if _LIB is None:
        _LIB = _load_library()
    return _LIB


def _b(value: str) -> bytes:
    return value.encode("utf-8")


class JointStateSharedMemory:
    """Python wrapper around the C++ robust-mutex shared memory implementation."""

    def __init__(self, side: str, create: bool = False, prefix: str = _PREFIX_DEFAULT):
        self._side = side
        self._prefix = prefix
        self._create = create
        self._handle = None

    def open(self) -> bool:
        if self._handle:
            return True

        handle = _lib().haier_joint_state_shm_open(
            _b(self._side), int(self._create), _b(self._prefix)
        )
        if not handle:
            return False
        self._handle = handle
        return True

    def close(self):
        if self._handle:
            _lib().haier_joint_state_shm_close(self._handle)
            self._handle = None

    def unlink(self):
        _lib().haier_joint_state_shm_unlink(_b(self._side), _b(self._prefix))

    @property
    def is_open(self) -> bool:
        return self._handle is not None

    def write(self, joints: list):
        if not self._handle and not self.open():
            return False

        values = [0.0] * _DATA_COUNT
        for i, value in enumerate(joints[:_DATA_COUNT]):
            values[i] = float(value)


        array_type = ctypes.c_double * _DATA_COUNT
        data = array_type(*values)
        return (
            _lib().haier_joint_state_shm_write(
                self._handle, data, ctypes.c_size_t(_DATA_COUNT)
            )
            == 0
        )

    def read(self):
        if not self._handle and not self.open():
            return False, None

        array_type = ctypes.c_double * _DATA_COUNT
        out = array_type()
        generation = ctypes.c_uint64()
        is_new = ctypes.c_int()
        rc = _lib().haier_joint_state_shm_read(
            self._handle,
            out,
            ctypes.c_size_t(_DATA_COUNT),
            ctypes.byref(generation),
            ctypes.byref(is_new),
        )
        if rc <= 0:
            return False, None
        return bool(is_new.value), list(out)

    def __del__(self):
        self.close()


__all__ = ["JointStateSharedMemory"]
