import os
import struct
from contextlib import contextmanager
from multiprocessing import shared_memory
from multiprocessing.resource_tracker import unregister

import fcntl
import numpy as np


def _safe_unregister(name: str) -> None:
    try:
        unregister(name, "shared_memory")
    except KeyError:
        pass


def _safe_shm_unlink(shm: shared_memory.SharedMemory) -> None:
    try:
        shared_memory._posixshmem.shm_unlink(shm._name)
    except FileNotFoundError:
        pass


_SHM_NAME = "fisheye_pose_shm"
_LOCK_FILE = f"/tmp/{_SHM_NAME}.lock"

_HEADER_FORMAT = "<QBBHI"
_HEADER_SIZE = struct.calcsize(_HEADER_FORMAT)
_MAT_SHAPE = (4, 4)
_MAT_DTYPE = np.float64
_MAT_BYTES = int(np.prod(_MAT_SHAPE)) * np.dtype(_MAT_DTYPE).itemsize


_LEFT_MAT_OFFSET = _HEADER_SIZE
_RIGHT_MAT_OFFSET = _LEFT_MAT_OFFSET + _MAT_BYTES
_SHM_SIZE = _RIGHT_MAT_OFFSET + _MAT_BYTES


class PoseSharedMemory:
    """基于 Python 多进程共享内存和文件锁的位姿共享区。"""

    def __init__(self, create: bool = False):
        self._create = create
        self._shm = None
        self._attached = False
        self._last_generation = 0
        self._lock_fd = None
        self._registered_ref = False

    def open(self) -> bool:
        if self._attached:
            return True

        self._open_lock_file()
        try:
            if self._create:
                try:
                    self._shm = shared_memory.SharedMemory(
                        name=_SHM_NAME,
                        create=True,
                        size=_SHM_SIZE,
                    )
                    _safe_unregister(f"/{_SHM_NAME}")
                    with self._exclusive_lock():
                        self._shm.buf[:_SHM_SIZE] = b"\x00" * _SHM_SIZE
                        struct.pack_into(
                            _HEADER_FORMAT,
                            self._shm.buf,
                            0,
                            0,
                            0,
                            0,
                            0,
                            0,
                        )
                except FileExistsError:
                    self._shm = shared_memory.SharedMemory(
                        name=_SHM_NAME,
                        create=False,
                    )
                    _safe_unregister(f"/{_SHM_NAME}")
            else:
                self._shm = shared_memory.SharedMemory(
                    name=_SHM_NAME,
                    create=False,
                )
                _safe_unregister(f"/{_SHM_NAME}")
        except FileNotFoundError:
            self._close_lock_file()
            return False
        except PermissionError:
            self._close_lock_file()
            return False

        with self._exclusive_lock():
            generation, left_valid, right_valid, reserved, ref_count = struct.unpack_from(
                _HEADER_FORMAT,
                self._shm.buf,
                0,
            )
            struct.pack_into(
                _HEADER_FORMAT,
                self._shm.buf,
                0,
                generation,
                left_valid,
                right_valid,
                reserved,
                ref_count + 1,
            )
        self._registered_ref = True
        self._attached = True
        return True

    def close(self) -> None:
        should_unlink = False
        shm = self._shm

        if self._attached and self._shm is not None and self._registered_ref:
            try:
                with self._exclusive_lock():
                    generation, left_valid, right_valid, reserved, ref_count = struct.unpack_from(
                        _HEADER_FORMAT,
                        self._shm.buf,
                        0,
                    )
                    next_ref_count = max(ref_count - 1, 0)
                    struct.pack_into(
                        _HEADER_FORMAT,
                        self._shm.buf,
                        0,
                        generation,
                        left_valid,
                        right_valid,
                        reserved,
                        next_ref_count,
                    )
                    should_unlink = next_ref_count == 0
            except (BufferError, FileNotFoundError):
                should_unlink = False

        if self._shm is not None:
            try:
                if should_unlink:
                    _safe_shm_unlink(self._shm)
            except FileNotFoundError:
                pass
            self._shm.close()

        self._shm = None
        self._attached = False
        self._registered_ref = False
        self._close_lock_file()

        if should_unlink:
            try:
                os.unlink(_LOCK_FILE)
            except FileNotFoundError:
                pass

    def unlink(self) -> None:
        if self._shm is not None:
            try:
                _safe_shm_unlink(self._shm)
            except FileNotFoundError:
                pass
        try:
            os.unlink(_LOCK_FILE)
        except FileNotFoundError:
            pass

    @property
    def is_open(self) -> bool:
        return self._attached

    def write_pose(self, hand_id: int, matrix: np.ndarray) -> None:
        if hand_id not in (0, 1):
            return
        if not self._attached and not self.open():
            return

        mat = np.asarray(matrix, dtype=_MAT_DTYPE)
        if mat.shape != _MAT_SHAPE:
            raise ValueError(f"pose matrix shape must be {_MAT_SHAPE}, got {mat.shape}")

        payload = np.ascontiguousarray(mat).tobytes()
        with self._exclusive_lock():
            generation, left_valid, right_valid, reserved, ref_count = struct.unpack_from(
                _HEADER_FORMAT,
                self._shm.buf,
                0,
            )

            if hand_id == 0:
                self._shm.buf[_LEFT_MAT_OFFSET:_LEFT_MAT_OFFSET + _MAT_BYTES] = payload
                left_valid = 1
            else:
                self._shm.buf[_RIGHT_MAT_OFFSET:_RIGHT_MAT_OFFSET + _MAT_BYTES] = payload
                right_valid = 1

            generation += 1
            struct.pack_into(
                _HEADER_FORMAT,
                self._shm.buf,
                0,
                generation,
                left_valid,
                right_valid,
                reserved,
                ref_count,
            )

    def read_poses(self):
        """返回 (is_new, left_mat, right_mat)。"""
        if not self._attached and not self.open():
            return False, None, None

        with self._shared_lock():
            generation, left_valid, right_valid, _, _ = struct.unpack_from(
                _HEADER_FORMAT,
                self._shm.buf,
                0,
            )

            left_mat = None
            right_mat = None

            if left_valid:
                left_mat = np.frombuffer(
                    self._shm.buf[_LEFT_MAT_OFFSET:_LEFT_MAT_OFFSET + _MAT_BYTES],
                    dtype=_MAT_DTYPE,
                ).reshape(_MAT_SHAPE).copy()

            if right_valid:
                right_mat = np.frombuffer(
                    self._shm.buf[_RIGHT_MAT_OFFSET:_RIGHT_MAT_OFFSET + _MAT_BYTES],
                    dtype=_MAT_DTYPE,
                ).reshape(_MAT_SHAPE).copy()

        is_new = generation != self._last_generation
        self._last_generation = generation
        return is_new, left_mat, right_mat

    def _open_lock_file(self) -> None:
        if self._lock_fd is None:
            self._lock_fd = os.open(_LOCK_FILE, os.O_CREAT | os.O_RDWR, 0o666)

    def _close_lock_file(self) -> None:
        if self._lock_fd is not None:
            os.close(self._lock_fd)
            self._lock_fd = None

    @contextmanager
    def _exclusive_lock(self):
        if self._lock_fd is None:
            self._open_lock_file()
        fcntl.flock(self._lock_fd, fcntl.LOCK_EX)
        try:
            yield
        finally:
            fcntl.flock(self._lock_fd, fcntl.LOCK_UN)

    @contextmanager
    def _shared_lock(self):
        if self._lock_fd is None:
            self._open_lock_file()
        fcntl.flock(self._lock_fd, fcntl.LOCK_SH)
        try:
            yield
        finally:
            fcntl.flock(self._lock_fd, fcntl.LOCK_UN)
