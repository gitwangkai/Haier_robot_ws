import struct
import numpy as np
from multiprocessing import shared_memory
from multiprocessing.resource_tracker import unregister


def _safe_unregister(name: str):
    try:
        unregister(name, 'shared_memory')
    except KeyError:
        pass

# 共享内存布局
# [0:4]   uint32 seq   (奇数=正在写入, 偶数=数据完整)
# [4]     uint8  left_valid
# [5]     uint8  right_valid
# [8:136] float64[16]  left 4x4 matrix
# [136:264] float64[16] right 4x4 matrix
_SHM_NAME = 'fisheye_pose_shm'
_SHM_SIZE = 264
_SEQ_OFFSET = 0
_LEFT_VALID_OFFSET = 4
_RIGHT_VALID_OFFSET = 5
_LEFT_MAT_OFFSET = 8
_RIGHT_MAT_OFFSET = 136
_MAT_BYTES = 128  # 16 * float64

_MAX_SPIN = 64  # 读取端最大自旋次数


class PoseSharedMemory:
    """进程安全的位姿共享内存管理（seqlock 模式）"""

    def __init__(self, create: bool = False):
        self._shm = None
        self._create = create
        self._attached = False

    def open(self) -> bool:
        if self._attached:
            return True
        try:
            if self._create:
                # 先尝试创建；如果已存在则尝试删除旧的再重建，权限不足则 attach 旧的
                try:
                    self._shm = shared_memory.SharedMemory(
                        name=_SHM_NAME, create=True, size=_SHM_SIZE
                    )
                    self._shm.buf[:_SHM_SIZE] = b'\x00' * _SHM_SIZE
                except FileExistsError:
                    try:
                        old = shared_memory.SharedMemory(name=_SHM_NAME, create=False)
                        old.close()
                        old.unlink()
                        _safe_unregister(f'/{_SHM_NAME}')
                        self._shm = shared_memory.SharedMemory(
                            name=_SHM_NAME, create=True, size=_SHM_SIZE
                        )
                        self._shm.buf[:_SHM_SIZE] = b'\x00' * _SHM_SIZE
                    except Exception:
                        # 权限不足或其他异常，fallback: attach 已有内存
                        try:
                            self._shm = shared_memory.SharedMemory(
                                name=_SHM_NAME, create=False
                            )
                        except Exception:
                            return False
                # 创建端保留 tracker 注册（崩溃时自动清理）
            else:
                self._shm = shared_memory.SharedMemory(
                    name=_SHM_NAME, create=False
                )
                # 读取端不拥有生命周期，从 tracker 中移除
                _safe_unregister(f'/{_SHM_NAME}')
            self._attached = True
            return True
        except (FileNotFoundError, PermissionError):
            return False

    def close(self):
        if self._shm:
            self._shm.close()
            self._shm = None
            self._attached = False

    def unlink(self):
        if self._shm:
            try:
                self._shm.unlink()
            except Exception:
                pass

    @property
    def is_open(self) -> bool:
        return self._attached

    # ─── 写入端 ───

    def write_pose(self, hand_id: int, matrix: np.ndarray):
        """写入单手位姿矩阵（进程安全）"""
        if not self._attached:
            return
        buf = self._shm.buf
        # seq++ → 奇数（正在写）
        seq = struct.unpack_from('<I', buf, _SEQ_OFFSET)[0]
        struct.pack_into('<I', buf, _SEQ_OFFSET, seq + 1)

        if hand_id == 0:
            buf[_LEFT_VALID_OFFSET] = 1
            buf[_LEFT_MAT_OFFSET:_LEFT_MAT_OFFSET + _MAT_BYTES] = matrix.tobytes()
        else:
            buf[_RIGHT_VALID_OFFSET] = 1
            buf[_RIGHT_MAT_OFFSET:_RIGHT_MAT_OFFSET + _MAT_BYTES] = matrix.tobytes()

        # seq++ → 偶数（写完）
        struct.pack_into('<I', buf, _SEQ_OFFSET, seq + 2)

    # ─── 读取端 ───

    def read_poses(self):
        """读取左右手位姿（进程安全），返回 (left_mat_or_None, right_mat_or_None)"""
        if not self._attached:
            if not self.open():
                return None, None
        buf = self._shm.buf

        for _ in range(_MAX_SPIN):
            seq1 = struct.unpack_from('<I', buf, _SEQ_OFFSET)[0]
            if seq1 & 1:  # 奇数 → 写入中，重试
                continue

            left_valid = buf[_LEFT_VALID_OFFSET]
            right_valid = buf[_RIGHT_VALID_OFFSET]

            left = None
            right = None
            if left_valid:
                left = np.ndarray(
                    (4, 4), dtype=np.float64,
                    buffer=bytes(buf[_LEFT_MAT_OFFSET:_LEFT_MAT_OFFSET + _MAT_BYTES])
                ).copy()
            if right_valid:
                right = np.ndarray(
                    (4, 4), dtype=np.float64,
                    buffer=bytes(buf[_RIGHT_MAT_OFFSET:_RIGHT_MAT_OFFSET + _MAT_BYTES])
                ).copy()

            seq2 = struct.unpack_from('<I', buf, _SEQ_OFFSET)[0]
            if seq1 == seq2:
                return left, right

        # 自旋超限，返回可能不一致的数据（极端情况）
        return None, None
