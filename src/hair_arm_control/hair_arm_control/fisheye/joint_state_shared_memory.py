import struct
import numpy as np
from multiprocessing import shared_memory
from multiprocessing.resource_tracker import unregister


def _safe_unregister(name: str):
    try:
        unregister(name, 'shared_memory')
    except KeyError:
        pass

# 共享内存布局（每个臂独立一块）
# [0:4]   uint32 seq   (奇数=正在写入, 偶数=数据完整)
# [4:68]  float64[8]   joints[0..6] + gripper_state
_DEFAULT_PREFIX = 'arm_joint_state'
_SHM_SIZE = 68  # 4 + 8*8
_SEQ_OFFSET = 0
_DATA_OFFSET = 4
_DATA_COUNT = 8  # 7 joints + 1 gripper
_DATA_BYTES = _DATA_COUNT * 8  # 64 bytes

_MAX_SPIN = 64


class JointStateSharedMemory:
    """单臂关节数据共享内存（seqlock 模式）

    可用于关节状态反馈或关节目标下发，通过 prefix 区分：
      - 'arm_joint_state'  — 关节反馈（driver → consumer）
      - 'arm_joint_target' — 关节目标（servo_control → driver）
    """

    def __init__(self, side: str, create: bool = False, prefix: str = _DEFAULT_PREFIX):
        self._side = side
        self._shm_name = f'{prefix}_{side}'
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
                        name=self._shm_name, create=True, size=_SHM_SIZE
                    )
                    self._shm.buf[:_SHM_SIZE] = b'\x00' * _SHM_SIZE
                except FileExistsError:
                    try:
                        old = shared_memory.SharedMemory(name=self._shm_name, create=False)
                        old.close()
                        old.unlink()
                        _safe_unregister(f'/{self._shm_name}')
                        self._shm = shared_memory.SharedMemory(
                            name=self._shm_name, create=True, size=_SHM_SIZE
                        )
                        self._shm.buf[:_SHM_SIZE] = b'\x00' * _SHM_SIZE
                    except Exception:
                        # 权限不足或其他异常，fallback: attach 已有内存
                        try:
                            self._shm = shared_memory.SharedMemory(
                                name=self._shm_name, create=False
                            )
                        except Exception:
                            return False
                # 创建端保留 tracker 注册（崩溃时自动清理）
            else:
                self._shm = shared_memory.SharedMemory(
                    name=self._shm_name, create=False
                )
                # 读取端不拥有生命周期，从 tracker 中移除
                _safe_unregister(f'/{self._shm_name}')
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

    def write(self, joints: list):
        """写入关节状态 [j0..j6, gripper]（共8个float64）"""
        if not self._attached:
            return
        buf = self._shm.buf
        seq = struct.unpack_from('<I', buf, _SEQ_OFFSET)[0]
        struct.pack_into('<I', buf, _SEQ_OFFSET, seq + 1)

        data = np.array(joints[:_DATA_COUNT], dtype=np.float64)
        if len(data) < _DATA_COUNT:
            data = np.pad(data, (0, _DATA_COUNT - len(data)))
        buf[_DATA_OFFSET:_DATA_OFFSET + _DATA_BYTES] = data.tobytes()

        struct.pack_into('<I', buf, _SEQ_OFFSET, seq + 2)

    # ─── 读取端 ───

    def read(self):
        """读取关节状态，返回长度8的list或None"""
        if not self._attached:
            if not self.open():
                return None
        buf = self._shm.buf

        for _ in range(_MAX_SPIN):
            seq1 = struct.unpack_from('<I', buf, _SEQ_OFFSET)[0]
            if seq1 & 1:
                continue

            data = np.frombuffer(
                bytes(buf[_DATA_OFFSET:_DATA_OFFSET + _DATA_BYTES]),
                dtype=np.float64
            ).copy()

            seq2 = struct.unpack_from('<I', buf, _SEQ_OFFSET)[0]
            if seq1 == seq2:
                return data.tolist()

        return None
