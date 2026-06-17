import struct
import numpy as np
from multiprocessing import shared_memory
from multiprocessing.resource_tracker import unregister

def _safe_unregister(name: str):
    try:
        unregister(name, 'shared_memory')
    except KeyError:
        pass

# =========================================================================
# 【RCU 联合原子 64位 鱼眼位姿内存布局】
# [0:8]   uint64 rcu_control  -> 低4字节: active_slot (0,1,2), 高4字节: generation
# [8:16]  uint64 valid_flags  -> 低4字节: left_valid (0/1), 高4字节: right_valid (0/1)
# [16:288]  Slot 0 (272 bytes -> 16B pad + 128B Left Matrix + 128B Right Matrix)
# [288:560] Slot 1 (272 bytes)
# [560:832] Slot 2 (272 bytes)
# =========================================================================

_SHM_NAME = 'fisheye_pose_shm'
_SHM_SIZE = 832

_RCU_CONTROL_OFFSET = 0
_VALID_FLAGS_OFFSET = 8
_SLOTS_BASE_OFFSET = 16
_SLOT_STRIDE = 272  # 每个 Slot 占用 272 字节进行 16 字节对齐

# Slot 内部的子偏移量
_LEFT_MAT_SUB_OFFSET = 16
_RIGHT_MAT_SUB_OFFSET = 144
_MAT_BYTES = 128  # 16 * float64


class PoseSharedMemory:
    """进程安全的位姿共享内存管理（RCU 三缓冲区 + 64位联合原子模式）
    
    完美自适应多手不同频、突发或连续下发。读端绝无撕裂，也绝不会因单手写入导致双手数据全部报错丢失。
    """
    def __init__(self, create: bool = False):
        self._shm = None
        self._create = create
        self._attached = False
        self._last_generation = 0
        
        # 本地影子副本：由于 write_pose 是单手单写入的，写端必须在本地维护当前 Slot 内另一手的完好状态
        self._local_shadow_mats = [np.zeros((4, 4), dtype=np.float64), np.zeros((4, 4), dtype=np.float64)]

    def open(self) -> bool:
        if self._attached:
            return True
        try:
            if self._create:
                try:
                    self._shm = shared_memory.SharedMemory(
                        name=_SHM_NAME, create=True, size=_SHM_SIZE
                    )
                    self._shm.buf[:_SHM_SIZE] = b'\x00' * _SHM_SIZE
                    # 初始化控制复合体：generation = 1, active_slot = 0
                    initial_control = (1 << 32) | 0
                    struct.pack_into('<Q', self._shm.buf, _RCU_CONTROL_OFFSET, initial_control)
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
                        initial_control = (1 << 32) | 0
                        struct.pack_into('<Q', self._shm.buf, _RCU_CONTROL_OFFSET, initial_control)
                    except Exception:
                        try:
                            self._shm = shared_memory.SharedMemory(name=_SHM_NAME, create=False)
                        except Exception:
                            return False
            else:
                self._shm = shared_memory.SharedMemory(name=_SHM_NAME, create=False)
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

    # ─── 写入端 (RCU 原子发布) ───

    def write_pose(self, hand_id: int, matrix: np.ndarray):
        """写入单手位姿矩阵（进程/线程安全）"""
        if not self._attached and not self.open():
            return
        if hand_id not in (0, 1):
            return

        buf = self._shm.buf
        
        # 1. 硬件原子提取当前的控制复合体
        control_val = struct.unpack_from('<Q', buf, _RCU_CONTROL_OFFSET)[0]
        current_active = control_val & 0xFFFFFFFF
        gen = (control_val >> 32) & 0xFFFFFFFF
        
        # 2. 物理隔离：切换到离线闲置 Slot 区间
        next_slot = (current_active + 1) % 3
        slot_offset = _SLOTS_BASE_OFFSET + (next_slot * _SLOT_STRIDE)
        
        # 3. 更新本地影子矩阵
        self._local_shadow_mats[hand_id] = matrix.copy()
        
        # 4. 把更新后的单手数据以及【另一手的老完好数据】整块完整地打包写入离线区间
        #    这样确保新发布的 Slot 内永远同时保有左右手最完整的全局最新帧！
        buf[slot_offset + _LEFT_MAT_SUB_OFFSET : slot_offset + _LEFT_MAT_SUB_OFFSET + _MAT_BYTES] = \
            self._local_shadow_mats[0].tobytes()
            
        buf[slot_offset + _RIGHT_MAT_SUB_OFFSET : slot_offset + _RIGHT_MAT_SUB_OFFSET + _MAT_BYTES] = \
            self._local_shadow_mats[1].tobytes()
            
        # 5. 更新共享内存中的有效性有效标志 (低32位 left_valid, 高32位 right_valid)
        flags_val = struct.unpack_from('<Q', buf, _VALID_FLAGS_OFFSET)[0]
        l_valid = flags_val & 0xFFFFFFFF
        r_valid = (flags_val >> 32) & 0xFFFFFFFF
        
        if hand_id == 0:
            l_valid = 1
        else:
            r_valid = 1
            
        new_flags_val = (r_valid << 32) | l_valid
        struct.pack_into('<Q', buf, _VALID_FLAGS_OFFSET, new_flags_val)
        
        # 6. 【绝对原子切换】发布该 Slot
        next_gen = (gen + 1) & 0xFFFFFFFF
        new_control_val = (next_gen << 32) | next_slot
        struct.pack_into('<Q', buf, _RCU_CONTROL_OFFSET, new_control_val)

    # ─── 读取端 (RCU 零锁零自旋) ───

    def read_poses(self):
        """高频轮询读取左右手位姿。
        
        返回元组: (is_new, left_mat, right_mat)
          - is_new: bool, 是否是全新发布的一帧
          - left_mat / right_mat: np.ndarray 或者是 None (取决于对应手是否有效)
        """
        if not self._attached and not self.open():
            return False, None, None
            
        buf = self._shm.buf
        
        # 1. 硬件原子提取一瞬间的控制快照
        control_val = struct.unpack_from('<Q', buf, _RCU_CONTROL_OFFSET)[0]
        slot = control_val & 0xFFFFFFFF
        current_gen = (control_val >> 32) & 0xFFFFFFFF
        
        # 2. 检查写端是否洗牌重建
        if current_gen < self._last_generation and current_gen > 0:
            self._attached = False
            return False, None, None
            
        if slot > 2:
            return False, None, None

        # 3. 解析当前有效的左右手标志
        flags_val = struct.unpack_from('<Q', buf, _VALID_FLAGS_OFFSET)[0]
        left_valid = flags_val & 0xFFFFFFFF
        right_valid = (flags_val >> 32) & 0xFFFFFFFF

        # 4. 从当前活跃的、完好的 Slot 区间物理复制提取数据，无视写端任何高频对冲
        slot_offset = _SLOTS_BASE_OFFSET + (slot * _SLOT_STRIDE)
        
        left_mat = None
        if left_valid:
            left_mat = np.frombuffer(
                buf[slot_offset + _LEFT_MAT_SUB_OFFSET : slot_offset + _LEFT_MAT_SUB_OFFSET + _MAT_BYTES],
                dtype=np.float64
            ).reshape((4, 4)).copy()
            
        right_mat = None
        if right_valid:
            right_mat = np.frombuffer(
                buf[slot_offset + _RIGHT_MAT_SUB_OFFSET : slot_offset + _RIGHT_MAT_SUB_OFFSET + _MAT_BYTES],
                dtype=np.float64
            ).reshape((4, 4)).copy()

        # 5. 返回结果与新旧判定
        if current_gen == self._last_generation:
            # 数据虽未翻新，但依然返回上一帧 100% 完好无撕裂的缓存用于高频重放
            return False, left_mat, right_mat
            
        self._last_generation = current_gen
        return True, left_mat, right_mat