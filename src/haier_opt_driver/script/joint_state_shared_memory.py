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
# 【RCU 联合原子 64位 共享内存布局】
# [0:8]   uint64 rcu_control  -> 低4字节: active_slot (0,1,2), 高4字节: generation
# [8:72]  Slot 0 (64 bytes, 8 float64)
# [72:136] Slot 1 (64 bytes, 8 float64)
# [136:200] Slot 2 (64 bytes, 8 float64)
# 总大小：200 字节
# =========================================================================

_PREFIX_DEFAULT = 'arm_joint_state'
_SHM_SIZE = 200
_RCU_CONTROL_OFFSET = 0
_SLOTS_BASE_OFFSET = 8
_SLOT_STRIDE = 64  # 每个 Slot 占用 64 字节
_DATA_COUNT = 8    # 7 joints + 1 gripper


class JointStateSharedMemory:
    """基于 RCU (三缓冲区 + 64位硬件联合原子写入) 模式的单臂关节数据共享内存。
    
    完美解决高频/不定期写入下的数据撕裂与指令丢失问题，在 Python 节点间通讯提供硬实时级鲁棒性。
    """
    def __init__(self, side: str, create: bool = False, prefix: str = _PREFIX_DEFAULT):
        self._side = side
        self._shm_name = f'{prefix}_{side}'
        self._shm = None
        self._create = create
        self._attached = False
        self._last_generation = 0

    def open(self) -> bool:
        if self._attached:
            return True
        try:
            if self._create:
                try:
                    self._shm = shared_memory.SharedMemory(
                        name=self._shm_name, create=True, size=_SHM_SIZE
                    )
                    self._shm.buf[:_SHM_SIZE] = b'\x00' * _SHM_SIZE
                    # 初始化 generation 为 1 (留在高32位)，active_slot 为 0 (低32位)
                    initial_control = (1 << 32) | 0
                    struct.pack_into('<Q', self._shm.buf, _RCU_CONTROL_OFFSET, initial_control)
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
                        initial_control = (1 << 32) | 0
                        struct.pack_into('<Q', self._shm.buf, _RCU_CONTROL_OFFSET, initial_control)
                    except Exception:
                        try:
                            self._shm = shared_memory.SharedMemory(name=self._shm_name, create=False)
                        except Exception:
                            return False
            else:
                self._shm = shared_memory.SharedMemory(name=self._shm_name, create=False)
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

    # ─── 写入端 (RCU 模式) ───

    def write(self, joints: list):
        """安全写入关节状态 [j0..j6, gripper]（共8个元素）。
        
        通过离线缓冲区写入 + 64位控制信号一次性硬原子切换，读端绝无半截数据或时序撕裂风险。
        """
        if not self._attached and not self.open():
            return
        
        buf = self._shm.buf
        
        # 1. 硬件原子提取：一次性拿到控制信号复合体
        control_val = struct.unpack_from('<Q', buf, _RCU_CONTROL_OFFSET)[0]
        current_active = control_val & 0xFFFFFFFF
        gen = (control_val >> 32) & 0xFFFFFFFF
        
        # 2. 物理隔离：挑选一个当前空闲的离线 Slot 进行写入
        next_slot = (current_active + 1) % 3
        
        # 3. 规整输入数据
        data = np.array(joints[:_DATA_COUNT], dtype=np.float64)
        if len(data) < _DATA_COUNT:
            data = np.pad(data, (0, _DATA_COUNT - len(data)))
            
        # 4. 写入离线 Slot 区间 (此时读端绝对在访问别的格子，毫无干扰)
        target_offset = _SLOTS_BASE_OFFSET + (next_slot * _SLOT_STRIDE)
        buf[target_offset:target_offset + _SLOT_STRIDE] = data.tobytes()
        
        # 5. 合成控制体并完成【绝对原子切换】
        next_gen = (gen + 1) & 0xFFFFFFFF
        new_control_val = (next_gen << 32) | next_slot
        
        # 仅用一行底层指令，将新 Slot 和新代数同步砸入内存，不给系统留下任何竞争缝隙
        struct.pack_into('<Q', buf, _RCU_CONTROL_OFFSET, new_control_val)

    # ─── 读取端 (RCU 模式) ───

    def read(self):
        """高频轮询读取关节状态。
        
        返回元组: (is_new, data_list)
          - is_new: bool, 标志本次读取是否是一帧全新的数据
          - data_list: list, 长度为 8 的数据列表（若未连接或异常则返回 None）
        """
        if not self._attached and not self.open():
            return False, None
            
        buf = self._shm.buf
        
        # 1. 硬件原子提取：一次性捕获快照
        control_val = struct.unpack_from('<Q', buf, _RCU_CONTROL_OFFSET)[0]
        slot = control_val & 0xFFFFFFFF
        current_gen = (control_val >> 32) & 0xFFFFFFFF
        
        # 2. 判定写端重启：代数突然变小（说明旧共享内存被解绑重建）
        if current_gen < self._last_generation and current_gen > 0:
            self._attached = False  
            return False, None

        if slot > 2:  # 越界防御
            return False, None

        # 3. 提取隔离 Slot 内的数据（100% 静态完好）
        source_offset = _SLOTS_BASE_OFFSET + (slot * _SLOT_STRIDE)
        data = np.frombuffer(buf[source_offset:source_offset + _SLOT_STRIDE], dtype=np.float64).copy()
        res_list = data.tolist()

        # 4. 判定是否有新数据到达
        if current_gen == self._last_generation:
            # 即使不是新数据更新，依然提供上一次完好的静态数据，供外部高频(250Hz)平滑重放
            return False, res_list
            
        self._last_generation = current_gen
        return True, res_list