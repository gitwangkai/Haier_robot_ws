import numpy as np
from typing import Dict, Any, Optional
from rclpy.node import Node
from hair_arm_control.fisheye.pose_shared_memory import PoseSharedMemory


class FishEyeInteractor:
    def __init__(self, node: Node):
        self.logger = node.get_logger()
        self._shm = PoseSharedMemory(create=False)
        self._pos_left: Optional[np.ndarray] = None
        self._pos_right: Optional[np.ndarray] = None

    def start(self):
        if self._shm.open():
            self.logger.info("已连接位姿共享内存")
        else:
            self.logger.info("位姿共享内存不存在，等待写入端创建")

    def stop(self):
        self._shm.close()
        self.logger.info("已断开位姿共享内存")

    def get_status(self) -> Dict[str, Any]:
        """直接从带锁共享内存读取位姿矩阵（多进程安全）"""
        _,left, right = self._shm.read_poses()
        if left is not None:
            self._pos_left = left
        if right is not None:
            self._pos_right = right

        return {
            "left": self._pos_left,
            "right": self._pos_right,
        }
