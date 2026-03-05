from __future__ import annotations

import threading
import time
import math
import collections
import json
from typing import List, Optional

import rclpy
from rclpy.node import Node
from queue import Queue


class OptArmDriver:
    def __init__(
        self,
        node: Node,
        network_ip: Optional[str] = None,
        rt_freq: float = 100.0,
        side: str = "right",
    ) -> None:
        self.node = node
        self.side = side
        self._rt_freq = float(rt_freq)
        self.__loop_period = 1.0 / max(1.0, float(self._rt_freq))


        self._network_ip = network_ip

        # state
        self._state_lock = threading.Lock()
        self._current_angles: List[float] = []
        self._state_event = threading.Event()

        # target angles
        self._target_lock = threading.Lock()
        self._target_angles: List[float] = []

        # sender thread
        self._send_thread: Optional[threading.Thread] = None
        self._send_stop = threading.Event()

        self._started = False
        self.__init_success = False
        self._r2d = 180.0/math.pi
        self._d2r = math.pi/180.0
        self._last_joint_values = None  # 存储上一次的关节值（初始为None）
        # self._joint_log = []  # 内存中的日志列表
        dir = "/home/ros2/workspace/haier_urdf_ws/src/servo_body_arm_control/servo_body_arm_control"

        self._log_file = dir+"/joint_angle_log.json"  # 日志文件路径

    def _record_joint_angles(self, joints: List[float]):
        """
        仅当关节角度变化时记录信息
        :param joints: [j0, j1, j2, j3, j4, j5, j6] 弧度值
        """
        # 1. 构造当前关节+夹爪的完整数据（用于对比）
        current_values = {
            "timestamp": time.time(),  # 时间戳（秒）
            "joints_rad": joints,  # 弧度值
        }
        
        # # 2. 首次记录（无历史数据）
        # if self._last_joint_values is None:
        #     self._save_joint_log(current_values)
        #     self._last_joint_values = joints
        #     return
        
        # # 3. 对比当前值与上一次值（允许微小误差，避免浮点精度问题）
        # last_joints = self._last_joint_values
        is_changed = True
        
        # # 检查关节角度是否变化（误差阈值0.001弧度，约0.057度）
        # for idx, (curr, last) in enumerate(zip(joints, last_joints)):
        #     if abs(curr - last) > 1e-3:
        #         is_changed = True
        #         break
        
        
        # 4. 仅当变化时记录
        if is_changed:
            # self._save_joint_log(current_values)
            self._save_joint_log(current_values)
            self._last_joint_values = joints

    # def _save_joint_log(self, log_data: dict):
    #     """保存日志到内存+文件（可选）"""
    #     # 加入内存日志
    #     # self._joint_log.append(log_data)
        
    #     # 写入文件（追加模式，避免覆盖）
    #     with open(self._log_file, "a", encoding="utf-8") as f:
    #         json.dump(log_data, f, ensure_ascii=False)
    #         f.write("\n")  # 每行一条，方便读取
    def _log_worker(self):
        """独立的日志记录线程"""
        while not self._send_stop.is_set():
            try:
                log_data = self._log_queue.get()
                if log_data is None: break # 退出信号
                with open(self._log_file, "a", encoding="utf-8") as f:
                    json.dump(log_data, f, ensure_ascii=False)
                    f.write("\n")
            except Exception as e:
                print(f"Logging error: {e}")

    def _save_joint_log(self, log_data: dict):
        """现在只负责把数据丢进队列，极其迅速"""
        self._log_queue.put(log_data)


    def _start(self) -> bool:
        """Private start: begin sender thread. Called by initialize_power_and_wait."""
        if self._started:
            return True
        self._send_stop.clear()
        self._send_thread = threading.Thread(target=self._send_loop, daemon=True)
        self._send_thread.start()
        self._log_queue = Queue(maxsize=1000)
        self._log_thread = threading.Thread(target=self._log_worker, daemon=True)
        self._log_thread.start()
        self._started = True
        return True

    def stop(self) -> None:
        print("stop system ...")
        if not self._started:
            return
        self._send_stop.set()
        if self._send_thread is not None:
            self._send_thread.join(timeout=1.0)
        self._started = False
        print("stop arm success ...")

    def initialize_power_and_wait(self, timeout: float = 8.0) -> tuple[bool, str]:
        self._current_angles = [0,0,0,0,0,0,0]
        self._start()
        return True, 'ok'


    def get_current_joint_angles(self) -> List[float]:
        with self._state_lock:
            return list(self._current_angles)


    def set_target_angles(self, angles: List[float]) -> None:
        j0, j1, j2, j3, j4, j5,j6,gr = angles
        new_data = [j0, j1, j2, j3, j4, j5,j6,gr]
        with self._target_lock:
            self._target_angles = new_data

    def set_init_success(self, success: bool, angles: List[float]) -> None:
        if not len(angles) == 7:
            self.node.get_logger().warning("arm joint not equal 7 set success failed")
            return
        if success:
            with self._target_lock:
                self._target_angles = [*angles, 0.0]
        self.__init_success = success

    def _send_loop(self) -> None:
        next_loop_time = time.perf_counter()
        last_times = collections.deque(maxlen=100)  # 滑动窗口
        count = 0

        while not self._send_stop.is_set():
            now = time.perf_counter()

            if now - next_loop_time > self.__loop_period * 2:
                next_loop_time = now
            # === 固定节拍睡眠 ===
            sleep_time = next_loop_time - now
            if sleep_time > 0:
                time.sleep(sleep_time)

            loop_start = time.perf_counter()
            next_loop_time += self.__loop_period     
            if self.__init_success is False:
                continue
                  
            with self._target_lock:
                target = self._target_angles.copy()
            if len(target) != 8:
                continue
            try:

                j0, j1, j2, j3, j4, j5,j6, target_g = target
                current_joints = [j0, j1, j2, j3, j4, j5, j6]
                self._record_joint_angles(current_joints)
                count += 1
                last_times.append(loop_start)

                if count % 200 == 0 and len(last_times) >= 2:
                    dt = last_times[-1] - last_times[0]
                    avg_freq = (len(last_times) - 1) / dt
                    self.node.get_logger().info(f"IK Average --- Frequency: {avg_freq:.2f} Hz")

            except Exception as exc:
                self.node.get_logger().warning(f"Failed to send angles: {exc}")

    # def _high_precision_delay(self,delay_time):
    #     start = time.perf_counter()
    #     while time.perf_counter() - start < delay_time:
    #         pass
    # def _send_loop(self) -> None:
    #     next_loop_time = time.perf_counter()
    #     last_times = collections.deque(maxlen=100)  # 滑动窗口
    #     count = 0
    #     t_time = 0
    #     while not self._send_stop.is_set():
    #         if self.__init_success is False:
    #             time.sleep(1.0)  # 避免空转过快
    #             continue
                  
    #         with self._target_lock:
    #             target = self._target_angles.copy()
    #         if len(target) != 8:
    #             time.sleep(1.0)  # 避免空转过快
    #             continue
    #         now = time.perf_counter()

    #         loop_start = time.perf_counter()
     

    #         try:

    #             j0, j1, j2, j3, j4, j5,j6, target_g = target
    #             current_joints = [j0, j1, j2, j3, j4, j5, j6]
    #             self._record_joint_angles(current_joints)
    #             execution_time = time.perf_counter() - now
    #             # 如果不是实时系统的话， 那么建议这个值设置的比EMI的发送周期要小一些，就是发送的快一些，以弥补网络的延时
    #             self._high_precision_delay(self.__loop_period  - (execution_time))

    #             t_time = t_time + self.__loop_period

    #             if t_time > 100:
    #                 break
    #             count += 1
    #             last_times.append(loop_start)

    #             if count % 200 == 0 and len(last_times) >= 2:
    #                 dt = last_times[-1] - last_times[0]
    #                 avg_freq = (len(last_times) - 1) / dt
    #                 self.node.get_logger().info(f"IK Average --- Frequency: {avg_freq:.2f} Hz")

    #         except Exception as exc:
    #             self.node.get_logger().warning(f"Failed to send angles: {exc}")
    def get_full_state(self) -> List[float]:
        """合并读取，最小化临界区代码量"""
        with self._state_lock:
            # 仅在锁内拷贝当前引用
            joints = self._current_angles[:] 
        
        # 逻辑判断与填充全部移至锁外
        joint_count = len(joints)
        if joint_count < 7:
            joints.extend([0.0] * (7 - joint_count))
        elif joint_count > 7:
            joints = joints[:7]

        return joints
