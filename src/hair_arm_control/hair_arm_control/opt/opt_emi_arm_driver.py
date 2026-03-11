from __future__ import annotations

import threading
import time
import math
import collections
import json
from typing import List, Optional
from scipy import signal
import numpy as np
import rclpy
from rclpy.node import Node
from hair_arm_control.opt.hand_agreement import HandAgreement

try:
    from PallasSDK import Controller, ComPort, Tool, UserFrame, Profile
except Exception as e:
    raise ImportError(f"PallasSDK is required for OptArmDriver: {e}")


class OptArmDriver:
    def __init__(
        self,
        node: Node,
        network_ip: Optional[str] = None,
        rt_freq: float = 25.0,
        side: str = "right",
    ) -> None:
        self.node = node
        self.side = side
        self._rt_freq = float(rt_freq)
        self.__loop_period = 1.0 / max(1.0, float(self._rt_freq))

        self._ctrl = Controller()
        self._robot = None

        # Declare ROS parameters for serial communication
        self.node.declare_parameter('gripper_serial_port', 'com2')
        self.node.declare_parameter('gripper_serial_enable', True)
        
        # Get parameter values
        serial_port = self.node.get_parameter('gripper_serial_port').get_parameter_value().string_value
        serial_enable = self.node.get_parameter('gripper_serial_enable').get_parameter_value().bool_value
        self.node.get_logger().info(f"Serial communication enabled: {serial_enable}, port: {serial_port}")
        # parameters for connection (network + optional serial endpoint)
        self._network_ip = network_ip
        self._com_port = serial_port if serial_enable else None
        self._com_type = ComPort.Com_485
        self._baud = 115200

        # state
        self._state_lock = threading.Lock()
        self._current_angles: List[float] = []
        self._state_event = threading.Event()

        # target angles
        self._target_lock = threading.Lock()
        self._target_angles: List[float] = []

        # power state
        self._power_enabled = False

        # gripper state (read from serial if available)
        self._current_gripper: Optional[float] = None
        self._gripper_lock = threading.Lock()
        self._hand = HandAgreement()
        self._gripper_status = False
        self._last_right_trig = 0.0
        self._press_locked = False

        # gripper control thread (独立线程处理夹爪指令，不阻塞关节下发)
        self._gripper_thread: Optional[threading.Thread] = None
        self._gripper_stop = threading.Event()
        self._gripper_command_lock = threading.Lock()
        self._gripper_command: Optional[bool] = None  # None表示无指令，True/False表示夹爪状态
        self._gripper_command_event = threading.Event()  # 用于通知有新指令

        # sender thread
        self._send_thread: Optional[threading.Thread] = None
        self._send_stop = threading.Event()

        self._started = False
        self.__init_success = False
        self._r2d = 180.0/math.pi
        self._d2r = math.pi/180.0
        self._last_joint_values = None  # 存储上一次的关节值（初始为None）
        self._joint_log = []  # 内存中的日志列表
        self._log_file = "joint_angle_log.json"  # 日志文件路径

        self._fs = self._rt_freq  # 采样频率 (Hz)
        self._cutoff = 10.0  # 截止频率 (Hz)
        self._order = 8  # 滤波器阶数
        # 滤波器系数缓存（避免重复计算）
        self._b, self._a = self._get_filter_coeffs()
        # 计算滤波所需最小长度（> padlen，padlen=3*(max(len(b),len(a))-1)）
        self._min_filter_len = 3 * max(len(self._b), len(self._a)) + 1  # 最小长度=28
        # 初始化固定长度的滑动缓存（形状：(min_filter_len, 7)）
        self._joint_sliding_buffer = np.zeros((0, 7))  # 初始为空，逐步填充至min_filter_len
        self._init_status = False

    def _get_filter_coeffs(self):
        """计算巴特沃斯低通滤波器系数并缓存"""
        nyquist = 0.5 * self._fs
        normal_cutoff = self._cutoff / nyquist
        # 获取滤波器系数
        b, a = signal.butter(self._order, normal_cutoff, btype='low', analog=False)
        return b, a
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
        
        # 2. 首次记录（无历史数据）
        if self._last_joint_values is None:
            self._save_joint_log(current_values)
            self._last_joint_values = joints
            return
        
        # 3. 对比当前值与上一次值（允许微小误差，避免浮点精度问题）
        last_joints = self._last_joint_values
        is_changed = False
        
        # 检查关节角度是否变化（误差阈值0.001弧度，约0.057度）
        for idx, (curr, last) in enumerate(zip(joints, last_joints)):
            if abs(curr - last) > 1e-3:
                is_changed = True
                break
        
        
        # 4. 仅当变化时记录
        if is_changed:
            self._save_joint_log(current_values)
            self._last_joint_values = joints

    def _save_joint_log(self, log_data: dict):
        """保存日志到内存+文件（可选）"""
        # 加入内存日志
        self._joint_log.append(log_data)
        
        # 写入文件（追加模式，避免覆盖）
        with open(self._log_file, "a", encoding="utf-8") as f:
            json.dump(log_data, f, ensure_ascii=False)
            f.write("\n")  # 每行一条，方便读取


    def _emi_callback(self,data):
        joint_pose = data.robot_joint_pos
        if not len(joint_pose) == 12:
            return
        try:
            converted = [
                joint_pose[0] * self._d2r,
                joint_pose[1] * self._d2r,
                joint_pose[2] * self._d2r,
                joint_pose[3] * self._d2r,
                joint_pose[4] * self._d2r,
                joint_pose[5] * self._d2r,
                joint_pose[6] * self._d2r
            ]

            with self._state_lock:
                self._current_angles = converted
            
            self._state_event.set()
            
        except (IndexError, TypeError):
            pass


    def connect(
        self,
        ip: str,
        port: int = 2094,
        power_enable: bool = True,
        robot_id: int = 1,
        frame_type: int = 1,
        speed_pct: int = 50,
    ) -> tuple[bool, str]:
        try:
            self._ctrl.Connect(ip, port)
        except Exception as e:
            self.node.get_logger().info(f"Connect(ip, port) failed: {e}")
            return False, str(e)

        # connected
        print("IsConnected", self._ctrl.IsConnected())

        if self._com_port:
            try:
                self._ctrl.ComOpen(self._com_port, self._com_type, self._baud, 8, 1, 0, True)
            except Exception as ex:
                self.node.get_logger().info(f"Failed to open com port {self._com_port} ex:{ex}")
        try:
            self._ctrl.SetPowerEnable(bool(power_enable))
            self._power_enabled = bool(power_enable)
        except Exception as e:
            self._power_enabled = False
            self.node.get_logger().info(f"Failed to set power enable: {e}")
        try:
            self._robot = self._ctrl.AddRobot(robot_id)
            # self._robot.SetFrameType(int(frame_type))
            self._robot.SetSpeed(int(speed_pct))
            self._robot.SetProfile(Profile(50,0,50,50,0.1,0.1,-1)) # speed, speed2, accel, decel, accelRamp, decelRamp, inRange, type, time, blend_type, blend_value
            self._robot.SetFrameType(2)                            # Joint(1), World(2), Tool(3), UserFrame(4), Base(5)
            self._robot.SetTool(Tool(0,0,0,0,0,0))
            self._robot.SetUserFrame(UserFrame(0,0,0,0,0,0))
            emi_enable_state = self._ctrl.IDNRead("1203.1")
            if emi_enable_state == "1":
                self._robot.EMIEnd()
            self._robot.SetJogMode(0,False)
            self._robot.SetEMIFeedbackCallback(self._emi_callback)
            self._init_status = True
        except Exception as e:
            self._init_status = False
            self._robot = None
            self.node.get_logger().info(f"Failed to initialize robot: {e}")
            return False, str(e)
        return True, ''


    def _start(self) -> bool:
        """Private start: begin sender thread. Called by initialize_power_and_wait."""
        if self._started:
            return True
        self._send_stop.clear()
        self._send_thread = threading.Thread(target=self._send_loop, daemon=True)
        self._send_thread.start()
        
        # 启动夹爪控制线程
        self._gripper_stop.clear()
        self._gripper_thread = threading.Thread(target=self._gripper_loop, daemon=True)
        self._gripper_thread.start()
        
        self._robot.EMIStart(2048, 1, self.__loop_period, 0, 0)
        self._started = True
        time.sleep(0.1)
        # 异步发送初始夹爪指令（打开夹爪）
        self._enqueue_gripper_command(False)
        time.sleep(0.1)
        self._enqueue_gripper_command(False)
        return True

    def stop(self) -> None:
        print("stop system ...")
        if not self._started:
            return
        self._send_stop.set()
        self._gripper_stop.set()
        self._gripper_command_event.set()  # 唤醒夹爪线程以便退出
        
        if self._send_thread is not None:
            self._send_thread.join(timeout=1.0)
        if self._gripper_thread is not None:
            self._gripper_thread.join(timeout=1.0)
        
        self._started = False
        print("stop arm resouce ...")
        try:
            self._robot.EMIEnd()
            self._ctrl.SetPowerEnable(False)
            self._ctrl.Disconnect()
            self._ctrl.ResetRobots()
        except Exception:
            pass
        print("stop arm success ...")
        self._robot = None

    def initialize_power_and_wait(self, timeout: float = 8.0) -> tuple[bool, str]:
        start_time = time.time()
        if self._network_ip:
            while rclpy.ok():
                remaining = timeout - (time.time() - start_time)
                if remaining <= 0:
                    return False, 'connect_timeout'
                ok, msg = self.connect(self._network_ip)
                if ok:
                    break
                self.node.get_logger().info(f"connect retry failed: {msg}, remaining={remaining:.1f}s")
                time.sleep(min(0.5, remaining))

        start_time = time.time()
        while rclpy.ok():
            remaining = timeout - (time.time() - start_time)
            if remaining <= 0:
                return False, 'state_wait_timeout'
            if self._state_event.wait(remaining):
                self._state_event.clear()
                with self._state_lock:
                    st = list(self._current_angles)
                if not st or len(st) < 7:
                    time.sleep(0.01)
                    continue
                self._start()
                return True, 'ok'
        return False, 'unexpected'

    # ---- state accessors ----
    def get_current_joint_angles(self) -> List[float]:
        with self._state_lock:
            return list(self._current_angles)

    def get_current_gripper(self) -> Optional[float]:
        with self._gripper_lock:
            return self._current_gripper

    def set_target_angles(self, angles: List[float]) -> None:
        j0, j1, j2, j3, j4, j5,j6,gr = angles
        new_data = [j0, j1, j2, j3, j4, j5,j6,gr]
        if self._com_port:
            trigger_threshold = 0.9
    
            # 1. 检测是否是「按下动作」：从≤阈值变为>阈值，且未被锁定
            if gr > trigger_threshold and self._last_right_trig <= trigger_threshold and not self._press_locked:
                self._gripper_status = not self._gripper_status
                self._enqueue_gripper_command(self._gripper_status)
                # 锁定：本次按压已处理，直到松开才解锁
                self._press_locked = True
            
            # 2. 检测是否是「松开动作」：从>阈值变为≤阈值，解锁按压状态
            elif gr <= trigger_threshold and self._last_right_trig > trigger_threshold:
                self._press_locked = False
            
            # 3. 更新上一次的数值
            self._last_right_trig = gr
        with self._target_lock:
            self._target_angles = new_data

    def set_init_success(self, success: bool, angles: List[float]) -> None:
        try:
            if not len(angles) == 7:
                self.node.get_logger().info("arm joint not equal 7 set success failed")
                return
            if success:
                with self._target_lock:
                    self._target_angles = list(angles.copy())
                    self._target_angles.append(0)
                self._gripper_status = False
                self._last_right_trig = 0.0    
            self.__init_success = success
        except Exception as e:
            self._gripper_status = False
            self._last_right_trig = 0.0 
            self.node.get_logger().info(f"set_init_success failed: {e}")
            self.__init_success = False

    def __high_precision_delay(self,delay_time):
        start = time.perf_counter()
        while time.perf_counter() - start < delay_time:
            pass
    def _update_sliding_buffer(self, new_joint_deg: np.ndarray):
        """更新滑动窗口缓存：保持长度为_min_filter_len，新数据加入时移除最旧数据"""
        # 追加新数据（形状(1,7)）
        self._joint_sliding_buffer = np.vstack([self._joint_sliding_buffer, new_joint_deg])
        # 如果长度超过最小滤波长度，移除最旧的数据（保持固定长度）
        if len(self._joint_sliding_buffer) > self._min_filter_len:
            self._joint_sliding_buffer = self._joint_sliding_buffer[-self._min_filter_len:]

    def _butter_lowpass_filter(self) -> List[float]:
        """滑动窗口滤波：仅用最小长度的缓存数据滤波，返回最新值"""
        buffer_copy = self._joint_sliding_buffer.copy()
        buffer_len = len(buffer_copy) # 提前获取长度

        if buffer_len < self._min_filter_len:
            if buffer_len == 0:
                return [0.0] * 7
            return buffer_copy[buffer_len - 1].tolist()

        filtered_last = []
        for i in range(7):
            joint_series = buffer_copy[:, i]
            filtered_series = signal.filtfilt(self._b, self._a, joint_series)
            filtered_last.append(filtered_series[len(filtered_series) - 1]) 

        return filtered_last

    def _send_loop(self) -> None:
        while not self._send_stop.is_set():
            start_time = time.perf_counter()
            if not self._power_enabled or self.__init_success is False:
                time.sleep(0.1)
                continue

            with self._target_lock:
                target = self._target_angles
            if len(target) < 8:
                time.sleep(0.1)
                continue
            try:
                if self._robot is None:
                    self.node.get_logger().info("No robot instance available; skipping MoveJ")
                    time.sleep(0.1)
                    continue
                j0_rad, j1_rad, j2_rad, j3_rad, j4_rad, j5_rad, j6_rad, target_g = target

                # 转换为角度值（单帧数据，形状(7,)）
                current_joints_deg = np.array([
                    j0_rad * self._r2d,
                    j1_rad * self._r2d,
                    j2_rad * self._r2d,
                    j3_rad * self._r2d,
                    j4_rad * self._r2d,
                    j5_rad * self._r2d,
                    j6_rad * self._r2d
                ])

                # 更新滑动窗口缓存
                self._update_sliding_buffer(current_joints_deg)

                # 执行滑动窗口滤波
                filtered_joints_deg = self._butter_lowpass_filter()
                # print(f"原始值: {current_joints_deg}, 滤波后: {filtered_joints_deg}")

                self._robot.ServoJ(
                    [
                        filtered_joints_deg[0],
                        filtered_joints_deg[1],
                        filtered_joints_deg[2],
                        filtered_joints_deg[3],
                        filtered_joints_deg[4],
                        filtered_joints_deg[5],
                        filtered_joints_deg[6],
                        0, 0, 0, 0, 0
                    ],
                    0.0,  # speed
                    0.0,  # accel
                    t=self.__loop_period,
                    lookahead_time=0.03,
                    gain=100.0
                )
                execution_time = time.perf_counter() - start_time
                # 高精度延时，保证发送频率
                self.__high_precision_delay(self.__loop_period - execution_time)
            except Exception as exc:
                self.node.get_logger().info(f"Failed to send angles: {exc}")
    # def _send_loop(self) -> None:
    #     next_loop_time = time.perf_counter()
    #     # last_times = collections.deque(maxlen=100)  # 滑动窗口
    #     # count = 0

    #     while not self._send_stop.is_set():
    #         now = time.perf_counter()

    #         # === 固定节拍睡眠 ===
    #         sleep_time = next_loop_time - now
    #         if sleep_time > 0:
    #             time.sleep(sleep_time)

    #         # loop_start = time.perf_counter()
    #         next_loop_time += self.__loop_period

    #         if not self._power_enabled or self.__init_success is False:
    #             continue

    #         with self._target_lock:
    #             target = self._target_angles
    #         if len(target) < 8:
    #             continue
    #         try:
    #             if self._robot is None:
    #                 self.node.get_logger().info("No robot instance available; skipping MoveJ")
    #                 continue
    #             j0, j1, j2, j3, j4, j5,j6, target_g = target
    #             # current_joints = [j0, j1, j2, j3, j4, j5, j6]
    #             # self._record_joint_angles(current_joints)
    #             self._robot.ServoJ(
    #                 [
    #                     j0 * self._r2d, 
    #                     j1 * self._r2d, 
    #                     j2 * self._r2d, 
    #                     j3 * self._r2d, 
    #                     j4 * self._r2d, 
    #                     j5 * self._r2d, 
    #                     j6 * self._r2d, 
    #                     0, 0, 0, 0, 0
    #                 ], 
    #                 0.0,  # speed
    #                 0.0,  # accel
    #                 t=self.__loop_period, 
    #                 lookahead_time=0.03, 
    #                 gain=100.0
    #             )

    #             # if self._com_port:
    #             #     # send gripper command via serial; format as simple CSV: G,<value>
    #             #     cmd = f"G,{int(target_g)}"
    #             #     try:
    #             #         self._ctrl.ComSend(self._com_port, cmd)
    #             #     except Exception:
    #             #         pass
    #             #     # attempt to read response/status
    #             #     try:
    #             #         resp = self._ctrl.ComReceive(self._com_port, 200)
    #             #         val = float(resp)
    #             #         with self._gripper_lock:
    #             #             self._current_gripper = val
    #             #     except Exception:
    #             #         pass
                    
    #             # count += 1
    #             # last_times.append(loop_start)

    #             # # === 频率统计（滑动窗口）===
    #             # if count % 30 == 0 and len(last_times) >= 2:
    #             #     dt = last_times[len(last_times) -1] - last_times[0]
    #             #     avg_freq = (len(last_times) - 1) / dt
    #             #     self.node.get_logger().info(f"IK Average Frequency: {avg_freq:.2f} Hz")

    #         except Exception as exc:
    #             self.node.get_logger().info(f"Failed to send angles: {exc}")
    def _enqueue_gripper_command(self, gripper_state: bool) -> None:
        """入队夹爪指令（只保留最新的指令）"""
        with self._gripper_command_lock:
            self._gripper_command = gripper_state
        self._gripper_command_event.set()  # 通知夹爪线程有新指令

    def _gripper_loop(self) -> None:
        """夹爪控制线程：独立处理夹爪指令，不阻塞关节下发"""
        while not self._gripper_stop.is_set():
            # 等待新的夹爪指令（超时1秒，避免线程卡死）
            if not self._gripper_command_event.wait(timeout=1.0):
                continue
            
            self._gripper_command_event.clear()
            
            # 获取最新的夹爪指令
            with self._gripper_command_lock:
                command = self._gripper_command
                self._gripper_command = None  # 清空指令
            
            if command is None or not self._init_status:
                continue
            
            # 执行夹爪控制（可能会有串口通信延迟）
            try:
                if self._com_port:
                    self._on_gripper_control(command)
            except Exception as e:
                self.node.get_logger().info(f"夹爪控制异常: {e}")

    def _on_gripper_control(self, gripper: bool) -> None:
        if self._ctrl is None:
            self.node.get_logger().info('机械臂未就绪，跳过夹爪指令')
            return
        self.node.get_logger().info(f'{"关闭" if gripper else "打开"}夹爪指令')
        frame = None
        if gripper:
            frame = self._hand.CloseHand()
        else:
            frame = self._hand.OpenHand()
        self._send_frame_command(frame)

    def _send_frame_command(self, frame: bytearray) -> None:
        try:
            hex_str = frame.hex().upper()
            self._ctrl.ComSend(self._com_port, hex_str)
        except Exception as e:
            self.node.get_logger().info(f"通信异常: {e}")

    def get_full_state(self) -> List[float]:
        """合并读取，最小化临界区代码量"""
        with self._state_lock:
            # 仅在锁内拷贝当前引用
            joints = self._current_angles[:] 
        
        with self._gripper_lock:
            gr = self._current_gripper

        # 逻辑判断与填充全部移至锁外
        joint_count = len(joints)
        if joint_count < 7:
            joints.extend([0.0] * (7 - joint_count))
        elif joint_count > 7:
            joints = joints[:7]

        return joints + [float(gr) if gr is not None else 0.0]
