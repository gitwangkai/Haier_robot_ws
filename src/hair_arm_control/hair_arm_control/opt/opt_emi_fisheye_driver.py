import threading
import time
import math
from enum import Enum
from typing import List, Optional, Tuple
from datetime import datetime
import numpy as np
import rclpy
from rclpy.node import Node
import os
from hair_arm_control.opt.hand_agreement import HandAgreement
from hair_arm_control.fisheye.joint_state_shared_memory import JointStateSharedMemory

if os.environ.get('PALLAS_MOCK', '0') == '1':
    from hair_arm_control.opt.opt_mock import Controller, ComPort, Tool, UserFrame, Profile
else:
    try:
        from PallasSDK import Controller, ComPort, Tool, UserFrame, Profile
    except Exception as e:
        raise ImportError(f"PallasSDK is required for OptArmDriver: {e}")

class DriveMode(Enum):
    kIdle = 0           # 已完全停止，可安全初始化
    kInitializing = 1   # 正在连接硬件/初始化线程
    kServoJ = 2         # 实时下发模式 (活跃状态)
    kSwitching = 3      # 正在模式切换 (ServoJ <-> Jog)
    kStopping = 4       # 正在释放资源，禁止新连接

class OptArmDriver:
    def __init__(self,node: Node,
        network_ip: Optional[str] = None,
        rt_freq: float = 100.0,
        side: str = "right",
    ) -> None:
        self._logger = node.get_logger()
        self.side = side
        self._rt_freq = float(rt_freq)
        self.__loop_period = 1.0 / max(1.0, float(self._rt_freq))

        self._ctrl = Controller()
        self._robot = None

        # 状态管理
        self._status_mtx = threading.Lock()
        self._current_mode = DriveMode.kIdle
        self._logger.info(f"[{self.side}] DriveMode: None -> {DriveMode.kIdle.name}")
        self._is_connected = False
        
        # 硬件参数
        self._network_ip = network_ip
        if side == "left":
            node.declare_parameter('left_gripper_serial_port', 'com2')
            node.declare_parameter('left_gripper_serial_enable', True)
            self._com_port = node.get_parameter('left_gripper_serial_port').value if node.get_parameter('left_gripper_serial_enable').value else None
            node.declare_parameter("left_lookahead_time",0.03)
            node.declare_parameter("left_gain", 500.0)
            self._lookahead_time = node.get_parameter("left_lookahead_time").value
            self._gain = node.get_parameter("left_gain").value
        else:
            node.declare_parameter('right_gripper_serial_port', 'com3')
            node.declare_parameter('right_gripper_serial_enable', True)
            self._com_port = node.get_parameter('right_gripper_serial_port').value if node.get_parameter('right_gripper_serial_enable').value else None
            node.declare_parameter("right_lookahead_time",0.03)
            node.declare_parameter("right_gain", 500.0)
            self._lookahead_time = node.get_parameter("right_lookahead_time").value
            self._gain = node.get_parameter("right_gain").value
        serial_enable = node.get_parameter(f'{side}_gripper_serial_enable').value
        serial_port = node.get_parameter(f'{side}_gripper_serial_port').value
        node.get_logger().info(f"{side.capitalize()} arm serial communication enabled: {serial_enable}, port: {serial_port} lookahead_time: {self._lookahead_time} gain: {self._gain}")
        self._com_type = ComPort.Com_485
        self._baud = 115200

        # 数据锁与同步
        self._state_lock = threading.Lock()
        self._current_angles: List[float] = []
        self._state_event = threading.Event()

        self._target_lock = threading.Lock()
        self._target_angles: List[float] = []

        # 线程控制
        self._send_thread: Optional[threading.Thread] = None
        self._threads_running = threading.Event()

        self._gripper_command_lock = threading.Lock()
        self._gripper_command: Optional[bool] = None
        self._gripper_command_event = threading.Event()
        self._gripper_status = False
        self._hand = HandAgreement()

        self._d2r = math.pi / 180.0
        self._r2d = 180.0 / math.pi
        self.__init_arm_limits()
        self.__init_success = False

        # ── 关节目标共享内存（读取端，servo_control_node 写入）──
        self._target_shm = JointStateSharedMemory(side, create=False, prefix='arm_joint_target')
        self._target_shm.open()
        self._error_code = 0
        self._robot_state = 0

    def __init_arm_limits(self):
        self._arm_max_deg = np.array([194.92, 104.96, 49.96, 89.95, 84.96, 29.96, 6.99])
        self._arm_min_deg = np.array([-64.97, 0.0, -49.96, 0.0, -84.96, -29.96, -6.99])

    def _set_mode(self, new_mode: DriveMode) -> None:
        """统一模式切换入口，打印状态变更信息（需在 _status_mtx 锁内调用）"""
        old_mode = self._current_mode
        self._current_mode = new_mode
        self._logger.info(f"[{self.side}] DriveMode: {old_mode.name} -> {new_mode.name}")

    def get_mode(self) -> DriveMode:
        with self._status_mtx:
            return self._current_mode
    def _get_current_time_str(self):
        now = datetime.now()
        return now.strftime("%Y-%m-%d %H:%M:%S:%f")[:-3]  # 精确到毫秒

    def initialize_power_and_wait(self, timeout: float = 8.0) -> Tuple[bool, str]:
        """初始化逻辑：利用 kInitializing 屏障防止重入"""
        with self._status_mtx:
            if self._current_mode != DriveMode.kIdle:
                return False, f"Cannot initialize. Current status: {self._current_mode.name}"
            self._set_mode(DriveMode.kInitializing)
        try:
            start_time = time.time()
            # 1. 连接设备 (锁外执行)
            if self._network_ip:
                connected = False
                while rclpy.ok() and (time.time() - start_time) < timeout:
                    ok, msg = self._connect_internal(self._network_ip)
                    if ok:
                        connected = True
                        break
                    else:
                        self._logger.info(f"connect retry failed: {msg}")
                    time.sleep(0.5)
                if not connected:
                    self._force_to_idle()
                    return False, "connection_timeout"
            # 2. 等待首帧反馈
            start_time = time.time()
            state_received = self._state_event.wait(timeout - (time.time() - start_time))
            if not state_received:
                self._force_to_idle()
                return False, "no_feedback_from_robot"
            self._start_background_threads()
            self._robot.EMIStart(2048, 1, 0.04, 0, 0)
            with self._status_mtx:
                self._set_mode(DriveMode.kServoJ)
                self._is_connected = True
            self._logger.info("OptArmDriver: System Initialized.")
            return True, "ok"

        except Exception as e:
            self._force_to_idle()
            return False, str(e)

    def start_joint_move(self) -> Tuple[bool,List]:
        """
        模式切换：增加 300 秒超时机制，处理 Jog 回限位逻辑。
        即使超时，也会尝试恢复 EMI 模式以保证实时控制不挂死。
        """
        with self._status_mtx:
            self._logger.info(f"start_joint_move: {self._current_mode}.")
            if self._current_mode != DriveMode.kServoJ:
                return False,None
            self._set_mode(DriveMode.kSwitching)
            robot = self._robot

        # 暂停发送循环（防止切回 ServoJ 后读到旧 shm 数据导致跳变）
        with self._target_lock:
            self.__init_success = False

        # 定义超时时间 (秒)
        TIMEOUT_LIMIT = 300.0
        start_time = time.perf_counter()
        is_timeout = False

        try:
            self._logger.info("OptArmDriver: Entering JointMove (Jog)...")
            robot.EMIEnable(False)
            time.sleep(1.0) 
            self._ctrl.SetPowerEnable(True)
            robot.SetSpeed(50)
            robot.SetFrameType(1)  # 切换到关节坐标系
            robot.SetJogMode(0, True) # 设置 Jog 连续运动模式
     
            # 遍历 7 个轴
            for ii in range(1, 8):
                if is_timeout: break  # 全局超时标志

                limit = robot.GetLimit(ii)
                if limit is None or len(limit) < 2:
                    self._logger.info(f"获取轴 {ii} 限位失败，跳过")
                    continue
                self._logger.info(f"轴{ii} 原始限位返回值：{limit}")  # 看打印结果是 [正, 负]
                jog_axis = f"J{ii}"
                
                while rclpy.ok():
                    # 检查总耗时
                    if (time.perf_counter() - start_time) > TIMEOUT_LIMIT:
                        self._logger.info(f"start_joint_move 全局超时 ({TIMEOUT_LIMIT}s)！轴 {ii} 未能完成移动。")
                        is_timeout = True
                        break

                    # 实时获取当前位置
                    locj = robot.GetJointPos()
                    
                    curr_pos = locj[ii - 1]
                    pos_limit,neg_limit = limit[0], limit[1]

                    # 检查负限位触发 (当前位置 < 负限位 + 2度)
                    if curr_pos < neg_limit + 2:
                        self._logger.info(f"轴 {ii} 超负限位({curr_pos}), 正在正向移动")
                        robot.MoveAlong(jog_axis, 50)
                        time.sleep(1.0)
                        robot.MoveStopJog()
                    
                    # 检查正限位触发 (当前位置 > 正限位 - 2度)
                    elif curr_pos > pos_limit - 2:
                        self._logger.info(f"轴 {ii} 超正限位({curr_pos}), 正在负向移动")
                        robot.MoveAlong(jog_axis, -50)
                        time.sleep(1.0)
                        robot.MoveStopJog()
                    
                    else:
                        self._logger.info(f"轴 {ii} 在限位内 ({curr_pos})")
                        break

            # 3. 无论正常结束还是超时，都必须尝试切回 EMI 模式
            if is_timeout:
                self._logger.info("Jog 逻辑因超时中断，正在强制恢复 EMI 模式...")

            robot.SetJogMode(0, False)
            self._start_emi_mode(speed_pct=10)
            # 同步当前实际位置到目标，防止切回时突跳
            current_pos = robot.GetJointPos()
            current_angle = None
            if current_pos is not None:
                try:
                    # LocationJ → 列表（取前7轴）
                    joint_list = [current_pos[i] for i in range(7)]
                    current_angle = [p * self._d2r for p in joint_list]
                    with self._target_lock:
                        self._target_angles = current_angle.copy()
                except Exception as e:
                    self._logger.info(f"解析 LocationJ 失败：{e}")
            # 重新启动实时控制
            robot.EMIStart(2048, 1, 0.04, 0, 0)

            with self._status_mtx:
                self._set_mode(DriveMode.kServoJ)
            
            self._logger.info(f"OptArmDriver: JointMove {'超时结束' if is_timeout else '正常完成'}已切回 ServoJ.")
            return not is_timeout,current_angle if current_angle else None

        except Exception as e:
            self._logger.info(f"start_joint_move 异常: {e}")
            self._force_to_idle()
            return False,None

    """停止逻辑：利用 kStopping 确保清理彻底完成"""
    def stop(self) -> None:
        with self._status_mtx:
            if self._current_mode in [DriveMode.kIdle, DriveMode.kStopping]:
                return
            self._set_mode(DriveMode.kStopping)
            robot_to_clean = self._robot
            self._robot = None
            self.__init_success =False

        self._logger.info(f"OptArmDriver: Shutting down hardware...")
        self._threads_running.clear()
        self._gripper_command_event.set()

        # 锁外执行耗时释放操作
        try:
            if robot_to_clean:
                robot_to_clean.EMIEnd()
            self._ctrl.SetPowerEnable(False)
            self._ctrl.ResetRobots()
        except Exception as e:
            self._logger.info(f"Cleanup error: {e}")
        finally:
            with self._status_mtx:
                self._set_mode(DriveMode.kIdle)
                self._is_connected = False
            self._target_shm.close()
            self._logger.info("OptArmDriver: Fully Stopped.")

    def _force_to_idle(self):
        """内部重置：清理并强制回到 Idle"""
        self.stop() 

    def _send_loop(self) -> None:
        next_loop_time = time.perf_counter()
        gripper_counter = 0
        GRIPPER_CHECK_INTERVAL = 5  # 100Hz / 5 = 20Hz
        last_target = None  # 缓存上一次有效读取

        while self._threads_running.is_set():
            now = time.perf_counter()

            sleep_time = next_loop_time - now
            if sleep_time > 0:
                time.sleep(sleep_time)

            next_loop_time += self.__loop_period

            with self._status_mtx:
                if self._current_mode != DriveMode.kServoJ or not self.__init_success:
                    continue
                robot = self._robot

            # ── ServoJ 下发 (100Hz) ──
            # 优先从共享内存读取目标，读取失败时 hold 上次指令
            shm_data = self._target_shm.read()
            if shm_data is not None and len(shm_data) >= 8:
                target = list(shm_data[:7])
                last_target = target  # 更新缓存
                gripper_cmd_val = shm_data[7]
                if gripper_cmd_val >= 0:
                    new_status = gripper_cmd_val < 0.5
                    if new_status != self._gripper_status:
                        self.set_gripper_status(new_status)
            else:
                if last_target is not None:
                    target = last_target
                else:
                    self._logger.info("get shm angles is empty")
                    continue

            if len(target) >= 7 and robot is not None:
                try:
                    current_joints_deg = np.clip(np.array(target) * self._r2d, self._arm_min_deg, self._arm_max_deg)
                    cmd = [0.0] * 12
                    for i in range(7): cmd[i] = current_joints_deg[i]
                    robot.ServoJ(cmd, 0.0, 0.0, t=0.04, lookahead_time=self._lookahead_time, gain=self._gain)
                except Exception as exc:
                    self._logger.info(f"Failed to send angles: {exc}")

            # ── 夹爪控制检查 (20Hz, 非阻塞) ──
            gripper_counter += 1
            if gripper_counter >= GRIPPER_CHECK_INTERVAL:
                gripper_counter = 0
                if self._gripper_command_event.is_set():
                    self._gripper_command_event.clear()
                    with self._gripper_command_lock:
                        gripper_cmd = self._gripper_command
                        self._gripper_command = None
                    if gripper_cmd is not None and self._com_port:
                        try:
                            self._logger.info(f'[{self.side}] {"打开" if gripper_cmd else "关闭"}夹爪指令')
                            frame = self._hand.OpenHand() if gripper_cmd else self._hand.CloseHand()
                            self._ctrl.ComSend(self._com_port, frame.hex().upper())
                        except Exception as e:
                            self._logger.info(f"通信异常: {e}")

    def _connect_internal(self, ip: str) -> Tuple[bool, str]:
        try:
            self._logger.info(f"[{self.side}] Connecting to {ip}:2094...")
            self._ctrl.Connect(ip, 2094)
            if self._com_port:
                try: 
                    self._ctrl.ComOpen(self._com_port, self._com_type, self._baud, 8, 1, 0, True)
                except: 
                    pass
            self._ctrl.SetTime(self._get_current_time_str())
            self._ctrl.SetPowerEnable(True)
            self._robot = self._ctrl.AddRobot(1)
            self._start_emi_mode(speed_pct=10)
            self._robot.SetEMIFeedbackCallback(self._emi_callback)
            
            return True, ""
        except Exception as e: 
            self._logger.info(f"emi mode: {e}")
            return False, str(e)

    def _start_emi_mode(self,speed_pct):
        self._robot.SetSpeed(int(speed_pct))
        self._robot.SetProfile(Profile(50,0,50,50,0.1,0.1,-1)) # speed, speed2, accel, decel, accelRamp, decelRamp, inRange, type, time, blend_type, blend_value
        self._robot.SetFrameType(2)                            # Joint(1), World(2), Tool(3), UserFrame(4), Base(5)
        self._robot.SetTool(Tool(0,0,0,0,0,0))
        self._robot.SetUserFrame(UserFrame(0,0,0,0,0,0))
        emi_enable_state = self._ctrl.IDNRead("1203.1")
        if emi_enable_state == "1":
            self._robot.EMIEnd()
        self._robot.SetJogMode(0,False)

    def _start_background_threads(self):
        if self._threads_running.is_set(): return
        self._threads_running.set()
        self._send_thread = threading.Thread(target=self._send_loop, daemon=True)
        self._send_thread.start()

    def _emi_callback(self, data):
        if len(data.robot_joint_pos) >= 7:
            with self._state_lock:
                self._current_angles = [p * self._d2r for p in data.robot_joint_pos[:7]]
                self._robot_state = data.robot_state
                self._error_code = data.error_code
            self._state_event.set()

    def set_target_angles(self, angles: List[float]) -> None:
        if len(angles) == 7:
            with self._target_lock: 
                self._target_angles = angles.copy()

    def set_gripper_status(self, status: bool) -> None:
        with self._gripper_command_lock:
            self._gripper_command = status
            self._gripper_status = status
        self._gripper_command_event.set()

    def get_robot_info(self) -> dict:
        with self._state_lock:
            angles_deg = [a * self._r2d for a in self._current_angles]
            error_code = self._error_code
            robot_state = self._robot_state
        return {
            "error_code": error_code,
            "robot_state": robot_state,
            "joint_angles_deg": angles_deg,
        }

    def get_current_joint(self):
        with self._state_lock:
            return list(self._current_angles)

    def get_full_state(self) -> List[float]:
        with self._state_lock:
            joints = self._current_angles[:]
        if len(joints) < 7: joints += [0.0] * (7 - len(joints))
        return joints[:7] + [1.0 if self._gripper_status else 0.0]

    def set_init_success(self, success: bool, angles: List[float]) -> None:
        if angles is None:
            with self._target_lock:
                self.__init_success = success
            return
        try:
            if not len(angles) == 7:
                self._logger.info("arm joint not equal 7 set success failed")
                return
            if success:
                with self._target_lock:
                    self._target_angles = list(angles.copy())  
                    self.__init_success = success
            else:
                with self._target_lock:
                    self.__init_success = False
        except Exception as e:
            self._logger.info(f"set_init_success failed: {e}")
            with self._target_lock:
                self.__init_success = False
