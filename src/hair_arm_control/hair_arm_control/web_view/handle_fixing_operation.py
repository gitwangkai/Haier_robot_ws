#!/usr/bin/env python3
import logging
import math
import os
import queue
import subprocess
import threading
import time
from dataclasses import dataclass
from typing import Dict, List, Optional, Tuple

import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist
from rclpy.node import Node

from hair_arm_control.pico.pico_reader import PicoReader
from hair_arm_control.opt.hand_agreement import HandAgreement
try:
    from PallasSDK import Controller, LocationJ,ComPort
    _PALLAS_AVAILABLE = True
except Exception as _pallas_err:
    Controller = None 
    LocationJ  = None
    ComPort = None
    _PALLAS_AVAILABLE = False

# ---------------------------------------------------------------------------
# 仿真模拟类
# ---------------------------------------------------------------------------

class SimulatedRobot:
    """模拟 PallasSDK Robot 对象，用于仿真测试"""
    
    def __init__(self, robot_id: int):
        self.robot_id = robot_id
        self.frame_type = 0
        self.speed = 50
        self.jog_mode = (0, False)
        self.current_joint_angles = [0.0] * 7
        self.is_moving = False
        print(f"[仿真] 创建模拟机械臂 #{robot_id}")
    
    def set_frame_type(self, frame_type: int):
        """设置坐标系类型"""
        self.frame_type = frame_type
    
    def set_speed(self, speed: int):
        """设置运动速度 (0-100)"""
        self.speed = max(0, min(100, speed))
    
    def set_jog_mode(self, mode: int, enable: bool):
        """设置点动模式"""
        self.jog_mode = (mode, enable)
    
    def move_j(self, location_j):
        """关节运动到目标位置"""
        if hasattr(location_j, '__iter__'):
            # LocationJ 对象或列表
            if hasattr(location_j, 'J1'):
                # LocationJ 对象
                angles = [
                    location_j.J1, location_j.J2, location_j.J3,
                    location_j.J4, location_j.J5, location_j.J6, location_j.J7
                ]
            else:
                # 列表或元组
                angles = list(location_j)
        else:
            angles = [0.0] * 7
        
        self.current_joint_angles = angles
        self.is_moving = True
        # 模拟运动时间
        time.sleep(1)
        self.is_moving = False
    
    def abort(self):
        """中止当前运动"""
        self.is_moving = False


class SimulatedController:
    """模拟 PallasSDK Controller 对象，用于仿真测试"""
    
    def __init__(self):
        self.connected = False
        self.power_enabled = False
        self.robots = {}
        self.ip_address = None
    
    def connect(self, ip: str):
        """连接到控制器"""
        self.ip_address = ip
        self.connected = True
    
    def is_connected(self) -> bool:
        """检查连接状态"""
        return self.connected
    
    def set_power_enable(self, enable: bool):
        """设置电源使能"""
        self.power_enabled = enable
    
    def add_robot(self, robot_id: int) -> SimulatedRobot:
        """添加机械臂"""
        robot = SimulatedRobot(robot_id)
        self.robots[robot_id] = robot
        return robot
    
    def disconnect(self):
        """断开连接"""
        self.connected = False
    
    def reset_robots(self):
        """重置所有机械臂"""
        self.robots.clear()


class SimulatedLocationJ:
    """模拟 LocationJ 类"""
    
    def __init__(self, j1=0, j2=0, j3=0, j4=0, j5=0, j6=0, j7=0):
        self.J1 = j1
        self.J2 = j2
        self.J3 = j3
        self.J4 = j4
        self.J5 = j5
        self.J6 = j6
        self.J7 = j7


# ---------------------------------------------------------------------------
# 关节姿态 / Action Library  (PallasSDK)
# ---------------------------------------------------------------------------

@dataclass
class JointPose:
    """机械臂 7 轴姿态结构体（单位: 弧度）"""
    j1: float = 0.0
    j2: float = 0.0
    j3: float = 0.0
    j4: float = 0.0
    j5: float = 0.0
    j6: float = 0.0
    j7: float = 0.0
    _R2D: float = 180.0 / math.pi

    def to_list(self) -> List[float]:
        return [self.j1, self.j2, self.j3, self.j4, self.j5, self.j6, self.j7]

    def to_deg_list(self) -> List[float]:
        r = self._R2D
        return [
            self.j1 * r, self.j2 * r, self.j3 * r,
            self.j4 * r, self.j5 * r, self.j6 * r, self.j7 * r,
        ]


# ---------------------------------------------------------------------------
# 配置加载函数
# ---------------------------------------------------------------------------
def load_robot_config():
    """从 YAML 配置文件加载机器人动作库和参数"""
    try:
        pkg_share = get_package_share_directory('hair_arm_control')
        config_path = os.path.join(pkg_share, 'config', 'robot_actions.yaml')
        
        with open(config_path, 'r', encoding='utf-8') as f:
            config = yaml.safe_load(f)
        
        # 解析动作库
        action_library = {}
        for action_name, poses_data in config['actions'].items():
            poses = []
            for pose_dict in poses_data:
                pose = JointPose(
                    j1=pose_dict.get('j1', 0.0),
                    j2=pose_dict.get('j2', 0.0),
                    j3=pose_dict.get('j3', 0.0),
                    j4=pose_dict.get('j4', 0.0),
                    j5=pose_dict.get('j5', 0.0),
                    j6=pose_dict.get('j6', 0.0),
                    j7=pose_dict.get('j7', 0.0)
                )
                poses.append(pose)
            action_library[action_name] = poses
        
        # 提取参数
        chassis_config = config.get('chassis', {})
        pico_config = config.get('pico', {})
        
        return {
            'action_library': action_library,
            'max_linear_velocity': chassis_config.get('max_linear_velocity', 0.5),
            'max_angular_velocity': chassis_config.get('max_angular_velocity', 1.0),
            'max_linear_acceleration': chassis_config.get('max_linear_acceleration', 1.0),
            'max_angular_acceleration': chassis_config.get('max_angular_acceleration', 2.0),
            'chassis_control_period': chassis_config.get('control_period', 0.05),
            'default_pico_ip': pico_config.get('default_ip', '192.168.112.49'),
            'default_pico_port': pico_config.get('default_port', 12345),
            'simulation': config.get('simulation', False),
            'button_mapping': config.get('button_mapping', {})
        }
    except Exception as e:
        print(f"警告：加载配置文件失败: {e}，使用默认值")
        return {
            'action_library': {"HOME": [JointPose()]},
            'max_linear_velocity': 0.5,
            'max_angular_velocity': 1.0,
            'max_linear_acceleration': 1.0,
            'max_angular_acceleration': 2.0,
            'chassis_control_period': 0.05,
            'default_pico_ip': '192.168.112.49',
            'default_pico_port': 12345,
            'simulation': False
        }


# ---------------------------------------------------------------------------
# Node
# ---------------------------------------------------------------------------
class HandleFixingOperationNode(Node):
    """底盘控制 + Pico 手柄按键处理节点。"""

    def __init__(self) -> None:
        super().__init__('handle_fixing_operation')
        self._hand = HandAgreement()
        # ---- 加载配置文件 ----
        self.config = load_robot_config()
        self.action_library = self.config['action_library']
        self.max_linear_velocity = self.config['max_linear_velocity']
        self.max_angular_velocity = self.config['max_angular_velocity']
        self.max_linear_acceleration = self.config['max_linear_acceleration']
        self.max_angular_acceleration = self.config['max_angular_acceleration']
        
        # ---- ROS 参数 ----
        self.declare_parameter('pico_ip', self.config['default_pico_ip'])
        self.declare_parameter('pico_port', self.config['default_pico_port'])
        self.declare_parameter('chassis_control_period', self.config['chassis_control_period'])
        self.declare_parameter('robot_ip', '192.168.3.100')

        pico_ip   = str(self.get_parameter('pico_ip').value)
        pico_port = int(self.get_parameter('pico_port').value)
        self.chassis_control_period = float(
            self.get_parameter('chassis_control_period').value
        )
        self._robot_ip = str(self.get_parameter('robot_ip').value)
        self._simulation = self.config['simulation']
        # ---- 速度状态 ----
        self.current_linear_vel  = 0.0
        self.current_angular_vel = 0.0
        self.target_joy_x = 0.0   # 转向（左摇杆 X）
        self.target_joy_y = 0.0   # 前进（左摇杆 Y）

        # ---- 双臂初始化标志 ----
        self.left_arm_initialized  = False
        self.right_arm_initialized = False

        # ---- 系统运行标志 ----
        self._is_started = False

        # ---- 按键到动作的映射 ----
        # 由配置文件提供；如果未配置，则不执行任何默认动作
        self.button_mapping = self.config.get('button_mapping', {}) or {}

        # ---- 按键记录 ----
        self._last_buttons: Dict = {}
        self._last_right_trig = 0.0
        self._last_left_trig  = 0.0
        self._right_gripper_is_closed = False

        # ---- PallasSDK 机械臂状态 ----
        self._ctrl: Optional[object]  = None
        self._robot: Optional[object] = None
        self._robot_speed: int = 50  # 机械臂运动速度 (0-100)
        self.stop_current_action: bool = False        # 中断当前动作序列标志
        self._last_joint_deg: List[float] = [0.0] * 7  # 最后下发的关节角度(度)
        self._action_lock = threading.Lock()            # 防止并发执行动作序列
        
        # ---- 动作执行状态跟踪 ----
        self._current_action_name: Optional[str] = None    # 当前执行的动作名称
        self._current_action_total_poses: int = 0          # 当前动作总点位数
        self._current_action_pose_index: int = 0           # 当前执行到第几个点位
        self._current_action_loop: int = 0                 # 当前循环轮次
        self._current_action_total_loops: int = 1          # 总循环次数
        self._queued_actions: List[str] = []               # 队列中等待的动作名称列表
        self._queue_lock = threading.Lock()                # 保护队列状态的锁

        # ---- Pico 读取器 ----
        self.pico = PicoReader(ip_address=pico_ip, port=pico_port)

        # ---- 发布者 ----
        self.cmdvel_pub = self.create_publisher(Twist, '/cmd_vel', 10)

        # ---- 定时器（延迟创建，在 start() 时启动）----
        self.chassis_timer: Optional[object] = None
        self._btn_poll_timer: Optional[object] = None

        # ---- 按键异步工作线程 ----
        self._btn_queue: queue.Queue = queue.Queue()
        self._btn_worker_thread = threading.Thread(
            target=self._button_worker, daemon=True
        )
        self._btn_worker_thread.start()

        self.get_logger().info(
            f'HandleFixingOperationNode 已初始化  pico={pico_ip}:{pico_port}'
        )
        from hair_arm_control.version.version import __version__, __build_time__
        self.get_logger().info(f"Version: {__version__} Build Time: {__build_time__}")
        # ---- Web 控制接口 ----
        self._web_thread: Optional[threading.Thread] = None
        self._start_web_interface()

    # ====================================================================
    # 底盘控制定时器回调
    # ====================================================================
    def chassis_control_callback(self) -> None:
        """定时发布底盘速度指令，带加速度限幅。"""
        if self.left_arm_initialized and self.right_arm_initialized:
            target_linear_vel  =  self.target_joy_y * self.max_linear_velocity
            target_angular_vel = -self.target_joy_x * self.max_angular_velocity

            max_linear_change  = self.max_linear_acceleration  * self.chassis_control_period
            max_angular_change = self.max_angular_acceleration * self.chassis_control_period

            linear_diff  = np.clip(
                target_linear_vel  - self.current_linear_vel,
                -max_linear_change,  max_linear_change
            )
            angular_diff = np.clip(
                target_angular_vel - self.current_angular_vel,
                -max_angular_change, max_angular_change
            )
            self.current_linear_vel  += linear_diff
            self.current_angular_vel += angular_diff

            if (
                abs(self.target_joy_x) > 1e-3
                or abs(self.target_joy_y) > 1e-3
                or abs(self.current_linear_vel)  > 1e-3
                or abs(self.current_angular_vel) > 1e-3
            ):
                twist = Twist()
                twist.linear.x  = self.current_linear_vel
                twist.angular.z = self.current_angular_vel
                self.cmdvel_pub.publish(twist)

        else:
            # 双臂未初始化 → 停车并锁定
            if self.current_linear_vel != 0.0 or self.current_angular_vel != 0.0:
                self.cmdvel_pub.publish(Twist())
                self.current_linear_vel  = 0.0
                self.current_angular_vel = 0.0

    # ====================================================================
    # Pico 按键轮询定时器回调
    # ====================================================================
    def _button_poll_callback(self) -> None:
        """轮询 Pico 手柄数据，更新摇杆值并检测按键边沿。"""
        _transforms, buttons = self.pico.get_transformations_and_buttons()

        if not buttons:
            return

        # 左摇杆 → 底盘控制
        left_js: Tuple[float, float] = buttons.get('rightJS', (0.0, 0.0))
        self.target_joy_x = float(left_js[0])   # X 轴 → 转向
        self.target_joy_y = float(left_js[1])   # Y 轴 → 前进


        if self._last_buttons:
            for key in ('A', 'B', 'X', 'Y'):
                old_val = self._last_buttons.get(key, False)
                new_val = buttons.get(key, False)
                if not old_val and new_val:   # 上升沿
                    # 其他按键：检查是否有动作在执行
                    if self._action_lock.locked():
                        self.get_logger().info(f'[手柄] {key} 按键被忽略：动作正在执行中')
                        continue  # 忽略这次按键
                    # 放入队列处理
                    self._btn_queue.put((f'{key}_press', {}))


            right_trig = float(buttons.get('rightTrig', 0.0))
            # --- 检测【按下】瞬间 (从松开状态 变成 深度按下状态) ---
            if right_trig > 0.9 and self._last_right_trig <= 0.9:
                if self._action_lock.locked():
                    self.get_logger().info('[手柄] 动作执行中，忽略指令')
                else:
                    self._right_gripper_is_closed = not self._right_gripper_is_closed
                   
                    if self._right_gripper_is_closed:
                        self._btn_queue.put(('right_gripper_close', {}))
                    else:
                        self._btn_queue.put(('right_gripper_open', {}))

            # --- 检测【松开】动作 ---
            elif right_trig < 0.1 and self._last_right_trig >= 0.1:
                pass 

            # 必须更新上一帧数值，确保下次能对比出“按下”的瞬间
            self._last_right_trig = right_trig

            # ---- 左扳机：触发WAVE_HAND序列（边沿检测）----
            left_trig = float(buttons.get('leftTrig', 0.0))
            if left_trig > 0.9 and self._last_left_trig <= 0.9:
                # 左扳机：检查是否有动作在执行
                if self._action_lock.locked():
                    self.get_logger().info('[手柄] 左扳机被忽略：动作正在执行中')
                else:
                    self._btn_queue.put(('left_trig_down', {}))
            elif left_trig < 0.1 and self._last_left_trig >= 0.1:
                self._btn_queue.put(('left_trig_up', {}))
            self._last_left_trig = left_trig

        self._last_buttons = dict(buttons)

    # ====================================================================
    # 按键异步处理线程
    # ====================================================================
    def _button_worker(self) -> None:
        """在独立线程中串行执行按键动作，避免阻塞 ROS spin 线程。"""
        while True:
            item = self._btn_queue.get()  # 阻塞等待，线程安全
            if item is None:
                break
            action, data = item
            try:
                self._dispatch_button_action(action, data)
            except Exception as exc:
                import traceback
                self.get_logger().info(f'按键动作执行异常 [{action}]: {exc}')
                self.get_logger().info(traceback.format_exc())

    def _dispatch_button_action(self, action: str, data: dict) -> None:
        """按键事件分发。"""
        self.get_logger().info(f'[按键] {action}')

        # 处理手动执行的动作
        if action.startswith('manual_action_'):
            action_name = action.replace('manual_action_', '')
            repeat_times = data.get('repeat_times', 1)
            source = data.get('source', 'unknown')
            
            # 从队列跟踪中移除
            with self._queue_lock:
                if action_name in self._queued_actions:
                    self._queued_actions.remove(action_name)
            
            self.get_logger().info(f'🎬 [{source.upper()}] 执行动作: {action_name}, 循环次数: {repeat_times}')
            self.run_sequence(action_name, repeat_times=repeat_times)
            return

        if action in ('A_press', 'B_press', 'X_press', 'Y_press'):
            btn = action.split('_')[0]
            self._handle_button_press(btn)

        elif action == 'right_gripper_close':
            self._on_gripper_control(True)
        elif action  == 'right_gripper_open':
            self._on_gripper_control(False  )
        elif action == 'left_trig_down':
            # 左扳机按下：执行 WAVE_HAND 序列（长时间操作，需要锁）
            self.get_logger().info('🦾 [左扳机] 执行 WAVE_HAND 序列...')
            self._clear_web_tasks()  # 清空Web任务
            self.run_sequence('WAVE_HAND', repeat_times=1)

        elif action == 'left_trig_up':
            # 左扳机松开：无操作（序列已完成或被中断）
            pass

        else:
            self.get_logger().info(f'未处理的按键事件: {action}')

    def _handle_button_press(self, button: str) -> None:
        """Execute the action mapped to a physical button.

        Supported mapping values:
        - action name present in `action_library` (will call `run_sequence`)
        - 'STOP' (will set `stop_current_action`)
        If no mapping is present, fallback to defaults.
        """
        mapped = self.button_mapping.get(button)
        if not mapped:
            # No mapping configured for this button — ignore
            self.get_logger().info(f'[手柄] 未配置按键映射: {button}，忽略按键')
            return

        self.get_logger().info(f'[手柄] 按键 {button} 触发配置动作: {mapped}')

        if mapped == 'STOP':
            self.get_logger().info(f'⏹️ [{button}] 中断当前序列 (mapped STOP)')
            self.stop_current_action = True
            return

        # Otherwise treat mapping as an action name from the action library
        if isinstance(mapped, str):
            self._clear_web_tasks()
            if mapped not in self.action_library:
                self.get_logger().info(f'映射的动作未找到: {mapped}')
                try:
                    from hair_arm_control.web_view.web_control_interface import log_action
                    log_action(f'映射的动作未找到: {mapped}', 'warning')
                except Exception:
                    pass
                return
            self.get_logger().info(f'🎬 [{button}] 执行动作: {mapped}')
            self.run_sequence(mapped, repeat_times=1)
            return

        self.get_logger().info(f'按键映射类型不支持: {button} -> {mapped}')

    # ====================================================================
    # Start / Stop — 程序控制
    # ====================================================================
    def start(self) -> None:
        """启动控制程序：连接 PallasSDK 机械臂，启动 Pico,解锁底盘。"""
        if self._is_started:
            self.get_logger().info('已在运行中，忽略 Start 请求')
            return

        self.get_logger().info('▶ START: 启动控制程序...')

        # ---- 连接机械臂（真实或仿真）----
        if self._simulation:
            # 仿真模式：使用模拟对象
            self.get_logger().info('🎮 仿真模式：使用模拟机械臂')
            try:
                self._ctrl = SimulatedController()
                self._ctrl.connect(self._robot_ip)
                self._ctrl.set_power_enable(True)
                self._robot = self._ctrl.add_robot(1)
                self._robot.set_frame_type(1)
                self._robot.set_speed(self._robot_speed)
                self._robot.set_jog_mode(0, False)
                self.get_logger().info(
                    f'🤖 [仿真] 模拟机械臂已连接 {self._robot_ip}'
                    f'  IsConnected={self._ctrl.is_connected()}'
                )
            except Exception as exc:
                self.get_logger().info(f'仿真机械臂初始化失败: {exc}')
                self._ctrl  = None
                self._robot = None
        else:   
            if _PALLAS_AVAILABLE:
                try:
                    self._ctrl = Controller()
                    self._ctrl.connect(self._robot_ip)
                    self._ctrl.set_power_enable(True)
                    self._robot = self._ctrl.add_robot(1)
                    self._robot.set_frame_type(1)
                    self._robot.set_speed(self._robot_speed)
                    self._robot.set_jog_mode(0, False)
                    self.get_logger().info(
                        f'🤖 机械臂已连接 {self._robot_ip}'
                        f'  IsConnected={self._ctrl.is_connected()}'
                    )
                    self.__open_hand_comport()
                except Exception as exc:
                    self.get_logger().info(f'机械臂连接失败: {exc}')
                    self._ctrl  = None
                    self._robot = None
            else:
                self.get_logger().info('PallasSDK 不可用，跳过机械臂连接')

        # ---- 启动 Pico 读取器 ----
        self.pico.start()

        # ---- 启动定时器 ----
        if self.chassis_timer is None:
            self.chassis_timer = self.create_timer(
                self.chassis_control_period, self.chassis_control_callback
            )
        if self._btn_poll_timer is None:
            self._btn_poll_timer = self.create_timer(0.05, self._button_poll_callback)

        self.stop_current_action = False
        self.left_arm_initialized  = True
        self.right_arm_initialized = True
        self._is_started = True
        self.get_logger().info('✅ 控制程序已启动，底盘已解锁')

    def stop(self) -> None:
        """停止控制程序：中断序列，锁定底盘，断开机械臂。"""
        if not self._is_started:
            self.get_logger().info('未在运行中，忽略 Stop 请求')
            return

        self.get_logger().info('⏹ STOP: 停止控制程序...')

        # 立即中断正在运行的动作序列
        self.stop_current_action = True

        # 立即发布零速度
        self.cmdvel_pub.publish(Twist())
        self.current_linear_vel  = 0.0
        self.current_angular_vel = 0.0
        self.target_joy_x = 0.0
        self.target_joy_y = 0.0

        # 锁定底盘
        self.left_arm_initialized  = False
        self.right_arm_initialized = False
        self._is_started = False

        # ---- 停止定时器 ----
        if self.chassis_timer is not None:
            self.chassis_timer.cancel()
            self.chassis_timer = None
        if self._btn_poll_timer is not None:
            self._btn_poll_timer.cancel()
            self._btn_poll_timer = None

        # ---- 断开机械臂（真实或仿真）----
        if self._ctrl is not None:
            try:
                if self._robot is not None:
                    self._robot.abort()
                self._ctrl.set_power_enable(False)
                self._ctrl.disconnect()
                self._ctrl.reset_robots()
                self.__close_hand_comport()
            except Exception as exc:
                self.get_logger().info(f'断开机械臂时异常: {exc}')
            finally:
                self._ctrl  = None
                self._robot = None

        self.pico.stop()
        self.get_logger().info('🔒 控制程序已停止，底盘已锁定')

    # ====================================================================
    # Web 控制接口
    # ====================================================================
    def _start_web_interface(self) -> None:
        """在独立线程中启动 Web 控制接口。"""
        # 屏蔽 Werkzeug 的 HTTP 请求日志（只显示 WARNING 及以上级别）
        logging.getLogger('werkzeug').setLevel(logging.WARNING)
        try:
            from hair_arm_control.web_view.web_control_interface import set_control_node, start_web_server
            
            # 设置控制节点引用
            set_control_node(self)
            
            # 在独立线程中启动 Web 服务器
            self._web_thread = threading.Thread(
                target=start_web_server,
                args=('0.0.0.0', 8082),
                daemon=True
            )
            self._web_thread.start()
            
            self.get_logger().info('🌐 Web 控制接口已启动: http://localhost:8082')
        except ImportError as e:
            err_msg = str(e)
            if '_request_ctx_stack' in err_msg:
                self.get_logger().info(
                    f'Web 控制接口加载失败: Flask 版本不兼容 ({err_msg})。'
                    f'请升级 flask-socketio: pip install --upgrade flask-socketio'
                )
            else:
                self.get_logger().info(f'Web 控制接口加载失败（缺少依赖）: {e}')
        except Exception as e:
            self.get_logger().info(f'Web 控制接口启动失败: {e}')

    # ====================================================================
    # 动作序列执行 (PallasSDK)
    # ====================================================================
    def run_sequence(self, name: str, repeat_times: int = 1) -> None:
        """在 _btn_worker 线程中执行预定义动作序列。

        Parameters
        ----------
        name         : action_library 中的序列名称。
        repeat_times : 循环次数,0 = 无限循环（直到 stop_current_action 置位）。
        """
        if self._robot is None:
            error_msg = f'机械臂未就绪，跳过序列 [{name}]'
            self.get_logger().info(error_msg)
            # 发送错误信息到Web界面
            from hair_arm_control.web_view.web_control_interface import log_action
            log_action(error_msg, 'warning')
            return

        poses = self.action_library.get(name)
        if not poses:
            error_msg = f'未知动作序列: {name}'
            self.get_logger().info(error_msg)
            # 发送错误信息到Web界面
            from hair_arm_control.web_view.web_control_interface import log_action
            log_action(error_msg, 'error')
            return

        # 尝试获取锁；若上一个序列仍在执行则直接放弃（不排队）
        if not self._action_lock.acquire(blocking=False):
            warning_msg = f'序列 [{name}] 请求被忽略：已有序列正在执行'
            self.get_logger().info(warning_msg)
            # 发送警告信息到Web界面
            from hair_arm_control.web_view.web_control_interface import log_action
            log_action(warning_msg, 'warning')
            return

        self.stop_current_action = False
        
        # 更新执行状态
        self._current_action_name = name
        self._current_action_total_poses = len(poses)
        self._current_action_total_loops = repeat_times if repeat_times > 0 else 0  # 0表示无限循环
        
        loop_count = 0
        try:
            while not self.stop_current_action:
                loop_count += 1
                self._current_action_loop = loop_count
                
                if repeat_times > 0 and loop_count > repeat_times:
                    break
                self.get_logger().info(
                    f'>> 序列: {name}  轮次: '
                    f'{loop_count}/{"∞" if repeat_times == 0 else repeat_times}'
                )
                for idx, pose in enumerate(poses):
                    if self.stop_current_action:
                        self.get_logger().info(f'  ⏸️ 序列 [{name}] 被中断于点位 {idx + 1}/{len(poses)}')
                        break
                    
                    # 更新当前点位索引
                    self._current_action_pose_index = idx + 1
                    
                    try:
                        deg_list = pose.to_deg_list()
                        
                        # 根据模式选择 LocationJ 类
                        if self._simulation:
                            location = SimulatedLocationJ(*deg_list)
                        else:
                            location = LocationJ(*deg_list)
                        
                        self._robot.move_j(location)
                        self._last_joint_deg = deg_list
                        self.get_logger().info(
                            f'  ✓ 点位 {idx + 1}/{len(poses)}'
                        )
                    except Exception as exc:
                        error_msg = f'点位 {idx + 1} 执行失败: {exc}'
                        self.get_logger().info(f'  ✗ {error_msg}')
                        # 发送错误信息到Web界面
                        from hair_arm_control.web_view.web_control_interface import log_action
                        log_action(f'❌ {name} - {error_msg}', 'error')
                    
                    # 每个点位后检查中断标志，立即响应
                    if self.stop_current_action:
                        self.get_logger().info(f'  ⏸️ 序列 [{name}] 被中断')
                        break
                    if name in ("SHAKE") and self._current_action_pose_index == (len(poses) -1):
                        count = 6
                        while not self.stop_current_action and rclpy.ok():
                            time.sleep(0.5)
                            count -= 1
                            if count <= 0:
                                break
                    time.sleep(0.1)
            self.get_logger().info(f'>> 序列 [{name}] 执行完成。')
        finally:
            # 清除执行状态
            self._current_action_name = None
            self._current_action_total_poses = 0
            self._current_action_pose_index = 0
            self._current_action_loop = 0
            self._current_action_total_loops = 1
            self._action_lock.release()

    # ====================================================================
    # 工具方法
    # ====================================================================
    def get_available_actions(self) -> List[str]:
        """获取可用的动作名称列表"""
        return list(self.action_library.keys())
    
    def get_action_info(self, action_name: str) -> Optional[Dict]:
        """获取动作的详细信息"""
        if action_name not in self.action_library:
            return None
        poses = self.action_library[action_name]
        return {
            'name': action_name,
            'pose_count': len(poses),
            'joint_count': 7  # 7轴机械臂
        }
    
    def get_action_execution_status(self) -> Dict:
        """获取当前动作执行状态"""
        with self._queue_lock:
            queued = list(self._queued_actions)
        
        return {
            'is_executing': self._action_lock.locked(),
            'action_name': self._current_action_name,
            'total_poses': self._current_action_total_poses,
            'current_pose': self._current_action_pose_index,
            'current_loop': self._current_action_loop,
            'total_loops': self._current_action_total_loops,
            'queued_actions': queued,  # 队列中等待的动作列表
            'queue_length': len(queued)
        }
    
    def execute_action(self, action_name: str, repeat_times: int = 1, source: str = 'web') -> bool:
        """手动执行指定动作（只保留最新任务，清空旧任务）
        
        Args:
            action_name: 动作名称
            repeat_times: 重复次数
            source: 来源标识 ('web' 或 'gamepad')
        
        Returns:
            bool: 成功排队执行返回True,否则返回False
        """
        if action_name not in self.action_library:
            self.get_logger().info(f'未知动作: {action_name}')
            return False
        
        # 防抖：如果已有动作在执行，拒绝新请求
        if self._action_lock.locked():
            self.get_logger().info(f'动作 [{action_name}] 请求被忽略：已有动作正在执行')
            return False
        
        # 清空旧的队列任务，只保留最新的
        cleared_count = 0
        with self._queue_lock:
            # 清空队列跟踪
            cleared_count = len(self._queued_actions)
            self._queued_actions.clear()
            # 添加新任务
            self._queued_actions.append(action_name)
        
        # 清空按键队列中的旧任务
        temp_tasks = []
        while True:
            try:
                old_item = self._btn_queue.get_nowait()
                action, data = old_item
                # 保留非动作任务（如按键事件）
                if not action.startswith('manual_action_'):
                    temp_tasks.append(old_item)
            except queue.Empty:
                break
        
        # 将非动作任务放回
        for item in temp_tasks:
            self._btn_queue.put(item)
        
        if cleared_count > 0:
            self.get_logger().info(f'🗑️ 已清空 {cleared_count} 个旧任务，只保留最新: {action_name}')
        
        # 将新动作添加到按键队列（带来源标记）
        self._btn_queue.put((f'manual_action_{action_name}', {
            'repeat_times': repeat_times,
            'source': source
        }))
        return True
    
    # ====================================================================
    # 内部辅助方法
    # ====================================================================
    def _clear_web_tasks(self) -> None:
        """清空队列中Web发起的任务(手柄优先)"""
        cleared_count = 0
        # 创建临时列表存储非Web任务
        non_web_tasks = []
        
        # 清空队列并过滤
        while True:
            try:
                item = self._btn_queue.get_nowait()
                action, data = item
                # 保留手柄任务（没有source或source不是web的）
                if not action.startswith('manual_action_') or data.get('source') != 'web':
                    non_web_tasks.append(item)
                else:
                    cleared_count += 1
                    # 从队列跟踪中移除
                    action_name = action.replace('manual_action_', '')
                    with self._queue_lock:
                        if action_name in self._queued_actions:
                            self._queued_actions.remove(action_name)
            except queue.Empty:
                break
        
        # 将非Web任务放回队列
        for item in non_web_tasks:
            self._btn_queue.put(item)
        
        if cleared_count > 0:
            self.get_logger().info(f'🎮 手柄操作：已清空 {cleared_count} 个Web排队任务')
    
    # ====================================================================
    # Web接口线程安全方法
    # ====================================================================
    def request_stop_action(self) -> None:
        """请求停止当前动作（线程安全）"""
        self.stop_current_action = True
        
        # 清空队列跟踪
        with self._queue_lock:
            self._queued_actions.clear()
        
        while True:
            try:
                self._btn_queue.get_nowait()
            except queue.Empty:
                break
    
    def get_pico_ip(self) -> str:
        """获取Pico IP地址（线程安全）"""
        return self.pico._ip_address
    
    def set_pico_ip(self, ip: str) -> None:
        """设置Pico IP地址（线程安全）"""
        self.pico._ip_address = ip
    
    def get_robot_ip(self) -> str:
        """获取机械臂IP地址（线程安全）"""
        return self._robot_ip
    
    def get_robot_speed(self) -> int:
        """获取机械臂速度（线程安全）"""
        return self._robot_speed
    
    def set_robot_speed(self, speed: int) -> bool:
        """设置机械臂速度（线程安全）
        
        Returns:
            bool: 成功返回True，失败返回False
        """
        try:
            speed = max(0, min(100, int(speed)))
            self._robot_speed = speed
            
            # 如果机械臂已连接，立即生效
            if self._robot is not None:
                self._robot.set_speed(speed)
            
            return True
        except Exception as e:
            self.get_logger().info(f'设置速度失败: {e}')
            return False
    
    def update_robot_config(self, new_ip: str, new_speed: int, is_started: bool) -> Dict:
        """更新机械臂配置（线程安全）
        
        规则：
        - IP修改:必须系统停止状态
        - 速度修改:系统启动后，只要没有执行动作就可以修改；系统停止时也可以保存
        
        Args:
            new_ip: 新的IP地址
            new_speed: 新的速度(0-100)
            is_started: 系统是否已启动
            
        Returns:
            dict: {
                'success': bool,
                'message': str,
                'ip_updated': bool,
                'speed_updated': bool,
                'speed_applied': bool
            }
        """
        result = {
            'success': True,
            'message': '',
            'ip_updated': False,
            'speed_updated': False,
            'speed_applied': False
        }
        
        # 检查变化
        ip_changed = (self._robot_ip != new_ip)
        speed_changed = (self._robot_speed != int(new_speed))
        
        # 规则1：IP修改必须在系统停止状态
        if ip_changed and is_started:
            result['success'] = False
            result['message'] = '请先停止系统再修改机械臂IP'
            return result
        
        # 规则2：速度修改要求
        if speed_changed:
            if is_started:
                # 系统启动后：检查是否有动作正在执行
                if self.is_action_executing():
                    result['success'] = False
                    result['message'] = '动作执行中，请等待完成后再修改速度'
                    return result
                
                # 没有动作执行，且机械臂已连接，立即生效
                if self._robot is not None:
                    try:
                        self._robot.set_speed(int(new_speed))
                        self._robot_speed = int(new_speed)
                        result['speed_updated'] = True
                        result['speed_applied'] = True
                    except Exception as e:
                        result['success'] = False
                        result['message'] = f'更新速度失败: {e}'
                        return result
                else:
                    # 机械臂未连接，仅保存配置
                    self._robot_speed = int(new_speed)
                    result['speed_updated'] = True
                    result['speed_applied'] = False
            else:
                # 系统停止状态：仅保存配置，下次启动时生效
                self._robot_speed = int(new_speed)
                result['speed_updated'] = True
                result['speed_applied'] = False
        
        # 更新IP（仅在停止状态且IP变化时）
        if ip_changed:
            self._robot_ip = new_ip
            result['ip_updated'] = True
        
        return result
    
    def is_action_executing(self) -> bool:
        """检查是否有动作正在执行（线程安全)"""
        return self._action_lock.locked()
    
    def get_pico_running_status(self) -> bool:
        """获取Pico运行状态(线程安全)"""
        return self.pico.is_connected()
    
    def is_robot_connected(self) -> bool:
        """检查机械臂是否已连接(线程安全)"""
        return self._robot is not None and self._ctrl is not None and self._ctrl.is_connected()
    
    def __open_hand_comport(self) -> None:
        """初始化手部通信(如果需要）"""
        if _PALLAS_AVAILABLE and self._ctrl is not None and self._simulation == False:
            try:
                self._ctrl.com_open("com2", ComPort.Com_485, 115200, 8, 1, 0, True)
                time.sleep(0.1)
                self._on_gripper_control(False)
                time.sleep(0.1)
                self._on_gripper_control(False)
            except Exception as ex:
                self.get_logger().info(f"Failed to open com port ex:{ex}")
    def __close_hand_comport(self) -> None:
        """关闭手部通信（如果需要）"""
        if _PALLAS_AVAILABLE and self._ctrl is not None and self._simulation == False:
            try:
                self._ctrl.com_close("com2")
            except Exception as ex:
                self.get_logger().info(f"Failed to close com port ex:{ex}")

    def _on_gripper_control(self, gripper: bool) -> None:
        if self._ctrl is None:
            self.get_logger().info('机械臂未就绪，跳过夹爪指令')
            return
        self.get_logger().info(f'{"关闭" if gripper else "打开"}夹爪指令')
        frame = None
        if gripper:
            frame = self._hand.CloseHand()
        else:
            frame = self._hand.OpenHand()
        self._send_frame_command(frame)

    def _on_gripper_hand(self):
        if self._ctrl is None:
            self.get_logger().info('机械臂未就绪，跳过夹爪指令')
            return
        frame = self._hand.HandShake()
        self._send_frame_command(frame)

    def _send_frame_command(self, frame: bytearray) -> None:
        try:
            hex_str = frame.hex().upper()
            self._ctrl.com_send("com2", hex_str)
            # recv = self._ctrl.ComReceive(self.port_name, 1000)
        except Exception as e:
            self.get_logger().info(f"通信异常: {e}")

    # ====================================================================
    # 节点销毁
    # ====================================================================
    def destroy_node(self) -> None:
        # 中断正在运行的动作序列
        self.stop_current_action = True
        # 停止前先发零速
        try:
            self.cmdvel_pub.publish(Twist())
        except Exception:
            pass
        # ---- 安全断开 PallasSDK 机械臂 ----
        if self._ctrl is not None:
            try:
                if self._robot is not None:
                    self._robot.abort()
                self._ctrl.set_power_enable(False)
                self._ctrl.disconnect()
                self._ctrl.reset_robots()
                self.__close_hand_comport()
            except Exception:
                pass
            finally:
                self._ctrl  = None
                self._robot = None
        self.pico.stop()
        # 通知工作线程退出
        self._btn_queue.put(None)
        if hasattr(self, '_btn_worker_thread'):
            self._btn_worker_thread.join(timeout=2)


# ---------------------------------------------------------------------------
# Entry point
# ---------------------------------------------------------------------------
def main(args=None) -> None:
    rclpy.init(args=args)
    node = HandleFixingOperationNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.stop()
        except Exception:
            pass
        node.destroy_node()


if __name__ == '__main__':
    main()
