import threading
import time
import random
from typing import List, Optional, Callable

# --- 模拟枚举与结构体 ---
class ComPort:
    Com_232 = 0
    Com_485 = 1

class Profile:
    def __init__(self, *args): pass

class Tool:
    def __init__(self, *args): pass

class UserFrame:
    def __init__(self, *args): pass

class EMIData:
    def __init__(self, joints: List[float]):
        self.robot_joint_pos = joints
        self.error_code = 0
        self.robot_state = 0

# --- Mock Robot 类 ---
class Robot:
    def __init__(self, robot_id: int):
        self.id = robot_id
        # 初始化 7 个轴的角度 (单位：度)
        self._joints = [0.0] * 7
        self._is_emi_running = False
        self._emi_callback: Optional[Callable] = None
        self._jog_mode = False
        self._speed = 10
        
        # 模拟限位
        self._limits = [
            [-64.97, 194.92], [0.0, 104.96], [-49.96, 49.96], 
            [0.0, 89.95], [-84.96, 84.96], [-29.96, 29.96], [-6.99, 6.99]
        ]

        # 启动背景线程模拟硬件反馈
        self._stop_event = threading.Event()
        self._thread = threading.Thread(target=self._hardware_loop, daemon=True)
        self._thread.start()

    def _hardware_loop(self):
        """模拟硬件内部插补和反馈循环"""
        while not self._stop_event.is_set():

            if self._emi_callback:
                noisy_joints = [j + random.uniform(-0.001, 0.001) for j in self._joints]
                self._emi_callback(EMIData(noisy_joints))
            
            if self._jog_mode:
                pass 
                
            time.sleep(0.01) # 100Hz 反馈

    def EMIStart(self, *args): self._is_emi_running = True
    def EMIEnd(self): self._is_emi_running = False
    def EMIEnable(self, enable: bool): self._is_emi_running = enable
    def SetEMIFeedbackCallback(self, cb): self._emi_callback = cb
    def SetSpeed(self, speed): self._speed = speed
    def SetFrameType(self, frame_type): pass
    def SetTool(self, tool): pass
    def SetUserFrame(self, uf): pass
    def SetJogMode(self, index, enable): self._jog_mode = enable

    def GetJointPos(self) -> List[float]:
        return self._joints.copy()

    def GetLimit(self, axis_index: int) -> List[float]:
        return self._limits[axis_index - 1]

    def MoveAlong(self, axis: str, speed: float):
        """模拟 Jog 移动"""
        idx = int(axis[1:]) - 1
        # 模拟 1 秒后移动 5 度以跳出限位
        self._joints[idx] += 5.0 if speed > 0 else -5.0
        print(f"[Mock] Axis {axis} moving to {self._joints[idx]}")

    def MoveStopJog(self): pass

    def ServoJ(self, joints: List[float], *args, **kwargs):
        """实时接收目标点"""
        if self._is_emi_running:
            self._joints[:7] = joints[:7]
    def SetProfile(self,profile:Profile):
        pass

# --- Mock Controller 类 ---
class Controller:
    def __init__(self, auto_init: bool = True):
        self._connected = False
        self._robots = {}
        self._idn_storage = {"1203.1": "0"} # 模拟 EMI 状态寄存器

    def Connect(self, ip: str, port: int = 2094):
        print(f"[Mock] Connecting to {ip}:{port}...")
        time.sleep(0.2)
        self._connected = True

    def Disconnect(self):
        self._connected = False
        print("[Mock] Disconnected.")

    def IsConnected(self) -> bool:
        return self._connected

    def SetPowerEnable(self, on_off: bool, robot_id: int = 1):
        status = "ON" if on_off else "OFF"
        print(f"[Mock] Robot {robot_id} Power: {status}")
    def SetTime(self, time):
        print(f"[Mock] Timeout set to {time} ms")

    def AddRobot(self, robot_id: int = 1) -> Robot:
        if robot_id not in self._robots:
            self._robots[robot_id] = Robot(robot_id)
        return self._robots[robot_id]

    def ResetRobots(self):
        for r in self._robots.values():
            r._stop_event.set()
        self._robots.clear()

    def ComOpen(self, port, p_type, baud, *args):
        print(f"[Mock] Serial Port {port} Opened (Baud: {baud})")

    def ComSend(self, port, data_hex):
        print(f"[Mock] Serial Write to {port}: {data_hex}")

    def IDNRead(self, module_index: str) -> str:
        return self._idn_storage.get(module_index, "0")

    def IDNWrite(self, module, index, value):
        self._idn_storage[module] = value