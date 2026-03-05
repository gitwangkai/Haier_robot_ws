import sys
import time
import select
import math
from dataclasses import dataclass
from typing import List, Dict, Optional
from pynput import keyboard

try:
    from PallasSDK import Controller, LocationJ
except Exception as e:
    raise ImportError(f"PallasSDK is required for OptArmDriver: {e}")

@dataclass
class JointPose:
    """机械臂 7 轴姿态结构体 (单位: 弧度)"""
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
            self.j4 * r, self.j5 * r, self.j6 * r, self.j7 * r
        ]
# --- 2. 动作库配置 ---
ACTION_LIBRARY: Dict[str, List[JointPose]] = {
    "HOME": [JointPose()],
    "SHAKE": [
        JointPose(),
        JointPose(j1=0.841,j4=0.747),
        JointPose(),
    ],
    "WAVE": [
        JointPose(),
        JointPose(j1=1.554,j4=0.747,j5=-1.57),
        JointPose(j1=1.554,j4=1.452,j5=-1.57),
        JointPose(j1=1.554,j3=-0.429,j4=1.452,j5=-1.57),
        JointPose(j1=1.554,j3=0.429,j4=1.452,j5=-1.57),
        JointPose(j1=1.554,j3=-0.429,j4=1.452,j5=-1.57),
        JointPose(j1=1.554,j3=0.429,j4=1.452,j5=-1.57),
        JointPose(j1=1.554,j3=-0.429,j4=1.452,j5=-1.57),
        JointPose(j1=1.554,j3=0.429,j4=1.452,j5=-1.57),
        JointPose(j1=1.554,j4=1.452,j5=-1.57),
        JointPose(j1=1.554,j4=0.747,j5=-1.57),
        JointPose()
    ],
    "WAVE_HAND": [
        JointPose(),
        JointPose(j1=0.459),
        JointPose(j1=0.459, j2=0.351),
        JointPose(j1=0.459, j2=0.351, j4=0.488),
        JointPose(j1=-0.305, j2=0.351, j4=0.488),
        JointPose()
    ]
}

# 自动生成序号映射
ACTION_NAMES = list(ACTION_LIBRARY.keys())

# --- 3. 主程序逻辑 ---
class RobotApp:
    def __init__(self, ip: str):
        self.__ip = ip
        self._ctrl = Controller()
        self.stop_current_action = False  # 中断当前动作标志
        self.exit_program = False         # 退出脚本标志
        self.listener: Optional[keyboard.Listener] = None

    def _on_press(self, key):
        """后台按键回调"""
        try:
            if key.char == 's':
                print("\n[控制] 收到停止信号，即将跳回菜单...")
                self.stop_current_action = True
            elif key.char == 'q':
                print("\n[控制] 收到退出信号，正在关闭系统...")
                self.stop_current_action = True
                self.exit_program = True
        except AttributeError:
            pass

    def _get_input(self, prompt: str, timeout: float = 0.1) -> str:
        """非阻塞式输入，允许在 input 等待时响应键盘信号"""
        sys.stdout.write(prompt)
        sys.stdout.flush()
        while not self.exit_program:
            # 检查 stdin 是否有输入，每 timeout 秒检查一次退出标志
            ready, _, _ = select.select([sys.stdin], [], [], timeout)
            if ready:
                return sys.stdin.readline().rstrip('\n')
        return "q"

    def run_sequence(self, name: str, repeat_times: int):
        """执行动作循环"""
        poses = ACTION_LIBRARY.get(name)
        if not poses:
            return

        self.stop_current_action = False
        loop_count = 0

        while not self.stop_current_action:
            loop_count += 1
            # 检查循环次数限制 (0 为无限循环)
            if repeat_times > 0 and loop_count > repeat_times:
                break

            print(f"\n>> 正在执行序列: {name} | 轮次: {loop_count}/{repeat_times if repeat_times > 0 else '∞'}")
            
            for idx, pose in enumerate(poses):
                if self.stop_current_action:
                    break
                try:
                    self._robot.MoveJ(LocationJ(*pose.to_deg_list()))
                except Exception as e:
                    print(f"  [错误] 点位 {idx+1} 执行失败: {e}")
                    time.sleep(1)  
                    continue   
                print(f"  - 成功到达点位 {idx+1}/{len(poses)}")
                time.sleep(1) 

        print(f">> 序列 [{name}] 执行流程结束。")

    def start(self):
        """运行主界面"""

        self._ctrl.Connect(self.__ip)
        # 1. 启动按键监听
        self.listener = keyboard.Listener(on_press=self._on_press)
        self.listener.start()

        try:
            print("正在连接机械臂并初始化电源...")
            self._ctrl.SetPowerEnable(True)
            self._robot = self._ctrl.AddRobot(1)
            self._robot.SetFrameType(1)
            self._robot.SetSpeed(50)
            self._robot.SetJogMode(0,False)
            print(f"系统就绪 IsConnected: {self._ctrl.IsConnected()}")

            # 3. 主交互循环
            while not self.exit_program:
                print("\n" + "="*40)
                print(f"{'ID':<4} | {'动作序列名称':<20}")
                print("-" * 40)
                for i, name in enumerate(ACTION_NAMES):
                    print(f"{i+1:<4} | {name:<20}")
                print("-" * 40)
                print("指令: [s] 中断当前序列 | [q] 退出程序")
                print("="*40)

                # 获取序号选择
                raw_idx = self._get_input("请选择序列序号: ")
                if self.exit_program or raw_idx.lower() == 'q':
                    break
                
                if not raw_idx: continue

                try:
                    idx = int(raw_idx) - 1
                    if not (0 <= idx < len(ACTION_NAMES)):
                        print("!! 序号超出范围，请重新输入。")
                        continue
                    selected_name = ACTION_NAMES[idx]
                except ValueError:
                    print("!! 输入无效，请输入数字序号。")
                    continue

                # 获取循环次数
                raw_times = self._get_input(f"已选 [{selected_name}]，请输入循环次数 (0为无限): ")
                if self.exit_program: break
                
                try:
                    times = int(raw_times) if raw_times else 1
                except ValueError:
                    times = 1

                # 开始运动
                self.run_sequence(selected_name, times)

        except KeyboardInterrupt:
            print("\n检测到强制中断 (Ctrl+C)")
        finally:
            self.shutdown()

    def shutdown(self):
        """资源释放"""
        print("\n正在释放机械臂资源并关闭监听...")
        if self.listener:
            self.listener.stop()
        if self._ctrl:
            try:
                self._robot.Abort()
                self._ctrl.SetPowerEnable(False)
                self._ctrl.Disconnect()
                self._ctrl.ResetRobots()
            except Exception:
                pass
        print("已安全退出。")

# --- 4. 程序入口 ---
if __name__ == '__main__':
    # 填入你的机械臂 IP
    APP_IP = "192.168.1.100"
    app = RobotApp(APP_IP)
    app.start()