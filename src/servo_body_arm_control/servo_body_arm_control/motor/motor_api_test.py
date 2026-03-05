import sys
import time
import select
import threading
from dataclasses import dataclass
from typing import List, Dict

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from action_msgs.msg import GoalStatus
from pynput import keyboard

from arm_control_interface.action import ArmMove
from arm_control_interface.srv import SetPower


@dataclass
class JointPose:
    """机械臂 7 轴姿态 (弧度)"""
    j1: float = 0.0; j2: float = 0.0; j3: float = 0.0
    j4: float = 0.0; j5: float = 0.0; j6: float = 0.0

    def to_list(self) -> List[float]:
        return [self.j1, self.j2, self.j3, self.j4, self.j5, self.j6]

# --- 2. 动作库配置 ---
ACTION_LIBRARY: Dict[str, List[JointPose]] = {
    "HOME": [JointPose()],
    "WAVE_HAND": [
        JointPose(),
        JointPose(j1=0.459),
        JointPose(j1=0.459, j2=0.351),
        JointPose(j1=-0.305, j2=0.351, j4=0.488),
        JointPose()
    ]
}

ACTION_NAMES = list(ACTION_LIBRARY.keys())

class RobotMoveApp(Node):
    def __init__(self, ns="wy_robot1"):
        super().__init__(f"{ns}_move_app")
        self.ns = ns
        
        # Action 客户端初始化
        self._action_client = ActionClient(self, ArmMove, self._topic("A6_move_action"))
        self._power_client = self.create_client(SetPower, self._topic('A6_set_power'))
        self._goal_handle = None
        
 
        self.stop_current_action = False
        self.exit_program = False
        self.is_waiting_result = False
        self.last_action_succeeded = False



    def start(self):
        self.get_logger().info("正在连接 ArmMove Action 服务器...")
        if not self._action_client.wait_for_server(timeout_sec=3.0):
            self.get_logger().error("无法连接到 Action 服务器！")
            sys.exit(1)

        self.get_logger().info("正在连接 Power 服务...")
        if not self._power_client.wait_for_service(timeout_sec=3.0):
            self.get_logger().error("无法连接到 Power 服务！")
            sys.exit(1)

        for i in range(0, 3):
            if not rclpy.ok():
                break
                
            req = SetPower.Request()
            req.power_enable = True
            
            future = self._power_client.call_async(req)
            
            while rclpy.ok() and not future.done():
                time.sleep(0.1) 
            
            if future.done() and future.result():
                self.get_logger().info(f"电源使能尝试 {i+1} 成功")
            
            start_sleep = time.time()
            while rclpy.ok() and (time.time() - start_sleep) < 0.5:
                time.sleep(0.1)

        if rclpy.ok():
            self.get_logger().info("所有连接已建立，准备就绪！")
   


    def _topic(self, name: str) -> str:
        return f"/{self.ns}/{name}"

    def send_move_goal_sync(self, pose: JointPose):
        """发送目标并阻塞等待结果（直到完成或被手动中断）"""
        goal_msg = ArmMove.Goal()
        goal_msg.move_type = "MoveJ" # 默认使用 MoveJ
        goal_msg.joint_angles = pose.to_list()

        self.is_waiting_result = True
        self.last_action_succeeded = False
        
        self.get_logger().info(f"发送点位: {goal_msg.joint_angles}")
        
        send_goal_future = self._action_client.send_goal_async(goal_msg)
        send_goal_future.add_done_callback(self._goal_response_callback)

        while self.is_waiting_result and rclpy.ok():
            if self.stop_current_action:
                self.cancel_current_goal()
                break
            time.sleep(0.1)
        
        return self.last_action_succeeded

    def _goal_response_callback(self, future):
        self._goal_handle = future.result()
        if not self._goal_handle.accepted:
            self.get_logger().error("目标被服务器拒绝")
            self.is_waiting_result = False
            return

        result_future = self._goal_handle.get_result_async()
        result_future.add_done_callback(self._result_callback)

    def _result_callback(self, future):
        status = future.result().status
        if status == GoalStatus.STATUS_SUCCEEDED:
            self.last_action_succeeded = True
            self.get_logger().info("到达点位成功")
        else:
            self.last_action_succeeded = False
            self.get_logger().warn(f"动作结束，状态码: {status}")
            
        self.is_waiting_result = False
        self._goal_handle = None

    def cancel_current_goal(self):
        if self._goal_handle:
            self.get_logger().warn("正在取消当前动作...")
            self._goal_handle.cancel_goal_async()

    def _on_press(self, key):
        try:
            if key.char == 's':
                self.stop_current_action = True
            elif key.char == 'q':
                self.stop_current_action = True
                self.exit_program = True
        except: pass

    def run_sequence(self, name: str, repeat_times: int):
        poses = ACTION_LIBRARY.get(name)
        self.stop_current_action = False
        count = 0
        
        while not self.stop_current_action:
            count += 1
            if repeat_times > 0 and count > repeat_times: break
            
            print(f"\n>> 正在执行序列: {name} (轮次: {count}/{repeat_times if repeat_times > 0 else '∞'})")
            
            for idx, pose in enumerate(poses):
                if self.stop_current_action: break
                print(f"  - 移动中... 点位 {idx+1}/{len(poses)}")
                
                success = self.send_move_goal_sync(pose)
                if not success and not self.stop_current_action:
                    print("  [警告] 点位执行未成功，跳向下一个")
                
                time.sleep(0.1) 

    def _get_input(self, prompt: str) -> str:
        sys.stdout.write(prompt)
        sys.stdout.flush()
        while rclpy.ok() and not self.exit_program:
            r, _, _ = select.select([sys.stdin], [], [], 0.1)
            if r: return sys.stdin.readline().strip()
        return "q"

    def main_menu(self):
        # 启动按键监听
        listener = keyboard.Listener(on_press=self._on_press)
        listener.start()

        while rclpy.ok() and not self.exit_program:
            print("\n" + "="*30)
            for i, name in enumerate(ACTION_NAMES):
                print(f"{i+1:<4} | {name}")
            print("-" * 30 + "\n[s] 中断 | [q] 退出")
            
            sel = self._get_input("请选择序号: ")
            
            if self.exit_program or sel.lower() == 'q': break
            if not sel.isdigit(): continue
            
            idx = int(sel) - 1
            if 0 <= idx < len(ACTION_NAMES):
                raw_times = self._get_input("循环次数 (0无限): ")
                try:
                    t = int(raw_times) if raw_times else 1
                except: t = 1
                
                self.run_sequence(ACTION_NAMES[idx], t)

        listener.stop()
        print("程序已退出")


def main():
    rclpy.init()
    app = RobotMoveApp(ns="wy_robot1")
    
    spin_thread = threading.Thread(target=lambda: rclpy.spin(app), daemon=True)
    spin_thread.start()

    try:
        app.start()
        app.main_menu()
    except KeyboardInterrupt:
        pass

if __name__ == '__main__':
    main()