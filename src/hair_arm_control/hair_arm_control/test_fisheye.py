import json
import threading
from typing import Dict, Any
from concurrent.futures import ThreadPoolExecutor

import rclpy
from rclpy.node import Node
from rclpy.callback_groups import ReentrantCallbackGroup

from std_msgs.msg import String
from aid_robot_msgs.srv import ArmControl

# 定义线程池最大并发数（根据机械臂硬件能力调整，比如机械臂一次只能执行1个任务，设为1）
MAX_WORKERS = 2

class FishEyeGamepad(Node):
    def __init__(self):
        super().__init__('fish_eye_gamepad')
        self._lock = threading.Lock()  # 保证状态读写的线程安全

        # 状态管理（加锁保护）
        self._current_position = None
        self._current_act = "idle"
        self._is_busy = False

        # 指令映射表
        self._mode_map = {
            "left_start": '左臂开机',
            "left_stop": '左臂复位并关机',
            "left_init": '左臂复位',
            "left_open": '左臂打开夹爪',
            "left_close": '左臂关闭夹爪',
            "left_move": '左臂运动中',
            "right_start": '右臂开机',
            "right_stop": '右臂复位并关机',
            "right_init": '右臂复位',
            "right_open": '右臂打开夹爪',
            "right_close": '右臂关闭夹爪',
            "right_move": '右臂运动中',
        }

        # 1. 创建可重入回调组（支持多请求并行入队）
        self._cb_group = ReentrantCallbackGroup()
        # 2. 创建服务端（绑定回调组）
        self._srv = self.create_service(
            ArmControl,
            '/arm_control_act',
            self._handle_arm_control,  # 同步回调（ROS2要求）
            callback_group=self._cb_group
        )
        # 3. 创建位置订阅器（绑定同一回调组，共享多线程）
        self._position_sub = self.create_subscription(
            String,
            '/arm_transform_pose',
            self._on_position,
            10,
            callback_group=self._cb_group
        )

        self.get_logger().info("FishEyeGamepad 机械臂控制服务已启动！")
        self.get_logger().info(f"支持指令：{list(self._mode_map.keys())}")


    def _on_position(self, msg: String):
        if not msg.data:
            self.get_logger().info("收到空的位置消息，忽略！")
            return
        self.get_logger().info(f"收到位置消息: {msg.data[:100]}")  # 截断日志输出
        return



    def _handle_arm_control(self, request: ArmControl.Request, response: ArmControl.Response):
        res_data = {"code": 200, "reqid": 0, "msg": ""}
        try:
            self.get_logger().info(f"收到机械臂控制请求：{request.request[:100]}")  # 截断长数据

        except json.JSONDecodeError as e:
            pass
        except Exception as e:
            pass
        finally:
            return self._finalize_response(response, res_data)
    
    def _finalize_response(self, response, res_data):
        """统一封装 Response 赋值逻辑，防止漏写"""
        response.response = json.dumps(res_data, ensure_ascii=False)
        self.get_logger().info(f"response ->{response.response[:100]}") 
        return response


def main(args=None):
    rclpy.init(args=args)
    node = FishEyeGamepad()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        pass

if __name__ == '__main__':
    main()