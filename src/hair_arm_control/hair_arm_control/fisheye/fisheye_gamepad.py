import json
import threading
from typing import Dict, Any
from concurrent.futures import ThreadPoolExecutor

from rclpy.node import Node
from rclpy.callback_groups import ReentrantCallbackGroup

from std_msgs.msg import String
from aid_robot_msgs.srv import ArmControl

# 定义线程池最大并发数（根据机械臂硬件能力调整，比如机械臂一次只能执行1个任务，设为1）
MAX_WORKERS = 1

class FishEyeGamepad:
    def __init__(self, node: Node, callback=None):
        self.node = node
        self._lock = threading.Lock()  # 保证状态读写的线程安全
        self._callback = callback      # 外部执行回调

        # 状态管理（加锁保护）
        self._current_position = None
        self._current_act = "idle"
        self._is_busy = False

        # 指令映射表
        self._mode_map = {
            "start": '开机',
            "stop": '复位并关机',
            "init": '复位',
            "open": '打开夹爪',
            "close": '关闭夹爪',
            "move": '运动中',
            
        }

        # 1. 创建可重入回调组（支持多请求并行入队）
        self._cb_group = ReentrantCallbackGroup()
        # 2. 创建服务端（绑定回调组）
        self._srv = self.node.create_service(
            ArmControl,
            '/arm_control_act',
            self._handle_arm_control,  # 同步回调（ROS2要求）
            callback_group=self._cb_group
        )
        # 3. 创建位置订阅器（绑定同一回调组，共享多线程）
        self._position_sub = self.node.create_subscription(
            String,
            '/arm_transform_pose',
            self._on_position,
            10,
            callback_group=self._cb_group
        )

        # 4. 预创建线程池（核心优化：避免每次请求创建新线程，控制并发）
        self._executor = ThreadPoolExecutor(
            max_workers=MAX_WORKERS,
            thread_name_prefix="ArmControlWorker-"
        )

        self.node.get_logger().info("FishEyeGamepad 机械臂控制服务已启动！")
        self.node.get_logger().info(f"支持指令：{list(self._mode_map.keys())}")

    def stop(self):
        self._executor.shutdown(wait=False)

    def get_status(self) -> Dict[str, Any]:
        with self._lock:
            return {
                "position": self._current_position,
                "action": self._current_act,
                "is_busy": self._is_busy,
                "status_text": self._mode_map.get(self._current_act, "未知状态")
            }

    def _on_position(self, msg: String):
        if not msg.data:
            self.node.get_logger().warn("收到空的位置消息，忽略！")
            return
        self.node.get_logger().info(f"收到位置消息: {msg.data[:100]}")  # 截断日志输出
        return
        data = json.loads(msg.data)
        with self._lock:
            # self._current_position =  msg.data
            self._current_position = data['r']


    def _handle_arm_control(self, request: ArmControl.Request, response: ArmControl.Response):
        res_data = {"code": 400, "reqid": 0, "msg": "服务处理异常"}
        try:
            self.node.get_logger().info(f"收到机械臂控制请求：{request.request[:100]}")  # 截断长数据
            if not request.request:
                res_data["msg"] = "请求数据为空"
                return self._finalize_response(response, res_data)

            data = json.loads(request.request)
            reqid = data.get('reqid', 0)
            act = data.get('act', '').strip()
            act_data = data.get('data', '')
            arm_side = data.get('side', 'right')
            res_data["reqid"] = reqid 

            if act not in self._mode_map:
                res_data["msg"] = f"未知指令: {act}"
                return self._finalize_response(response, res_data)

            with self._lock:
                if self._is_busy and act in ("start", "stop", "init"):
                    res_data["msg"] = f"机械臂忙于执行 {self._current_act}"
                    return self._finalize_response(response, res_data)
            if act in ("move", "open", "close"):
                moving = False
                if act_data:
                    try:
                        moving = json.loads(act_data).get('moving', False)
                    except: pass
                if self._callback:
                    ok, msg = self._callback(act, arm_side, moving)
                    msg if msg else ""
                    res_data.update({"code": 200 if ok else 400, "msg": msg})
                else:
                    res_data.update({"code": 400, "msg": f"指令{act}无执行回调，跳过执行"})
                    self.node.get_logger().info(res_data["msg"])
            else:
                with self._lock:
                    self._is_busy = True
                    self._current_act = act

                try:
                    if self._callback:
                        future = self._executor.submit(self._callback, act, arm_side, False)
                        ok, msg = future.result() 
                        res_data.update({"code": 200 if ok else 400, "msg": msg})
                    else:
                        res_data.update({"code": 400, "msg": f"指令{act}无执行回调，跳过执行"})
                        self.node.get_logger().info(res_data["msg"])
                finally:
                    with self._lock:
                        self._is_busy = False
                        self._current_act = "idle"    
        except json.JSONDecodeError as e:
            res_data["msg"] = "JSON解析失败"
            self.node.get_logger().info(f"请求解析异常：{res_data['msg']}  {e}")
        except Exception as e:
            res_data["msg"] = "服务执行异常"
            self.node.get_logger().info(f"机械臂控制服务异常：{res_data['msg']}  {e}")
        finally:
            return self._finalize_response(response, res_data)
    
    def _finalize_response(self, response, res_data):
        """统一封装 Response 赋值逻辑，防止漏写"""
        response.response = json.dumps(res_data, ensure_ascii=False)
        self.node.get_logger().info(f"response ->{response.response[:100]}") 
        return response