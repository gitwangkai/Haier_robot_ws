import json
import threading
from typing import Dict, Any
from concurrent.futures import ThreadPoolExecutor
from scipy.spatial.transform import Rotation
import numpy as np

from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

from std_msgs.msg import String
from aid_robot_msgs.srv import ArmControl

# 定义线程池最大并发数（根据机械臂硬件能力调整，比如机械臂一次只能执行1个任务，设为1）
MAX_WORKERS = 2

class FishEyeGamepad:
    def __init__(self, node: Node, callback=None):
        self.node = node
        self._lock = threading.Lock()  # 保证状态读写的线程安全
        self._callback = callback      # 外部执行回调

        # 位置状态：CPython GIL 保证属性赋值/读取原子性，无需加锁
        # 初始为 None，直到第一条真实消息到达
        self._pos_left = np.eye(4)  # 默认单位矩阵，表示初始位置
        self._pos_right = np.eye(4)
        self._current_act = "idle"
        self._is_busy = False

        self._raw_position_data = None   # 最新的原始 JSON 字符串
        self._last_parsed_raw = None     # 上次已解析的原始字符串（用于去重）

        # 指令映射表
        self._mode_map = {
            "left_start": '左臂开机',
            "left_stop": '左臂复位并关机',
            "left_init": '左臂复位',
            "left_open": '左臂打开夹爪',
            "left_close": '左臂关闭夹爪',
            "left_move": '左臂运动中',
            "left_reset_joint": '左臂归位',
            "right_start": '右臂开机',
            "right_stop": '右臂复位并关机',
            "right_init": '右臂复位',
            "right_open": '右臂打开夹爪',
            "right_close": '右臂关闭夹爪',
            "right_move": '右臂运动中',
            "right_reset_joint": '右臂归位',
        }

        # 2. 创建服务端（绑定回调组）
        self._srv = self.node.create_service(
            ArmControl,
            '/arm_control_act',
            self._handle_arm_control
        )
        # 3. 创建位置订阅器（绑定同一回调组，QoS depth=1 只保留最新帧）
        _pos_qos = QoSProfile(
            depth=3,
            # reliability=ReliabilityPolicy.BEST_EFFORT,
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
        )
        self._position_sub = self.node.create_subscription(
            String,
            '/arm_transform_pose',
            self._on_position,
            _pos_qos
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
        # ---- 延迟解析：仅在有新数据时解析，且在调用者线程执行 ----
        raw = self._raw_position_data
        if raw is not None and raw is not self._last_parsed_raw:
            self._last_parsed_raw = raw
            try:
                data = json.loads(raw)
                if "left" in data:
                    matrix = self._pose_to_matrix(data["left"])
                    if matrix is not None:
                        self._pos_left = matrix
                if "right" in data:
                    matrix = self._pose_to_matrix(data["right"])
                    if matrix is not None:
                        self._pos_right = matrix
            except json.JSONDecodeError as e:
                self.node.get_logger().info(f"位置消息JSON解析失败: {e}")
            except Exception as e:
                self.node.get_logger().info(f"位置更新异常: {e}")

        left = self._pos_left
        right = self._pos_right
        with self._lock:
            action = self._current_act
            is_busy = self._is_busy
        return {
            "left": left,
            "right": right,
            "action": action,
            "is_busy": is_busy,
            "status_text": self._mode_map.get(action, "未知状态")
        }

    def _on_position(self, msg: String):
        """回调只做原子赋值，所有解析延迟到 get_status()，最小化 GIL 占用"""
        if msg.data:
            self._raw_position_data = msg.data  # CPython 原子赋值，极短 GIL

    def _pose_to_matrix(self, pose_data: Dict) -> np.ndarray:
        """将position和orientation转换为4x4齐次变换矩阵"""
        matrix = np.eye(4)
        
        try:
            # 提取position
            pos = pose_data.get("position", {})
            matrix[0, 3] = pos.get("x", 0.0)
            matrix[1, 3] = pos.get("y", 0.0)
            matrix[2, 3] = pos.get("z", 0.0)
            # frame_id = pos.get("fn", 0)
            # self.node.get_logger().info(f" frame_id: {frame_id}")
            # 提取四元数orientation
            quat = pose_data.get("orientation", {})
            x = quat.get("x", 0.0)
            y = quat.get("y", 0.0)
            z = quat.get("z", 0.0)
            w = quat.get("w", 1.0)
            # 快速预检：防止零向量导致 SciPy 异常（SciPy 内部会自动归一化）
            if x * x + y * y + z * z + w * w < 1e-10:
                self.node.get_logger().info("Invalid quaternion (near-zero norm)")
                return None
            rotation = Rotation.from_quat([x, y, z, w])
            matrix[:3, :3] = rotation.as_matrix()
        except Exception as e:
            self.node.get_logger().info(f"矩阵转换异常: {e}")
            return None
        
        return matrix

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
            res_data["reqid"] = reqid 

            if act not in self._mode_map:
                res_data["msg"] = f"未知指令: {act}"
                return self._finalize_response(response, res_data)

            with self._lock:
                if self._is_busy and act in ("left_start", "left_stop", "left_init","left_reset_joint", "right_start", "right_stop", "right_init","right_reset_joint"):
                    res_data["msg"] = f"机械臂忙于执行 {self._current_act}"
                    return self._finalize_response(response, res_data)
            
            # 处理实时指令（move, open, close）
            if act in ("left_move", "left_open", "left_close", "right_move", "right_open", "right_close"):
                moving = False
                if act_data:
                    try:
                        moving = json.loads(act_data).get('moving', False)
                    except: pass
                
                # 从指令中提取side和action
                side = 'left' if act.startswith('left_') else 'right'
                action = act.split('_', 1)[1]  # 提取 'move', 'open', 'close'
                
                if self._callback:
                    ok, msg = self._callback(action, side, moving)
                    msg = msg if msg else ""
                    res_data.update({"code": 200 if ok else 400, "msg": msg})
                else:
                    res_data.update({"code": 400, "msg": f"指令{act}无执行回调，跳过执行"})
                    self.node.get_logger().info(res_data["msg"])
            else:
                # 处理阻塞型指令（start, stop, init）
                side = 'left' if act.startswith('left_') else 'right'
                action = act.split('_', 1)[1]  # 提取 'start', 'stop', 'init'
                
                with self._lock:
                    self._is_busy = True
                    self._current_act = act

                try:
                    if self._callback:
                        future = self._executor.submit(self._callback, action, side, False)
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