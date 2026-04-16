import rclpy
from rclpy.node import Node
import socket
import json
import threading
import os
import time
import numpy as np
from concurrent.futures import ThreadPoolExecutor
from scipy.spatial.transform import Rotation
from std_msgs.msg import String
from aid_robot_msgs.srv import ArmControl

class FishEyeGamepadNode(Node):
    def __init__(self):
        super().__init__('FishEyeGamepadNode')
        # self._init_log()
        # --- 1. 原 FishEyeGamepad 的属性初始化 ---
        self._lock = threading.Lock()
        self.enable_left_arm = True   # 可根据实际情况调整
        self.enable_right_arm = True
        self._pos_left = np.eye(4)
        self._pos_right = np.eye(4)
        self._current_act = "idle"
        self._is_busy = False
        self._raw_position_data = None

        self._mode_map = {
            "left_start": '左臂开机', "left_stop": '左臂复位并关机', "left_init": '左臂复位',
            "left_open": '左臂打开夹爪', "left_close": '左臂关闭夹爪', "left_move": '左臂运动中',
            "left_reset_joint": '左臂归位', "right_start": '右臂开机', "right_stop": '右臂复位并关机',
            "right_init": '右臂复位', "right_open": '右臂打开夹爪', "right_close": '右臂关闭夹爪',
            "right_move": '右臂运动中', "right_reset_joint": '右臂归位',
        }

        # 线程池处理阻塞型任务
        self._executor = ThreadPoolExecutor(max_workers=1, thread_name_prefix="ArmWorker-")

        # --- 2. UDS 通讯状态 ---
        self.uds_path = '/tmp/fisheye_bridge.sock'
        self.client_conn = None
        self.service_wait_event = threading.Event()
        self.service_response_payload = (False, "外部类未连接")

        # --- 3. ROS 订阅与服务 ---
        # self.create_subscription(String, '/arm_transform_pose', self._on_position, 3)
        self.create_service(ArmControl, '/arm_control_act', self._handle_arm_control)

        # 启动 UDS 服务端
        threading.Thread(target=self._run_uds_server, daemon=True).start()
        self.get_logger().info("FishEyeGamepadNode 集成节点已启动，等待 UDS 连接...")

    def _init_log(self):
        self.log_file = open("/home/aidlux/pose_log.jsonl", "a", encoding="utf-8")
    # --- 核心逻辑 A：位姿处理与 UDS 广播 ---
    def _on_position(self, msg: String):
        """100Hz 原始数据缓存并广播"""
        if msg.data:
            self._raw_position_data = msg.data
            # timestamp = time.time()
            # # 组装数据
            # _data = json.dumps({
            #     "data": msg.data,
            #     "timestamp": timestamp
            # }) + "\n"
            # self.log_file.write(_data)
            # self.log_file.flush()  # 必须加！
            # 如果有 UDS 客户端连接，实时转发
            if self.client_conn:
                try:
                    packet = json.dumps({"type": "TOPIC", "data": msg.data}) + "\n"
                    self.client_conn.sendall(packet.encode())
                except:
                    self.client_conn = None

    # --- 核心逻辑 B：Action 校验 (融入 ActionCallback 逻辑) ---
    def ActionCallbackLogic(self, act: str, side: str = 'right', moving: bool = False):
        """
        这里的逻辑被 _handle_arm_control 调用。
        它不直接执行硬件操作，而是通过 UDS 转发给外部交互类。
        """
        # 1. 基础校验
        if side not in ["right", "left"]:
            return False, "未知机械臂参数"

        # 2. 检查 UDS 连接
        if not self.client_conn:
            return False, "外部控制类未连接(UDS)"

        # 3. 通过 UDS 触发外部回调并等待
        self.service_wait_event.clear()
        try:
            req = json.dumps({
                "type": "ACTION_TRIGGER",
                "act": act,
                "side": side,
                "moving": moving
            }) + "\n"
            self.client_conn.sendall(req.encode())
        except Exception as e:
            return False, f"UDS发送异常: {e}"

        success = self.service_wait_event.wait(timeout=10.0)
        if not success:
            return False, "外部回调处理超时"
        
        return self.service_response_payload

    def _handle_arm_control(self, request, response):
        res_data = {"code": 400, "reqid": 0, "msg": "服务异常"}
        try:
            data = json.loads(request.request)
            reqid = data.get('reqid', 0)
            act = data.get('act', '').strip()
            act_data = data.get('data', '')
            res_data["reqid"] = reqid
            
            if act not in self._mode_map:
                res_data["msg"] = f"未知指令: {act}"
                return self._finalize_response(response, res_data)

            # 提取参数
            side = 'left' if act.startswith('left_') else 'right'
            action = act.split('_', 1)[1]

            # 分类处理：实时指令 vs 阻塞指令
            if action in ("move", "open", "close"):
                # 实时指令：直接调用逻辑并等待回复
                moving = False
                try: moving = json.loads(act_data).get('moving', False)
                except: pass
                
                ok, msg = self.ActionCallbackLogic(action, side, moving)
                res_data.update({"code": 200 if ok else 400, "msg": msg})
            
            else:
                # 阻塞指令（start, stop, init）：进线程池
                with self._lock:
                    if self._is_busy:
                        res_data["msg"] = f"机械臂正忙: {self._current_act}"
                        return self._finalize_response(response, res_data)
                    self._is_busy = True
                    self._current_act = act

                try:
                    # 在线程池中执行 UDS 交互逻辑
                    future = self._executor.submit(self.ActionCallbackLogic, action, side, False)
                    ok, msg = future.result()
                    res_data.update({"code": 200 if ok else 400, "msg": msg})
                finally:
                    with self._lock:
                        self._is_busy = False
                        self._current_act = "idle"

        except Exception as e:
            res_data["msg"] = f"解析异常: {str(e)}"
        
        return self._finalize_response(response, res_data)

    def _finalize_response(self, response, res_data):
        response.response = json.dumps(res_data, ensure_ascii=False)
        return response


    def _run_uds_server(self):
        if os.path.exists(self.uds_path): os.remove(self.uds_path)
        server = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        server.bind(self.uds_path)
        os.chmod(self.uds_path, 0o777)
        server.listen(1)
        
        while rclpy.ok():
            conn, _ = server.accept()
            self.client_conn = conn
            self._handle_client_messages(conn)

    def _handle_client_messages(self, conn):
        buffer = ""
        try:
            while rclpy.ok():
                data = conn.recv(4096).decode()
                if not data: break
                buffer += data
                while "\n" in buffer:
                    line, buffer = buffer.split("\n", 1)
                    msg = json.loads(line)
                    # 当外部类处理完回调后发回此消息
                    if msg.get("type") == "ACTION_DONE":
                        self.service_response_payload = (msg["ok"], msg["msg"])
                        self.service_wait_event.set()
        except: pass
        finally:
            self.client_conn = None
            conn.close()
    def destroy_node(self):
        # if hasattr(self, 'log_file') and self.log_file:
        #     self.log_file.close()
        pass

def main():
    rclpy.init()
    node = FishEyeGamepadNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
    
if __name__ == '__main__':
    main()