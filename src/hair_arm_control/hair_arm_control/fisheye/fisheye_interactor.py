import socket
import json
import threading
import time
import numpy as np
from typing import Dict, Any, Optional
from scipy.spatial.transform import Rotation
from rclpy.node import Node
from collections import deque

class FishEyeInteractor:
    def __init__(self,node: Node, on_action_callback, uds_path='/tmp/fisheye_bridge.sock'):
        self.logger = node.get_logger()

        self.uds_path = uds_path
        self.on_action_callback = on_action_callback
        

        self._lock = threading.Lock()
        
        self.latest_raw_pose = None
        # self.pose_queue = deque(maxlen=50)
        self._last_parsed_raw = None
        self._pos_left = np.eye(4)
        self._pos_right = np.eye(4)
        self._current_act = "idle"
        self._is_busy = False
        
        # --- 配置与标志 ---
        self._running = True
        self.__server_running = False
        self._uds_thread = None
        
        self._mode_map = {
            "start": '开机', "stop": '关机', "init": '复位',
            "open": '打开夹爪', "close": '关闭夹爪', "move": '运动中',
            "reset_joint": '归位', "idle": "空闲"
        }

    def start(self):
        with self._lock:
            if not self.__server_running:
                self.__server_running = True
                self._uds_thread = threading.Thread(target=self._uds_client_thread, daemon=True)
                self._uds_thread.start()

    def stop(self):
        self._running = False
        with self._lock:
            self.__server_running = False
        if self._uds_thread:
            self._uds_thread.join(timeout=1.0)
            self._uds_thread = None

    def _uds_client_thread(self):
        """负责从 UDS 读取数据并更新原始状态"""
        while self._running:
            try:
                conn = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
                conn.connect(self.uds_path)
                self.logger.info(f"已连接至 {self.uds_path}")
                
                buffer = ""
                while self._running:
                    data = conn.recv(8192).decode()
                    if not data: break
                    buffer += data
                    while "\n" in buffer:
                        line, buffer = buffer.split("\n", 1)
                        try:
                            msg = json.loads(line)
                            self._handle_incoming_msg(msg, conn)
                        except json.JSONDecodeError:
                            continue
            except (ConnectionRefusedError, FileNotFoundError):
                time.sleep(1) # 等待服务端启动
            except Exception as e:
                self.logger.info(f"[UDS] 错误: {e}")
                time.sleep(1)
            finally:
                try: conn.close()
                except: pass

    def _handle_incoming_msg(self, msg, conn):
        """处理不同类型的 UDS 消息"""
        m_type = msg.get("type")
        
        if m_type == "TOPIC":
            # 写入最新原始数据（加锁保护）
            with self._lock:
                self.latest_raw_pose = msg.get("data")
            # with self._lock:
            #     raw_data = msg.get("data")
            #     if raw_data:
            #         self.pose_queue.append(raw_data)
        
        elif m_type == "ACTION_TRIGGER":
            act = msg.get("act", "")
            side = msg.get("side", "")
            moving = msg.get("moving", False)
            # print(f"ACTION_TRIGGER received: act={act}, side={side}, moving={moving}")
            self.logger.info(f"ACTION_TRIGGER received: act={act}, side={side}, moving={moving}")
            # 更新状态为忙碌
            with self._lock:
                self._is_busy = True
                self._current_act = f"{side}_{act}"
            # 执行外部回调
            ok, res_msg = self.on_action_callback(act, side, moving)
            
            # 任务结束，恢复状态
            with self._lock:
                self._is_busy = False
                # 注意：实时指令(move)执行完后通常回到 idle
                if not moving: self._current_act = "idle"
            self.logger.info(f"response sent ok:{ok}, msg:{res_msg}")
            # 回复服务端解除阻塞
            reply = json.dumps({
                "type": "ACTION_DONE",
                "ok": ok,
                "msg": res_msg
            }) + "\n"

            conn.sendall(reply.encode())

    def get_status(self) -> Dict[str, Any]:
        """供用户调用的主接口：延迟解析位姿矩阵并返回一致性状态"""
        # 1. 获取最新原始数据的快照（减少锁占用时间）
        with self._lock:
            raw = self.latest_raw_pose
            is_busy = self._is_busy
            current_act = self._current_act
            # 2. 检查是否有新数据需要解析
        if raw is not None and raw != self._last_parsed_raw:
        # raw = None
        # # 4. 从队头取出并删除最早的数据
        # with self._lock:
        #     if len(self.pose_queue) > 0:
        #         raw = self.pose_queue.popleft()
            
        #     is_busy = self._is_busy
        #     current_act = self._current_act
        # if raw is not None:
            try:
                data = json.loads(raw)
                # 临时存储解析结果
                new_left = self._pose_to_matrix(data.get("left")) if "left" in data else None
                new_right = self._pose_to_matrix(data.get("right")) if "right" in data else None
                
                # 3. 更新解析后的状态（加锁确保赋值原子性）
                with self._lock:
                    if new_left is not None: self._pos_left = new_left
                    if new_right is not None: self._pos_right = new_right
                    self._last_parsed_raw = raw
            except Exception as e:
                print(f"[Interactor] 解析异常: {e}")

        # 4. 返回完整状态快照
        with self._lock:
            return {
                "left": self._pos_left.copy(),
                "right": self._pos_right.copy(),
                "action": current_act,
                "is_busy": is_busy,
                "status_text": self._mode_map.get(current_act.split('_')[-1], "未知状态")
            }

    def _pose_to_matrix(self, pose_data: Optional[Dict]) -> Optional[np.ndarray]:
        """将 ROS Pose 字典转换为 4x4 矩阵"""
        if not pose_data: return None
        try:
            matrix = np.eye(4)
            pos = pose_data.get("position", {})
            matrix[0, 3] = pos.get("x", 0.0)
            matrix[1, 3] = pos.get("y", 0.0)
            matrix[2, 3] = pos.get("z", 0.0)
            quat = pose_data.get("orientation", {})
            x, y, z, w = quat.get("x", 0), quat.get("y", 0), quat.get("z", 0), quat.get("w", 1)
        
            if x**2 + y**2 + z**2 + w**2 < 1e-6: return None
            
            rotation = Rotation.from_quat([x, y, z, w])
            matrix[:3, :3] = rotation.as_matrix()
            return matrix
        except:
            return None