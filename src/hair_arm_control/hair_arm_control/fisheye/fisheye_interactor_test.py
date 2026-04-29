import socket
import json
import threading
import time
import numpy as np
import collections
import struct
import os
from typing import Dict, Any, Optional
from scipy.spatial.transform import Rotation
from rclpy.node import Node


class CRC16Calculator:
    CRC_INIT_VALUE = 0xA1B2 
    
    @staticmethod
    def calc_crc16(buffer: bytes) -> int:
        # 确保输入是 bytes，如果是 memoryview 则转换
        if isinstance(buffer, memoryview):
            buffer = buffer.tobytes()
            
        crc = CRC16Calculator.CRC_INIT_VALUE
        for byte in buffer:
            crc = ((crc >> 8) & 0xFF) | ((crc << 8) & 0xFFFF)
            crc ^= (byte & 0xFF)
            crc ^= (crc & 0xFF) >> 4
            crc ^= (crc << 12) & 0xFFFF
            crc ^= ((crc & 0xFF) << 5) & 0xFFFF
            crc &= 0xFFFF
        return crc

    @staticmethod
    def verify_crc(buffer) -> bool:
        try:
            # 统一转为 memoryview 处理切片，减少拷贝
            mv = memoryview(buffer)
            if len(mv) < 2: return False
            
            actual_crc = int.from_bytes(mv[-2:], 'big')
            # 调用时转为 bytes 以适配大部分 calc_crc16 的实现
            calc_crc = CRC16Calculator.calc_crc16(mv[:-2].tobytes())
            return actual_crc == calc_crc
        except Exception:
            return False
        
class UnifiedProtocolParser:
    def __init__(self, timeout: float = 2.0):
        self._timeout = timeout
        self.__frame_header = b'\xFE\x04\x08'
        self.__min_frame_size = 8
        
        # 内存安全设置
        self.__max_buffer_size = 1024 * 512 # 512KB 水位线
        self._raw_chunks = collections.deque(maxlen=self.__max_buffer_size) # 防止 raw 数据积压
        self._data_ready_event = threading.Event()

        
        self._data_lock = threading.Lock()
        self._hands = {0: self._init_hand_data(), 1: self._init_hand_data()}

        self._running = True
        self._worker_thread = threading.Thread(target=self._parsing_worker, name="VRParser", daemon=True)
        self._worker_thread.start()

    def _init_hand_data(self):
        return {
            'last_heartbeat': 0.0,
            'pos': [0.0, 0.0, 0.0],
            'rot': [1.0, 0.0, 0.0, 0.0],
            'btns': {'primary': False, 'secondary': False,'side_trigger': False, 'main_trigger': 0.0, 'js_x': 0.0, 'js_y': 0.0}
        }
    
    def stop(self):
        self._running = False
        self._data_ready_event.set()

    def feed_data(self, data: bytes):
        if data:
            self._raw_chunks.append(data)
            self._data_ready_event.set()

    def _parsing_worker(self):
        local_buffer = bytearray()
        while self._running:
            if not self._raw_chunks:
                self._data_ready_event.wait(timeout=0.1)
                self._data_ready_event.clear()

            while self._raw_chunks:
                local_buffer.extend(self._raw_chunks.popleft())

            if len(local_buffer) > self.__max_buffer_size:
                del local_buffer[:-1024] 

            while len(local_buffer) >= self.__min_frame_size:
                idx = local_buffer.find(self.__frame_header)
                if idx == -1:
                    if len(local_buffer) > 3: del local_buffer[:-3]
                    break
                if idx > 0:
                    del local_buffer[:idx]
                    continue
                
                try:
                    data_len = local_buffer[5]
                    full_len = self.__min_frame_size + data_len
                except IndexError: break

                if len(local_buffer) < full_len:
                    break 
                
                frame_mv = memoryview(local_buffer)[:full_len]
                try:
                    if CRC16Calculator.verify_crc(frame_mv.tobytes()):
                        self._dispatch_frame(frame_mv)
                        frame_mv.release() 
                        del local_buffer[:full_len]
                    else:
                        frame_mv.release()
                        del local_buffer[:1]
                except Exception as e:
                    print(f"Error processing frame: {e}")
                    if 'frame_mv' in locals(): frame_mv.release()
                    del local_buffer[:1]

    def _dispatch_frame(self, frame: memoryview):
        msg_type = frame[3]
        if not msg_type in (0xFF,0x00):
            return
        hand_id = frame[4]

        payload = frame[6:-2] 
        if hand_id not in (0, 1): return
        with self._data_lock:
            h = self._hands[hand_id]
            if msg_type in (0x01, 0x02): 
                h['btns']['primary'] = (msg_type == 0x01) if payload[0] == 0x01 else h['btns']['primary']
                h['btns']['secondary'] = (msg_type == 0x01) if payload[0] == 0x02 else h['btns']['secondary']
                h['btns']['side_trigger'] = (msg_type == 0x01) if payload[0] == 0x03 else h['btns']['side_trigger']
                h['btns']['main_trigger'] = (msg_type == 0x01) if payload[0] == 0x04 else h['btns']['main_trigger']
            elif msg_type == 0x03: 
                h['btns']['js_x'], h['btns']['js_y'] = struct.unpack('>ii', payload)
                # print(f"Joystick update for hand {hand_id}: X {h['btns']['js_x']}, Y {h['btns']['js_y']}")
            elif msg_type == 0x04:
                print(f"Trigger hand {hand_id} error code: {payload[0]}")
            elif msg_type == 0xFF: 
                data = struct.unpack('>fffffff B', payload[:29])
                h['pos'][:] = data[0:3]    # 前3个：位置 x,y,z
                h['rot'][:] = data[3:7]    # 中间4个：四元数
                h['frame_id'] = data[7]    # 最后1个：帧ID
                # print(f"Pose update for hand {hand_id}: Pos {h['pos']} Frame ID {h['frame_id']}")
            elif msg_type == 0x00: 
                h['last_heartbeat'] = time.time()

    def get_snapshots(self):
        now = time.time()
        with self._data_lock:
            return {hid: {
                "online": (now - d['last_heartbeat']) < self._timeout,
                "pos": list(d['pos']), "rot": list(d['rot']), "btns": dict(d['btns'])
            } for hid, d in self._hands.items()}  

class FishEyeInteractor:
    def __init__(self,node: Node, on_action_callback, uds_path='/tmp/fisheye_bridge.sock'):
        self.logger = node.get_logger()

        self.uds_path = uds_path
        self.on_action_callback = on_action_callback

        self._lock = threading.Lock()
        
        self.latest_raw_pose = None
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
        self._parsers = {}
        self._lock_parse = threading.Lock()
        self.__socket_path = '/mmkv/fish_eye.sock'
        self.__run_fish = False

    def __InitSocketServer(self):
        if os.path.exists(self.__socket_path):
            os.remove(self.__socket_path)
        self.__run_fish = True
        self._server = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        self._server.bind(self.__socket_path)
        os.chmod(self.__socket_path, 0o777)
        self._server.listen(2)

        self._fish_thread = threading.Thread(target=self.__accept_loop, daemon=True)
        self._fish_thread.start()
        self.logger.info("init fish thread")

    def __accept_loop(self):
        while self.__run_fish:
            conn, _ = self._server.accept()

            with self._lock_parse:
                if len(self._parsers) >= 2:
                    conn.close()
                    self.logger.info("Too many connections, rejected.")
                    continue

                parser = UnifiedProtocolParser()
                self._parsers[conn] = parser
            self.logger.info("Client connected.")
            threading.Thread(
                target=self._client_loop,
                args=(conn, parser),
                daemon=True
            ).start()

    def _client_loop(self, conn, parser):
        try:
            while self.__run_fish:
                data = conn.recv(4096)
                if not data:
                    break
                parser.feed_data(data)
        finally:
            self.logger.info("Client disconnected.")
            conn.close()
            parser.stop()
            with self._lock_parse:
                self._parsers.pop(conn, None)
    def _start_server(self):
        if not self.__run_fish:
            self.__InitSocketServer()

    def _stop_server(self):
        self.__run_fish = False
        with self._lock_parse:
            for parse in self._parsers.values():
                if parse:
                    parse.stop()

    def start(self):
        with self._lock:
            if not self.__server_running:
                self.__server_running = True
                self._uds_thread = threading.Thread(target=self._uds_client_thread, daemon=True)
                self._uds_thread.start()
        self._start_server()

    def stop(self):
        self._running = False
        with self._lock:
            self.__server_running = False
        if self._uds_thread:
            self._uds_thread.join(timeout=1.0)
            self._uds_thread = None
        self._stop_server()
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

            with self._lock:
                self.latest_raw_pose = msg.get("data")
        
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
            is_busy = self._is_busy
            current_act = self._current_act
        hands = {0: None, 1: None}
        with self._lock_parse:
            parsers = list(self._parsers.values())

        for p in parsers:
            snaps = p.get_snapshots()
            for hid in (0, 1):
                if snaps[hid]["online"]:
                    hands[hid] = snaps[hid]

        l, r = hands[0], hands[1]
        left_pose = np.eye(4)
        right_pose = np.eye(4)
        right_pose = self.__pico_pose_to_map(r['pos'], r['rot']) if r else None

        return {
            "left": left_pose,
            "right": right_pose,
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
        
    def __build_matrix(self, pos: list, current_rot: Rotation):
        """将位置和旋转转换为 4x4 齐次变换矩阵"""
        px, py, pz = pos[0], pos[1], pos[2]

        matrix = np.eye(4)
        matrix[:3, :3] = current_rot.as_matrix()
        matrix[0, 3] = px
        matrix[1, 3] = py
        matrix[2, 3] = pz 
        return matrix

    def __pico_pose_to_map(self, pos_list: list, rot_list: list):
            """
            适配：处理从 Parser 获取的 list 格式数据
            rot_list 格式假设为 [w, x, y, z] (根据 struct 解包惯例)
            """
            qw, qx, qy, qz = rot_list[0], rot_list[1], rot_list[2], rot_list[3]
            
            try:
                right_rot = Rotation.from_quat([qx, qy, qz, qw])
                
                if not np.isclose(np.linalg.norm(right_rot.as_quat()), 1.0, atol=1e-6):
                    return None
            except Exception:
                return None

            arm_matrix = self.__build_matrix(pos_list, right_rot)

            # # 打印最终变换后的位姿信息
            # current_rot = Rotation.from_matrix(arm_matrix[:3, :3])
            # yaw, pitch, roll = current_rot.as_euler("zyx", degrees=False)
            # transition = arm_matrix[:3, 3]
            # print(f"[机械臂坐标系] r:{roll:.3f}  p:{pitch:.3f} y:{yaw:.3f}    x:{transition[0]:.3f}  y:{transition[1]:.3f}  z:{transition[2]:.3f}")

            return arm_matrix
