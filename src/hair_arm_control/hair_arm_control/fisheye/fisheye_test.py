import os
import struct
import threading
import time
import collections
import socket
from typing import Dict, Any
import numpy as np
from scipy.spatial.transform import Rotation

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

class VRDeviceManager:
    # def __init__(self, socket_path='/tmp/fish_eye.sock'):
    def __init__(self, socket_path='/mmkv/fish_eye.sock'):
        self.__server_running = False
        self.__socket_path = socket_path
        self._parsers = {}
        self._lock = threading.Lock()


    def __InitSocketServer(self):
        if os.path.exists(self.__socket_path):
            os.remove(self.__socket_path)
        self.__server_running = True
        self._server = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        self._server.bind(self.__socket_path)
        os.chmod(self.__socket_path, 0o777)
        self._server.listen(2)
        threading.Thread(target=self.__accept_loop, daemon=True).start()
        print("VR Server started.")

    def __accept_loop(self):
        while self.__server_running:
            conn, _ = self._server.accept()

            with self._lock:
                if len(self._parsers) >= 2:
                    conn.close()
                    print("Too many connections, rejected.")
                    continue

                parser = UnifiedProtocolParser()
                self._parsers[conn] = parser
            print("Client connected.")
            threading.Thread(
                target=self._client_loop,
                args=(conn, parser),
                daemon=True
            ).start()

    def _client_loop(self, conn, parser):
        try:
            while self.__server_running:
                data = conn.recv(4096)
                if not data:
                    break
                parser.feed_data(data)
        finally:
            print("Client disconnected.")
            conn.close()
            parser.stop()
            with self._lock:
                self._parsers.pop(conn, None)
    def start_server(self):
        if not self.__server_running:
            self.__InitSocketServer()

    def stop_server(self):
        self.__server_running = False
        for parse in self._parsers.values():
            if parse:
                parse.stop()

    def __build_matrix(self, pos: list, current_rot: Rotation):
        """将位置和旋转转换为 4x4 齐次变换矩阵"""
        px, py, pz = pos[0], pos[1], pos[2]
        # inv_rot = current_rot.inv()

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

            # pico_matrix = self.__build_matrix(pos_list, right_rot)

            # adj_mat = np.array([
            #     [0, 0, 1, 0], 
            #     [0, -1, 0, 0], 
            #     [1, 0, 0, 0], 
            #     [0, 0, 0, 1]   
            # ])

            # return adj_mat @ pico_matrix @ adj_mat.T
            # arm_matrix = adj_mat @ pico_matrix @ adj_mat.T

            arm_matrix = self.__build_matrix(pos_list, right_rot)

            # # 打印最终变换后的位姿信息
            # current_rot = Rotation.from_matrix(arm_matrix[:3, :3])
            # yaw, pitch, roll = current_rot.as_euler("zyx", degrees=False)
            # transition = arm_matrix[:3, 3]
            # print(f"[机械臂坐标系] r:{roll:.3f}  p:{pitch:.3f} y:{yaw:.3f}    x:{transition[0]:.3f}  y:{transition[1]:.3f}  z:{transition[2]:.3f}")

            return arm_matrix


    def get_transformations_and_buttons(self) -> tuple[Dict, Dict]:
        hands = {0: None, 1: None}
        with self._lock:
            parsers = list(self._parsers.values())

        for p in parsers:
            snaps = p.get_snapshots()
            for hid in (0, 1):
                if snaps[hid]["online"]:
                    hands[hid] = snaps[hid]

        l, r = hands[0], hands[1]
        
        # 构建最终输出
        transformations = {
            # 'l': self.__pico_pose_to_map(l['pos'], l['rot']) if l else None,
            'r': self.__pico_pose_to_map(r['pos'], r['rot']) if r else None
        }

        buttons = {
            'r_online': bool(r),
            'l_online': bool(l),
            'A': r['btns']['primary'] if r else False,
            'B': r['btns']['secondary'] if r else False,
            'X': l['btns']['primary'] if l else False,
            'Y': l['btns']['secondary'] if l else False,
            'RG': r['btns']['side_trigger'] if r else False,
            'LG': l['btns']['side_trigger'] if l else False,
            'rightTrig': r['btns']['main_trigger'] if r else 0.0,
            'leftTrig': l['btns']['main_trigger'] if l else 0.0,
            'rightJS': (r['btns']['js_x'], r['btns']['js_y']) if r else (0.0, 0.0),
            'leftJS': (l['btns']['js_x'], l['btns']['js_y']) if l else (0.0, 0.0),
        }
        return transformations, buttons

    
if __name__ == "__main__":
    manager = VRDeviceManager()
    manager.start_server()
    try:
        while True:
            # transformations, buttons = manager.get_transformations_and_buttons()
            # print(f"数据快照: {transformations['r']}, 按钮状态: {buttons}")
            # print(f"Left Online: {buttons['r_online']}, Right Online: {buttons['r_online']}")
            time.sleep(0.05)
    except KeyboardInterrupt:
        pass
    finally:
        manager.stop_server()