import socket
import json
import threading
import time
import numpy as np
import collections
import struct
import os
from scipy.spatial.transform import Rotation
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from std_msgs.msg import String
from hair_arm_control.fisheye.pose_shared_memory import PoseSharedMemory

_RT_QOS = QoSProfile(
    reliability=ReliabilityPolicy.BEST_EFFORT,
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
)

LOG = rclpy.logging.get_logger('fisheye_bluetooth_node')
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
    def __init__(self, pose_shm: PoseSharedMemory, timeout: float = 2.0):
        self._timeout = timeout
        self._pose_shm = pose_shm
        self.__frame_header = b'\xFE\x04\x08'
        self.__min_frame_size = 8
        
        # 内存安全设置
        self.__max_buffer_size = 1024 * 512 # 512KB 水位线
        self._raw_chunks = collections.deque(maxlen=self.__max_buffer_size)
        self._data_ready_event = threading.Event()

        # 心跳时间戳（独立于位姿，无需共享锁）
        self._last_heartbeat = {0: 0.0, 1: 0.0}
        self._last_pose_update = {0: 0.0, 1: 0.0}

        self._running = True
        self._worker_thread = threading.Thread(target=self._parsing_worker, name="VRParser", daemon=True)
        self._worker_thread.start()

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
                    LOG.info(f"Error processing frame: {e}")
                    if 'frame_mv' in locals(): frame_mv.release()
                    del local_buffer[:1]

    def _dispatch_frame(self, frame: memoryview):
        msg_type = frame[3]
        if msg_type not in (0xFF, 0x00):
            return
        hand_id = frame[4]
        if hand_id not in (0, 1):
            return

        if msg_type == 0xFF:
            payload = frame[6:-2]
            data = struct.unpack('>fffffff B', payload[:29])
            pos = data[0:3]
            rot = data[3:7]  # w, x, y, z
            self._write_pose_to_shm(hand_id, pos, rot)
            self._last_pose_update[hand_id] = time.time()
        elif msg_type == 0x00:
            self._last_heartbeat[hand_id] = time.time()

    def _write_pose_to_shm(self, hand_id: int, pos: tuple, rot: tuple):
        """解析完立即写入共享内存（seqlock 保证进程安全）"""
        qw, qx, qy, qz = rot
        try:
            r = Rotation.from_quat([qx, qy, qz, qw])
            if not np.isclose(np.linalg.norm(r.as_quat()), 1.0, atol=1e-6):
                return
        except Exception:
            return

        matrix = np.eye(4)
        matrix[:3, :3] = r.as_matrix()
        matrix[0, 3] = pos[0]
        matrix[1, 3] = pos[1]
        matrix[2, 3] = pos[2]

        self._pose_shm.write_pose(hand_id, matrix)

    def get_pose_online_status(self) -> dict:
        """返回左右手位姿数据（0xFF）是否在超时内更新过"""
        now = time.time()
        return {
            hid: (now - self._last_pose_update[hid]) < self._timeout
            for hid in (0, 1)
        }

    def get_heartbeat_online_status(self) -> dict:
        now = time.time()
        return {
            hid: (now - self._last_heartbeat[hid]) < self._timeout
            for hid in (0, 1)
        }

class FisheyeBluetoothNode(Node):
    def __init__(self):
        super().__init__('fisheye_bluetooth_node')
        self.logger = self.get_logger()

        self._parsers = {}
        self._lock_parse = threading.Lock()
        self.__socket_path = '/mmkv/fish_eye.sock'
        self.__run_fish = False

        # ── 共享内存 ──
        self._pose_shm = PoseSharedMemory(create=True)
        self._pose_shm.open()

        self._fish_thread = None

        # ── 手柄定位状态发布 ──
        self._hand_status_pub = self.create_publisher(String, '/fisheye_hand_status', _RT_QOS)
        self.create_timer(0.1, self._publish_hand_status)
        from hair_arm_control.version.version import __version__, __build_time__
        self.get_logger().info(f"Version: {__version__} Build Time: {__build_time__}")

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
            try:
                conn, _ = self._server.accept()
            except OSError:
                break

            with self._lock_parse:
                if len(self._parsers) >= 2:
                    conn.close()
                    self.logger.info("Too many connections, rejected.")
                    continue

                parser = UnifiedProtocolParser(self._pose_shm)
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
        try:
            self._server.close()
        except Exception:
            pass
        with self._lock_parse:
            for parse in self._parsers.values():
                if parse:
                    parse.stop()
        if self._fish_thread:
            self._fish_thread.join(timeout=2.0)
            self._fish_thread = None

    def _publish_hand_status(self):
        """10Hz 发布左右鱼眼手柄定位数据是否有更新（0xFF 帧）"""
        with self._lock_parse:
            parsers = list(self._parsers.values())

        left_online = False
        right_online = False
        for p in parsers:
            online = p.get_pose_online_status()
            if not left_online:
                left_online = online.get(0, False)
            if not right_online:
                right_online = online.get(1, False)
            if left_online and right_online:
                break

        payload = {
            "left_online": left_online,
            "right_online": right_online,
        }
        msg = String()
        msg.data = json.dumps(payload)
        self._hand_status_pub.publish(msg)

    def start(self):
        self._start_server()

    def stop(self):
        self._stop_server()
        self._pose_shm.unlink()
        self._pose_shm.close()


def main():
    rclpy.init()
    node = FisheyeBluetoothNode()
    node.start()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop()


if __name__ == '__main__':
    main()
