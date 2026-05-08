import json
import socket
import threading
import time

import numpy as np
from scipy.spatial.transform import Rotation
import rclpy

# module logger
LOG = rclpy.logging.get_logger('pico_reader')


class PicoReader:
    """TCP client used to mirror Pico VR controller poses and buttons."""
    def __init__(self, ip_address: str, port: int):
        self._ip_address = ip_address
        self.__port = port
        self.__running = False
        self.last_transforms = {}
        self.last_buttons = {}
        self._lock = threading.Lock()
        self.__retry_count = 0
        self.__max_retry_display = 5
        self.__connection_status = False

    def start(self):
        if self.__running:
            return
        self.__running = True
        self.__thread = threading.Thread(target=self._socket_thread_func, daemon=True)
        self.__thread.start()
        LOG.info(f"PicoReader started, waiting for {self._ip_address}:{self.__port}")

    def stop(self):
        if not self.__running:
            return
        self.__running = False
        if hasattr(self, '__thread'):
            self.__thread.join(timeout=1)
        LOG.info("PicoReader stopped")
        self.__connection_status = False

    def _socket_thread_func(self):
        while self.__running:
            client_socket = None
            try:
                client_socket = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
                client_socket.settimeout(5)

                if self.__retry_count == 0:
                    LOG.info(f"Connecting to VR server {self._ip_address}:{self.__port}...")
                elif self.__retry_count < self.__max_retry_display:
                    LOG.info(f"Retrying connection... ({self.__retry_count + 1})")
                elif self.__retry_count == self.__max_retry_display:
                    LOG.info("Continuing to wait for server (further retries suppressed)...")

                client_socket.connect((self._ip_address, self.__port))
                self.__retry_count = 0
                LOG.info("VR server connected. Receiving data...")

                client_socket.settimeout(None)
                buffer = ""

                while self.__running:
                    chunk = client_socket.recv(4096)
                    if not chunk:
                        LOG.info("VR server closed the connection")
                        break

                    buffer += chunk.decode('utf-8', errors='ignore')

                    while '\n' in buffer:
                        line, buffer = buffer.split('\n', 1)
                        if not line.strip():
                            continue
                        self.__connection_status = True
                        try:
                            vr_data = json.loads(line)
                            self.__process_arm_data(vr_data)
                        except json.JSONDecodeError:
                            continue
                        except Exception as exc:  # pragma: no cover - debugging aid
                            LOG.info(f"Data processing error: {exc}")

            except (socket.timeout, ConnectionError, OSError) as exc:
                self.__connection_status = False
                self.__retry_count += 1
                if self.__retry_count <= self.__max_retry_display:
                    LOG.info(f"Connection unavailable ({type(exc).__name__}), retrying in 3s...")
            except Exception as exc:  # pragma: no cover
                self.__connection_status = False
                LOG.info(f"Unexpected socket exception: {exc}")
            finally:
                if client_socket:
                    client_socket.close()
                if self.__running:
                    time.sleep(3)

    def __build_matrix(self, pos, current_rot: Rotation):
        px, py, pz = pos.get('x', 0), pos.get('y', 0), pos.get('z', 0)
        current_rot = current_rot.inv()

        matrix = np.eye(4)
        matrix[:3, :3] = current_rot.as_matrix()
        matrix[0, 3] = px
        matrix[1, 3] = py
        matrix[2, 3] = -pz
        return matrix

    def __pico_pose_to_map(self, pose, quat):
        qx, qy, qz, qw = quat.get('x', 0), quat.get('y', 0), quat.get('z', 0), quat.get('w', 1)

        try:
            right_rot = Rotation.from_quat([qx, qy, -qz, qw])
            normalized_quat = right_rot.as_quat()
            norm = np.linalg.norm(normalized_quat)
            if not np.isclose(norm, 1.0, atol=1e-6):
                LOG.info("Invalid quaternion magnitude")
                return None
        except (ValueError, TypeError) as exc:
            LOG.info(f"Invalid quaternion: {exc}")
            return None

        pico_matrix = self.__build_matrix(pose, right_rot)
        adj_mat = np.array([
            [0, 0, -1, 0],
            [-1, 0, 0, 0],
            [0, 1, 0, 0],
            [0, 0, 0, 1],
        ])
        arm_matrix = adj_mat @ pico_matrix @ adj_mat.T
        # current_rot = Rotation.from_matrix(arm_matrix[:3,:3])
        # yaw,pitch,roll = current_rot.as_euler("zyx",degrees=False)
        # transition = arm_matrix[:3,3]
        # print(f"r:{roll}  p:{pitch} y:{yaw}    x:{transition[0]}  y:{transition[1]}  z:{transition[2]}")
        return arm_matrix

    def __process_arm_data(self, vr_data):
        try:
            lp = vr_data.get('leftPosition', {})
            lr = vr_data.get('leftRotation', {})
            rp = vr_data.get('rightPosition', {})
            rr = vr_data.get('rightRotation', {})

            transformations = {
                key: val
                for key, val in [
                    ('left', self.__pico_pose_to_map(lp, lr)),
                    ('right', self.__pico_pose_to_map(rp, rr)),
                ]
                if val is not None
            }
            buttons = {
                'A': vr_data.get('isRightPrimary', False),
                'B': vr_data.get('isRightSecondary', False),
                'RG': vr_data.get('isRightSecondary', False),
                'rightTrig': vr_data.get('rightTrigger', 0.0),
                'X': vr_data.get('isLeftPrimary', False),
                'Y': vr_data.get('isLeftSecondary', False),
                'leftTrig': vr_data.get('leftTrigger', 0.0),
                'LG': vr_data.get('isLeftSecondary', False),
                'rightJS': (
                    vr_data.get('rightJoystick', {}).get('x', 0.0),
                    vr_data.get('rightJoystick', {}).get('y', 0.0),
                ),
                'leftJS': (
                    vr_data.get('leftJoystick', {}).get('x', 0.0),
                    vr_data.get('leftJoystick', {}).get('y', 0.0),
                ),
            }
            with self._lock:
                self.last_transforms = transformations
                self.last_buttons = buttons
        except Exception as exc:  # pragma: no cover - runtime diagnostics
            LOG.info(f"Failed to parse VR data: {exc}")

    def get_transformations_and_buttons(self):
        with self._lock:
            return self.last_transforms, self.last_buttons
        
    def is_connected(self):
        return self.__connection_status
