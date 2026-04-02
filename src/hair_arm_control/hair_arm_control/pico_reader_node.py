import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from aid_robot_msgs.srv import ArmControl
import json
import numpy as np
from harm_arm_control.pico.pico_reader import PicoReader
import threading
import queue

class PicoReaderManager(Node):
    def __init__(self, ip='192.168.112.86', port=12345, publish_period=0.02):
        super().__init__('pico_reader_manager')
        self.pico = PicoReader(ip, port)
        self.pico.start()
        self.publisher = self.create_publisher(String, '/arm_transform_pose', 10)
        self.cli = self.create_client(ArmControl, '/arm_control_act')
        self.timer = self.create_timer(publish_period, self.timer_callback)
        self.last_buttons = None
        self.lock = threading.Lock()
        self._srv_queue = queue.Queue()
        self._srv_thread = threading.Thread(target=self._srv_worker, daemon=True)
        self._srv_thread.start()
        self.last_right_trig = None
        self.get_logger().info('PicoReaderManager started')

    def timer_callback(self):
        # 只负责发布右手齐次矩阵
        transforms, buttons = self.pico.get_transformations_and_buttons()
        r_mat = transforms.get('r')
        if r_mat is not None:
            msg = String()
            msg.data = json.dumps({'r': r_mat.tolist()})
            self.publisher.publish(msg)
        # 检查按键信息变化，放入服务队列
        with self.lock:
            if self.last_buttons is not None and buttons != self.last_buttons:
                for key in buttons:
                    if buttons[key] != self.last_buttons.get(key):
                        if key == 'A' and buttons[key]:
                            self._srv_queue.put(('start', {}))
                        elif key == 'B' and buttons[key]:
                            self._srv_queue.put(('stop', {}))
                        elif key == 'X':
                            if buttons[key]:
                                self._srv_queue.put(('move', {"moving": True}))
                            else:
                                self._srv_queue.put(('move', {"moving": False}))
                        elif key == 'Y' and buttons[key]:
                            self._srv_queue.put(('init', {}))
                # rightTrig单独做上升沿/下降沿检测
                right_trig = buttons.get('rightTrig', 0.0)
                if self.last_right_trig is not None and abs(right_trig - self.last_right_trig) > 1e-3:
                    if right_trig > 0.9:
                        self._srv_queue.put(('open', {}))
                    elif right_trig < 0.1:
                        self._srv_queue.put(('close', {}))
                self.last_right_trig = right_trig
            self.last_buttons = buttons.copy() if buttons else None

    def send_arm_control_async(self, act, data=None):
        req = ArmControl.Request()
        reqid = int(rclpy.clock.Clock().now().nanoseconds)
        req.request = json.dumps({
            'reqid': reqid,
            'act': act,
            'data': json.dumps(data) if data is not None else ''
        })
        while not self.cli.wait_for_service(timeout_sec=0.5):
            self.get_logger().info('/arm_control 服务不可用，等待中...')
        future = self.cli.call_async(req)
        future.add_done_callback(self.arm_control_response_cb)
        self.get_logger().info(f'已发送指令: {act}, reqid={reqid}, data={data}')

    def _srv_worker(self):
        while True:
            item = self._srv_queue.get()
            if item is None:
                break
            act, data = item
            self.send_arm_control_async(act, data)

    def arm_control_response_cb(self, future):
        try:
            resp = future.result()
            self.get_logger().info(f'/arm_control 响应: {resp.response}')
        except Exception as e:
            self.get_logger().info(f'/arm_control 调用异常: {e}')

    def destroy_node(self):
        self.pico.stop()
        self._srv_queue.put(None)
        if hasattr(self, '_srv_thread'):
            self._srv_thread.join(timeout=1)


def main(args=None):
    rclpy.init()
    node = PicoReaderManager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()

