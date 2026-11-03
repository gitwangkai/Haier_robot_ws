#!/usr/bin/env python3

import rclpy
from rclpy.executors import ExternalShutdownException
import time
import json
import threading
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor

from std_msgs.msg import String
from aid_robot_msgs.srv import GeneralInterface


class SystemInitManager(Node):

    def __init__(self):
        super().__init__('system_init_manage')
        self.__lock = threading.Lock()
        self.status_pub = self.create_publisher(String, "/system_init_status", 10)
        self.status_client = self.create_client(GeneralInterface, '/aid_sensor_node_status')

        # percent tracking
        self.start_time = time.time()
        self.percent = 0
        self.duration_time = 42.0

        # service result
        self.node_status = {"status": False, "nodes": []}
        self.sensor_status = {"status": False, "sensors": []}

        # service state
        self.service_called = False           # 是否已经发送请求
        self.service_finished = False         # 服务返回成功
        self.allow_call = True                # 是否允许再次请求

        # timer
        self.create_timer(0.1, self.timer_callback)

        # request thread
        self.service_thread = threading.Thread(
            target=self.service_request_worker, daemon=True
        )
        self.service_thread.start()
        self.get_logger().info("system_init_manage init success")

    # ----------------------------
    # Timer：仅负责发布消息
    # ----------------------------
    def timer_callback(self):
        with self.__lock:
            finish_status = self.service_finished
        if not finish_status:
            elapsed = time.time() - self.start_time
            self.percent = min(int((elapsed / self.duration_time) * 100), 100)

            if not self.service_called:
                # 未成功前最大 99
                self.percent = min(self.percent, 99)

        msg = String()
        with self.__lock:
            msg.data = json.dumps({
                "percent": self.percent,
                "node_status": self.node_status,
                "sensor_status": self.sensor_status
            }, ensure_ascii=False)

        self.status_pub.publish(msg)

    # ----------------------------
    # 后台线程：持续重试服务直到成功
    # ----------------------------
    def service_request_worker(self):
        while rclpy.ok():
            with self.__lock:
                finish_status = self.service_finished
                percent = self.percent
            if percent >= 99 and self.allow_call and not finish_status:
                self.try_call_service()

            time.sleep(0.5)  

    # ----------------------------
    # 发一次服务（非阻塞），错误不退出
    # ----------------------------
    def try_call_service(self):
        if not self.status_client.wait_for_service(timeout_sec=0.5):
            self.get_logger().warn("Service not available, retrying...")
            return

        self.get_logger().info("Sending service request...")

        req = GeneralInterface.Request()
        req.body = json.dumps({"type": 1})

        future = self.status_client.call_async(req)
        future.add_done_callback(self.service_response_callback)

        self.service_called = True
        self.allow_call = False  # 暂停，等 callback 结果

    # ----------------------------
    # 处理返回，失败则允许再次请求
        # ----------------------------
    def service_response_callback(self, future):
        try:
            resp = future.result()
            resp_json = json.loads(resp.result)

            # 判断 success
            success = resp_json.get("success", False)
            msg = resp_json.get("msg", "")

            if not success:
                self.get_logger().error(f"Service returned error: {msg}")
                # 重置状态，允许继续尝试请求
                self.allow_call = True
                self.service_called = False
                return

      
            data = resp_json.get("data", {})
            if not isinstance(data, dict):
                self.get_logger().error("Service data format invalid")
                self.allow_call = True
                self.service_called = False
                return


            with self.__lock:
                self.node_status = data.get("node_status")
                self.sensor_status = data.get("sensor_status")

                self.percent = 100
                self.service_finished = True

            self.get_logger().info("Init finished! percent = 100")

        except Exception as e:
            self.get_logger().error(f"Service call failed: {e}")

            # 允许下一轮重新尝试
            self.allow_call = True
            self.service_called = False


def main(args=None):
    rclpy.init(args=args)
    node = SystemInitManager()
    executor = SingleThreadedExecutor()
    executor.add_node(node)

    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    except ExternalShutdownException:
        # 外部(进程组/launch)已触发 shutdown，属正常退出
        pass
    finally:
        executor.shutdown()
        node.destroy_node()


if __name__ == "__main__":
    main()
