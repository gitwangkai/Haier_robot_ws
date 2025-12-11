#!/usr/bin/env python3
"""Simple ROS2 client to test add_forbidden/update_forbidden service."""
import rclpy
from rclpy.node import Node

from aid_robot_msgs.srv import ForbiddenSet
from aid_robot_msgs.msg import StartToEndPoint
from geometry_msgs.msg import Point32


def main():
    rclpy.init()
    node = rclpy.create_node('test_set_forbidden_client')

    client = node.create_client(ForbiddenSet, 'add_forbidden')
    if not client.wait_for_service(timeout_sec=5.0):
        node.get_logger().error('Service "add_forbidden" not available')
        rclpy.shutdown()
        return

    req = ForbiddenSet.Request()
    # Adjust map_id/frame_id as appropriate for your environment
    req.map_id = 3
    req.frame_id = 'map'

    # Create one forbidden line from (1,2,0) to (3,4,0)
    line = StartToEndPoint()
    line.start = Point32()
    line.start.x = 1.0
    line.start.y = 2.0
    line.start.z = 0.0
    line.end = Point32()
    line.end.x = 3.0
    line.end.y = 4.0
    line.end.z = 0.0

    req.lines = [line,line]

    fut = client.call_async(req)
    rclpy.spin_until_future_complete(node, fut, timeout_sec=10.0)

    if fut.done() and fut.result() is not None:
        res = fut.result()
        print('Service response:')
        print('  success:', getattr(res, 'success', None))
        print('  message:', getattr(res, 'message', None))
    else:
        print('Service call failed or timed out')

    client = node.create_client(ForbiddenSet, 'update_forbidden')



    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
