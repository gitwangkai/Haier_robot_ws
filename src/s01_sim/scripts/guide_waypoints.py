#!/usr/bin/env python3
"""Send named simulation tour poses to Nav2; it deliberately has no voice or hardware output."""
import argparse
import math
import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateThroughPoses
from rclpy.action import ActionClient
from rclpy.node import Node

WAYPOINTS = {'FrontDesk': (-4.5, -4.0, 0.0), 'ExhibitA': (-1.5, 2.5, 0.0),
             'ExhibitB': (3.0, 2.0, math.pi), 'Dock': (-5.8, -5.8, 0.0)}


class GuideWaypoints(Node):
    def __init__(self):
        super().__init__('s01_guide_waypoints')
        self.client = ActionClient(self, NavigateThroughPoses, 'navigate_through_poses')

    def pose(self, name):
        x, y, yaw = WAYPOINTS[name]
        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x, pose.pose.position.y = x, y
        pose.pose.orientation.z, pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        return pose

    def run(self, names):
        if not self.client.wait_for_server(timeout_sec=15.0):
            raise RuntimeError('Nav2 NavigateThroughPoses action server is unavailable')
        goal = NavigateThroughPoses.Goal()
        goal.poses = [self.pose(name) for name in names]
        future = self.client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future)
        handle = future.result()
        if handle is None or not handle.accepted:
            raise RuntimeError('Nav2 rejected guide route')
        result = handle.get_result_async()
        rclpy.spin_until_future_complete(self, result)
        return result.result().status


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('waypoints', nargs='*', default=['FrontDesk', 'ExhibitA', 'ExhibitB', 'Dock'], choices=WAYPOINTS)
    args = parser.parse_args()
    rclpy.init()
    node = GuideWaypoints()
    try:
        status = node.run(args.waypoints)
        node.get_logger().info(f'Guide route finished with Nav2 status {status}')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
