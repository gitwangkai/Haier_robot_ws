#!/usr/bin/env python3
"""End-to-end ROS 2 check for global_relocalization.py.

Run inside a ROS 2 Humble environment with rclpy, tf2_ros and scipy:

    python3 tests/ros2/global_relocalization_ros2_check.py

The script publishes a synthetic transient-local map, a laser scan and a
map->odom->base_footprint TF tree whose map pose starts away from the truth.
It passes when the node publishes /initialpose within tolerance and completes
its three-scan verification after the harness simulates Cartographer accepting
the pose.
"""

import math
import sys
import threading
import time
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
from nav_msgs.msg import OccupancyGrid
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src/aid_cartographer/scripts"))
from global_relocalization import GlobalRelocalization

RES = 0.05
WIDTH = 240
HEIGHT = 200
TRUE_POSE = (3.2, 3.5, 0.5)
WRONG_POSE = (6.0, 5.0, -0.8)
RAYS = 720
DOCK_HOLD = 6.0


def build_map():
    grid = np.full((HEIGHT, WIDTH), -1, dtype=np.int8)
    grid[2:HEIGHT - 2, 2:WIDTH - 2] = 0
    grid[0:2, :] = 100
    grid[HEIGHT - 2:, :] = 100
    grid[:, 0:2] = 100
    grid[:, WIDTH - 2:] = 100
    grid[86:90, 40:90] = 100
    grid[40:90, 40:44] = 100
    grid[126:134, 126:134] = 100
    grid[146:156, 186:196] = 100
    grid[56:64, 196:216] = 100
    grid[166:174, 96:116] = 100
    grid[26:34, 86:94] = 100
    grid[120:140, 150:158] = 100
    return grid


GRID = build_map()
ANGLES = np.linspace(-math.pi, math.pi, RAYS, endpoint=False)


def raycast(pose):
    x, y, yaw = pose
    ranges = np.empty(RAYS, dtype=float)
    for index, angle in enumerate(ANGLES):
        dx, dy = math.cos(yaw + angle), math.sin(yaw + angle)
        distance = 0.30
        hit = 10.0
        while distance < 10.0:
            col = int((x + dx * distance) / RES)
            row = int((y + dy * distance) / RES)
            if not (0 <= row < HEIGHT and 0 <= col < WIDTH) or GRID[row, col] >= 65:
                hit = distance
                break
            distance += 0.02
        ranges[index] = hit
    return ranges


TRUE_RANGES = raycast(TRUE_POSE)


def yaw_of(quaternion):
    return math.atan2(2 * (quaternion.w * quaternion.z + quaternion.x * quaternion.y),
                      1 - 2 * (quaternion.y ** 2 + quaternion.z ** 2))


def compose(parent, child):
    x, y, heading = parent
    dx, dy, turn = child
    return (x + math.cos(heading) * dx - math.sin(heading) * dy,
            y + math.sin(heading) * dx + math.cos(heading) * dy, heading + turn)


def inverse(pose):
    x, y, heading = pose
    return (-math.cos(heading) * x - math.sin(heading) * y,
            math.sin(heading) * x - math.cos(heading) * y, -heading)


class Harness(Node):
    def __init__(self):
        super().__init__("global_relocalization_test")
        map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.map_publisher = self.create_publisher(OccupancyGrid, "/map", map_qos)
        self.scan_publisher = self.create_publisher(LaserScan, "/scan", qos_profile_sensor_data)
        self.dock_publisher = self.create_publisher(String, "/dock_state", 10)
        self.tf_publisher = TransformBroadcaster(self)
        self.static_publisher = StaticTransformBroadcaster(self)
        self.create_subscription(PoseWithCovarianceStamped, "/initialpose",
                                 self.on_initialpose, 10)
        self.initialpose = None
        self.initialpose_at = None
        self.map_error = (0.0, 0.0, 0.0, 0.0)
        self.map_pose = WRONG_POSE

        transform = TransformStamped()
        transform.header.stamp = self.get_clock().now().to_msg()
        transform.header.frame_id = "base_footprint"
        transform.child_frame_id = "laser"
        transform.transform.rotation.w = 1.0
        self.static_publisher.sendTransform(transform)

    def publish_map(self):
        message = OccupancyGrid()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = "map"
        message.info.resolution = RES
        message.info.width = WIDTH
        message.info.height = HEIGHT
        message.info.origin.orientation.w = 1.0
        message.data = GRID.ravel().tolist()
        self.map_publisher.publish(message)

    def publish_scan(self, stamp):
        message = LaserScan()
        message.header.stamp = stamp
        message.header.frame_id = "laser"
        message.angle_min = -math.pi
        message.angle_increment = 2 * math.pi / RAYS
        message.angle_max = math.pi
        message.range_min = 0.1
        message.range_max = 12.0
        message.ranges = TRUE_RANGES.tolist()
        self.scan_publisher.publish(message)

    def publish_tf(self, stamp):
        map_to_odom = compose(self.map_pose, inverse(TRUE_POSE))
        for parent, child, pose in (("map", "odom", map_to_odom),
                                    ("odom", "base_footprint", TRUE_POSE)):
            transform = TransformStamped()
            transform.header.stamp = stamp
            transform.header.frame_id = parent
            transform.child_frame_id = child
            transform.transform.translation.x = pose[0]
            transform.transform.translation.y = pose[1]
            transform.transform.rotation.z = math.sin(pose[2] / 2)
            transform.transform.rotation.w = math.cos(pose[2] / 2)
            self.tf_publisher.sendTransform(transform)

    def publish_dock(self, state):
        message = String()
        message.data = state
        self.dock_publisher.publish(message)

    def on_initialpose(self, message):
        self.initialpose = message
        self.initialpose_at = time.monotonic()
        pose = message.pose.pose
        yaw = yaw_of(pose.orientation)
        self.map_error = (pose.position.x, pose.position.y, yaw,
                          math.hypot(pose.position.x - TRUE_POSE[0],
                                     pose.position.y - TRUE_POSE[1]))
        self.map_pose = (pose.position.x, pose.position.y, yaw)


def main():
    rclpy.init()
    reloc = GlobalRelocalization()
    harness = Harness()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(reloc)
    executor.add_node(harness)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()

    started = time.monotonic()
    saw_verifying = False
    verified_at = None
    dock_released = False
    try:
        while time.monotonic() - started < 40.0:
            elapsed = time.monotonic() - started
            stamp = harness.get_clock().now().to_msg()
            harness.publish_tf(stamp)
            harness.publish_scan(stamp)
            if elapsed < 1.0:
                harness.publish_map()
            if elapsed < DOCK_HOLD:
                harness.publish_dock("goto_dock_pose")
                if harness.initialpose is not None:
                    print("FAIL: /initialpose published while docking")
                    return 1
            else:
                dock_released = True
                harness.publish_dock("undock")
            if reloc.verifying:
                saw_verifying = True
            if (harness.initialpose is not None and saw_verifying
                    and not reloc.verifying and reloc.anchor is None
                    and time.monotonic() - harness.initialpose_at < 5.0):
                verified_at = time.monotonic()
                break
            time.sleep(0.10)
    finally:
        executor.shutdown()
        reloc.worker.shutdown(wait=True)
        reloc.destroy_node()
        harness.destroy_node()
        rclpy.try_shutdown()

    if harness.initialpose is None:
        print("FAIL: no /initialpose within 40 s")
        return 1
    x, y, yaw, error = harness.map_error
    yaw_error = abs(math.remainder(yaw - TRUE_POSE[2], 2 * math.pi))
    print(f"published x={x:.3f} y={y:.3f} yaw={math.degrees(yaw):.2f}deg")
    print(f"true      x={TRUE_POSE[0]:.3f} y={TRUE_POSE[1]:.3f} "
          f"yaw={math.degrees(TRUE_POSE[2]):.2f}deg")
    print(f"error     {error:.3f} m / {math.degrees(yaw_error):.2f} deg")
    print(f"verification_completed={verified_at is not None}")
    print(f"dock_gate_respected={dock_released}")
    if error > 0.25 or yaw_error > math.radians(5.0):
        print("FAIL: pose outside tolerance")
        return 1
    if verified_at is None:
        print("FAIL: verification did not complete")
        return 1
    print("PASS")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
