#!/usr/bin/env python3
"""Replay a real robot fixture through the complete global relocalization node.

The fixture is produced by ``reloc_field_probe.py`` on the robot and contains
the production Cartographer grid, real LaserScan frames, the laser mount and
both odom and map truth poses.  This test publishes a deliberately wrong
map->odom transform first, then switches to the truth after the node submits
``/initialpose``.  It passes only when the submitted pose is accurate and the
node completes its three-frame verification.

Run inside a ROS 2 Humble environment:

    python3 tests/ros2/global_relocalization_live_fixture_check.py \
      --fixture /private/tmp/reloc_live_fixture.npz
"""

import argparse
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
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src/aid_cartographer/scripts"))
from global_relocalization import GlobalRelocalization


def compose(parent, child):
    x, y, heading = parent
    dx, dy, turn = child
    return (
        x + math.cos(heading) * dx - math.sin(heading) * dy,
        y + math.sin(heading) * dx + math.cos(heading) * dy,
        heading + turn,
    )


def inverse(pose):
    x, y, heading = pose
    return (
        -math.cos(heading) * x - math.sin(heading) * y,
        math.sin(heading) * x - math.cos(heading) * y,
        -heading,
    )


def yaw_of(quaternion):
    return math.atan2(
        2 * (quaternion.w * quaternion.z + quaternion.x * quaternion.y),
        1 - 2 * (quaternion.y ** 2 + quaternion.z ** 2),
    )


def ray_ranges(raw):
    values = np.asarray(raw, dtype=float)
    values[~np.isfinite(values)] = np.inf
    return values.tolist()


class FixtureHarness(Node):
    def __init__(self, fixture):
        super().__init__("global_relocalization_fixture_harness")
        self.grid = np.asarray(fixture["grid"], dtype=np.int8)
        self.resolution = float(fixture["resolution"])
        self.origin = tuple(float(value) for value in fixture["origin"])
        self.ranges = np.asarray(fixture["ranges"], dtype=float)
        self.mount = tuple(float(value) for value in fixture["mounts"][0])
        self.odom = np.asarray(fixture["odom_poses"], dtype=float)
        self.truth = np.asarray(fixture["true_poses"], dtype=float)
        self.angle_min = float(fixture["angle_min"])
        self.angle_increment = float(fixture["angle_increment"])
        self.range_min = float(fixture["range_min"])
        self.range_max = float(fixture["range_max"])
        self.scan_frame = str(fixture["scan_frame"])
        self.map_frame = str(fixture["map_frame"])
        self.true_pose = tuple(float(value) for value in self.truth[0])
        self.wrong_pose = (
            self.true_pose[0] + 2.5,
            self.true_pose[1] - 1.7,
            self.true_pose[2] + 0.9,
        )
        self.accepted = False
        self.initialpose = None
        self.initialpose_at = None
        self.initialpose_count = 0
        self.map_published = False

        map_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.map_publisher = self.create_publisher(OccupancyGrid, "/map", map_qos)
        self.scan_publisher = self.create_publisher(
            LaserScan, "/scan", qos_profile_sensor_data
        )
        self.tf_publisher = TransformBroadcaster(self)
        self.static_publisher = StaticTransformBroadcaster(self)
        self.create_subscription(
            PoseWithCovarianceStamped, "/initialpose", self.on_initialpose, 10
        )

        mount = TransformStamped()
        mount.header.stamp = self.get_clock().now().to_msg()
        mount.header.frame_id = "base_footprint"
        mount.child_frame_id = self.scan_frame
        mount.transform.translation.x = self.mount[0]
        mount.transform.translation.y = self.mount[1]
        mount.transform.rotation.z = math.sin(self.mount[2] / 2)
        mount.transform.rotation.w = math.cos(self.mount[2] / 2)
        self.static_publisher.sendTransform(mount)

    def publish_map(self):
        if self.map_published:
            return
        message = OccupancyGrid()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = self.map_frame
        message.info.resolution = self.resolution
        message.info.width = self.grid.shape[1]
        message.info.height = self.grid.shape[0]
        message.info.origin.position.x = self.origin[0]
        message.info.origin.position.y = self.origin[1]
        message.info.origin.orientation.z = math.sin(self.origin[2] / 2)
        message.info.origin.orientation.w = math.cos(self.origin[2] / 2)
        message.data = self.grid.ravel().tolist()
        self.map_publisher.publish(message)
        self.map_published = True

    def publish_scan(self, stamp, index):
        message = LaserScan()
        message.header.stamp = stamp
        message.header.frame_id = self.scan_frame
        message.angle_min = self.angle_min
        message.angle_increment = self.angle_increment
        message.angle_max = (
            self.angle_min + (self.ranges.shape[1] - 1) * self.angle_increment
        )
        message.range_min = self.range_min
        message.range_max = self.range_max
        message.ranges = ray_ranges(self.ranges[index % len(self.ranges)])
        self.scan_publisher.publish(message)

    def publish_tf(self, stamp, index):
        odom = tuple(float(value) for value in self.odom[index % len(self.odom)])
        truth = tuple(float(value) for value in self.truth[index % len(self.truth)])
        map_pose = truth if self.accepted else self.wrong_pose
        map_to_odom = compose(map_pose, inverse(odom))
        for parent, child, pose in (
            (self.map_frame, "odom", map_to_odom),
            ("odom", "base_footprint", odom),
        ):
            transform = TransformStamped()
            transform.header.stamp = stamp
            transform.header.frame_id = parent
            transform.child_frame_id = child
            transform.transform.translation.x = pose[0]
            transform.transform.translation.y = pose[1]
            transform.transform.rotation.z = math.sin(pose[2] / 2)
            transform.transform.rotation.w = math.cos(pose[2] / 2)
            self.tf_publisher.sendTransform(transform)

    def on_initialpose(self, message):
        self.initialpose_count += 1
        if self.initialpose is None:
            self.initialpose = message
            self.initialpose_at = time.monotonic()
        pose = message.pose.pose
        yaw = yaw_of(pose.orientation)
        self.accepted = True
        self.accepted_pose = (pose.position.x, pose.position.y, yaw)


def main(args):
    fixture_path = Path(args.fixture)
    fixture = np.load(fixture_path, allow_pickle=True)
    rclpy.init()
    reloc = GlobalRelocalization()
    harness = FixtureHarness(fixture)
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(reloc)
    executor.add_node(harness)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()

    started = time.monotonic()
    saw_verifying = False
    verified_at = None
    index = 0
    try:
        while time.monotonic() - started < args.timeout:
            elapsed = time.monotonic() - started
            stamp = harness.get_clock().now().to_msg()
            harness.publish_tf(stamp, index)
            harness.publish_scan(stamp, index)
            if elapsed < 0.5:
                harness.publish_map()
            index += 1
            if reloc.verifying:
                saw_verifying = True
            if (
                harness.initialpose is not None
                and saw_verifying
                and not reloc.verifying
                and reloc.anchor is None
                and time.monotonic() - harness.initialpose_at < 8.0
            ):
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
        print("FAIL: no /initialpose within timeout")
        return 1
    x, y, yaw = harness.accepted_pose
    truth = harness.true_pose
    error = math.hypot(x - truth[0], y - truth[1])
    yaw_error = abs(math.remainder(yaw - truth[2], 2 * math.pi))
    print(f"fixture={fixture_path}")
    print(f"map={harness.grid.shape[1]}x{harness.grid.shape[0]} "
          f"res={harness.resolution:.3f}m")
    print(f"published map=({x:.3f},{y:.3f},{math.degrees(yaw):.2f}deg)")
    print(f"truth        map=({truth[0]:.3f},{truth[1]:.3f},"
          f"{math.degrees(truth[2]):.2f}deg)")
    print(f"error={error:.3f}m /{math.degrees(yaw_error):.2f}deg")
    print(f"initialpose_count={harness.initialpose_count}")
    print(f"verification_completed={verified_at is not None}")
    if error > 0.25 or yaw_error > math.radians(5.0):
        print("FAIL: pose outside tolerance")
        return 1
    if verified_at is None:
        print("FAIL: verification did not complete")
        return 1
    print("PASS")
    return 0


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--fixture", required=True)
    parser.add_argument("--timeout", type=float, default=45.0)
    raise SystemExit(main(parser.parse_args()))
