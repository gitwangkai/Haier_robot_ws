#!/usr/bin/env python3
"""Read-only field probe for the global relocalization matcher.

Run on the robot after sourcing its ROS environment:

    python3 tests/ros2/reloc_field_probe.py \
      --map-topic /global_costmap/localization_map --match

The probe subscribes only. It never publishes /initialpose and never commands
motion.
"""

import argparse
import math
import sys
import time
from pathlib import Path

import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src/aid_cartographer/scripts"))
from global_relocalization import compose, inverse, planar, scan_points
from global_scan_matcher import GridMatcher


class FieldProbe(Node):
    def __init__(self, map_topic, scan_topic, max_scans=20):
        super().__init__("global_relocalization_field_probe")
        self.map_message = None
        self.scans = []
        self.max_scans = max(1, int(max_scans))
        map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, map_topic, self.on_map, map_qos)
        self.create_subscription(LaserScan, scan_topic, self.on_scan, qos_profile_sensor_data)
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)

    def on_map(self, message):
        self.map_message = message

    def on_scan(self, message):
        if len(message.ranges) >= 30:
            self.scans.append(message)
            del self.scans[:-self.max_scans]


def lookup(tf, target, source, stamp):
    try:
        return tf.lookup_transform(
            target, source, Time.from_msg(stamp),
            timeout=rclpy.duration.Duration(seconds=0.3)).transform
    except Exception:
        return tf.lookup_transform(
            target, source, Time(),
            timeout=rclpy.duration.Duration(seconds=0.3)).transform


def main(args):
    rclpy.init()
    node = FieldProbe(args.map_topic, args.scan_topic, max_scans=max(20, args.samples))
    deadline = time.monotonic() + args.timeout
    while time.monotonic() < deadline and (
            node.map_message is None or len(node.scans) < min(args.samples, 5)):
        rclpy.spin_once(node, timeout_sec=0.1)
    if node.map_message is None or not node.scans:
        print("FAIL: no map or scan")
        return 1
    if args.watch_seconds > 0:
        watch_deadline = time.monotonic() + args.watch_seconds
        while time.monotonic() < watch_deadline:
            rclpy.spin_once(node, timeout_sec=0.1)

    tf_deadline = time.monotonic() + 30.0
    while time.monotonic() < tf_deadline:
        try:
            lookup(node.tf, args.map_frame, args.base_frame,
                   node.scans[-1].header.stamp)
            break
        except Exception:
            rclpy.spin_once(node, timeout_sec=0.2)
    else:
        print("FAIL: map TF tree not connected")
        return 1

    message = node.map_message
    info = message.info
    grid = np.asarray(message.data, dtype=np.int8).reshape(
        info.height, info.width)
    origin = planar(info.origin.position, info.origin.orientation)
    matcher = GridMatcher(grid, info.resolution)
    print(f"map={info.width}x{info.height} res={info.resolution:.3f} "
          f"origin=({origin[0]:.2f},{origin[1]:.2f},"
          f"{math.degrees(origin[2]):.2f}deg)")

    scores = []
    latest = None
    selected = node.scans[-max(1, args.samples):]
    for scan in selected:
        try:
            mount = lookup(node.tf, args.base_frame, scan.header.frame_id,
                           scan.header.stamp)
            odom = lookup(node.tf, args.odom_frame, args.base_frame,
                          scan.header.stamp)
            mapped = lookup(node.tf, args.map_frame, args.base_frame,
                            scan.header.stamp)
        except Exception as exc:
            print(f"tf skip: {exc}")
            continue
        points = scan_points(scan, mount)
        current = compose(
            inverse(origin), planar(mapped.translation, mapped.rotation))
        scores.append(matcher.score(points, current))
        latest = (points, current, planar(odom.translation, odom.rotation))
    if latest is None:
        print("FAIL: no scorable frame")
        return 1

    if len(scores) <= 20:
        print("live scores:", " ".join(f"{score:.3f}" for score in scores))
    print(f"live score mean={np.mean(scores):.3f} "
          f"min={np.min(scores):.3f} p50={np.percentile(scores, 50):.3f} "
          f"p95={np.percentile(scores, 95):.3f} max={np.max(scores):.3f} "
          f"samples={len(scores)}")
    points, current, odom = latest
    print(f"grid current=({current[0]:.3f},{current[1]:.3f},"
          f"{math.degrees(current[2]):.2f}deg) "
          f"odom=({odom[0]:.3f},{odom[1]:.3f})")

    if args.match:
        started = time.perf_counter()
        estimate = matcher.match(points)
        elapsed = time.perf_counter() - started
        print(f"global match={estimate} elapsed={elapsed:.3f}s")
        if estimate is not None:
            predicted = compose(origin, estimate)
            error = math.hypot(estimate[0] - current[0],
                               estimate[1] - current[1])
            yaw_error = abs(math.remainder(
                estimate[2] - current[2], 2 * math.pi))
            print(f"match map=({predicted[0]:.3f},{predicted[1]:.3f},"
                  f"{math.degrees(predicted[2]):.2f}deg) "
                  f"score={matcher.score(points, estimate):.3f}")
            print(f"delta(grid)={error:.3f}m "
                  f"{math.degrees(yaw_error):.2f}deg")
    rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--map-topic", default="/global_costmap/localization_map")
    parser.add_argument("--scan-topic", default="/scan")
    parser.add_argument("--map-frame", default="map")
    parser.add_argument("--odom-frame", default="odom")
    parser.add_argument("--base-frame", default="base_footprint")
    parser.add_argument("--timeout", type=float, default=20.0)
    parser.add_argument("--watch-seconds", type=float, default=0.0)
    parser.add_argument("--samples", type=int, default=5)
    parser.add_argument("--match", action="store_true")
    raise SystemExit(main(parser.parse_args()))
