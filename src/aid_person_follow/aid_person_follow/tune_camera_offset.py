#!/usr/bin/env python3
"""Sweep the camera mounting offset and report how well the cloud fits the image.

The tracker projects the fused point cloud (``/merged_points``) into the head
camera image. When the pitch/roll/yaw of the camera link in TF is wrong, the
projected points drift out of the picture - typically the 2D lidar ring, which
sits at floor level, ends up below the bottom edge.

This tool publishes :class:`geometry_msgs/Vector3` offsets (degrees) on
``/person_tracker/camera_extrinsic_correction`` and reads back
``cloud_debug_points`` from ``/person_tracker/status``, printing a table so the
best value can be picked by eye. The tracker writes every offset it receives to
``camera_offset_file`` (default ``~/.ros/aid_person_follow/camera_offset.yaml``)
and reloads it on the next start, so the last published value is already
permanent. The launch argument ``camera_offset_deg`` is only the fallback used
when that file does not exist (``camera_offset_autoload:=false``).

Usage::

    # the tracker must already be running with the debug image enabled
    ros2 run aid_person_follow tune_camera_offset
    ros2 run aid_person_follow tune_camera_offset --axis pitch --start -40 --stop 10 --step 5
    ros2 run aid_person_follow tune_camera_offset --axis all --start -30 --stop 30 --step 10
    # apply a value and leave it there
    ros2 run aid_person_follow tune_camera_offset --set 0 -19 0
"""
import argparse
import json
import time

import rclpy
from geometry_msgs.msg import Vector3
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import String

try:
    from .geometry_utils import clamp
except ImportError:  # pragma: no cover - script style import fallback
    def clamp(value, low, high):
        return low if value < low else (high if value > high else value)


class CameraOffsetTuner(Node):
    """Publish camera offsets and watch how many cloud points stay visible."""

    def __init__(self):
        super().__init__("camera_offset_tuner")
        self.topic = str(self.declare_parameter(
            "extrinsic_correction_topic",
            "/person_tracker/camera_extrinsic_correction").value)
        self.status_topic = str(self.declare_parameter(
            "status_topic", "/person_tracker/status").value)
        self.debug_topic = str(self.declare_parameter(
            "debug_topic", "/person_tracker/debug/compressed").value)
        self.pub = self.create_publisher(Vector3, self.topic, 10)
        self._status = None
        self._debug_frames = 0
        self.create_subscription(String, self.status_topic, self.on_status, 10)
        # The debug image is only produced while somebody subscribes to it, and
        # the overlay (and therefore cloud_debug_points) rides along with it.
        self.create_subscription(CompressedImage, self.debug_topic, self.on_debug,
                                 qos_profile_sensor_data)

    def on_status(self, msg):
        try:
            self._status = json.loads(msg.data)
        except Exception:  # noqa: BLE001 - malformed status is not fatal
            pass

    def on_debug(self, msg):
        self._debug_frames += 1

    # -- helpers -------------------------------------------------------------
    def pump(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def apply(self, roll, pitch, yaw, settle=3.0):
        """Publish an offset and return the reported status after ``settle``."""
        msg = Vector3()
        msg.x = float(roll)
        msg.y = float(pitch)
        msg.z = float(yaw)
        self.pub.publish(msg)
        self._status = None
        self.pump(settle)
        return self._status or {}

    def report(self, roll, pitch, yaw):
        status = self.apply(roll, pitch, yaw)
        points = status.get("cloud_debug_points")
        source = status.get("position_source")
        position = status.get("target_position")
        print(f"  offset r{roll:+6.1f} p{pitch:+6.1f} y{yaw:+6.1f} deg"
              f" -> cloud px {str(points):>5}   position {position} ({source})")
        return points if isinstance(points, int) else -1


def parse_args(argv=None):
    parser = argparse.ArgumentParser(
        description="Sweep the camera extrinsic offset and report cloud visibility.")
    parser.add_argument("--axis", choices=("pitch", "roll", "yaw", "all"),
                        default="pitch", help="which angle to sweep (default: pitch)")
    parser.add_argument("--start", type=float, default=-40.0, help="first value (deg)")
    parser.add_argument("--stop", type=float, default=15.0, help="last value (deg)")
    parser.add_argument("--step", type=float, default=5.0, help="increment (deg)")
    parser.add_argument("--set", nargs=3, type=float, metavar=("ROLL", "PITCH", "YAW"),
                        help="publish one offset and keep it (no sweep)")
    parser.add_argument("--settle", type=float, default=3.0,
                        help="seconds to wait after each publish (default: 3)")
    return parser.parse_args(argv)


def main(argv=None):
    args = parse_args(argv)
    if abs(args.step) < 1e-6:
        args.step = 5.0

    rclpy.init()
    node = CameraOffsetTuner()
    try:
        if args.set is not None:
            roll, pitch, yaw = args.set
            print(f"applying offset r{roll:+.1f} p{pitch:+.1f} y{yaw:+.1f} deg")
            status = node.apply(roll, pitch, yaw, settle=max(args.settle, 2.0))
            print("cloud px:", status.get("cloud_debug_points"),
                  " position:", status.get("target_position"))
            return

        print(f"sweeping {args.axis} from {args.start:+.1f} to {args.stop:+.1f} deg "
              f"step {args.step:+.1f}")
        node.pump(1.0)
        if node._debug_frames == 0:
            print("WARNING: no debug image yet - is person_tracker running with "
                  "publish_debug_image:=true? cloud px will stay 0 without it.")

        count = int(abs((args.stop - args.start) / args.step)) + 1
        values = [args.start + args.step * i for i in range(count)]
        best = (None, -1)
        for value in values:
            roll, pitch, yaw = 0.0, 0.0, 0.0
            if args.axis in ("roll", "all"):
                roll = value
            if args.axis in ("pitch", "all"):
                pitch = value
            if args.axis in ("yaw", "all"):
                yaw = value
            points = node.report(roll, pitch, yaw)
            if points > best[1]:
                best = ((roll, pitch, yaw), points)

        if best[0] is None:
            print("no points were visible at any offset: check that "
                  "/merged_points is being published and that the camera TF "
                  "('camera_frame') exists")
        else:
            roll, pitch, yaw = best[0]
            print(f"\nbest: r{roll:+.1f} p{pitch:+.1f} y{yaw:+.1f} deg "
                  f"with {best[1]} cloud px")
            print("the tracker saves the offset it receives, so the value left "
                  "applied below is reused on the next start")
            print("to reuse it on another robot instead, pass it explicitly:")
            print(f"  ros2 launch aid_person_follow person_tracker.launch.py "
                  f"camera_offset_deg:='{roll:.1f} {pitch:.1f} {yaw:.1f}' "
                  f"camera_offset_autoload:=false")
        node.apply(*(best[0] or (0.0, 0.0, 0.0)), settle=0.2)
    finally:
        try:
            node.destroy_node()
        except BaseException:
            pass
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
