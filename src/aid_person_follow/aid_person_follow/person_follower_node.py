#!/usr/bin/env python3
"""PD person-following controller for the QNN person tracker.

Consumes ``geometry_msgs/PoseStamped`` from the tracker (``/person_tracker/
target_position``), converts the point into the odom frame so it becomes a fixed
world target, then drives the base with two PD loops:

* **heading** — the angle of the robot->target line (in odom) is the target
  angle; ``wz = kp_ang * yaw_err + kd_ang * d(yaw_err)/dt``
* **range**   — keep ``follow_distance`` (default 1 m) to the target;
  ``vx = kp_lin * dist_err + kd_lin * d(dist_err)/dt``

Safety behaviour:

* no fresh target (``target_timeout``) or no TF  -> command zero and reset the D terms
* forward motion is gated by how well the heading is aligned (``min_alignment``)
  so a differential-drive base rotates towards the target before driving
* reverse is disabled unless ``allow_reverse`` is set
* both outputs are clamped to ``max_linear`` / ``max_angular``
* ``~/enable`` (``std_srvs/SetBool``) disables driving without killing the node

The Twist goes to ``/cmd_vel_remote_ctrl`` by default, which the robot's
``collision_monitor`` gates into ``/cmd_vel_remote_ctrl_safe`` for the chassis.
NOTE: stop any other publisher on that topic (e.g. the legacy ``body_tracker``)
or the two will fight over the base.
"""
import json
import math
import time

import rclpy
import tf2_ros
from geometry_msgs.msg import PoseStamped, Twist
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import String
from std_srvs.srv import SetBool

try:
    from .geometry_utils import clamp, transform_point, wrap_angle, yaw_from_quaternion
except ImportError:  # pragma: no cover - script style import fallback
    from geometry_utils import clamp, transform_point, wrap_angle, yaw_from_quaternion


class PersonFollowerNode(Node):
    """Follow the tracker's target point with PD heading/range loops."""

    def __init__(self):
        super().__init__("person_follower")

        self.target_topic = str(self.declare_parameter(
            "target_topic", "/person_tracker/target_position").value)
        self.cmd_vel_topic = str(self.declare_parameter(
            "cmd_vel_topic", "/cmd_vel_remote_ctrl").value)
        self.odom_frame = str(self.declare_parameter("odom_frame", "odom").value)
        self.base_frame = str(self.declare_parameter("base_frame", "base_link").value)
        self.follow_distance = float(self.declare_parameter("follow_distance", 1.0).value)
        self.control_rate = float(self.declare_parameter("control_rate", 20.0).value)
        # Range loop (metres -> m/s)
        self.kp_linear = float(self.declare_parameter("kp_linear", 0.9).value)
        self.kd_linear = float(self.declare_parameter("kd_linear", 0.15).value)
        self.max_linear = float(self.declare_parameter("max_linear", 0.35).value)
        self.linear_tolerance = float(self.declare_parameter("linear_tolerance", 0.15).value)
        # Heading loop (radians -> rad/s)
        self.kp_angular = float(self.declare_parameter("kp_angular", 2.8).value)
        self.kd_angular = float(self.declare_parameter("kd_angular", 0.5).value)
        self.max_angular = float(self.declare_parameter("max_angular", 1.5).value)
        self.angular_tolerance = float(self.declare_parameter("angular_tolerance", 0.05).value)
        # Safety / shaping
        self.min_alignment = float(self.declare_parameter("min_alignment", 0.5).value)
        self.allow_reverse = bool(self.declare_parameter("allow_reverse", False).value)
        self.target_timeout = float(self.declare_parameter("target_timeout", 0.7).value)
        self.derivative_filter = float(self.declare_parameter("derivative_filter", 0.7).value)
        self.enable = bool(self.declare_parameter("enable", True).value)
        self.publish_status = bool(self.declare_parameter("publish_status", True).value)

        self._tfbuf = tf2_ros.Buffer()
        self._tfl = tf2_ros.TransformListener(self._tfbuf, self)

        self._target = None          # (x, y) in odom_frame
        self._target_time = 0.0
        self._prev_time = None
        self._prev_range_err = 0.0
        self._prev_yaw_err = 0.0
        self._d_range = 0.0
        self._d_yaw = 0.0
        self._last_warn_time = 0.0

        self.cmd_pub = self.create_publisher(Twist, self.cmd_vel_topic, 1)
        self.status_pub = None
        if self.publish_status:
            self.status_pub = self.create_publisher(String, "~/status", 10)
        self.create_subscription(PoseStamped, self.target_topic, self.on_target, 10)
        self.create_service(SetBool, "~/enable", self.on_enable)

        period = 1.0 / self.control_rate if self.control_rate > 0.0 else 0.05
        self.create_timer(period, self.control)
        self.get_logger().info(
            "PD person follower\n"
            f"  target : {self.target_topic}\n"
            f"  odom   : {self.odom_frame} (robot frame {self.base_frame})\n"
            f"  cmd_vel: {self.cmd_vel_topic} @ {self.control_rate:.0f} Hz\n"
            f"  range  : {self.follow_distance:.2f} m  "
            f"(kp={self.kp_linear}, kd={self.kd_linear}, max={self.max_linear} m/s)\n"
            f"  heading: kp={self.kp_angular}, kd={self.kd_angular}, "
            f"max={self.max_angular} rad/s")

    # -- helpers -------------------------------------------------------------
    def _warn_throttled(self, message, period=5.0):
        now = time.monotonic()
        if now - self._last_warn_time >= period:
            self._last_warn_time = now
            self.get_logger().warning(message)

    def _lookup(self, parent, child, stamp=None):
        """lookup_transform that falls back to the latest available transform."""
        attempts = [stamp, Time()] if stamp is not None else [Time()]
        last_exc = None
        for candidate in attempts:
            try:
                return self._tfbuf.lookup_transform(
                    parent, child, candidate, Duration(seconds=0.05))
            except Exception as exc:            # noqa: BLE001 - reported below
                last_exc = exc
        self._warn_throttled(f"TF {parent} <- {child} unavailable: {last_exc}")
        return None

    def on_enable(self, request, response):
        self.enable = bool(request.data)
        if not self.enable:
            self._publish_cmd(0.0, 0.0)
            self._reset_derivatives()
        response.success = True
        response.message = "following enabled" if self.enable else "following disabled"
        self.get_logger().info(response.message)
        return response

    def on_target(self, msg):
        stamp = None
        if msg.header.stamp.sec or msg.header.stamp.nanosec:
            stamp = msg.header.stamp
        frame = msg.header.frame_id or self.base_frame
        if frame == self.odom_frame:
            point = msg.pose.position
            self._store_target((point.x, point.y))
            return
        tf = self._lookup(self.odom_frame, frame, stamp)
        if tf is None:
            return
        point = msg.pose.position
        x, y, _ = transform_point(tf, (point.x, point.y, point.z))
        self._store_target((x, y))

    def _store_target(self, xy):
        self._target = xy
        self._target_time = time.monotonic()

    def _reset_derivatives(self):
        self._prev_time = None
        self._d_range = 0.0
        self._d_yaw = 0.0
        self._prev_range_err = 0.0
        self._prev_yaw_err = 0.0

    def _publish_cmd(self, vx, wz):
        msg = Twist()
        msg.linear.x = float(vx)
        msg.angular.z = float(wz)
        self.cmd_pub.publish(msg)

    def _stop(self, reason, status=None):
        self._publish_cmd(0.0, 0.0)
        self._reset_derivatives()
        if self.status_pub is not None:
            payload = {"enabled": self.enable, "stopped": reason}
            payload.update(status or {})
            self.status_pub.publish(String(data=json.dumps(payload, ensure_ascii=False)))

    # -- control loop --------------------------------------------------------
    def control(self):
        now = time.monotonic()
        if not self.enable:
            self._stop("disabled")
            return
        if self._target is None or (now - self._target_time) > self.target_timeout:
            self._stop("no_target")
            return
        tf = self._lookup(self.odom_frame, self.base_frame)
        if tf is None:
            self._stop("no_tf")
            return

        robot_x = float(tf.transform.translation.x)
        robot_y = float(tf.transform.translation.y)
        robot_yaw = yaw_from_quaternion(tf.transform.rotation)
        target_x, target_y = self._target

        dx, dy = target_x - robot_x, target_y - robot_y
        distance = math.hypot(dx, dy)
        if distance < 1e-6:
            self._stop("target_on_robot")
            return
        target_yaw = math.atan2(dy, dx)
        yaw_err = wrap_angle(target_yaw - robot_yaw)
        range_err = distance - self.follow_distance

        # --- derivatives (EMA-filtered: vision targets are noisy) -----------
        dt = 0.0 if self._prev_time is None else now - self._prev_time
        if 0.001 < dt < 0.5:
            alpha = clamp(self.derivative_filter, 0.0, 0.95)
            self._d_range = alpha * self._d_range + (1.0 - alpha) * (
                (range_err - self._prev_range_err) / dt)
            self._d_yaw = alpha * self._d_yaw + (1.0 - alpha) * (
                (yaw_err - self._prev_yaw_err) / dt)
        elif self._prev_time is None:
            self._d_range = self._d_yaw = 0.0
        self._prev_time = now
        self._prev_range_err = range_err
        self._prev_yaw_err = yaw_err

        # --- angular PD on the robot->target line ---------------------------
        wz = self.kp_angular * yaw_err + self.kd_angular * self._d_yaw
        wz = clamp(wz, -self.max_angular, self.max_angular)
        if abs(yaw_err) < self.angular_tolerance:
            wz = 0.0

        # --- linear PD on the range error -----------------------------------
        vx = self.kp_linear * range_err + self.kd_linear * self._d_range
        if abs(range_err) < self.linear_tolerance:
            vx = 0.0
        alignment = math.cos(yaw_err)
        if alignment < self.min_alignment:
            vx = 0.0                      # rotate towards the target first
        else:
            span = 1.0 - self.min_alignment
            if span > 1e-6:
                vx *= (alignment - self.min_alignment) / span
        if vx < 0.0 and not self.allow_reverse:
            vx = 0.0
        vx = clamp(vx, -self.max_linear, self.max_linear)

        self._publish_cmd(vx, wz)

        if self.status_pub is not None:
            self.status_pub.publish(String(data=json.dumps({
                "enabled": True,
                "distance": round(distance, 3),
                "range_error": round(range_err, 3),
                "yaw_error": round(yaw_err, 4),
                "target_yaw": round(target_yaw, 4),
                "robot_yaw": round(robot_yaw, 4),
                "alignment": round(alignment, 3),
                "vx": round(vx, 4),
                "wz": round(wz, 4),
                "target_odom": [round(target_x, 3), round(target_y, 3)],
                "robot_odom": [round(robot_x, 3), round(robot_y, 3)],
                "target_age": round(now - self._target_time, 3),
            }, ensure_ascii=False)))


def main(args=None):
    rclpy.init(args=args)
    node = PersonFollowerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node._publish_cmd(0.0, 0.0)
        except BaseException:
            pass
        # A second SIGINT can land while the node tears down its entities and
        # rclpy re-raises KeyboardInterrupt from inside destroy_node(); that is
        # harmless, so never let it surface as a traceback.
        try:
            node.destroy_node()
        except BaseException:
            pass
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
