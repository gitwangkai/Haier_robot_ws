#!/usr/bin/env python3
"""Camera-driven person following through /cmd_vel_remote_ctrl."""

import json
import math
import time

import rclpy
import tf2_ros
from geometry_msgs.msg import PoseStamped, Twist
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import Float32MultiArray, String
from std_srvs.srv import SetBool, Trigger

try:
    from .geometry_utils import yaw_from_quaternion, wrap_angle
    from .person_follow_filter import pixel_heading_error
except ImportError:
    from geometry_utils import yaw_from_quaternion, wrap_angle
    from person_follow_filter import pixel_heading_error


def clamp(value, low, high):
    return low if value < low else high if value > high else value


def direct_motion_command(
    distance,
    heading_error,
    visual_fresh,
    standoff=1.5,
    distance_deadband=0.12,
    heading_deadband=0.035,
    linear_kp=1.2,
    angular_kp=2.2,
    max_linear=0.5,
    max_turn_angular=1.5,
    max_move_angular=0.45,
    move_heading_limit=0.18,
    approach_deceleration=0.8,
):
    error = 0.0 if abs(heading_error) <= heading_deadband else heading_error
    turn_limit = max_turn_angular
    wz = clamp(angular_kp * error, -turn_limit, turn_limit)
    if not visual_fresh:
        return 0.0, wz, "rotate_only"

    distance_error = distance - standoff
    if distance_error < -distance_deadband:
        return 0.0, wz, "too_close"
    if distance_error <= distance_deadband:
        return 0.0, wz, "hold_distance"
    if abs(error) >= move_heading_limit:
        return 0.0, wz, "align"

    approach_speed = math.sqrt(
        2.0 * approach_deceleration * max(0.0, distance_error - distance_deadband))
    vx = min(max_linear, linear_kp * distance_error, approach_speed)
    vx *= max(0.0, 1.0 - abs(error) / move_heading_limit)
    wz = clamp(angular_kp * error, -max_move_angular, max_move_angular)
    return vx, wz, "approach"


class PersonPathPlannerNode(Node):
    def __init__(self):
        super().__init__("person_path_planner")
        self.target_topic = str(self.declare_parameter(
            "target_topic", "/person_tracker/target_position").value)
        self.odom_frame = str(self.declare_parameter("odom_frame", "odom").value)
        self.base_frame = str(self.declare_parameter("base_frame", "base_link").value)
        self.tf_timeout = float(self.declare_parameter("tf_timeout", 0.05).value)
        self.standoff_distance = float(self.declare_parameter(
            "standoff_distance", 1.5).value)
        self.target_timeout = float(self.declare_parameter("target_timeout", 0.12).value)
        self.target_box_topic = str(self.declare_parameter(
            "target_box_topic", "/person_tracker/target_box").value)
        self.target_box_timeout = float(self.declare_parameter(
            "target_box_timeout", 0.25).value)
        self.cmd_vel_topic = str(self.declare_parameter(
            "cmd_vel_topic", "/cmd_vel_remote_ctrl").value)
        self.image_width = int(self.declare_parameter("image_width", 1280).value)
        self.camera_hfov_deg = float(self.declare_parameter(
            "camera_hfov_deg", 60.0).value)
        self.command_rate = float(self.declare_parameter("rot_rate", 20.0).value)
        self.distance_deadband = float(self.declare_parameter(
            "distance_deadband", 0.12).value)
        self.heading_deadband = float(self.declare_parameter(
            "heading_deadband", self.declare_parameter("rot_tolerance", 0.04).value).value)
        self.linear_kp = float(self.declare_parameter("linear_kp", 1.2).value)
        self.angular_kp = float(self.declare_parameter("angular_kp", 2.2).value)
        self.max_linear = float(self.declare_parameter("max_linear_speed", 0.5).value)
        self.max_turn_angular = float(self.declare_parameter(
            "max_turn_angular", 1.5).value)
        self.max_move_angular = float(self.declare_parameter(
            "max_move_angular", 0.45).value)
        self.move_heading_limit = float(self.declare_parameter(
            "move_heading_limit", 0.18).value)
        self.approach_deceleration = float(self.declare_parameter(
            "approach_deceleration", 0.8).value)
        self.status_topic = str(self.declare_parameter("status_topic", "~/status").value)
        self._enabled = bool(self.declare_parameter("enable", False).value)
        self.keep_last_goal_on_lost = bool(self.declare_parameter(
            "keep_last_goal_on_lost", False).value)
        self.align_threshold = float(self.declare_parameter("align_threshold", 0.08).value)
        self.replan_period = float(self.declare_parameter("replan_period", 0.8).value)
        self.rot_tolerance = self.heading_deadband
        self.close_rotate_enable = bool(self.declare_parameter("close_rotate_enable", True).value)

        self._tfbuf = tf2_ros.Buffer()
        self._tfl = tf2_ros.TransformListener(self._tfbuf, self)
        self._target = None
        self._target_time = 0.0
        self._box_center = None
        self._box_time = 0.0
        self._heading_error = None
        self._heading_source = "odom"
        self._state = "disabled" if not self._enabled else "no_target"
        self._robot = None
        self._distance = None
        self._vx = 0.0
        self._wz = 0.0
        self._zero_burst = 0
        self._last_status_time = 0.0
        self._last_published_state = None
        self._last_log_time = 0.0
        self._last_log_signature = None

        self.cmd_pub = self.create_publisher(Twist, self.cmd_vel_topic, 1)
        self.status_pub = self.create_publisher(String, self.status_topic, 10)
        self.create_subscription(PoseStamped, self.target_topic, self.on_target, 10)
        self.create_subscription(
            Float32MultiArray, self.target_box_topic, self.on_target_box, 10)
        self.create_service(SetBool, "~/enable", self.on_enable)
        self.create_service(Trigger, "~/start", self.on_start)
        self.create_service(Trigger, "~/stop", self.on_stop)
        period = 1.0 / self.command_rate if self.command_rate > 0.0 else 0.05
        self.create_timer(period, self.tick)
        self.get_logger().info(
            "Direct camera person follower\n"
            f"  target : {self.target_topic}\n"
            f"  output : {self.cmd_vel_topic}\n"
            f"  keep   : {self.standoff_distance:.2f} m\n"
            f"  speed  : linear {self.max_linear:.2f} m/s, "
            f"turn {self.max_turn_angular:.2f} rad/s, "
            f"moving angular {self.max_move_angular:.2f} rad/s")

    def on_target(self, msg):
        point = (float(msg.pose.position.x), float(msg.pose.position.y))
        frame = msg.header.frame_id or self.odom_frame
        if frame != self.odom_frame:
            tf = self._lookup(self.odom_frame, frame)
            if tf is None:
                return
            yaw = yaw_from_quaternion(tf.transform.rotation)
            x, y = point
            point = (
                x * math.cos(yaw) - y * math.sin(yaw) + tf.transform.translation.x,
                x * math.sin(yaw) + y * math.cos(yaw) + tf.transform.translation.y,
            )
        self._target = point
        self._target_time = time.monotonic()

    def on_target_box(self, msg):
        if len(msg.data) >= 4:
            self._box_center = (float(msg.data[0]) + float(msg.data[2])) / 2.0
            self._box_time = time.monotonic()
        else:
            self._box_center = None
            self._heading_error = None

    def on_enable(self, request, response):
        self._set_enabled(bool(request.data))
        response.success = True
        response.message = "direct person follower enabled" if self._enabled else "direct person follower disabled"
        return response

    def on_start(self, _request, response):
        self._set_enabled(True)
        response.success = True
        response.message = "direct person follower started"
        return response

    def on_stop(self, _request, response):
        self._set_enabled(False)
        response.success = True
        response.message = "direct person follower stopped"
        return response

    def _set_enabled(self, enabled):
        if enabled == self._enabled:
            return
        self._enabled = enabled
        self._heading_error = None
        self._vx = 0.0
        self._wz = 0.0
        if not enabled:
            self._state = "disabled"
            self._zero_burst = 5
            self._publish_cmd(0.0, 0.0)
        self.get_logger().info(
            "direct person follower enabled" if enabled else "direct person follower disabled")

    def _lookup(self, parent, child):
        try:
            return self._tfbuf.lookup_transform(
                parent, child, Time(), Duration(seconds=self.tf_timeout))
        except Exception:
            return None

    def _robot_pose(self):
        tf = self._lookup(self.odom_frame, self.base_frame)
        if tf is None:
            return None
        return (
            float(tf.transform.translation.x),
            float(tf.transform.translation.y),
            yaw_from_quaternion(tf.transform.rotation),
        )

    def _publish_cmd(self, vx, wz):
        msg = Twist()
        msg.linear.x = float(vx)
        msg.angular.z = float(wz)
        self.cmd_pub.publish(msg)
        self._vx = float(vx)
        self._wz = float(wz)

    def tick(self):
        now = time.monotonic()
        if not self._enabled:
            if self._zero_burst > 0:
                self._publish_cmd(0.0, 0.0)
                self._zero_burst -= 1
            self._state = "disabled"
            self._publish_status(now)
            return

        position_fresh = (
            self._target is not None and now - self._target_time <= max(0.30, self.target_timeout))
        box_fresh = (
            self._box_center is not None and now - self._box_time <= self.target_box_timeout)
        if not position_fresh and not box_fresh:
            self._heading_error = None
            self._state = "no_target"
            self._publish_cmd(0.0, 0.0)
            self._publish_status(now)
            return

        self._robot = self._robot_pose()
        if self._robot is None:
            self._state = "no_tf"
            self._publish_cmd(0.0, 0.0)
            self._publish_status(now)
            return

        if box_fresh:
            raw_error = pixel_heading_error(
                self._box_center, self.image_width, self.camera_hfov_deg)
            source = "pixel"
        else:
            bearing = math.atan2(
                self._target[1] - self._robot[1], self._target[0] - self._robot[0])
            raw_error = wrap_angle(bearing - self._robot[2])
            source = "odom"
        if self._heading_error is None or source != self._heading_source:
            self._heading_error = raw_error
        else:
            self._heading_error = 0.50 * raw_error + 0.50 * self._heading_error
        self._heading_source = source

        if position_fresh:
            self._distance = math.hypot(
                self._target[0] - self._robot[0], self._target[1] - self._robot[1])
        else:
            self._distance = None
        vx, wz, state = direct_motion_command(
            self._distance if self._distance is not None else self.standoff_distance,
            self._heading_error,
            position_fresh and box_fresh,
            standoff=self.standoff_distance,
            distance_deadband=self.distance_deadband,
            heading_deadband=self.heading_deadband,
            linear_kp=self.linear_kp,
            angular_kp=self.angular_kp,
            max_linear=self.max_linear,
            max_turn_angular=self.max_turn_angular,
            max_move_angular=self.max_move_angular,
            move_heading_limit=self.move_heading_limit,
            approach_deceleration=self.approach_deceleration,
        )
        self._state = state if self._distance is not None else "position_stale"
        self._publish_cmd(vx, wz)
        self._publish_status(now)

    def _publish_status(self, now):
        if now - self._last_status_time < 0.1 and self._state == self._last_published_state:
            return
        self._last_status_time = now

        def rnd(value, digits=3):
            return None if value is None else round(float(value), digits)

        payload = {
            "enabled": self._enabled,
            "state": self._state,
            "robot_odom": ([rnd(v) for v in self._robot] if self._robot else None),
            "target_odom": ([rnd(v) for v in self._target] if self._target else None),
            "goal_odom": None,
            "goal_yaw": None,
            "distance": rnd(self._distance),
            "goal_distance": None,
            "path_length": 0.0,
            "yaw_error": rnd(abs(self._heading_error) if self._heading_error is not None else None),
            "heading_error": rnd(self._heading_error),
            "standoff": round(self.standoff_distance, 3),
            "mode": "direct",
            "close_distance": 0.0,
            "linear_x": rnd(self._vx),
            "rot_wz": rnd(self._wz),
            "heading_source": self._heading_source,
            "target_box_center": rnd(self._box_center),
            "action_state": "direct",
            "target_age_s": (round(now - self._target_time, 3) if self._target_time else None),
            "box_age_s": (round(now - self._box_time, 3) if self._box_time else None),
            "replan_pending": False,
            "lost": self._state == "no_target",
            "counters": {"sent": 0, "succeeded": 0, "cancelled": 0, "rejected": 0},
            "last_result": None,
        }
        self.status_pub.publish(String(data=json.dumps(payload, ensure_ascii=False)))
        signature = (self._state, self._heading_source)
        if signature != self._last_log_signature or now - self._last_log_time >= 2.0:
            self._last_log_time = now
            self.get_logger().info(
                f"FOLLOW state={self._state} mode=direct heading={self._heading_source} "
                f"distance={payload['distance']} vx={payload['linear_x']} "
                f"rot_wz={payload['rot_wz']} heading_error={payload['heading_error']}")
        self._last_log_signature = signature
        self._last_published_state = self._state

    def shutdown(self):
        for _ in range(5):
            if not rclpy.ok():
                return
            self._publish_cmd(0.0, 0.0)


def main(args=None):
    rclpy.init(args=args)
    node = PersonPathPlannerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
