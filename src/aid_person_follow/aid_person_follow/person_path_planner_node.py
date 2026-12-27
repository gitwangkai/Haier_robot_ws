#!/usr/bin/env python3
"""Straight-line path planner that keeps a standoff distance from a person.

This replaces the PD follower's direct ``cmd_vel`` output with a *path* that
Nav2's controller follows, so the base keeps using the navigation stack
(costmaps, MPPI / pure-pursuit shim, velocity smoother, collision monitor)
instead of an open-loop twist.

How it works,每 ``control_rate`` 循环::

    person (odom) ──┐
                    ├─ goal = person + standoff * unit(person -> robot)
    robot  (odom) ──┘         (so the robot never walks *through* the person)
                              goal yaw = atan2(person - goal)  -> face them

    robot pose ──(straight line, ``path_step`` spacing)──> goal

The path is sent to ``nav2_msgs/action/FollowPath`` (``/follow_path``) which is
exactly what ``bt_navigator`` uses, so the running ``controller_server``
follows it. Replanning happens only when the goal actually moved (person walked
further than ``replan_distance``), when the heading needs correcting, or after
``replan_period``; a stale goal is cancelled first so the controller does not
fight two paths.

Notes
-----
* Needs the Nav2 stack up (``controller_server`` active) but **not** the
  behavior-tree navigator: no global planner is involved, the straight line is
  the plan.
* Do not run ``person_follower_node`` at the same time - both drive the base.
* The path is published in ``odom`` because that is the local costmap's global
  frame, and the tracker already reports the person in ``odom``.

Close-range handover
--------------------
When the standoff goal is basically at the base (closer than
``max(goal_tolerance, min_path_length)``, 0.12 m by default) and the heading is
already close, there is nothing left to drive: MPPI is forward-only and asking
Nav2 for a 2-pose in-place turn costs a goal round-trip. In that band the planner
releases Nav2 and drives the yaw directly on ``cmd_vel_topic`` with a PID::

    wz = kp * e + ki * integral(e) + kd * d(e)/dt,   e = bearing(person) - yaw

It re-enters the path mode as soon as the standoff goal is a little ahead again
(more than ``max(goal_tolerance, min_path_length)`` away, or the heading needs
work), and always sends a few zero twists on the way out so the chassis does not
keep the last yaw rate.  ``close_distance`` (default
``standoff + 2 * goal_tolerance``) only caps how far away the PID may engage.

Target loss
-----------
The tracker publishes nothing once it has no target box (short occlusion,
walking behind a wall, or the identity really lost). Instead of stopping on the
spot - which used to cancel the FollowPath goal immediately - the planner
**freezes the standoff goal** computed with the last known person position and
keeps driving to it, then holds there (``state: lost_hold``). A fresh target
position resumes live following. Knobs::

    keep_last_goal_on_lost   false  true = freeze & drive to last goal on lost
    lost_give_up_seconds     0.0    0 = keep trying until the goal is reached
    lost_retry_limit         3      FollowPath aborts tolerated, 0 = forever

Published / subscribed::

    sub  /person_tracker/target_position   geometry_msgs/PoseStamped (odom)
    sub  TF  odom -> base_frame            robot pose
    act  /follow_path                      nav2_msgs/action/FollowPath
    pub  ~/path                            nav_msgs/Path (for rviz)
    pub  ~/status                          std_msgs/String (JSON)
    pub  /cmd_vel_follow                   geometry_msgs/Twist (close range only)
    srv  ~/enable                          std_srvs/SetBool
    srv  ~/start, ~/stop                   std_srvs/Trigger (aliases)

Example::

    ros2 launch aid_person_follow person_path_follower.launch.py
    ros2 launch aid_person_follow person_path_follower.launch.py standoff_distance:=1.2
"""
import json
import math
import time

import rclpy
import tf2_ros
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import FollowPath
from nav_msgs.msg import Path
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger

try:
    from .geometry_utils import yaw_from_quaternion, wrap_angle
except ImportError:  # pragma: no cover - script style import fallback
    from geometry_utils import yaw_from_quaternion, wrap_angle


def clamp(value, low, high):
    return low if value < low else (high if value > high else value)


class PersonPathPlannerNode(Node):
    """Plan a straight standoff path to the tracked person for Nav2."""

    #: action states of the internal FollowPath goal state machine
    IDLE, SENDING, FOLLOWING, CANCELLING = "idle", "sending", "following", "cancelling"

    def __init__(self):
        super().__init__("person_path_planner")

        self.target_topic = str(self.declare_parameter(
            "target_topic", "/person_tracker/target_position").value)
        self.odom_frame = str(self.declare_parameter("odom_frame", "odom").value)
        self.base_frame = str(self.declare_parameter("base_frame", "base_link").value)
        self.tf_timeout = float(self.declare_parameter("tf_timeout", 0.05).value)

        # --- geometry ------------------------------------------------------
        self.standoff_distance = float(self.declare_parameter(
            "standoff_distance", 1.0).value)
        # Ignore goal changes smaller than this (vision jitter).
        self.goal_tolerance = float(self.declare_parameter(
            "goal_tolerance", 0.10).value)
        # Pose spacing along the straight line.
        self.path_step = float(self.declare_parameter("path_step", 0.10).value)
        # A path shorter than this is not worth sending; the robot then just
        # keeps (or corrects) its heading.
        self.min_path_length = float(self.declare_parameter(
            "min_path_length", 0.12).value)
        self.align_threshold = float(self.declare_parameter(
            "align_threshold", 0.20).value)
        # False: never plan backwards, hold position when the person comes
        # closer than standoff_distance (MPPI is configured for forward only).
        self.allow_backup = bool(self.declare_parameter(
            "allow_backup", False).value)

        # --- replanning ----------------------------------------------------
        self.control_rate = float(self.declare_parameter("control_rate", 5.0).value)
        self.replan_distance = float(self.declare_parameter(
            "replan_distance", 0.20).value)
        self.replan_period = float(self.declare_parameter(
            "replan_period", 1.5).value)
        # Floor between two sends: if the controller finishes (or rejects) a goal
        # instantly, the "nothing active" branch would otherwise re-send at the
        # full control rate.
        self.min_send_interval = float(self.declare_parameter(
            "min_send_interval", 0.4).value)
        self.target_timeout = float(self.declare_parameter(
            "target_timeout", 0.7).value)

        # --- behaviour when the person is lost -----------------------------
        # The tracker stops publishing as soon as it has no target box (a short
        # occlusion, walking behind a wall, or the identity really lost).
        # Instead of stopping on the spot, freeze the standoff goal computed
        # from the last known person position and keep driving to it; hold
        # there when it is reached. A fresh target resumes live following.
        self.keep_last_goal_on_lost = bool(self.declare_parameter(
            "keep_last_goal_on_lost", False).value)
        # 0 = keep trying until the frozen goal is reached.
        self.lost_give_up_seconds = float(self.declare_parameter(
            "lost_give_up_seconds", 0.0).value)
        # FollowPath aborts/rejections tolerated after the loss before giving
        # up (0 = retry forever). Stops a pathological "goal unreachable"
        # retry loop.
        self.lost_retry_limit = int(self.declare_parameter(
            "lost_retry_limit", 3).value)

        # --- nav2 controller ----------------------------------------------
        self.action_name = str(self.declare_parameter(
            "action_name", "/follow_path").value)
        # Empty ids make controller_server use its own defaults (best when the
        # param file may name the plugin/goal checker differently).
        self.controller_id = str(self.declare_parameter(
            "controller_id", "FollowPath").value)
        self.goal_checker_id = str(self.declare_parameter(
            "goal_checker_id", "").value)
        self.action_wait = float(self.declare_parameter("action_wait", 0.0).value)
        # An action goal whose response/cancel never comes back used to freeze
        # the planner in SENDING/CANCELLING for good (the robot just stood
        # still, which showed up after a "lost -> re-acquired" cycle). Drop such
        # a goal after this long and start over.
        self.action_watchdog_seconds = float(self.declare_parameter(
            "action_watchdog_seconds", 5.0).value)

        # --- close-range PID rotation --------------------------------------
        # Near the person there is nothing to drive (the standoff goal sits at
        # or behind the base and MPPI is forward-only), only a heading to keep.
        # In that band Nav2 is released and the base yaw is driven directly by
        # a PID: it reacts within one ``rot_rate`` period instead of waiting
        # for a new FollowPath goal to be accepted and tracked.
        self.close_rotate_enable = bool(self.declare_parameter(
            "close_rotate_enable", True).value)
        # Explicit switch-over range in metres; <= 0 means "auto"
        # (= standoff_distance + 2 * goal_tolerance).
        self.close_distance_param = float(self.declare_parameter(
            "close_distance", 0.0).value)
        # Extra margin before handing control back to the path planner, so a
        # person hovering at the threshold does not make the two modes flip.
        self.close_hysteresis = float(self.declare_parameter(
            "close_hysteresis", 0.15).value)
        self.cmd_vel_topic = str(self.declare_parameter(
            "cmd_vel_topic", "/cmd_vel_follow").value)
        self.rot_rate = float(self.declare_parameter("rot_rate", 20.0).value)
        self.rot_kp = float(self.declare_parameter("rot_kp", 1.8).value)
        self.rot_ki = float(self.declare_parameter("rot_ki", 0.4).value)
        self.rot_kd = float(self.declare_parameter("rot_kd", 0.08).value)
        # Integral term is clamped to this contribution (rad/s) -> anti-windup.
        self.rot_i_clamp = float(self.declare_parameter("rot_i_clamp", 0.6).value)
        self.rot_d_filter = float(self.declare_parameter("rot_d_filter", 0.7).value)
        self.rot_max_angular = float(self.declare_parameter(
            "rot_max_angular", 1.2).value)
        self.rot_tolerance = float(self.declare_parameter(
            "rot_tolerance", 0.05).value)
        if self.close_distance_param > 0.0:
            self.close_distance = self.close_distance_param
        else:
            self.close_distance = self.standoff_distance + 2.0 * self.goal_tolerance

        self.publish_path = bool(self.declare_parameter(
            "publish_path", True).value)
        self.path_topic = str(self.declare_parameter("path_topic", "~/path").value)
        self.status_topic = str(self.declare_parameter("status_topic", "~/status").value)
        self.enable = bool(self.declare_parameter("enable", True).value)

        self._tfbuf = None
        self._tfl = None
        self._last_disabled_status_time = None
        self._was_enabled = bool(self.enable)
        if self.enable:
            self._ensure_tf()

        # target state
        self._target = None          # (x, y) in odom_frame
        self._target_time = 0.0
        # "keep driving to the last goal" state
        self._lost_since = None      # monotonic time of the first lost tick
        self._lost_goal = None       # frozen (x, y, yaw) standoff goal
        self._lost_retries = 0
        self._lost_done = False      # reached/given up: hold in place
        # action state machine
        self._action = ActionClient(self, FollowPath, self.action_name)
        self._state = self.IDLE
        self._state_since = time.monotonic()
        self._goal_handle = None
        self._queued_path = None
        self._sent = None            # (gx, gy, gyaw, monotonic time)
        self._last_send = 0.0
        self._last_result = None
        self._last_warn_time = 0.0
        # Set when a person is visible again: the frozen-goal drive must be
        # replaced at once instead of being left to finish on its own.
        self._replan_now = False
        self._counters = {"sent": 0, "succeeded": 0, "cancelled": 0, "rejected": 0}
        # close-range PID rotation state
        self._close_mode = False
        self._rot_integral = 0.0
        self._rot_last_error = 0.0
        self._rot_last_derivative = 0.0
        self._rot_last_time = None
        self._rot_wz = 0.0
        self._rot_cmd_active = False
        self._rot_zero_burst = 0

        self.cmd_pub = None
        if self.close_rotate_enable:
            self.cmd_pub = self.create_publisher(Twist, self.cmd_vel_topic, 1)

        self.path_pub = None
        if self.publish_path:
            self.path_pub = self.create_publisher(Path, self.path_topic, 1)
        self.status_pub = self.create_publisher(String, self.status_topic, 10)
        self.create_subscription(PoseStamped, self.target_topic, self.on_target, 10)
        self.create_service(SetBool, "~/enable", self.on_enable)
        # Trigger aliases, so the same call shape works for the tracker and the
        # planner: 'ros2 service call /person_path_planner/start std_srvs/srv/Trigger'
        self.create_service(Trigger, "~/start", self.on_start)
        self.create_service(Trigger, "~/stop", self.on_stop)

        period = 1.0 / self.control_rate if self.control_rate > 0.0 else 0.2
        self.create_timer(period, self.tick)
        if self.cmd_pub is not None:
            rot_period = 1.0 / self.rot_rate if self.rot_rate > 0.0 else 0.05
            self.create_timer(rot_period, self._rot_tick)
        self.get_logger().info(
            "Straight-line person planner\n"
            f"  target : {self.target_topic} ({self.odom_frame})\n"
            f"  action : {self.action_name} (controller '{self.controller_id}')\n"
            f"  keep   : {self.standoff_distance:.2f} m, "
            f"replan > {self.replan_distance:.2f} m / {self.replan_period:.1f} s\n"
            f"  backup : {self.allow_backup}\n"
            "  lost   : "
            + ("drive to the last goal, hold on arrival\n"
               if self.keep_last_goal_on_lost else "stop\n")
            + "  close  : "
            + (f"PID rotate <= {self.close_distance:.2f} m "
               f"(exit > {self.close_distance + self.close_hysteresis:.2f} m) "
               f"-> {self.cmd_vel_topic}"
               if self.cmd_pub is not None else "disabled"))

    # -- inputs ---------------------------------------------------------------
    def _warn_throttled(self, message, period=5.0):
        now = time.monotonic()
        if now - self._last_warn_time >= period:
            self._last_warn_time = now
            self.get_logger().warning(message)

    def on_target(self, msg):
        """Remember the person position (converted to ``odom_frame``)."""
        position = msg.pose.position
        point = (float(position.x), float(position.y))
        frame = msg.header.frame_id or self.odom_frame
        if frame != self.odom_frame:
            tf = self._lookup(self.odom_frame, frame)
            if tf is None:
                return
            point = self._transform_xy(tf, point)
        self._target = point
        self._target_time = time.monotonic()

    def on_enable(self, request, response):
        self._apply_enable(bool(request.data))
        response.success = True
        response.message = "path planner enabled" if self.enable else "path planner disabled"
        return response

    def on_start(self, _request, response):
        self._apply_enable(True)
        response.success = True
        response.message = "path planner enabled"
        return response

    def on_stop(self, _request, response):
        self._apply_enable(False)
        response.success = True
        response.message = "path planner disabled"
        return response

    def _ensure_tf(self):
        """Lazily create the TF buffer and listener when planning is enabled."""
        if self._tfbuf is None:
            self._tfbuf = tf2_ros.Buffer()
        if self._tfl is None:
            self._tfl = tf2_ros.TransformListener(self._tfbuf, self)

    def _apply_enable(self, enabled):
        was_enabled = self.enable
        self.enable = bool(enabled)
        if self.enable:
            self._ensure_tf()
            self._last_disabled_status_time = None
            self._was_enabled = True
        else:
            if was_enabled:
                self._last_disabled_status_time = None
            self._cancel_goal("disabled")
            self._exit_close_rotate("disabled")
            self._clear_lost_state("disabled", quiet=True)
        self.get_logger().info("path planner enabled" if self.enable
                               else "path planner disabled")

    # -- \"the person is gone, keep driving to the last goal\" -----------------
    def _hold_last_goal(self, now):
        """Arm the last-goal mode on the first tick without a fresh target.

        Returns True when the last-goal mode is (or just became) active, i.e.
        the caller should keep planning instead of stopping.
        """
        if self._target is None or not self.keep_last_goal_on_lost:
            return False
        if self._lost_since is None:
            robot = self._robot_pose()
            goal = None
            if robot is not None:
                goal = self.goal_for(self._target, (robot[0], robot[1]), robot[2])
            if goal is None:
                return False
            self._lost_goal = goal
            self._lost_since = now
            self._lost_retries = 0
            self._lost_done = False
            # The person is gone, so the close-range heading PID has nothing to
            # follow: release it and let the path logic drive.
            self._exit_close_rotate("target lost")
            self.get_logger().info(
                "target lost: continuing to the last goal "
                f"({goal[0]:.2f}, {goal[1]:.2f}) in {self.odom_frame}")
        if (not self._lost_done and self.lost_give_up_seconds > 0.0
                and now - self._lost_since > self.lost_give_up_seconds):
            self._lost_done = True
            self.get_logger().info(
                f"gave up driving to the last goal after "
                f"{self.lost_give_up_seconds:.1f} s without a target")
        return True

    def _clear_lost_state(self, reason="", quiet=False):
        if self._lost_since is None:
            return
        if not quiet:
            self.get_logger().info(
                f"resuming live following ({reason or 'target visible again'})")
        self._lost_since = None
        self._lost_goal = None
        self._lost_retries = 0
        self._lost_done = False
        # Force a replan from the fresh target on the next tick.
        self._sent = None
        # The frozen-goal drive has to be replaced, not waited out: leaving it
        # running while ``_sent`` is cleared means no replan can happen until
        # that old goal finishes, which is exactly the "robot stands still
        # after the person is re-acquired" symptom.
        self._replan_now = True

    def _goal_worth_sending(self, length, yaw_error, drive_gap=None):
        """True when there is something worth handing to Nav2.

        ``drive_gap`` is the distance from the robot to the standoff goal; when
        it is smaller than both the goal tolerance and the minimum path length
        there is nothing to drive and the close-range PID takes over. Passing
        ``None`` keeps the old behaviour (use the path length itself).
        """
        if yaw_error >= self.align_threshold:
            return True
        gap = length if drive_gap is None else drive_gap
        return gap > max(self.goal_tolerance, self.min_path_length)

    def _note_lost_failure(self):
        """Count a failed goal while driving to the frozen last goal."""
        if self._lost_since is None or self._lost_done:
            return
        self._lost_retries += 1
        if self.lost_retry_limit > 0 and self._lost_retries > self.lost_retry_limit:
            self._lost_done = True
            self.get_logger().warning(
                "could not reach the last known goal after "
                f"{self._lost_retries} attempts; holding here")

    def _lookup(self, parent, child):
        """TF ``parent <- child``, or None (once per warn period)."""
        if self._tfbuf is None:
            return None
        try:
            return self._tfbuf.lookup_transform(
                parent, child, Time(), Duration(seconds=self.tf_timeout))
        except Exception as exc:      # noqa: BLE001 - reported below
            self._warn_throttled(f"TF {parent} <- {child} unavailable: {exc}")
            return None

    @staticmethod
    def _transform_xy(tf, xy):
        t = tf.transform.translation
        q = tf.transform.rotation
        yaw = yaw_from_quaternion(q)
        c, s = math.cos(yaw), math.sin(yaw)
        return (c * xy[0] - s * xy[1] + t.x, s * xy[0] + c * xy[1] + t.y)

    def _robot_pose(self):
        """Robot ``(x, y, yaw)`` in ``odom_frame``, or None."""
        tf = self._lookup(self.odom_frame, self.base_frame)
        if tf is None:
            return None
        t = tf.transform.translation
        return (float(t.x), float(t.y), yaw_from_quaternion(tf.transform.rotation))

    # -- path generation ------------------------------------------------------
    def goal_for(self, person_xy, robot_xy, robot_yaw):
        """Standoff goal ``(x, y, yaw)`` for a person/robot pair, or ``None``.

        The goal sits ``standoff_distance`` from the person along the
        person->robot direction, so the robot never has to walk through the
        person to reach it, and it faces the person.

        Two cases degrade to "hold the position and just turn to face them":

        * the robot is already closer than ``standoff_distance`` (backing up
          would be needed), and
        * the goal would be **behind** the robot's heading while ``allow_backup``
          is false.  This is the transition band just outside the standoff
          (0.9-1.0 m with the default 1 m): the goal is a few centimetres behind
          the robot, MPPI cannot reverse, and pure pursuit aims at a lookahead
          point behind the base so the robot turns the *wrong way* and never
          ends up facing the person.
        """
        px, py = person_xy
        rx, ry = robot_xy
        dx, dy = rx - px, ry - py
        distance = math.hypot(dx, dy)
        if distance < 1e-3:
            return None                    # person is on top of the robot
        ux, uy = dx / distance, dy / distance
        blocked = distance < self.standoff_distance - self.goal_tolerance
        if blocked and not self.allow_backup:
            gx, gy = rx, ry
        else:
            gx = px + ux * self.standoff_distance
            gy = py + uy * self.standoff_distance
        if not self.allow_backup:
            # Forward-only base: a goal behind the heading cannot be executed.
            dgx, dgy = gx - rx, gy - ry
            if math.hypot(dgx, dgy) > 1e-3:
                along = dgx * math.cos(robot_yaw) + dgy * math.sin(robot_yaw)
                if along < 0.0:
                    gx, gy = rx, ry
        gyaw = math.atan2(py - gy, px - gx)      # face the person
        if abs(gx - rx) < 1e-9 and abs(gy - ry) < 1e-9:
            gyaw = math.atan2(py - ry, px - rx)
        return (gx, gy, gyaw)

    def build_poses(self, robot_pose, goal):
        """Straight line from ``robot_pose`` to ``goal`` as ``(x, y, yaw)``.

        The first pose is the robot's current pose, the last one is the goal.
        The yaw is ramped smoothly from the current heading to the goal
        heading so the path never asks for more than one face-the-person turn.
        """
        rx, ry, ryaw = robot_pose
        gx, gy, gyaw = goal
        length = math.hypot(gx - rx, gy - ry)
        count = max(2, int(math.ceil(length / max(self.path_step, 0.01))) + 1)
        delta = wrap_angle(gyaw - ryaw)
        poses = []
        for index in range(count):
            t = index / float(count - 1)
            poses.append((rx + (gx - rx) * t, ry + (gy - ry) * t,
                          wrap_angle(ryaw + delta * t)))
        return poses, length

    def _make_path(self, poses):
        msg = Path()
        msg.header.frame_id = self.odom_frame
        msg.header.stamp = self.get_clock().now().to_msg()
        for x, y, yaw in poses:
            pose = PoseStamped()
            pose.header = msg.header
            pose.pose.position.x = float(x)
            pose.pose.position.y = float(y)
            pose.pose.orientation.z = math.sin(yaw / 2.0)
            pose.pose.orientation.w = math.cos(yaw / 2.0)
            msg.poses.append(pose)
        return msg

    # -- action state machine -------------------------------------------------
    def _set_state(self, state):
        """Change the action state, remembering when it changed (watchdog)."""
        if state != self._state:
            self._state = state
            self._state_since = time.monotonic()

    def _watchdog(self, now):
        """Drop an action goal stuck in SENDING/CANCELLING.

        If the controller never answers a goal request or a cancel request the
        planner used to stay in that state forever and stopped sending paths:
        the robot simply stood there. The tricky part is that the close-range
        PID still ran, so it looked like "it wakes up when the person comes
        close". Returns True when a reset happened.
        """
        if self._state not in (self.SENDING, self.CANCELLING):
            return False
        if self.action_watchdog_seconds <= 0.0:
            return False
        age = now - self._state_since
        if age <= self.action_watchdog_seconds:
            return False
        self.get_logger().warning(
            f"{self.action_name} stayed '{self._state}' for {age:.1f} s; "
            "dropping the goal and planning again")
        self._goal_handle = None
        self._queued_path = None
        self._sent = None
        self._set_state(self.IDLE)
        return True

    def _send_goal(self, path):
        if self._state in (self.SENDING, self.CANCELLING):
            self._queued_path = path
            return
        goal = FollowPath.Goal()
        goal.path = path
        goal.controller_id = self.controller_id
        goal.goal_checker_id = self.goal_checker_id
        self._set_state(self.SENDING)
        self._last_send = time.monotonic()
        future = self._action.send_goal_async(goal)
        future.add_done_callback(self._on_goal_response)

    def _on_goal_response(self, future):
        self._set_state(self.IDLE)
        try:
            handle = future.result()
        except Exception as exc:      # noqa: BLE001 - never break the loop
            self._warn_throttled(f"FollowPath goal failed: {exc}")
            return
        if handle is None or not handle.accepted:
            self._counters["rejected"] += 1
            self._note_lost_failure()
            self._warn_throttled(
                f"{self.action_name} rejected the path "
                f"(controller '{self.controller_id}')")
            self._sent = None
            return
        self._goal_handle = handle
        self._set_state(self.FOLLOWING)
        self._counters["sent"] += 1
        handle.get_result_async().add_done_callback(self._on_result)

    def _on_result(self, future):
        try:
            status = future.result().status
        except Exception:              # noqa: BLE001 - cancelled/torn down
            status = None
        self._last_result = status
        if status == 4:                # GoalStatus.STATUS_SUCCEEDED
            self._counters["succeeded"] += 1
        elif status == 5:              # STATUS_CANCELED
            self._counters["cancelled"] += 1
        elif status is not None:
            self._warn_throttled(f"FollowPath finished with status {status}")
            if status == 6:            # STATUS_ABORTED: goal not reachable
                self._note_lost_failure()
        if self._state == self.FOLLOWING:
            # A newer goal is already running; this was the old one finishing.
            self._queued_path = None
            return
        self._goal_handle = None
        self._set_state(self.IDLE)
        # Hand a replanned path straight over: a gap here would make the
        # controller stop (no goal) for at least one planning period.
        if self._queued_path is not None:
            path, self._queued_path = self._queued_path, None
            self._send_goal(path)

    def _cancel_goal(self, reason="", queued=None):
        """Cancel the running goal; ``queued`` is sent as soon as it is gone."""
        handle = self._goal_handle
        self._queued_path = queued
        if queued is None:
            self._sent = None
        if handle is None:
            return
        self._goal_handle = None
        self._set_state(self.CANCELLING)
        if reason:
            self.get_logger().info(f"cancelling FollowPath goal ({reason})")
        try:
            future = handle.cancel_goal_async()
            future.add_done_callback(self._on_cancelled)
        except Exception as exc:      # noqa: BLE001 - never break the loop
            self._warn_throttled(f"cancel failed: {exc}")
            self._set_state(self.IDLE)

    def _on_cancelled(self, _future):
        self._set_state(self.IDLE)

    # -- close-range PID rotation ---------------------------------------------
    def _enter_close_rotate(self, distance):
        self._close_mode = True
        self._rot_integral = 0.0
        self._rot_last_error = 0.0
        self._rot_last_derivative = 0.0
        self._rot_last_time = None
        self._rot_wz = 0.0
        self.get_logger().info(
            f"close range {distance:.2f} m <= {self.close_distance:.2f} m: "
            f"PID rotation on {self.cmd_vel_topic} (Nav2 released)")

    def _exit_close_rotate(self, reason=""):
        if not self._close_mode:
            return
        self._close_mode = False
        self._rot_integral = 0.0
        self._rot_last_time = None
        if self._rot_cmd_active:
            # Send a few zeros: one message can be missed, and the chassis
            # keeps the last yaw rate until it hears otherwise.
            self._rot_zero_burst = 3
        self._rot_cmd_active = False
        # Re-arm the planner so the path is re-sent on the next tick.
        self._sent = None
        self._last_send = 0.0
        if reason:
            self.get_logger().info(f"close-range PID rotation off ({reason})")

    def _publish_cmd(self, wz):
        if self.cmd_pub is None:
            return
        msg = Twist()
        msg.angular.z = float(wz)
        self.cmd_pub.publish(msg)
        self._rot_cmd_active = abs(wz) > 1e-6

    def _pid_wz(self, error, dt):
        """Yaw-rate command for a heading error (rad), with anti-windup."""
        p = self.rot_kp * error
        d = self.rot_kd * self._rot_last_derivative
        # Integrate only while the output is not saturated (conditional
        # integration) and only inside the linear band.
        if dt > 0.0 and abs(p + d) < self.rot_max_angular:
            self._rot_integral += error * dt
            limit = self.rot_i_clamp / max(abs(self.rot_ki), 1e-6)
            self._rot_integral = clamp(self._rot_integral, -limit, limit)
        i = clamp(self.rot_ki * self._rot_integral,
                  -self.rot_i_clamp, self.rot_i_clamp)
        return clamp(p + i + d, -self.rot_max_angular, self.rot_max_angular)

    def _rot_tick(self):
        """Drive the base yaw towards the person while in close range."""
        if not self.enable and self._rot_zero_burst <= 0:
            return
        if self._rot_zero_burst > 0:
            self._publish_cmd(0.0)
            self._rot_zero_burst -= 1
        if not self._close_mode or not self.enable or self.cmd_pub is None:
            return

        now = time.monotonic()
        if (self._target is None
                or now - self._target_time > self.target_timeout):
            self._publish_cmd(0.0)
            return
        robot = self._robot_pose()
        if robot is None:
            self._publish_cmd(0.0)
            return

        bearing = math.atan2(self._target[1] - robot[1],
                             self._target[0] - robot[0])
        error = wrap_angle(bearing - robot[2])

        dt = 0.0 if self._rot_last_time is None else now - self._rot_last_time
        dt = clamp(dt, 0.0, 0.5)
        self._rot_last_time = now
        if dt > 0.0:
            raw = (error - self._rot_last_error) / dt
            alpha = clamp(self.rot_d_filter, 0.0, 0.99)
            self._rot_last_derivative = (alpha * self._rot_last_derivative
                                         + (1.0 - alpha) * raw)
        self._rot_last_error = error

        if abs(error) <= self.rot_tolerance:
            self._rot_integral = 0.0
            self._rot_wz = 0.0
            self._publish_cmd(0.0)
            return

        self._rot_wz = self._pid_wz(error, dt)
        self._publish_cmd(self._rot_wz)

    # -- main loop ------------------------------------------------------------
    def tick(self):
        now = time.monotonic()
        target_fresh = (self._target is not None
                        and now - self._target_time <= self.target_timeout)

        if not self.enable:
            transition = self._was_enabled
            self._was_enabled = False
            if self._goal_handle is not None:
                self._cancel_goal("disabled")
            self._exit_close_rotate("disabled")
            self._clear_lost_state("disabled", quiet=True)
            if (transition or self._last_disabled_status_time is None
                    or (now - self._last_disabled_status_time) >= 2.0):
                self._publish_status(None, None, 0.0, 0.0, "disabled")
                self._last_disabled_status_time = now
            return

        self._was_enabled = True
        self._last_disabled_status_time = None
        self._ensure_tf()

        if target_fresh:
            self._clear_lost_state("target visible again")
        elif not self._hold_last_goal(now):
            # Nobody was ever seen (or keeping the goal is off): stop.
            if self._goal_handle is not None:
                self._cancel_goal("target lost")
            self._exit_close_rotate("target lost")
            self._publish_status(None, None, 0.0, 0.0, "no_target")
            return

        robot = self._robot_pose()
        if robot is None:
            if self._goal_handle is not None:
                self._cancel_goal("no_tf")
            self._exit_close_rotate("no_tf")
            self._publish_status(None, None, 0.0, 0.0, "no_tf")
            return

        lost_mode = self._lost_since is not None

        if lost_mode:
            # Person gone: drive to the goal frozen from the last known
            # position, then hold. Close-range PID is not used here - there is
            # nobody left to face.
            goal = self._lost_goal
            if goal is None:
                if self._goal_handle is not None:
                    self._cancel_goal("target lost")
                self._publish_status(None, None, 0.0, 0.0, "no_target", robot)
                return
            distance = math.hypot(goal[0] - robot[0], goal[1] - robot[1])
            yaw_error = abs(wrap_angle(goal[2] - robot[2]))
            if self._lost_done or (distance <= self.goal_tolerance
                                   and yaw_error <= self.align_threshold):
                if not self._lost_done:
                    self._lost_done = True
                    self.get_logger().info(
                        "reached the last known goal; holding position")
                if self._goal_handle is not None:
                    self._cancel_goal("last goal reached")
                self._exit_close_rotate("last goal reached")
                self._publish_status(goal, 0.0, yaw_error, distance,
                                     "lost_hold", robot)
                return
            poses, length = self.build_poses(robot, goal)
        else:
            distance = math.hypot(self._target[0] - robot[0],
                                  self._target[1] - robot[1])
            goal = self.goal_for(self._target, (robot[0], robot[1]), robot[2])
            if goal is None:
                self._publish_status(None, None, 0.0, 0.0, "target_on_robot", robot)
                return
            poses, length = self.build_poses(robot, goal)
            yaw_error = abs(wrap_angle(goal[2] - robot[2]))
            drive_gap = math.hypot(goal[0] - robot[0], goal[1] - robot[1])
            worth_driving = self._goal_worth_sending(length, yaw_error, drive_gap)

            # --- close range: hand the yaw over to the PID -----------------
            # Only while there is nothing to drive, i.e. the standoff goal sits
            # at or behind the base.  This used to be a fixed distance band
            # (close_distance .. close_distance + hysteresis), which left the
            # robot standing still for ~35 cm after the person stepped back; it
            # then looked frozen right after a loss/re-acquire cycle.  Driving
            # now resumes as soon as the goal is a little ahead again.
            if self.cmd_pub is not None:
                if self._close_mode:
                    if worth_driving:
                        self._exit_close_rotate("standoff goal ahead again")
                elif (not worth_driving
                      and distance <= self.close_distance + self.close_hysteresis):
                    self._enter_close_rotate(distance)
            if self._close_mode:
                if self._goal_handle is not None:
                    self._cancel_goal("close range, PID rotation")
                self._replan_now = False     # the goal was just dropped
                bearing = math.atan2(self._target[1] - robot[1],
                                     self._target[0] - robot[0])
                yaw_error = abs(wrap_angle(bearing - robot[2]))
                self._publish_status((robot[0], robot[1], bearing), 0.0, yaw_error,
                                     distance, "close_rotate", robot)
                return

        state = "lost_driving" if lost_mode else self._state
        if self._watchdog(now):
            self._publish_status(goal, length, yaw_error, distance, "reset", robot)
            return
        if self._replan_now and not lost_mode:
            # The person is visible again: replace the frozen-goal drive right
            # away instead of waiting for it to finish.  Leaving it running
            # while ``_sent`` was cleared blocked every replan, which is the
            # "robot stands still after being re-acquired" symptom.
            if self._state in (self.SENDING, self.CANCELLING):
                # A goal request/cancel is still in flight; the watchdog bounds
                # this, then the next tick replaces the goal.
                self._publish_status(goal, length, yaw_error, distance,
                                     "replan", robot)
                return
            self._replan_now = False
            if self._goal_handle is not None:
                path = self._make_path(poses) if worth_driving else None
                self._cancel_goal("target back, replan", queued=path)
                if path is not None:
                    self._sent = (goal[0], goal[1], goal[2], now)
                self._publish_status(goal, length, yaw_error, distance,
                                     "replan", robot)
                return
        if self._state in (self.SENDING, self.CANCELLING):
            self._publish_status(goal, length, yaw_error, distance, state, robot)
            return

        # Only (re)send when it is worth it.
        send = False
        if self._goal_handle is None:
            # Nothing running: start unless we are already where we should be.
            ready = now - self._last_send >= max(0.0, self.min_send_interval)
            send = ready and (length >= self.min_path_length
                              or yaw_error >= self.align_threshold)
        elif self._sent is not None:
            gx, gy, gyaw, sent_at = self._sent
            moved = math.hypot(goal[0] - gx, goal[1] - gy)
            turned = abs(wrap_angle(goal[2] - gyaw))
            if moved > self.replan_distance:
                send = True
            elif turned > self.align_threshold and yaw_error > self.align_threshold:
                send = True
            elif self.replan_period > 0.0 and now - sent_at > self.replan_period:
                # Heartbeat refresh, heading-only: the goal did not move but the
                # robot is still not facing the person (odometry drift, being
                # turned by hand, a rotation that stopped short).  Only fires
                # while the robot already sits at the standoff point -- there is
                # nothing to drive, just a heading to fix.  A real path is left
                # alone so the controller is not cancelled mid-drive.
                if (length < self.min_path_length
                        and yaw_error > self.align_threshold):
                    send = True
        if lost_mode and self._lost_done:
            send = False

        if self.publish_path and self.path_pub is not None:
            self.path_pub.publish(self._make_path(poses))

        if send:
            path = self._make_path(poses)
            self._sent = (goal[0], goal[1], goal[2], now)
            if self._goal_handle is not None:
                self._cancel_goal("replan", queued=path)
            else:
                self._send_goal(path)

        self._publish_status(goal, length, yaw_error, distance, state, robot)

    def _publish_status(self, goal, path_length, yaw_error, distance, state,
                        robot=None):
        def rnd(value, digits=3):
            return None if value is None else round(float(value), digits)

        payload = {
            "enabled": self.enable,
            "state": state,
            "robot_odom": ([round(robot[0], 3), round(robot[1], 3),
                            round(robot[2], 4)] if robot else None),
            "target_odom": ([round(v, 3) for v in self._target]
                            if self._target else None),
            "goal_odom": ([round(goal[0], 3), round(goal[1], 3)] if goal else None),
            "goal_yaw": rnd(goal[2], 4) if goal else None,
            "distance": rnd(distance),
            "goal_distance": (round(math.hypot(goal[0] - robot[0],
                                               goal[1] - robot[1]), 3)
                              if (goal and robot) else None),
            "path_length": rnd(path_length),
            "yaw_error": rnd(yaw_error),
            "standoff": round(self.standoff_distance, 3),
            "mode": "close_rotate" if self._close_mode else "path",
            "close_distance": round(self.close_distance, 3),
            "rot_wz": rnd(self._rot_wz),
            "action_state": self._state,
            "action_state_age_s": round(time.monotonic() - self._state_since, 2),
            "target_age_s": (round(time.monotonic() - self._target_time, 2)
                             if self._target_time else None),
            "replan_pending": bool(self._replan_now),
            # "Person gone, still driving to the goal frozen at the moment of
            # the loss" - lost_goal_reached means it arrived and holds there.
            "lost": self._lost_since is not None,
            "lost_seconds": (round(time.monotonic() - self._lost_since, 2)
                             if self._lost_since is not None else None),
            "lost_goal_reached": bool(self._lost_done),
            "lost_retries": int(self._lost_retries),
            "counters": dict(self._counters),
            "last_result": self._last_result,
        }
        self.status_pub.publish(String(data=json.dumps(payload, ensure_ascii=False)))

    def shutdown(self):
        self._cancel_goal("shutdown")
        try:
            self._action.destroy()
        except BaseException:
            pass


def main(args=None):
    rclpy.init(args=args)
    node = PersonPathPlannerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.shutdown()
        except BaseException:
            pass
        try:
            node.destroy_node()
        except BaseException:
            pass
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
