#!/usr/bin/env python3
from collections import deque
from concurrent.futures import ThreadPoolExecutor
import json
from math import atan2, cos, degrees, hypot, pi, radians, remainder, sin
import time

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus, GoalStatusArray
from action_msgs.srv import CancelGoal
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav_msgs.msg import OccupancyGrid
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,
)
from rclpy.time import Time
from sensor_msgs.msg import BatteryState, LaserScan
from std_msgs.msg import Bool, Float32, Int32, String
from tf2_ros import Buffer, TransformException, TransformListener

from global_scan_matcher import GridMatcher

MAP_RESET_CHANGE_RATIO = 0.02
ACTIVE_NAV_STATUSES = {
    GoalStatus.STATUS_ACCEPTED,
    GoalStatus.STATUS_EXECUTING,
    GoalStatus.STATUS_CANCELING,
}


def planar(position, rotation):
    yaw = atan2(2 * (rotation.w * rotation.z + rotation.x * rotation.y),
                1 - 2 * (rotation.y ** 2 + rotation.z ** 2))
    return position.x, position.y, yaw


def compose(parent, child):
    x, y, heading = parent
    dx, dy, turn = child
    return (x + cos(heading) * dx - sin(heading) * dy,
            y + sin(heading) * dx + cos(heading) * dy, heading + turn)


def inverse(pose):
    x, y, heading = pose
    return (-cos(heading) * x - sin(heading) * y,
            sin(heading) * x - cos(heading) * y, -heading)


def transform_points(points, pose):
    """Transform Nx2 points by a planar pose (x, y, yaw)."""
    pts = np.asarray(points, dtype=float)
    if pts.size == 0:
        return pts.reshape(0, 2)
    x, y, yaw = pose
    c, s = cos(yaw), sin(yaw)
    return np.column_stack((
        x + c * pts[:, 0] - s * pts[:, 1],
        y + s * pts[:, 0] + c * pts[:, 1],
    ))


def scan_points(scan, mount):
    ranges = np.asarray(scan.ranges, dtype=float)
    valid = np.isfinite(ranges) & (ranges >= max(0.3, scan.range_min))
    valid &= ranges < min(12.0, scan.range_max)
    angles = scan.angle_min + np.flatnonzero(valid) * scan.angle_increment
    along = ranges[valid] * np.cos(angles)
    across = ranges[valid] * np.sin(angles)
    rot = mount.rotation
    return np.column_stack((
        mount.translation.x + (1-2*(rot.y**2+rot.z**2))*along + 2*(rot.x*rot.y-rot.w*rot.z)*across,
        mount.translation.y + 2*(rot.x*rot.y+rot.w*rot.z)*along + (1-2*(rot.x**2+rot.z**2))*across))


class GlobalRelocalization(Node):
    def __init__(self):
        super().__init__('global_relocalization')
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.worker = ThreadPoolExecutor(max_workers=1)
        self.future = None
        self.matcher = None
        self.grid = None
        self.map_geometry = None
        self.map_fingerprint = None
        self.scans = deque(maxlen=20)
        self.last_stamp = None
        self.retry_after = 0
        self.low_since = None
        self.moving_low_since = None
        self.anchor = None
        self.verifying = False
        self.confirmations = 0
        self.generation = 0

        # Motion & recovery state machine
        self.prev_odom = None
        self.prev_odom_stamp = None
        self.stationary_since = None
        self.recovery_state = 'IDLE'  # IDLE | STOPPING | STATIC_SEARCH | ROTATING
        self.controlling_motion = False
        self.rotate_steps_done = 0
        self.rotate_start_yaw = 0.0
        self.rotate_step_start_ns = 0
        self.rotation_exhausted_odom = None
        self.recover_confirmations = 0
        self.accumulated_scans = []
        self.manual_rotate_pending = False
        self.manual_rotate_pending_since_ns = None
        self.manual_rotate_armed = False
        self.last_rotate_status = 'idle'
        self.last_quality_pub_ns = 0
        self.nav_active = False
        self.estop_active = False
        self.battery_charging = False
        self.is_docked = False
        self.boot_time_ns = self.get_clock().now().nanoseconds
        self.last_goal_pose = None
        self.resume_goal_pose = None
        self.resumed_goal_stamp = None

        self.base_frame = self.declare_parameter('base_frame', 'base_footprint').value
        self.odom_frame = self.declare_parameter('odom_frame', 'odom').value
        self.lost_score = self.declare_parameter('lost_score', 0.32).value
        self.confirm_score = self.declare_parameter('confirm_score', 0.45).value
        self.recover_score = float(
            self.declare_parameter('recover_score', 0.45).value)
        self.recover_confirm_frames = max(
            1, int(self.declare_parameter('recover_confirm_frames', 3).value))
        self.map_topic = self.declare_parameter('map_topic', '/map').value
        self.map_settle_messages = max(
            1, int(self.declare_parameter('map_settle_messages', 4).value))
        self.map_messages = 0
        self.map_subscription = None
        self.scan_topic = self.declare_parameter('scan_topic', '/scan').value
        self.publish_topic = self.declare_parameter('initialpose_topic', '/initialpose').value
        paused = self.declare_parameter('pause_dock_states', 'goto_dock_pose,charging').value
        self.pause_dock_states = {state.strip() for state in str(paused).split(',') if state.strip()}

        # Stationary gating & stop-and-rotate recovery parameters
        self.stationary_linear_tol = float(
            self.declare_parameter('stationary_linear_tol', 0.02).value)
        self.stationary_angular_tol = float(
            self.declare_parameter('stationary_angular_tol', 0.05).value)
        self.stationary_hold_sec = float(
            self.declare_parameter('stationary_hold_sec', 1.5).value)
        self.static_lost_sec = float(
            self.declare_parameter('static_lost_sec', 2.0).value)
        self.moving_lost_score = float(
            self.declare_parameter('moving_lost_score', 0.22).value)
        self.moving_lost_sec = float(
            self.declare_parameter('moving_lost_sec', 4.0).value)
        self.enable_stop_and_rotate = bool(
            self.declare_parameter('enable_stop_and_rotate', False).value)
        self.rotate_trigger_topic = str(
            self.declare_parameter(
                'rotate_trigger_topic', '/global_relocalization/rotate_trigger').value)
        self.rotate_status_topic = str(
            self.declare_parameter(
                'rotate_status_topic', '/global_relocalization/rotate_status').value)
        self.quality_topic = str(
            self.declare_parameter(
                'quality_topic', '/global_relocalization/quality').value)
        self.quality_publish_period_sec = float(
            self.declare_parameter('quality_publish_period_sec', 0.5).value)
        self.rotate_angular_speed = float(
            self.declare_parameter('rotate_angular_speed', 0.25).value)
        self.rotate_step_deg = float(
            self.declare_parameter('rotate_step_deg', 60.0).value)
        self.rotate_max_steps = int(
            self.declare_parameter('rotate_max_steps', 6).value)
        self.rotation_unlock_dist = float(
            self.declare_parameter('rotation_unlock_dist', 0.5).value)
        self.rotate_cooldown_sec = float(
            self.declare_parameter('rotate_cooldown_sec', 30.0).value)
        self.startup_grace_sec = float(
            self.declare_parameter('startup_grace_sec', 120.0).value)
        self.last_docked_pose_file = str(
            self.declare_parameter(
                'last_docked_pose_file', '/home/aidlux/.ros/s01_last_docked_pose.json').value)
        self.last_docked_pose_max_age_sec = float(
            self.declare_parameter('last_docked_pose_max_age_sec', 604800.0).value)
        self.prior_pose_min_score = float(
            self.declare_parameter('prior_pose_min_score', 0.45).value)
        self.resume_goal_after_recovery = bool(
            self.declare_parameter('resume_goal_after_recovery', True).value)
        self.cmd_vel_topic = str(
            self.declare_parameter('cmd_vel_topic', '/cmd_vel_reloc').value)
        self.estop_topic = str(
            self.declare_parameter('estop_topic', '/chassis_stop').value)
        self.goal_pose_topic = str(
            self.declare_parameter('goal_pose_topic', '/goal_pose').value)

        self.dock_state = None
        self.published_stamp = None
        self.publisher = self.create_publisher(
            PoseWithCovarianceStamped, self.publish_topic, 1)
        self.cmd_vel_pub = self.create_publisher(Twist, self.cmd_vel_topic, 1)
        self.goal_pub = self.create_publisher(PoseStamped, self.goal_pose_topic, 1)
        self.rotate_status_pub = self.create_publisher(String, self.rotate_status_topic, 1)
        self.quality_pub = self.create_publisher(Float32, self.quality_topic, 1)
        self.nav_cancel_client = self.create_client(
            CancelGoal, 'navigate_to_pose/_action/cancel_goal')

        self.map_subscription = self.create_subscription(
            OccupancyGrid, self.map_topic, self.on_map,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(LaserScan, self.scan_topic, self.on_scan, qos_profile_sensor_data)
        self.create_subscription(String, '/dock_state', self.on_dock_state, 1)
        self.create_subscription(
            PoseWithCovarianceStamped, self.publish_topic, self.on_manual_pose, 1)
        self.create_subscription(
            PoseStamped, self.goal_pose_topic, self.on_goal_pose, 1)
        self.create_subscription(
            GoalStatusArray, 'navigate_to_pose/_action/status', self.on_nav_status, 1)
        self.create_subscription(
            Int32,
            self.estop_topic,
            self.on_estop,
            QoSProfile(
                depth=1,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
            ),
        )
        self.create_subscription(BatteryState, '/battery_state', self.on_battery_state, 1)
        self.create_subscription(Bool, '/is_docked', self.on_is_docked, 1)
        self.create_subscription(Bool, self.rotate_trigger_topic, self.on_rotate_trigger, 1)
        self.create_timer(0.20, self.tick)

    def publish_rotate_status(self, status):
        self.last_rotate_status = status
        pub = getattr(self, 'rotate_status_pub', None)
        if pub is not None:
            pub.publish(String(data=status))

    def publish_quality(self, score, now, force=False):
        pub = getattr(self, 'quality_pub', None)
        if pub is None:
            return
        period_ns = int(max(0.0, getattr(self, 'quality_publish_period_sec', 0.5)) * 1e9)
        last_ns = getattr(self, 'last_quality_pub_ns', 0)
        if not force and last_ns > 0 and (now - last_ns) < period_ns:
            return
        self.last_quality_pub_ns = now
        pub.publish(Float32(data=float(score)))

    def disarm_manual_rotate(self, status=None):
        self.manual_rotate_pending = False
        self.manual_rotate_pending_since_ns = None
        self.manual_rotate_armed = False
        if status is not None:
            self.publish_rotate_status(status)

    def on_rotate_trigger(self, message):
        if not bool(message.data):
            if (self.manual_rotate_pending or self.manual_rotate_armed
                    or self.controlling_motion or self.recovery_state == 'ROTATING'):
                self.disarm_manual_rotate('canceled')
                self.reset_search(clear_resume=True)
            else:
                self.publish_rotate_status('idle')
            return
        if self.estop_active:
            self.publish_rotate_status('rejected_estop')
            self.get_logger().warn('Manual rotate relocalization rejected: e-stop active')
            return
        if (self.is_docked or self.battery_charging
                or self.dock_state in self.pause_dock_states):
            self.publish_rotate_status('rejected_docked')
            self.get_logger().warn('Manual rotate relocalization rejected: docked/charging')
            return
        if self.matcher is None:
            self.publish_rotate_status('rejected_no_map')
            self.get_logger().warn('Manual rotate relocalization rejected: map not ready')
            return
        if self.manual_rotate_armed or self.manual_rotate_pending:
            self.publish_rotate_status('rejected_busy')
            return
        self.manual_rotate_pending = True
        self.manual_rotate_pending_since_ns = self.get_clock().now().nanoseconds
        self.publish_rotate_status('pending')
        self.get_logger().info('Manual rotate relocalization requested; evaluating current localization')

    def publish_cmd_vel(self, angular_z=0.0):
        if self.cmd_vel_pub is None:
            return
        msg = Twist()
        msg.angular.z = float(angular_z)
        self.cmd_vel_pub.publish(msg)

    def stop_motion_if_controlling(self):
        if self.controlling_motion:
            self.publish_cmd_vel(0.0)
            self.controlling_motion = False

    def cancel_navigation(self):
        if self.nav_cancel_client is None:
            return
        try:
            if not self.nav_cancel_client.service_is_ready():
                return
            self.nav_cancel_client.async_send_request(CancelGoal.Request())
        except Exception as exc:
            self.get_logger().warn(f'Failed to cancel navigation goal: {exc}')

    def resume_saved_goal(self):
        if not self.resume_goal_after_recovery or self.resume_goal_pose is None or self.goal_pub is None:
            return
        goal = PoseStamped()
        goal.header.frame_id = self.resume_goal_pose.header.frame_id or 'map'
        stamp_msg = self.get_clock().now().to_msg()
        goal.header.stamp = stamp_msg
        goal.pose = self.resume_goal_pose.pose
        self.resumed_goal_stamp = (stamp_msg.sec, stamp_msg.nanosec)
        self.goal_pub.publish(goal)
        self.get_logger().info(
            f'Resumed interrupted navigation goal: '
            f'x={goal.pose.position.x:.2f}, y={goal.pose.position.y:.2f}')
        self.resume_goal_pose = None

    def reset_search(self, clear_resume=True):
        self.generation += 1
        self.low_since = None
        self.moving_low_since = None
        self.anchor = None
        self.verifying = False
        self.confirmations = 0
        self.recovery_state = 'IDLE'
        self.rotate_steps_done = 0
        self.recover_confirmations = 0
        self.accumulated_scans = []
        self.stop_motion_if_controlling()
        if clear_resume:
            self.resume_goal_pose = None

    def on_manual_pose(self, message):
        stamp = (message.header.stamp.sec, message.header.stamp.nanosec)
        if stamp == self.published_stamp:
            return
        self.rotation_exhausted_odom = None
        if self.manual_rotate_pending or self.manual_rotate_armed:
            self.disarm_manual_rotate('canceled')
        self.reset_search(clear_resume=True)
        self.retry_after = self.get_clock().now().nanoseconds + 10_000_000_000

    def on_goal_pose(self, message):
        stamp = (message.header.stamp.sec, message.header.stamp.nanosec)
        if stamp == self.resumed_goal_stamp:
            return
        self.last_goal_pose = message

    def on_nav_status(self, message):
        active = False
        succeeded = False
        for item in message.status_list:
            if item.status in ACTIVE_NAV_STATUSES:
                active = True
            elif item.status == GoalStatus.STATUS_SUCCEEDED:
                succeeded = True
        self.nav_active = active
        if not active and succeeded and self.recovery_state == 'IDLE':
            self.last_goal_pose = None

    def on_estop(self, message):
        was_active = self.estop_active
        self.estop_active = (message.data != 0)
        if self.estop_active and not was_active:
            if self.manual_rotate_pending or self.manual_rotate_armed:
                self.disarm_manual_rotate('rejected_estop')
            self.reset_search(clear_resume=True)

    def on_battery_state(self, message):
        charging = (message.charge > 0.01) or (message.current > 0.05)
        self.battery_charging = charging
        if charging and (self.recovery_state != 'IDLE' or self.controlling_motion
                         or self.manual_rotate_pending or self.manual_rotate_armed):
            self.controlling_motion = False
            if self.manual_rotate_pending or self.manual_rotate_armed:
                self.disarm_manual_rotate('rejected_docked')
            self.reset_search(clear_resume=True)

    def on_is_docked(self, message):
        self.is_docked = bool(message.data)
        if self.is_docked and (self.recovery_state != 'IDLE' or self.controlling_motion
                               or self.manual_rotate_pending or self.manual_rotate_armed):
            self.controlling_motion = False
            if self.manual_rotate_pending or self.manual_rotate_armed:
                self.disarm_manual_rotate('rejected_docked')
            self.reset_search(clear_resume=True)

    def on_scan(self, message):
        self.scans.append(message)

    def on_dock_state(self, message):
        self.dock_state = message.data

    def update_motion_state(self, odom, stamp):
        if self.prev_odom is None or self.prev_odom_stamp is None:
            self.prev_odom = odom
            self.prev_odom_stamp = stamp
            self.stationary_since = stamp
            return
        dt_ns = stamp - self.prev_odom_stamp
        if dt_ns <= 0:
            return
        dt = dt_ns / 1e9
        lin_speed = hypot(odom[0] - self.prev_odom[0], odom[1] - self.prev_odom[1]) / dt
        ang_speed = abs(remainder(odom[2] - self.prev_odom[2], 2 * pi)) / dt
        self.prev_odom = odom
        self.prev_odom_stamp = stamp
        if lin_speed <= self.stationary_linear_tol and ang_speed <= self.stationary_angular_tol:
            if self.stationary_since is None:
                self.stationary_since = stamp
        else:
            self.stationary_since = None

    def is_stationary(self, stamp):
        if self.stationary_since is None:
            return False
        return (stamp - self.stationary_since) >= int(self.stationary_hold_sec * 1e9)

    def check_recovered(self, quality):
        """Hysteresis check: require quality >= recover_score for consecutive frames."""
        if quality >= self.recover_score:
            self.recover_confirmations += 1
            return self.recover_confirmations >= self.recover_confirm_frames
        self.recover_confirmations = 0
        return False

    def build_accumulated_points(self, current_odom):
        """Merge accumulated multi-angle scans into current_odom's base frame."""
        if not self.accumulated_scans:
            return None
        if len(self.accumulated_scans) == 1:
            return self.accumulated_scans[0][1]
        inv_cur = inverse(current_odom)
        chunks = []
        for hist_odom, hist_pts in self.accumulated_scans:
            rel = compose(inv_cur, hist_odom)
            chunks.append(transform_points(hist_pts, rel))
        merged = np.vstack(chunks)
        if len(merged) > 0:
            _, unique = np.unique(np.floor(merged / 0.08), axis=0, return_index=True)
            merged = merged[unique]
        return merged

    def load_last_docked_pose(self):
        path = getattr(self, 'last_docked_pose_file', '')
        if not path:
            return None
        try:
            with open(path, 'r', encoding='utf-8') as f:
                data = json.load(f)
            ts = data.get('ts')
            if isinstance(ts, (int, float)) and not isinstance(ts, bool) and float(ts) > 0.0:
                max_age = float(getattr(self, 'last_docked_pose_max_age_sec', 604800.0))
                if max_age > 0.0 and (time.time() - float(ts)) > max_age:
                    return None
            x = float(data['x'])
            y = float(data['y'])
            yaw = float(data['yaw'])
            if all(np.isfinite([x, y, yaw])):
                return (x, y, yaw)
        except Exception:
            return None
        return None

    def _run_match(self, single_points, merged_points, num_views, current_quality=0.0):
        """Try persisted last-docked prior first (zero-motion), then 360 merged scan, then single."""
        matcher = self.matcher
        if num_views == 1 and hasattr(matcher, 'match_local'):
            prior_map = self.load_last_docked_pose()
            if prior_map is not None:
                prior_grid = compose(inverse(self.grid_origin), prior_map)
                prior_min = float(getattr(self, 'prior_pose_min_score', 0.45))
                local = matcher.match_local(
                    single_points, prior_grid,
                    xy_radius=0.35, yaw_radius_deg=20.0, min_score=prior_min)
                if local is not None and local[3] >= current_quality + 0.12:
                    stats = {
                        'reason': 'ok_prior_dock',
                        'best_score': float(local[3]),
                        'top_competitor': float(current_quality),
                        'margin': float(local[3] - current_quality),
                        'competitors': 0,
                    }
                    return (local[0], local[1], local[2]), 'prior_dock', 1, stats
        if num_views > 1 and merged_points is not None:
            pose = matcher.match(merged_points)
            stats = dict(getattr(matcher, 'last_match_stats', {}) or {})
            if pose is not None:
                return pose, 'merged', num_views, stats
            single_pose = matcher.match(single_points)
            single_stats = dict(getattr(matcher, 'last_match_stats', {}) or {})
            if single_pose is not None:
                return single_pose, 'single_fallback', 1, single_stats
            return None, 'merged', num_views, (stats or single_stats)
        pose = matcher.match(single_points)
        stats = dict(getattr(matcher, 'last_match_stats', {}) or {})
        return pose, 'single', 1, stats

    @staticmethod
    def _format_match_stats(stats, mode, num_views):
        if not stats:
            return f'mode={mode}, views={num_views}'
        reason = stats.get('reason', 'unknown')
        if 'best_score' in stats:
            return (
                f"mode={mode}, views={num_views}, reason={reason}, "
                f"best={stats['best_score']:.3f}, top2={stats.get('top_competitor', 0.0):.3f}, "
                f"margin={stats.get('margin', 0.0):.3f}, comp={stats.get('competitors', 0)}"
            )
        return f'mode={mode}, views={num_views}, reason={reason}'

    def submit_static_search(self, points, odom, now, current_quality=0.0):
        self.search_generation = self.generation
        self.search_odom = odom
        self.search_stamp = self.last_stamp
        self.accumulated_scans.append((odom, np.array(points, dtype=float, copy=True)))
        # Keep at most 3 recent views (~120 deg span + 252 deg FOV = full 360 deg without odom ghosting)
        if len(self.accumulated_scans) > 3:
            self.accumulated_scans = self.accumulated_scans[-3:]
        num_views = len(self.accumulated_scans)
        merged_points = self.build_accumulated_points(odom) if num_views > 1 else None
        self.future = self.worker.submit(
            self._run_match, points, merged_points, num_views, float(current_quality))
        self.retry_after = now + 10_000_000_000
        self.recovery_state = 'STATIC_SEARCH'
        if num_views > 1:
            self.get_logger().info(
                f'Stationary scan mismatch; searching the saved map (merged {num_views} views)')
        else:
            self.get_logger().info('Stationary scan mismatch; searching the saved map')

    def on_map(self, message):
        info = message.info
        if (message.header.frame_id != 'map' or min(info.width, info.height) == 0
                or len(message.data) != info.width * info.height or not info.resolution > 0):
            self.get_logger().error(f'Invalid occupancy grid on {self.map_topic}')
            return
        self.map_messages += 1
        force = self.map_messages >= self.map_settle_messages
        grid = np.asarray(message.data, dtype=np.int8).reshape(info.height, info.width)
        origin = planar(info.origin.position, info.origin.orientation)
        geometry = (message.header.frame_id, info.width, info.height,
                    float(info.resolution),
                    tuple(round(value, 6) for value in origin))
        fingerprint = (info.width, info.height, float(info.resolution),
                       tuple(round(value, 6) for value in origin),
                       hash(grid.tobytes()))
        same_geometry = geometry == self.map_geometry
        if same_geometry and fingerprint == self.map_fingerprint:
            if force:
                self.get_logger().info(
                    f'Global recovery map stable after {self.map_messages} messages; '
                    f'latching {self.map_topic}')
            return
        previous_grid = self.grid if same_geometry else None
        changed = (grid.size if previous_grid is None
                   else int(np.count_nonzero(grid != previous_grid)))
        change_ratio = changed / grid.size
        if (not force and same_geometry and previous_grid is not None
                and change_ratio <= MAP_RESET_CHANGE_RATIO):
            self.get_logger().debug(
                f'Keeping current matcher for {change_ratio * 100:.3f}% grid '
                f'update on {self.map_topic}')
            return
        try:
            matcher = GridMatcher(grid, info.resolution)
        except ValueError as exc:
            self.get_logger().error(f'Cannot search occupancy grid: {exc}')
            return
        reset = previous_grid is not None and (
            not same_geometry or change_ratio > MAP_RESET_CHANGE_RATIO)
        self.grid = grid
        self.map_geometry = geometry
        self.map_fingerprint = fingerprint
        self.matcher = matcher
        self.grid_origin = origin
        if reset:
            self.reset_search(clear_resume=True)
        message_text = (
            f'Global recovery map {info.width}x{info.height} @ {info.resolution:.3f} m '
            f'origin=({origin[0]:.3f},{origin[1]:.3f},{origin[2]:.3f}) '
            f'on {self.map_topic}, changed={change_ratio * 100:.3f}%')
        if reset or previous_grid is None or force:
            self.get_logger().info(message_text)
        else:
            self.get_logger().debug(message_text)

    def observation(self, now):
        for scan in reversed(self.scans):
            stamp = Time.from_msg(scan.header.stamp)
            if self.last_stamp is not None and stamp.nanoseconds <= self.last_stamp:
                continue
            if not 0 <= now - stamp.nanoseconds <= 750_000_000 or stamp.nanoseconds == 0:
                continue
            try:
                mount = self.tf.lookup_transform(self.base_frame, scan.header.frame_id, stamp).transform
                odom = self.tf.lookup_transform(self.odom_frame, self.base_frame, stamp).transform
                mapped = self.tf.lookup_transform('map', self.base_frame, stamp).transform
            except TransformException:
                continue
            if self.last_stamp is not None and stamp.nanoseconds - self.last_stamp > 1_000_000_000:
                self.reset_search(clear_resume=True)
            self.last_stamp = stamp.nanoseconds
            points = scan_points(scan, mount)
            if len(points) < 30 or not np.isfinite(points).all():
                self.reset_search(clear_resume=True)
                return None
            return (points, planar(odom.translation, odom.rotation),
                    compose(inverse(self.grid_origin), planar(mapped.translation, mapped.rotation)))
        return None

    def tick(self):
        if (self.map_subscription is not None
                and self.map_messages >= self.map_settle_messages):
            self.destroy_subscription(self.map_subscription)
            self.map_subscription = None
            self.get_logger().info(
                f'Latched global recovery map after {self.map_messages} messages; '
                f'map updates stopped')
        if (self.dock_state in self.pause_dock_states or self.estop_active
                or self.battery_charging or self.is_docked):
            if (self.low_since is not None or self.moving_low_since is not None
                    or self.anchor is not None or self.verifying
                    or self.recovery_state != 'IDLE' or self.controlling_motion
                    or self.manual_rotate_pending or self.manual_rotate_armed):
                self.controlling_motion = False  # never publish /cmd_vel while docking, charging, or e-stopped
                if self.manual_rotate_pending or self.manual_rotate_armed:
                    reject_status = 'rejected_estop' if self.estop_active else 'rejected_docked'
                    self.disarm_manual_rotate(reject_status)
                self.reset_search(clear_resume=True)
            now_paused = self.get_clock().now().nanoseconds
            if self.matcher is not None:
                obs_paused = self.observation(now_paused)
                if obs_paused is not None:
                    self.publish_quality(
                        self.matcher.score(obs_paused[0], obs_paused[2]), now_paused)
            else:
                self.publish_quality(-1.0, now_paused)
            return
        if self.matcher is None:
            self.publish_quality(-1.0, self.get_clock().now().nanoseconds)
            return
        now = self.get_clock().now().nanoseconds
        if self.last_stamp is not None and now < self.last_stamp:
            self.reset_search(clear_resume=True)
            self.last_stamp = None
            self.prev_odom = None
            self.prev_odom_stamp = None
            self.stationary_since = None
            self.retry_after = 0
            self.scans.clear()
        obs = self.observation(now)
        if obs is None:
            self.publish_quality(-1.0, now)
            if (self.manual_rotate_pending
                    and self.manual_rotate_pending_since_ns is not None
                    and now - self.manual_rotate_pending_since_ns >= 1_000_000_000):
                self.disarm_manual_rotate('rejected_no_obs')
                self.get_logger().warn('Manual rotate relocalization rejected: no fresh scan/TF')
            return
        points, odom, current = obs
        self.update_motion_state(odom, self.last_stamp)
        if (self.rotation_exhausted_odom is not None
                and hypot(odom[0] - self.rotation_exhausted_odom[0],
                          odom[1] - self.rotation_exhausted_odom[1]) >= self.rotation_unlock_dist):
            self.rotation_exhausted_odom = None
        stationary = self.is_stationary(self.last_stamp)
        quality = self.matcher.score(points, current)
        self.publish_quality(quality, now)

        # Evaluate pending manual rotate trigger against fresh scan quality
        if self.manual_rotate_pending:
            self.manual_rotate_pending = False
            self.manual_rotate_pending_since_ns = None
            if self.nav_active and quality >= self.lost_score:
                self.publish_rotate_status('ignored_localized')
                self.get_logger().info(
                    f'Manual rotate relocalization ignored during navigation: '
                    f'score={quality:.2f} >= lost_score={self.lost_score:.2f}')
            else:
                saved_goal = self.last_goal_pose if self.nav_active else None
                if self.nav_active:
                    self.cancel_navigation()
                self.reset_search(clear_resume=True)
                self.resume_goal_pose = saved_goal
                self.manual_rotate_armed = True
                self.retry_after = 0
                if stationary and self.future is None:
                    self.submit_static_search(points, odom, now, quality)
                    self.publish_rotate_status('searching')
                else:
                    self.recovery_state = 'STOPPING'
                    self.controlling_motion = True
                    self.publish_cmd_vel(0.0)
                    self.publish_rotate_status('stopping')
                self.get_logger().info(
                    f'Manual rotate relocalization armed (score={quality:.2f}, '
                    f'nav_active={self.nav_active}, stationary={stationary})')
                return

        # Handle completed background grid search
        if self.future is not None and self.future.done():
            match_mode = 'single'
            match_views = 1
            match_stats = {}
            try:
                raw_result = self.future.result()
                if isinstance(raw_result, tuple) and len(raw_result) == 4 and isinstance(raw_result[1], str):
                    result, match_mode, match_views, match_stats = raw_result
                else:
                    result = raw_result
            except Exception as exc:
                self.get_logger().error(f'Global scan search failed: {exc}')
                result = None
            self.future = None
            if (result is not None and self.search_generation == self.generation
                    and self.last_stamp - self.search_stamp < 30_000_000_000):
                self.anchor = compose(result, inverse(self.search_odom))
                self.confirmations = 0
                self.deadline = now + 4_000_000_000
                self.get_logger().info(
                    f'Global candidate found ({self._format_match_stats(match_stats, match_mode, match_views)}); '
                    f'verifying before submission')
            elif self.search_generation == self.generation and self.recovery_state == 'STATIC_SEARCH':
                stats_text = self._format_match_stats(match_stats, match_mode, match_views)
                boot_ready = (now - self.boot_time_ns) >= int(self.startup_grace_sec * 1e9)
                allow_rotate = (
                    self.manual_rotate_armed
                    or (self.enable_stop_and_rotate and boot_ready
                        and self.rotation_exhausted_odom is None)
                )
                can_rotate = allow_rotate and (self.rotate_steps_done < self.rotate_max_steps)
                if can_rotate:
                    self.recovery_state = 'ROTATING'
                    self.controlling_motion = True
                    self.rotate_start_yaw = odom[2]
                    self.rotate_step_start_ns = now
                    self.recover_confirmations = 0
                    if self.manual_rotate_armed:
                        self.publish_rotate_status(
                            f'rotating_{self.rotate_steps_done + 1}_{self.rotate_max_steps}')
                    self.get_logger().info(
                        f'Static search found no unique match ({stats_text}); '
                        f'rotating {self.rotate_step_deg:.0f} deg for new perspective '
                        f'({self.rotate_steps_done + 1}/{self.rotate_max_steps})')
                else:
                    if self.manual_rotate_armed:
                        self.disarm_manual_rotate('failed_no_match')
                        self.get_logger().warn(
                            f'Manual rotate relocalization found no match after '
                            f'{self.rotate_steps_done}/{self.rotate_max_steps} steps ({stats_text}); stopping')
                    elif self.rotate_steps_done >= self.rotate_max_steps and self.rotation_exhausted_odom is None:
                        self.rotation_exhausted_odom = odom
                        self.get_logger().warn(
                            f'Global relocalization found no match after {self.rotate_max_steps} rotation steps '
                            f'({stats_text}); locking rotation at this spot until robot moves >= {self.rotation_unlock_dist:.2f}m')
                    else:
                        self.get_logger().info(
                            f'Static search found no unique match ({stats_text})')
                    self.retry_after = now + int(self.rotate_cooldown_sec * 1e9)
                    self.reset_search(clear_resume=True)

        # Verification & pose submission phase (strictly stationary before publish)
        if self.anchor is not None:
            predicted = compose(self.anchor, odom)
            if now > self.deadline:
                self.get_logger().warn('Timed out verifying global localization')
                if self.manual_rotate_armed:
                    self.disarm_manual_rotate('failed_no_match')
                    self.retry_after = now + int(self.rotate_cooldown_sec * 1e9)
                elif self.rotate_steps_done > 0:
                    self.rotation_exhausted_odom = odom
                    self.retry_after = now + int(self.rotate_cooldown_sec * 1e9)
                self.reset_search(clear_resume=True)
                return
            if self.verifying:
                delta = compose(inverse(predicted), current)
                agrees = (hypot(*delta[:2]) < 0.35 and cos(delta[2]) > cos(0.17)
                          and quality >= self.confirm_score)
                self.confirmations = self.confirmations + 1 if agrees else 0
                if self.confirmations >= 3:
                    self.get_logger().info('Global localization verified by fresh TF and laser scans')
                    self.rotation_exhausted_odom = None
                    if self.manual_rotate_armed:
                        self.disarm_manual_rotate('succeeded')
                    saved_goal = self.resume_goal_pose
                    self.reset_search(clear_resume=True)
                    if saved_goal is not None:
                        self.resume_goal_pose = saved_goal
                        self.resume_saved_goal()
                return
            if quality >= self.recover_score or self.matcher.score(points, predicted) < self.confirm_score:
                if self.manual_rotate_armed:
                    status = 'succeeded' if quality >= self.recover_score else 'failed_no_match'
                    self.disarm_manual_rotate(status)
                    self.retry_after = now + int(self.rotate_cooldown_sec * 1e9)
                elif self.rotate_steps_done > 0 and quality < self.recover_score:
                    self.rotation_exhausted_odom = odom
                    self.retry_after = now + int(self.rotate_cooldown_sec * 1e9)
                self.reset_search(clear_resume=True)
                return
            if not stationary:
                # Never publish /initialpose while moving
                self.confirmations = 0
                return
            self.confirmations += 1
            # The node subscribes to its own output to ignore manual poses; a
            # real consumer (the Cartographer bridge) therefore makes this 2.
            if self.confirmations >= 3 and self.publisher.get_subscription_count() >= 2:
                self.stop_motion_if_controlling()
                self.publish_pose(compose(self.grid_origin, predicted))
                self.verifying = True
                self.confirmations = 0
                self.deadline = now + 12_000_000_000
                self.retry_after = now + 20_000_000_000
            return

        # Active recovery state machine: STOPPING -> STATIC_SEARCH -> ROTATING
        if self.recovery_state == 'STOPPING':
            self.controlling_motion = True
            self.publish_cmd_vel(0.0)
            if self.check_recovered(quality):
                self.get_logger().info(
                    f'Localization recovered while stopping (score={quality:.2f} >= {self.recover_score:.2f}); releasing hold')
                if self.manual_rotate_armed:
                    self.disarm_manual_rotate('succeeded')
                saved_goal = self.resume_goal_pose
                self.reset_search(clear_resume=True)
                if saved_goal is not None:
                    self.resume_goal_pose = saved_goal
                    self.resume_saved_goal()
                return
            if stationary and self.future is None:
                self.submit_static_search(points, odom, now, quality)
                if self.manual_rotate_armed:
                    self.publish_rotate_status('searching')
            return

        if self.recovery_state == 'STATIC_SEARCH':
            if self.controlling_motion:
                self.publish_cmd_vel(0.0)
            if self.check_recovered(quality):
                if self.manual_rotate_armed:
                    self.disarm_manual_rotate('succeeded')
                saved_goal = self.resume_goal_pose
                self.reset_search(clear_resume=True)
                if saved_goal is not None:
                    self.resume_goal_pose = saved_goal
                    self.resume_saved_goal()
            return

        if self.recovery_state == 'ROTATING':
            if self.check_recovered(quality):
                self.get_logger().info(
                    f'Localization recovered during rotation (score={quality:.2f} >= {self.recover_score:.2f}); stopping')
                if self.manual_rotate_armed:
                    self.disarm_manual_rotate('succeeded')
                saved_goal = self.resume_goal_pose
                self.reset_search(clear_resume=True)
                if saved_goal is not None:
                    self.resume_goal_pose = saved_goal
                    self.resume_saved_goal()
                return
            step_rad = radians(max(10.0, self.rotate_step_deg))
            turned = abs(remainder(odom[2] - self.rotate_start_yaw, 2 * pi))
            speed = max(0.05, abs(self.rotate_angular_speed))
            step_timeout_ns = int(((step_rad / speed) + 4.0) * 1e9)
            if turned >= step_rad or (now - self.rotate_step_start_ns) >= step_timeout_ns:
                self.publish_cmd_vel(0.0)
                self.rotate_steps_done += 1
                self.stationary_since = None  # force fresh stationary settle before rescan
                self.recovery_state = 'STOPPING'
                self.get_logger().info(
                    f'Rotation step {self.rotate_steps_done}/{self.rotate_max_steps} complete '
                    f'({degrees(turned):.1f} deg); settling before rescan')
            else:
                self.controlling_motion = True
                self.publish_cmd_vel(speed)
            return

        # IDLE monitoring
        if quality >= self.lost_score:
            if self.low_since is not None or self.moving_low_since is not None:
                self.reset_search(clear_resume=True)
            return

        if stationary:
            self.moving_low_since = None
            if self.low_since is None:
                self.low_since = self.last_stamp
            if (self.last_stamp - self.low_since >= int(self.static_lost_sec * 1e9)
                    and now >= self.retry_after and self.future is None):
                self.submit_static_search(points, odom, now, quality)
        else:
            # Never run global scan matching while moving!
            self.low_since = None
            if not self.enable_stop_and_rotate:
                return
            if quality < self.moving_lost_score:
                if self.moving_low_since is None:
                    self.moving_low_since = self.last_stamp
                if (self.last_stamp - self.moving_low_since >= int(self.moving_lost_sec * 1e9)
                        and now >= self.retry_after and self.future is None):
                    if self.nav_active and self.last_goal_pose is not None:
                        self.resume_goal_pose = self.last_goal_pose
                        self.cancel_navigation()
                    elif self.nav_active:
                        self.cancel_navigation()
                    self.recovery_state = 'STOPPING'
                    self.controlling_motion = True
                    self.publish_cmd_vel(0.0)
                    self.get_logger().warn(
                        f'Persistent localization drift while moving (score={quality:.2f} < '
                        f'{self.moving_lost_score:.2f} for {self.moving_lost_sec:.1f}s); '
                        f'stopping robot to relocalize')
            else:
                self.moving_low_since = None

    def publish_pose(self, pose):
        message = PoseWithCovarianceStamped()
        message.header.frame_id = 'map'
        message.header.stamp = Time(nanoseconds=self.last_stamp).to_msg()
        message.pose.pose.position.x, message.pose.pose.position.y, yaw = pose
        message.pose.pose.orientation.z = sin(yaw / 2)
        message.pose.pose.orientation.w = cos(yaw / 2)
        self.published_stamp = (message.header.stamp.sec, message.header.stamp.nanosec)
        self.publisher.publish(message)
        yaw_norm = remainder(pose[2], 2 * pi)
        self.get_logger().info(
            f'Submitted laser-verified global pose to Cartographer: '
            f'x={pose[0]:.3f}, y={pose[1]:.3f}, yaw={yaw_norm:.3f} rad ({degrees(yaw_norm):.1f} deg)')


def main():
    rclpy.init()
    node = GlobalRelocalization()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.stop_motion_if_controlling()
        node.worker.shutdown(wait=True)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
