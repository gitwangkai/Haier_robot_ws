#!/usr/bin/env python3
from collections import deque
from concurrent.futures import ThreadPoolExecutor
from math import atan2, cos, degrees, hypot, pi, remainder, sin

import numpy as np
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

from global_scan_matcher import GridMatcher

MAP_RESET_CHANGE_RATIO = 0.02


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
        self.anchor = None
        self.verifying = False
        self.confirmations = 0
        self.generation = 0
        self.base_frame = self.declare_parameter('base_frame', 'base_footprint').value
        self.odom_frame = self.declare_parameter('odom_frame', 'odom').value
        self.lost_score = self.declare_parameter('lost_score', 0.32).value
        self.confirm_score = self.declare_parameter('confirm_score', 0.55).value
        self.map_topic = self.declare_parameter('map_topic', '/map').value
        self.map_settle_messages = max(
            1, int(self.declare_parameter('map_settle_messages', 4).value))
        self.map_messages = 0
        self.map_subscription = None
        self.scan_topic = self.declare_parameter('scan_topic', '/scan').value
        self.publish_topic = self.declare_parameter('initialpose_topic', '/initialpose').value
        paused = self.declare_parameter('pause_dock_states', 'goto_dock_pose,charging').value
        self.pause_dock_states = {state.strip() for state in str(paused).split(',') if state.strip()}
        self.dock_state = None
        self.published_stamp = None
        self.publisher = self.create_publisher(
            PoseWithCovarianceStamped, self.publish_topic, 1)
        self.map_subscription = self.create_subscription(
            OccupancyGrid, self.map_topic, self.on_map,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(LaserScan, self.scan_topic, self.on_scan, qos_profile_sensor_data)
        self.create_subscription(String, '/dock_state', self.on_dock_state, 1)
        self.create_subscription(
            PoseWithCovarianceStamped, self.publish_topic, self.on_manual_pose, 1)
        self.create_timer(0.20, self.tick)

    def reset_search(self):
        self.generation += 1
        self.low_since = None
        self.anchor = None
        self.verifying = False
        self.confirmations = 0

    def on_manual_pose(self, message):
        stamp = (message.header.stamp.sec, message.header.stamp.nanosec)
        if stamp == self.published_stamp:
            return
        self.reset_search()
        self.retry_after = self.get_clock().now().nanoseconds + 10_000_000_000

    def on_scan(self, message):
        self.scans.append(message)

    def on_dock_state(self, message):
        self.dock_state = message.data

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
            self.reset_search()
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
                self.reset_search()
            self.last_stamp = stamp.nanoseconds
            points = scan_points(scan, mount)
            if len(points) < 30 or not np.isfinite(points).all():
                self.reset_search()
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
        if self.dock_state in self.pause_dock_states:
            if self.low_since is not None or self.anchor is not None or self.verifying:
                self.reset_search()
            return
        if self.matcher is None:
            return
        now = self.get_clock().now().nanoseconds
        if self.last_stamp is not None and now < self.last_stamp:
            self.reset_search()
            self.last_stamp = None
            self.retry_after = 0
            self.scans.clear()
        obs = self.observation(now)
        if obs is None:
            return
        points, odom, current = obs
        quality = self.matcher.score(points, current)
        if self.future is not None and self.future.done():
            try:
                result = self.future.result()
            except Exception as exc:
                self.get_logger().error(f'Global scan search failed: {exc}')
                result = None
            self.future = None
            if (result is not None and self.search_generation == self.generation
                    and self.last_stamp - self.search_stamp < 30_000_000_000):
                self.anchor = compose(result, inverse(self.search_odom))
                self.confirmations = 0
                self.deadline = now + 4_000_000_000
        if self.anchor is not None:
            predicted = compose(self.anchor, odom)
            if now > self.deadline:
                self.get_logger().warn('Timed out verifying global localization')
                self.reset_search()
                return
            if self.verifying:
                delta = compose(inverse(predicted), current)
                agrees = (hypot(*delta[:2]) < 0.35 and cos(delta[2]) > cos(0.17)
                          and quality >= self.confirm_score)
                self.confirmations = self.confirmations + 1 if agrees else 0
                if self.confirmations >= 3:
                    self.get_logger().info('Global localization verified by fresh TF and laser scans')
                    self.reset_search()
                return
            if quality >= self.lost_score or self.matcher.score(points, predicted) < self.confirm_score:
                self.reset_search()
                return
            self.confirmations += 1
            # The node subscribes to its own output to ignore manual poses; a
            # real consumer (the Cartographer bridge) therefore makes this 2.
            if self.confirmations >= 3 and self.publisher.get_subscription_count() >= 2:
                self.publish_pose(compose(self.grid_origin, predicted))
                self.verifying = True
                self.confirmations = 0
                self.deadline = now + 12_000_000_000
                self.retry_after = now + 20_000_000_000
            return
        if quality >= self.lost_score:
            if self.low_since is not None:
                self.reset_search()
            return
        if self.low_since is None:
            self.low_since = self.last_stamp
        if (self.last_stamp - self.low_since >= 2_000_000_000
                and now >= self.retry_after and self.future is None):
            self.search_generation = self.generation
            self.search_odom = odom
            self.search_stamp = self.last_stamp
            self.future = self.worker.submit(self.matcher.match, points)
            self.retry_after = now + 10_000_000_000
            self.get_logger().info('Persistent scan mismatch; searching the saved map')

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
        node.worker.shutdown(wait=True)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
