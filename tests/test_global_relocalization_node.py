import importlib.util
import math
import sys
import types
import unittest
from collections import deque
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
SCRIPT = ROOT / "src/aid_cartographer/scripts/global_relocalization.py"
sys.path.insert(0, str(SCRIPT.parent))


def module(name, **attrs):
    value = types.ModuleType(name)
    for key, item in attrs.items():
        setattr(value, key, item)
    sys.modules[name] = value
    return value


class Stamp:
    def __init__(self, seconds):
        self.sec = int(seconds)
        self.nanosec = int((seconds - int(seconds)) * 1e9)


class Time:
    def __init__(self, nanoseconds=0, clock_type=None):
        self.nanoseconds = int(nanoseconds)

    @classmethod
    def from_msg(cls, message):
        return cls(message.sec * 1_000_000_000 + message.nanosec)

    def to_msg(self):
        return Stamp(self.nanoseconds / 1e9)


class Vector:
    def __init__(self, x=0.0, y=0.0, z=0.0):
        self.x, self.y, self.z = x, y, z


class Quaternion:
    def __init__(self):
        self.x = self.y = self.z = 0.0
        self.w = 1.0


class Transform:
    def __init__(self, x=0.0, y=0.0, yaw=0.0):
        self.translation = Vector(x, y, 0)
        self.rotation = Quaternion()
        self.rotation.z = math.sin(yaw / 2)
        self.rotation.w = math.cos(yaw / 2)


class Stamped:
    def __init__(self, transform):
        self.transform = transform


class Pose:
    def __init__(self):
        self.position = Vector()
        self.orientation = Quaternion()


class Header:
    def __init__(self, seconds, frame="laser"):
        self.stamp = Stamp(seconds)
        self.frame_id = frame


class LaserScan:
    def __init__(self, seconds, ranges):
        self.header = Header(seconds)
        self.ranges = ranges
        self.angle_min = -math.pi
        self.angle_increment = 2 * math.pi / len(ranges)
        self.range_min = 0.1
        self.range_max = 12.0


class OccupancyGrid:
    pass


class String:
    def __init__(self, data=""):
        self.data = data


class PoseWithCovarianceStamped:
    def __init__(self):
        self.header = Header(0, "map")
        self.pose = types.SimpleNamespace(pose=Pose(), covariance=[])


class Publisher:
    def __init__(self):
        self.messages = []

    def get_subscription_count(self):
        # self subscription + the Cartographer bridge
        return 2

    def publish(self, message):
        self.messages.append(message)


class Node:
    def __init__(self, name):
        self.name = name


class Logger:
    def info(self, message):
        pass

    def debug(self, message):
        pass

    def warn(self, message):
        pass

    def error(self, message):
        pass


class Clock:
    def __init__(self):
        self.nanoseconds = 0

    def now(self):
        return Time(self.nanoseconds)


class Buffer:
    def __init__(self):
        self.mount = Transform()
        self.odom = Transform()
        self.map = Transform()

    def lookup_transform(self, target, source, stamp):
        if target == "base_footprint":
            return Stamped(self.mount)
        if target == "odom":
            return Stamped(self.odom)
        if target == "map":
            return Stamped(self.map)
        raise AssertionError(target)


class TransformListener:
    def __init__(self, buffer, node):
        pass


class TransformException(Exception):
    pass


class Executor:
    def __init__(self, max_workers):
        self.pool = ThreadPoolExecutor(max_workers)

    def submit(self, function, *args):
        return self.pool.submit(function, *args)

    def shutdown(self, wait=True):
        self.pool.shutdown(wait)


def install_stubs():
    rclpy = module("rclpy")
    rclpy.init = lambda: None
    rclpy.spin = lambda node: None
    rclpy.try_shutdown = lambda: None
    module("rclpy.node", Node=Node)
    module("rclpy.executors",
           ExternalShutdownException=type("ExternalShutdownException", (Exception,), {}))
    module("rclpy.qos", DurabilityPolicy=types.SimpleNamespace(TRANSIENT_LOCAL=1),
           QoSProfile=lambda **kwargs: object(), qos_profile_sensor_data=object())
    module("rclpy.time", Time=Time)
    module("geometry_msgs")
    module("geometry_msgs.msg", PoseWithCovarianceStamped=PoseWithCovarianceStamped)
    module("nav_msgs")
    module("nav_msgs.msg", OccupancyGrid=OccupancyGrid)
    module("sensor_msgs")
    module("sensor_msgs.msg", LaserScan=LaserScan)
    module("std_msgs")
    module("std_msgs.msg", String=String)
    module("tf2_ros", Buffer=Buffer, TransformException=TransformException,
           TransformListener=TransformListener)


install_stubs()
spec = importlib.util.spec_from_file_location("global_relocalization", SCRIPT)
global_relocalization = importlib.util.module_from_spec(spec)
sys.modules["global_relocalization"] = global_relocalization
spec.loader.exec_module(global_relocalization)

TRUTH = (2.0, 3.0, 0.4)
DRIFT = (6.0, 3.0, 0.4)


class Matcher:
    def score(self, points, pose):
        error = math.hypot(pose[0] - TRUTH[0], pose[1] - TRUTH[1])
        return 0.9 if error < 0.3 else 0.05

    def match(self, points):
        return TRUTH


def make_node():
    node = global_relocalization.GlobalRelocalization.__new__(
        global_relocalization.GlobalRelocalization)
    node.tf = Buffer()
    node.worker = Executor(1)
    node.future = None
    node.matcher = Matcher()
    node.grid = None
    node.map_geometry = None
    node.map_fingerprint = None
    node.grid_origin = (0.0, 0.0, 0.0)
    node.scans = deque(maxlen=20)
    node.last_stamp = None
    node.retry_after = 0
    node.low_since = None
    node.anchor = None
    node.verifying = False
    node.confirmations = 0
    node.generation = 0
    node.base_frame = "base_footprint"
    node.odom_frame = "odom"
    node.map_topic = "/global_costmap/localization_map"
    node.map_settle_messages = 99
    node.map_messages = 0
    node.map_subscription = None
    node.lost_score = 0.32
    node.confirm_score = 0.55
    node.publisher = Publisher()
    node.published_stamp = None
    node.dock_state = None
    node.pause_dock_states = {"goto_dock_pose", "charging"}
    node.clock = Clock()
    node.get_clock = lambda: node.clock
    node.get_logger = lambda: Logger()
    node.tf.map = Transform(*DRIFT)
    return node


def run(node, steps, start_step=0, dock_state=None, truth=TRUTH):
    published = False
    verified = False
    ranges = [5.0] * 360
    for step in range(start_step, start_step + steps):
        seconds = step * 0.1
        node.clock.nanoseconds = int(seconds * 1e9)
        node.dock_state = dock_state
        if not node.publisher.messages:
            node.tf.map = Transform(*DRIFT)
        else:
            node.tf.map = Transform(*truth)
        node.scans.append(LaserScan(seconds, ranges))
        node.tick()
        if node.publisher.messages and not published:
            published = True
            message = node.publisher.messages[0]
            assert message.header.frame_id == "map"
            assert abs(message.pose.pose.position.x - truth[0]) < 0.3
            assert abs(message.pose.pose.position.y - truth[1]) < 0.3
        if published and node.anchor is None and not node.verifying and step > start_step + 20:
            verified = True
            break
    return published, verified


class TestGlobalRelocalizationNode(unittest.TestCase):
    @staticmethod
    def grid_message(grid, origin=(0.0, 0.0, 0.0)):
        message = OccupancyGrid()
        message.header = Header(0, "map")
        message.info = types.SimpleNamespace(
            width=grid.shape[1],
            height=grid.shape[0],
            resolution=0.05,
            origin=types.SimpleNamespace(
                position=Vector(*origin),
                orientation=Transform(0, 0, origin[2]).rotation,
            ),
        )
        message.data = grid.ravel().tolist()
        return message

    def test_periodic_map_update_does_not_reset_search(self):
        node = make_node()
        grid = np.zeros((40, 40), dtype=np.int8)
        grid[0, :] = grid[-1, :] = grid[:, 0] = grid[:, -1] = 100
        grid[15:18, 20:30] = 100
        node.on_map(self.grid_message(grid))
        first_matcher = node.matcher
        self.assertIsNotNone(first_matcher)
        node.scans.append(LaserScan(1.0, [5.0] * 360))
        node.low_since = 500_000_000
        node.anchor = TRUTH
        node.verifying = True
        node.confirmations = 2
        generation = node.generation

        node.on_map(self.grid_message(grid))

        self.assertIs(node.matcher, first_matcher)
        self.assertEqual(node.generation, generation)
        self.assertEqual(node.anchor, TRUTH)
        self.assertTrue(node.verifying)
        self.assertEqual(node.confirmations, 2)
        self.assertEqual(len(node.scans), 1)

        tiny = grid.copy()
        tiny[22:24, 4:6] = 100
        node.on_map(self.grid_message(tiny))

        self.assertIs(node.matcher, first_matcher)
        self.assertEqual(node.generation, generation)
        self.assertEqual(node.anchor, TRUTH)
        self.assertTrue(node.verifying)
        self.assertEqual(len(node.scans), 1)

        incremental = tiny.copy()
        incremental[24:26, 4:14] = 100
        node.on_map(self.grid_message(incremental))

        self.assertIs(node.matcher, first_matcher)
        self.assertEqual(node.generation, generation)
        self.assertEqual(node.anchor, TRUTH)
        self.assertTrue(node.verifying)
        self.assertEqual(len(node.scans), 1)

        changed = incremental.copy()
        changed[26:30, 4:14] = 100
        node.on_map(self.grid_message(changed))

        self.assertIsNot(node.matcher, first_matcher)
        self.assertEqual(node.generation, generation + 1)
        self.assertIsNone(node.anchor)
        self.assertFalse(node.verifying)
        self.assertEqual(node.confirmations, 0)
        self.assertEqual(len(node.scans), 1)
        node.worker.shutdown()

    def test_map_latching_stops_subscription(self):
        node = make_node()
        node.map_settle_messages = 2
        subscription = object()
        node.map_subscription = subscription
        destroyed = []
        node.destroy_subscription = destroyed.append
        grid = np.zeros((40, 40), dtype=np.int8)
        grid[0, :] = grid[-1, :] = grid[:, 0] = grid[:, -1] = 100
        grid[15:18, 20:30] = 100
        node.on_map(self.grid_message(grid))
        node.on_map(self.grid_message(grid))
        node.dock_state = "charging"
        node.tick()
        node.worker.shutdown()
        self.assertEqual(destroyed, [subscription])
        self.assertIsNone(node.map_subscription)

    def test_recovers_and_verifies(self):
        node = make_node()
        published, verified = run(node, 400)
        node.worker.shutdown()
        self.assertTrue(published)
        self.assertTrue(verified)
        self.assertEqual(len(node.publisher.messages), 1)

    def test_dock_state_pauses_recovery(self):
        node = make_node()
        published, _ = run(node, 200, dock_state="goto_dock_pose")
        self.assertFalse(published)
        self.assertIsNone(node.low_since)
        published, _ = run(node, 400, start_step=200, dock_state="undock")
        node.worker.shutdown()
        self.assertTrue(published)

    def test_manual_initialpose_cancels_search(self):
        node = make_node()
        node.clock.nanoseconds = 2_000_000_000
        node.low_since = 500_000_000
        node.anchor = TRUTH
        node.verifying = True
        node.confirmations = 2
        node.generation = 4
        message = PoseWithCovarianceStamped()
        message.header.stamp = Stamp(1.5)
        node.on_manual_pose(message)
        node.worker.shutdown()
        self.assertIsNone(node.low_since)
        self.assertIsNone(node.anchor)
        self.assertFalse(node.verifying)
        self.assertEqual(node.confirmations, 0)
        self.assertEqual(node.generation, 5)
        self.assertEqual(node.retry_after, 12_000_000_000)

    def test_stale_scans_do_not_trigger(self):
        node = make_node()
        for step in range(15):
            seconds = step * 0.1
            node.clock.nanoseconds = int(seconds * 1e9)
            node.tf.map = Transform(*DRIFT)
            node.scans.append(LaserScan(seconds, [5.0] * 360))
            node.tick()
        for _ in range(100):
            node.clock.nanoseconds += 100_000_000
            node.tick()
        node.worker.shutdown()
        self.assertFalse(node.publisher.messages)
        self.assertIsNotNone(node.low_since)

    def test_duplicate_timestamp_scans_are_skipped_without_stalling(self):
        node = make_node()
        for step in range(15):
            seconds = 1.0
            node.clock.nanoseconds = int(seconds * 1e9)
            node.tf.map = Transform(*DRIFT)
            node.scans.append(LaserScan(seconds, [5.0] * 360))
            node.tick()
        published, verified = run(node, 400, start_step=15)
        node.worker.shutdown()
        self.assertTrue(published)
        self.assertTrue(verified)

    def test_clock_rollback_clears_candidate(self):
        node = make_node()
        for step in range(15):
            seconds = step * 0.1
            node.clock.nanoseconds = int(seconds * 1e9)
            node.tf.map = Transform(*DRIFT)
            node.scans.append(LaserScan(seconds, [5.0] * 360))
            node.tick()
        node.clock.nanoseconds = 500_000_000
        node.tick()
        node.worker.shutdown()
        self.assertIsNone(node.low_since)
        self.assertIsNone(node.last_stamp)
        self.assertEqual(len(node.scans), 0)
        self.assertFalse(node.publisher.messages)


if __name__ == "__main__":
    unittest.main()
