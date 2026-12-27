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


class BatteryState:
    def __init__(self, charge=0.0, current=0.0):
        self.charge = charge
        self.current = current


class OccupancyGrid:
    pass


class String:
    def __init__(self, data=""):
        self.data = data


class Bool:
    def __init__(self, data=False):
        self.data = data


class Float32:
    def __init__(self, data=0.0):
        self.data = float(data)


class Int32:
    def __init__(self, data=0):
        self.data = data


class Twist:
    def __init__(self):
        self.linear = Vector()
        self.angular = Vector()


class PoseStamped:
    def __init__(self, x=0.0, y=0.0, frame="map"):
        self.header = Header(0, frame)
        self.pose = Pose()
        self.pose.position.x = x
        self.pose.position.y = y


class GoalStatus:
    STATUS_ACCEPTED = 1
    STATUS_EXECUTING = 2
    STATUS_CANCELING = 3
    STATUS_SUCCEEDED = 4


class GoalStatusArray:
    def __init__(self, statuses=()):
        self.status_list = [types.SimpleNamespace(status=s) for s in statuses]


class CancelGoal:
    class Request:
        pass


class FakeCancelClient:
    def __init__(self):
        self.calls = 0

    def service_is_ready(self):
        return True

    def async_send_request(self, req):
        self.calls += 1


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
           ReliabilityPolicy=types.SimpleNamespace(RELIABLE=1, BEST_EFFORT=2),
           QoSProfile=lambda **kwargs: object(), qos_profile_sensor_data=object())
    module("rclpy.time", Time=Time)
    module("action_msgs")
    module("action_msgs.msg", GoalStatus=GoalStatus, GoalStatusArray=GoalStatusArray)
    module("action_msgs.srv", CancelGoal=CancelGoal)
    module("geometry_msgs")
    module("geometry_msgs.msg", PoseStamped=PoseStamped,
           PoseWithCovarianceStamped=PoseWithCovarianceStamped, Twist=Twist)
    module("nav_msgs")
    module("nav_msgs.msg", OccupancyGrid=OccupancyGrid)
    module("sensor_msgs")
    module("sensor_msgs.msg", BatteryState=BatteryState, LaserScan=LaserScan)
    module("std_msgs")
    module("std_msgs.msg", Bool=Bool, Float32=Float32, Int32=Int32, String=String)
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
    node.moving_low_since = None
    node.anchor = None
    node.verifying = False
    node.confirmations = 0
    node.generation = 0
    node.prev_odom = None
    node.prev_odom_stamp = None
    node.stationary_since = None
    node.recovery_state = "IDLE"
    node.controlling_motion = False
    node.rotate_steps_done = 0
    node.rotate_start_yaw = 0.0
    node.rotate_step_start_ns = 0
    node.rotation_exhausted_odom = None
    node.recover_confirmations = 0
    node.accumulated_scans = []
    node.manual_rotate_pending = False
    node.manual_rotate_pending_since_ns = None
    node.manual_rotate_armed = False
    node.last_rotate_status = "idle"
    node.last_quality_pub_ns = 0
    node.quality_publish_period_sec = 0.5
    node.nav_active = False
    node.estop_active = False
    node.battery_charging = False
    node.is_docked = False
    node.boot_time_ns = -200_000_000_000
    node.last_goal_pose = None
    node.resume_goal_pose = None
    node.resumed_goal_stamp = None
    node.stationary_linear_tol = 0.02
    node.stationary_angular_tol = 0.05
    node.stationary_hold_sec = 0.5
    node.static_lost_sec = 2.0
    node.moving_lost_score = 0.22
    node.moving_lost_sec = 4.0
    node.enable_stop_and_rotate = True
    node.rotate_angular_speed = 0.25
    node.rotate_step_deg = 60.0
    node.rotate_max_steps = 6
    node.rotation_unlock_dist = 0.5
    node.rotate_cooldown_sec = 30.0
    node.startup_grace_sec = 120.0
    node.last_docked_pose_file = ""
    node.prior_pose_min_score = 0.45
    node.resume_goal_after_recovery = True
    node.base_frame = "base_footprint"
    node.odom_frame = "odom"
    node.map_topic = "/global_costmap/localization_map"
    node.map_settle_messages = 99
    node.map_messages = 0
    node.map_subscription = None
    node.lost_score = 0.32
    node.confirm_score = 0.45
    node.recover_score = 0.45
    node.recover_confirm_frames = 3
    node.publisher = Publisher()
    node.cmd_vel_pub = Publisher()
    node.goal_pub = Publisher()
    node.rotate_status_pub = Publisher()
    node.quality_pub = Publisher()
    node.nav_cancel_client = FakeCancelClient()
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

    def test_moving_transient_mismatch_never_searches_or_stops(self):
        node = make_node()
        # Drive at 0.3 m/s for 3.0s (< moving_lost_sec=4.0s): must not search or stop
        for step in range(30):
            seconds = step * 0.1
            node.clock.nanoseconds = int(seconds * 1e9)
            node.tf.odom = Transform(step * 0.03, 0.0, 0.0)
            node.tf.map = Transform(DRIFT[0] + step * 0.03, DRIFT[1], DRIFT[2])
            node.scans.append(LaserScan(seconds, [5.0] * 360))
            node.tick()
        node.worker.shutdown()
        self.assertEqual(node.recovery_state, "IDLE")
        self.assertFalse(node.publisher.messages)
        self.assertFalse(node.cmd_vel_pub.messages)
        self.assertEqual(node.nav_cancel_client.calls, 0)

    def test_moving_persistent_drift_stops_recovers_and_resumes_goal(self):
        node = make_node()
        node.stationary_hold_sec = 0.5
        node.moving_lost_sec = 2.0
        node.on_goal_pose(PoseStamped(10.3, 8.76))
        node.on_nav_status(GoalStatusArray([GoalStatus.STATUS_EXECUTING]))

        x_odom = 0.0
        published = False
        for step in range(150):
            seconds = step * 0.1
            node.clock.nanoseconds = int(seconds * 1e9)
            if node.recovery_state == "IDLE" and not published:
                x_odom += 0.03  # 0.3 m/s moving
            node.tf.odom = Transform(x_odom, 0.0, 0.0)
            if published:
                node.tf.map = Transform(*TRUTH)
            else:
                node.tf.map = Transform(DRIFT[0] + x_odom, DRIFT[1], DRIFT[2])
            node.scans.append(LaserScan(seconds, [5.0] * 360))
            node.tick()
            if node.future is not None:
                node.future.result()
            if node.publisher.messages and not published:
                published = True
        node.worker.shutdown()
        self.assertEqual(node.nav_cancel_client.calls, 1)
        self.assertTrue(published)
        self.assertEqual(len(node.goal_pub.messages), 1)
        self.assertAlmostEqual(node.goal_pub.messages[0].pose.position.x, 10.3)
        self.assertAlmostEqual(node.goal_pub.messages[0].pose.position.y, 8.76)

    def test_static_no_match_rotates_and_rescans_when_settled(self):
        class RotateThenMatch(Matcher):
            def __init__(self):
                self.calls = 0

            def match(self, points):
                self.calls += 1
                return None if self.calls == 1 else TRUTH

        node = make_node()
        node.matcher = RotateThenMatch()
        node.stationary_hold_sec = 0.4
        node.rotate_step_deg = 60.0
        yaw = 0.0
        published = False
        for step in range(180):
            seconds = step * 0.1
            node.clock.nanoseconds = int(seconds * 1e9)
            if node.recovery_state == "ROTATING":
                yaw += 0.15  # simulate rotation
            node.tf.odom = Transform(0.0, 0.0, yaw)
            node.tf.map = Transform(*TRUTH) if published else Transform(*DRIFT)
            node.scans.append(LaserScan(seconds, [5.0] * 360))
            node.tick()
            if node.future is not None:
                node.future.result()
            if node.publisher.messages and not published:
                published = True
        node.worker.shutdown()
        self.assertGreaterEqual(node.matcher.calls, 2)
        self.assertTrue(any(m.angular.z > 0.0 for m in node.cmd_vel_pub.messages))
        self.assertTrue(published)

    def test_rotation_exhaustion_enters_cooldown_and_stops(self):
        class AlwaysNoneMatcher(Matcher):
            def match(self, points):
                return None

        node = make_node()
        node.matcher = AlwaysNoneMatcher()
        node.stationary_hold_sec = 0.2
        node.rotate_max_steps = 2
        node.rotate_step_deg = 60.0
        yaw = 0.0
        for step in range(120):
            seconds = step * 0.1
            node.clock.nanoseconds = int(seconds * 1e9)
            if node.recovery_state == "ROTATING":
                yaw += 0.2
            node.tf.odom = Transform(0.0, 0.0, yaw)
            node.tf.map = Transform(*DRIFT)
            node.scans.append(LaserScan(seconds, [5.0] * 360))
            node.tick()
            if node.future is not None:
                node.future.result()
        self.assertEqual(node.recovery_state, "IDLE")
        self.assertFalse(node.controlling_motion)
        self.assertGreater(node.retry_after, node.clock.nanoseconds)
        self.assertIsNotNone(node.rotation_exhausted_odom)
        # Even after cooldown expires at the same spot, must NOT rotate again
        rot_count_before = sum(1 for m in node.cmd_vel_pub.messages if m.angular.z > 0.0)
        for step in range(120, 600):
            seconds = step * 0.1
            node.clock.nanoseconds = int(seconds * 1e9)
            node.tf.odom = Transform(0.0, 0.0, yaw)
            node.tf.map = Transform(*DRIFT)
            node.scans.append(LaserScan(seconds, [5.0] * 360))
            node.tick()
            if node.future is not None:
                node.future.result()
        node.worker.shutdown()
        rot_count_after = sum(1 for m in node.cmd_vel_pub.messages if m.angular.z > 0.0)
        self.assertEqual(rot_count_after, rot_count_before)

    def test_estop_and_docking_block_motion_and_search(self):
        node = make_node()
        node.on_estop(Int32(1))
        for step in range(40):
            seconds = step * 0.1
            node.clock.nanoseconds = int(seconds * 1e9)
            node.scans.append(LaserScan(seconds, [5.0] * 360))
            node.tick()
        node.worker.shutdown()
        self.assertEqual(node.recovery_state, "IDLE")
        self.assertFalse(node.publisher.messages)
        self.assertFalse(node.cmd_vel_pub.messages)

    def test_chassis_stop_states_unknown_pressed_and_clear(self):
        node = make_node()
        node.manual_rotate_armed = True
        node.recovery_state = "ROTATING"
        node.controlling_motion = True

        # Unknown (-1) blocks and disarms manual rotate
        node.on_estop(Int32(-1))
        self.assertTrue(node.estop_active)
        self.assertFalse(node.manual_rotate_armed)
        self.assertEqual(node.last_rotate_status, "rejected_estop")
        self.assertEqual(node.recovery_state, "IDLE")
        self.assertFalse(node.controlling_motion)

        # Explicit 0 releases block; 1 re-blocks
        node.on_estop(Int32(0))
        self.assertFalse(node.estop_active)
        node.on_estop(Int32(1))
        self.assertTrue(node.estop_active)
        node.worker.shutdown()

    def test_is_docked_blocks_rotation_even_when_full_charge_stops_current(self):
        node = make_node()
        node.dock_state = "undock"
        node.on_battery_state(BatteryState(charge=0.0, current=0.0))
        node.on_is_docked(Bool(True))
        for step in range(60):
            seconds = step * 0.1
            node.clock.nanoseconds = int(seconds * 1e9)
            node.scans.append(LaserScan(seconds, [5.0] * 360))
            node.tick()
        node.worker.shutdown()
        self.assertEqual(node.recovery_state, "IDLE")
        self.assertFalse(node.publisher.messages)
        self.assertFalse(node.cmd_vel_pub.messages)

    def test_hysteresis_prevents_marginal_score_from_aborting_rotation(self):
        class MarginalScoreMatcher(Matcher):
            def __init__(self):
                self.current_score = 0.25

            def score(self, points, pose):
                if math.hypot(pose[0] - TRUTH[0], pose[1] - TRUTH[1]) < 0.3:
                    return 0.9
                return self.current_score

            def match(self, points):
                return None

        node = make_node()
        node.matcher = MarginalScoreMatcher()
        node.stationary_hold_sec = 0.2
        node.rotate_max_steps = 3
        node.rotate_step_deg = 60.0
        yaw = 0.0
        entered_rotating = False
        for step in range(45):
            seconds = step * 0.1
            node.clock.nanoseconds = int(seconds * 1e9)
            if node.recovery_state == "ROTATING":
                entered_rotating = True
                # Jitter score to 0.36 (> lost_score 0.32, but < recover_score 0.50)
                node.matcher.current_score = 0.36
                yaw += 0.1
            node.tf.odom = Transform(0.0, 0.0, yaw)
            node.tf.map = Transform(*DRIFT)
            node.scans.append(LaserScan(seconds, [5.0] * 360))
            node.tick()
            if node.future is not None:
                node.future.result()
        self.assertTrue(entered_rotating)
        # Must NOT have prematurely reset to IDLE because score was only 0.36 (< 0.50)
        self.assertNotEqual(node.recovery_state, "IDLE")
        # Now genuinely recover (>= 0.50 for 3 consecutive frames)
        node.matcher.current_score = 0.58
        for step in range(45, 50):
            seconds = step * 0.1
            node.clock.nanoseconds = int(seconds * 1e9)
            node.tf.odom = Transform(0.0, 0.0, yaw)
            node.tf.map = Transform(*DRIFT)
            node.scans.append(LaserScan(seconds, [5.0] * 360))
            node.tick()
        node.worker.shutdown()
        self.assertEqual(node.recovery_state, "IDLE")
        self.assertFalse(node.controlling_motion)

    def test_rotation_accumulates_multi_view_points_and_matches(self):
        class MultiViewMatcher(Matcher):
            def __init__(self):
                self.seen_counts = []

            def match(self, points):
                self.seen_counts.append(len(points))
                # Succeed only once multi-view merged cloud has more distinct points than 1 view
                if len(points) > 120:
                    self.last_match_stats = {
                        "reason": "ok",
                        "best_score": 0.78,
                        "top_competitor": 0.52,
                        "margin": 0.26,
                        "competitors": 0,
                    }
                    return TRUTH
                self.last_match_stats = {
                    "reason": "low_score",
                    "best_score": 0.54,
                    "top_competitor": 0.50,
                    "margin": 0.04,
                    "competitors": 3,
                }
                return None

        node = make_node()
        node.matcher = MultiViewMatcher()
        node.stationary_hold_sec = 0.2
        node.rotate_max_steps = 3
        node.rotate_step_deg = 60.0
        yaw = 0.0
        published = False
        for step in range(120):
            seconds = step * 0.1
            node.clock.nanoseconds = int(seconds * 1e9)
            if node.recovery_state == "ROTATING":
                yaw += 0.25
            node.tf.odom = Transform(0.0, 0.0, yaw)
            if not published:
                node.tf.map = Transform(*DRIFT)
            # Simulate narrow 120-degree front FOV scan (other rays out of range)
            ranges = [5.0 if (i < 60 or i >= 300) else float("inf") for i in range(360)]
            node.scans.append(LaserScan(seconds, ranges))
            node.tick()
            if node.future is not None:
                node.future.result()
            if node.publisher.messages and not published:
                published = True
                node.tf.map = Transform(*TRUTH)
        node.worker.shutdown()
        self.assertTrue(published)
        self.assertGreaterEqual(len(node.matcher.seen_counts), 2)
        self.assertGreater(max(node.matcher.seen_counts), node.matcher.seen_counts[0])

    def test_multi_view_falls_back_to_single_scan_if_merged_fails(self):
        class SingleFallbackMatcher(Matcher):
            def __init__(self):
                self.calls = 0

            def match(self, points):
                self.calls += 1
                # Reject merged cloud (>20 points), accept single cloud (<=20 points)
                if len(points) > 20:
                    self.last_match_stats = {"reason": "low_score", "best_score": 0.40}
                    return None
                self.last_match_stats = {"reason": "ok", "best_score": 0.72}
                return TRUTH

        node = make_node()
        node.matcher = SingleFallbackMatcher()
        single = np.array([[float(i), 1.0] for i in range(10)])
        merged = np.array([[float(i), 1.0] for i in range(40)])
        pose, mode, views, stats = node._run_match(single, merged, 2)
        node.worker.shutdown()
        self.assertEqual(pose, TRUTH)
        self.assertEqual(mode, "single_fallback")
        self.assertEqual(views, 1)
        self.assertEqual(node.matcher.calls, 2)
        self.assertEqual(stats.get("reason"), "ok")

    def test_accumulated_scans_capped_at_three_views(self):
        node = make_node()
        pts = np.array([[1.0, 0.0], [2.0, 0.5]])
        for i in range(5):
            node.last_stamp = (i + 1) * 1_000_000_000
            node.submit_static_search(pts, (0.0, 0.0, i * 1.0), node.last_stamp)
            node.future.result()
        node.worker.shutdown()
        self.assertEqual(len(node.accumulated_scans), 3)
        self.assertAlmostEqual(node.accumulated_scans[0][0][2], 2.0)
        self.assertAlmostEqual(node.accumulated_scans[-1][0][2], 4.0)

    def test_startup_grace_120s_blocks_rotation_after_boot(self):
        class AlwaysNoneMatcher(Matcher):
            def match(self, points):
                return None

        node = make_node()
        node.matcher = AlwaysNoneMatcher()
        node.boot_time_ns = 0
        node.startup_grace_sec = 120.0
        for step in range(50):
            seconds = step * 0.5  # up to 25s (< 120s grace)
            node.clock.nanoseconds = int(seconds * 1e9)
            node.tf.map = Transform(*DRIFT)
            node.scans.append(LaserScan(seconds, [5.0] * 360))
            node.tick()
            if node.future is not None:
                node.future.result()
        node.worker.shutdown()
        self.assertEqual(node.recovery_state, "IDLE")
        self.assertFalse(any(m.angular.z != 0.0 for m in node.cmd_vel_pub.messages))

    def test_prior_dock_pose_matches_zero_motion_before_global_search(self):
        import json, tempfile, os

        class PriorLocalMatcher(Matcher):
            def __init__(self):
                self.global_calls = 0
                self.local_calls = 0

            def match(self, points):
                self.global_calls += 1
                return None

            def match_local(self, points, center_pose, xy_radius=0.35, yaw_radius_deg=20.0, min_score=0.45):
                self.local_calls += 1
                return (TRUTH[0], TRUTH[1], TRUTH[2], 0.62)

        fd, path = tempfile.mkstemp(suffix=".json")
        try:
            with os.fdopen(fd, "w", encoding="utf-8") as f:
                json.dump({"x": TRUTH[0], "y": TRUTH[1], "yaw": TRUTH[2], "db_x": 0.0, "db_y": 0.0}, f)
            node = make_node()
            node.matcher = PriorLocalMatcher()
            node.last_docked_pose_file = path
            single = np.array([[1.0, 0.0], [2.0, 1.0]])
            pose, mode, views, stats = node._run_match(single, None, 1, current_quality=0.05)
            node.worker.shutdown()
            self.assertEqual(pose, TRUTH)
            self.assertEqual(mode, "prior_dock")
            self.assertEqual(views, 1)
            self.assertEqual(node.matcher.local_calls, 1)
            self.assertEqual(node.matcher.global_calls, 0)
            self.assertEqual(stats.get("reason"), "ok_prior_dock")
        finally:
            os.unlink(path)

    def test_manual_mode_default_no_rotation_on_static_no_match(self):
        class AlwaysNoneMatcher(Matcher):
            def match(self, points):
                return None

        node = make_node()
        node.enable_stop_and_rotate = False
        node.matcher = AlwaysNoneMatcher()
        for step in range(40):
            seconds = step * 0.2
            node.clock.nanoseconds = int(seconds * 1e9)
            node.tf.map = Transform(*DRIFT)
            node.scans.append(LaserScan(seconds, [5.0] * 360))
            node.tick()
            if node.future is not None:
                node.future.result()
        node.worker.shutdown()
        self.assertEqual(node.recovery_state, "IDLE")
        self.assertEqual(len(node.cmd_vel_pub.messages), 0)

    def test_manual_mode_default_no_stop_while_moving_mismatch(self):
        node = make_node()
        node.enable_stop_and_rotate = False
        node.nav_active = True
        node.last_goal_pose = PoseStamped(4.0, 5.0)
        for step in range(40):
            seconds = step * 0.2
            node.clock.nanoseconds = int(seconds * 1e9)
            node.tf.odom = Transform(step * 0.1, 0.0, 0.0)
            node.tf.map = Transform(*DRIFT)
            node.scans.append(LaserScan(seconds, [5.0] * 360))
            node.tick()
        node.worker.shutdown()
        self.assertEqual(node.recovery_state, "IDLE")
        self.assertEqual(node.nav_cancel_client.calls, 0)
        self.assertEqual(len(node.cmd_vel_pub.messages), 0)

    def test_manual_trigger_ignored_during_navigation_when_localized(self):
        node = make_node()
        node.enable_stop_and_rotate = False
        node.nav_active = True
        node.last_goal_pose = PoseStamped(4.0, 5.0)
        node.tf.map = Transform(*TRUTH)
        node.clock.nanoseconds = 1_000_000_000
        node.scans.append(LaserScan(1.0, [5.0] * 360))
        node.on_rotate_trigger(Bool(True))
        self.assertEqual(node.last_rotate_status, "pending")
        node.tick()
        node.worker.shutdown()
        self.assertEqual(node.last_rotate_status, "ignored_localized")
        self.assertEqual(node.nav_cancel_client.calls, 0)
        self.assertFalse(node.manual_rotate_armed)
        self.assertEqual(len(node.cmd_vel_pub.messages), 0)

    def test_manual_trigger_cancels_nav_and_recovers_when_lost(self):
        node = make_node()
        node.enable_stop_and_rotate = False
        node.nav_active = True
        node.last_goal_pose = PoseStamped(4.0, 5.0)
        node.tf.map = Transform(*DRIFT)
        node.clock.nanoseconds = 1_000_000_000
        node.scans.append(LaserScan(1.0, [5.0] * 360))
        node.on_rotate_trigger(Bool(True))
        node.tick()
        self.assertEqual(node.nav_cancel_client.calls, 1)
        self.assertTrue(node.manual_rotate_armed)
        self.assertEqual(node.recovery_state, "STOPPING")
        self.assertEqual(node.last_rotate_status, "stopping")
        node.worker.shutdown()

    def test_manual_trigger_rotates_exactly_one_round_then_disarms(self):
        class AlwaysNoneMatcher(Matcher):
            def match(self, points):
                return None

        node = make_node()
        node.enable_stop_and_rotate = False
        node.matcher = AlwaysNoneMatcher()
        node.stationary_hold_sec = 0.2
        node.rotate_max_steps = 2
        node.rotate_step_deg = 60.0
        node.boot_time_ns = 0  # verify startup grace does not block manual trigger
        yaw = 0.0
        node.clock.nanoseconds = 1_000_000_000
        node.tf.odom = Transform(0.0, 0.0, yaw)
        node.tf.map = Transform(*DRIFT)
        node.scans.append(LaserScan(1.0, [5.0] * 360))
        node.on_rotate_trigger(Bool(True))
        for step in range(11, 160):
            seconds = step * 0.1
            node.clock.nanoseconds = int(seconds * 1e9)
            if node.recovery_state == "ROTATING":
                yaw += 0.25
            node.tf.odom = Transform(0.0, 0.0, yaw)
            node.tf.map = Transform(*DRIFT)
            node.scans.append(LaserScan(seconds, [5.0] * 360))
            node.tick()
            if node.future is not None:
                node.future.result()
        node.worker.shutdown()
        self.assertFalse(node.manual_rotate_armed)
        self.assertEqual(node.last_rotate_status, "failed_no_match")
        self.assertEqual(node.recovery_state, "IDLE")

    def test_manual_trigger_disarms_on_verify_failure_no_second_round(self):
        node = make_node()
        node.enable_stop_and_rotate = False
        node.manual_rotate_armed = True
        node.rotate_steps_done = 2
        node.anchor = TRUTH
        node.deadline = 1_000_000_000
        node.clock.nanoseconds = 1_500_000_000
        node.tf.map = Transform(*DRIFT)
        node.scans.append(LaserScan(1.5, [5.0] * 360))
        node.tick()
        node.worker.shutdown()
        self.assertFalse(node.manual_rotate_armed)
        self.assertEqual(node.last_rotate_status, "failed_no_match")
        self.assertEqual(node.rotate_steps_done, 0)

    def test_manual_trigger_cancel_and_safety_rejects(self):
        node = make_node()
        node.enable_stop_and_rotate = False
        node.is_docked = True
        node.on_rotate_trigger(Bool(True))
        self.assertEqual(node.last_rotate_status, "rejected_docked")
        self.assertFalse(node.manual_rotate_pending)

        node.is_docked = False
        node.estop_active = True
        node.on_rotate_trigger(Bool(True))
        self.assertEqual(node.last_rotate_status, "rejected_estop")

        node.estop_active = False
        node.on_rotate_trigger(Bool(True))
        self.assertEqual(node.last_rotate_status, "pending")
        node.on_rotate_trigger(Bool(True))
        self.assertEqual(node.last_rotate_status, "rejected_busy")

        node.on_rotate_trigger(Bool(False))
        self.assertEqual(node.last_rotate_status, "canceled")
        self.assertFalse(node.manual_rotate_pending)
        self.assertFalse(node.manual_rotate_armed)
        node.worker.shutdown()

    def test_manual_trigger_disarms_on_recovery_during_rotation(self):
        node = make_node()
        node.enable_stop_and_rotate = False
        node.manual_rotate_armed = True
        node.recovery_state = "ROTATING"
        node.controlling_motion = True
        node.rotate_steps_done = 1
        node.rotate_start_yaw = 0.0
        node.rotate_step_start_ns = 0
        for step in range(1, 5):
            seconds = step * 0.2
            node.clock.nanoseconds = int(seconds * 1e9)
            node.tf.map = Transform(*TRUTH)
            node.scans.append(LaserScan(seconds, [5.0] * 360))
            node.tick()
        node.worker.shutdown()
        self.assertFalse(node.manual_rotate_armed)
        self.assertEqual(node.last_rotate_status, "succeeded")
        self.assertEqual(node.recovery_state, "IDLE")

    def test_quality_topic_publishes_throttled_scores_and_unavailable(self):
        node = make_node()
        node.quality_publish_period_sec = 0.5
        node.matcher = None
        node.clock.nanoseconds = 1_000_000_000
        node.tick()
        self.assertEqual(len(node.quality_pub.messages), 1)
        self.assertAlmostEqual(node.quality_pub.messages[0].data, -1.0)

        node.matcher = Matcher()
        node.tf.map = Transform(*TRUTH)
        node.clock.nanoseconds = 1_200_000_000  # within 0.5s throttle
        node.scans.append(LaserScan(1.2, [5.0] * 360))
        node.tick()
        self.assertEqual(len(node.quality_pub.messages), 1)

        node.clock.nanoseconds = 1_600_000_000  # >= 0.5s elapsed
        node.scans.append(LaserScan(1.6, [5.0] * 360))
        node.tick()
        node.worker.shutdown()
        self.assertEqual(len(node.quality_pub.messages), 2)
        self.assertAlmostEqual(node.quality_pub.messages[-1].data, 0.9)


if __name__ == "__main__":
    unittest.main()
