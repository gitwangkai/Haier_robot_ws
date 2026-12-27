"""Unit tests for PersonPathPlannerNode & person_path_follower.launch.py."""
import ast
import json
import math
import sys
import unittest
from pathlib import Path
from unittest.mock import patch

TEST_DIR = Path(__file__).resolve().parent
if str(TEST_DIR) not in sys.path:
    sys.path.insert(0, str(TEST_DIR))

from _ros_stubs import FakeNode, FakeTransformListener, TransformStamped, install_ros_stubs  # noqa: E402

install_ros_stubs()

from aid_person_follow import person_path_planner_node as planner_mod  # noqa: E402
from aid_person_follow.person_path_planner_node import PersonPathPlannerNode  # noqa: E402


def _make_planner(**param_overrides):
    FakeTransformListener.init_count = 0
    FakeNode._param_overrides = dict(param_overrides)
    try:
        node = PersonPathPlannerNode()
    finally:
        FakeNode._param_overrides = {}
    return node


def _set_robot_pose(node, x, y, yaw):
    node._ensure_tf()
    node._tfbuf.transforms[(node.odom_frame, node.base_frame)] = TransformStamped(
        x=x, y=y, yaw=yaw, frame_id=node.odom_frame, child=node.base_frame
    )


class FakeClock:
    def __init__(self, start=100.0):
        self.now = float(start)

    def __call__(self):
        return self.now


class TestPathPlanner(unittest.TestCase):
    def test_defaults_aligned_between_node_and_launch(self):
        node = _make_planner(enable=False)
        self.assertFalse(node.keep_last_goal_on_lost)
        self.assertAlmostEqual(node.close_hysteresis, 0.15)
        self.assertEqual(node.cmd_vel_topic, "/cmd_vel_follow")

        launch_path = TEST_DIR.parent / "launch" / "person_path_follower.launch.py"
        tree = ast.parse(launch_path.read_text(encoding="utf-8"))
        launch_defaults = {}
        for call in ast.walk(tree):
            if isinstance(call, ast.Call) and getattr(call.func, "id", "") == "DeclareLaunchArgument":
                if call.args and isinstance(call.args[0], ast.Constant):
                    arg_name = call.args[0].value
                    for kw in call.keywords:
                        if kw.arg == "default_value" and isinstance(kw.value, ast.Constant):
                            launch_defaults[arg_name] = kw.value.value
        self.assertEqual(launch_defaults["keep_last_goal_on_lost"], "false")
        self.assertEqual(launch_defaults["close_hysteresis"], "0.15")
        self.assertEqual(launch_defaults["cmd_vel_topic"], "/cmd_vel_follow")

    def test_lazy_tf_listener_creation(self):
        node = _make_planner(enable=False)
        self.assertIsNone(node._tfbuf)
        self.assertIsNone(node._tfl)
        self.assertEqual(FakeTransformListener.init_count, 0)

        node._apply_enable(True)
        self.assertIsNotNone(node._tfbuf)
        self.assertIsNotNone(node._tfl)
        self.assertEqual(FakeTransformListener.init_count, 1)

    def test_idle_gating_skips_tf_and_throttles_disabled_status(self):
        clock = FakeClock(10.0)
        with patch.object(planner_mod.time, "monotonic", side_effect=clock):
            node = _make_planner(enable=False)
            # 11 ticks at 5 Hz (0.2 s step from t=10.0 to t=12.0):
            # t=10.0 publishes (initial transition), t=10.2..11.8 suppressed, t=12.0 publishes (0.5 Hz)
            for idx in range(11):
                clock.now = 10.0 + idx * 0.2
                node.tick()
            self.assertIsNone(node._tfbuf)
            statuses = [json.loads(m.data)["state"] for m in node.status_pub.messages]
            self.assertEqual(statuses, ["disabled", "disabled"])

            # Transition True -> False publishes "disabled" immediately on transition
            node._apply_enable(True)
            _set_robot_pose(node, 0.0, 0.0, 0.0)
            node._apply_enable(False)
            node.tick()
            self.assertEqual(json.loads(node.status_pub.messages[-1].data)["state"], "disabled")

    def test_rot_tick_idle_gating_and_zero_burst_drain(self):
        node = _make_planner(enable=False)
        node._rot_tick()
        self.assertEqual(len(node.cmd_pub.messages), 0)

        # Even when disabled, a queued zero burst from exiting close_rotate must drain
        node._rot_zero_burst = 2
        node._rot_tick()
        node._rot_tick()
        node._rot_tick()  # third call returns at entry without publishing extra message
        self.assertEqual(len(node.cmd_pub.messages), 2)
        self.assertTrue(all(m.angular.z == 0.0 for m in node.cmd_pub.messages))

    def test_standoff_geometry_and_straight_line_path(self):
        node = _make_planner(enable=True, standoff_distance=1.0, goal_tolerance=0.10, path_step=0.25)
        # Person at (3, 0), robot at (0, 0) facing +x -> goal at (2, 0), yaw = 0
        goal = node.goal_for((3.0, 0.0), (0.0, 0.0), 0.0)
        self.assertIsNotNone(goal)
        self.assertAlmostEqual(goal[0], 2.0, places=5)
        self.assertAlmostEqual(goal[1], 0.0, places=5)
        self.assertAlmostEqual(goal[2], 0.0, places=5)

        poses, length = node.build_poses((0.0, 0.0, 0.0), goal)
        self.assertAlmostEqual(length, 2.0, places=5)
        self.assertEqual(poses[0], (0.0, 0.0, 0.0))
        self.assertAlmostEqual(poses[-1][0], 2.0, places=5)
        self.assertGreaterEqual(len(poses), 9)

        # Closer than standoff with allow_backup=False -> hold (rx, ry), turn to face person
        hold_goal = node.goal_for((0.5, 0.5), (0.0, 0.0), 0.0)
        self.assertAlmostEqual(hold_goal[0], 0.0, places=5)
        self.assertAlmostEqual(hold_goal[1], 0.0, places=5)
        self.assertAlmostEqual(hold_goal[2], math.pi / 4.0, places=5)

        # Goal behind heading with allow_backup=False -> hold (rx, ry)
        behind_goal = node.goal_for((-2.0, 0.0), (0.0, 0.0), 0.0)
        self.assertAlmostEqual(behind_goal[0], 0.0, places=5)
        self.assertAlmostEqual(behind_goal[1], 0.0, places=5)
        self.assertAlmostEqual(abs(behind_goal[2]), math.pi, places=5)

        # Person on top of robot -> None
        self.assertIsNone(node.goal_for((0.0, 0.0), (0.0, 0.0), 0.0))

    def test_stop_on_lost_when_keep_last_goal_false(self):
        clock = FakeClock(50.0)
        with patch.object(planner_mod.time, "monotonic", side_effect=clock):
            node = _make_planner(enable=True, keep_last_goal_on_lost=False, target_timeout=0.5)
            _set_robot_pose(node, 0.0, 0.0, 0.0)
            node._target = (3.0, 0.0)
            node._target_time = clock.now
            node.tick()
            # Simulate FollowPath accepted
            goal, fut = node._action.sent_goals[0]
            self.assertEqual(len(goal.path.poses), 21)  # 2.0 m / 0.10 m + 1
            cancelled = []
            handle = type("H", (), {
                "accepted": True,
                "get_result_async": lambda self: type("RF", (), {"add_done_callback": lambda s, cb: None})(),
                "cancel_goal_async": lambda self: (cancelled.append(True), fut)[1],
            })()
            fut.resolve(handle)

            # Target expires -> stop immediately & cancel goal
            clock.now += 0.8
            node.tick()
            self.assertTrue(cancelled)
            self.assertEqual(json.loads(node.status_pub.messages[-1].data)["state"], "no_target")

    def test_optional_keep_last_goal_on_lost_with_timeout_and_retry(self):
        clock = FakeClock(200.0)
        with patch.object(planner_mod.time, "monotonic", side_effect=clock):
            node = _make_planner(
                enable=True,
                keep_last_goal_on_lost=True,
                target_timeout=0.5,
                lost_give_up_seconds=2.0,
                lost_retry_limit=1,
            )
            _set_robot_pose(node, 0.0, 0.0, 0.0)
            node._target = (3.0, 0.0)
            node._target_time = clock.now
            node.tick()

            # Target lost -> freezes standoff goal (2.0, 0.0, 0.0)
            clock.now += 0.8
            node.tick()
            self.assertIsNotNone(node._lost_since)
            self.assertAlmostEqual(node._lost_goal[0], 2.0, places=5)
            self.assertEqual(json.loads(node.status_pub.messages[-1].data)["state"], "lost_driving")

            # Exceed retry limit -> lost_hold
            node._note_lost_failure()
            self.assertFalse(node._lost_done)
            node._note_lost_failure()
            self.assertTrue(node._lost_done)
            node.tick()
            self.assertEqual(json.loads(node.status_pub.messages[-1].data)["state"], "lost_hold")

            # Give-up timeout branch on a fresh loss
            node._clear_lost_state("reacquired")
            self.assertTrue(node._replan_now)
            node._target_time = clock.now
            clock.now += 0.8
            node.tick()
            clock.now += 2.5
            node.tick()
            self.assertTrue(node._lost_done)
            self.assertEqual(json.loads(node.status_pub.messages[-1].data)["state"], "lost_hold")


if __name__ == "__main__":
    unittest.main()
