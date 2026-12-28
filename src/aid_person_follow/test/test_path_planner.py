"""Unit tests for direct-follower PersonPathPlannerNode & launch defaults."""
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

from _ros_stubs import (  # noqa: E402
    FakeNode,
    FakeTransformListener,
    Float32MultiArray,
    PoseStamped,
    SetBool,
    TransformStamped,
    Trigger,
    install_ros_stubs,
)

install_ros_stubs()

from aid_person_follow import person_path_planner_node as planner_mod  # noqa: E402
from aid_person_follow.person_path_planner_node import (  # noqa: E402
    PersonPathPlannerNode,
    direct_motion_command,
)


def _make_planner(**param_overrides):
    FakeTransformListener.init_count = 0
    FakeNode._param_overrides = dict(param_overrides)
    try:
        node = PersonPathPlannerNode()
    finally:
        FakeNode._param_overrides = {}
    return node


def _set_robot_pose(node, x, y, yaw):
    node._tfbuf.transforms[(node.odom_frame, node.base_frame)] = TransformStamped(
        x=x, y=y, yaw=yaw, frame_id=node.odom_frame, child=node.base_frame
    )


def _box_msg(x1, y1, x2, y2):
    return Float32MultiArray(data=[float(x1), float(y1), float(x2), float(y2)])


class FakeClock:
    def __init__(self, start=100.0):
        self.now = float(start)

    def __call__(self):
        return self.now


class TestDirectMotionCommand(unittest.TestCase):
    def test_approach_respects_max_linear_and_move_angular_limits(self):
        vx, wz, state = direct_motion_command(
            distance=4.0,
            heading_error=0.05,
            visual_fresh=True,
            standoff=1.5,
            max_linear=0.5,
        )
        self.assertEqual(state, "approach")
        self.assertAlmostEqual(vx, 0.5 * (1.0 - 0.05 / 0.18), places=5)
        self.assertGreater(vx, 0.0)
        self.assertLessEqual(vx, 0.5)
        self.assertLessEqual(abs(wz), 0.45)

    def test_heading_deadband_suppresses_small_rotation(self):
        vx, wz, state = direct_motion_command(
            distance=3.5,
            heading_error=0.02,
            visual_fresh=True,
            standoff=1.5,
            heading_deadband=0.04,
            max_linear=0.5,
        )
        self.assertEqual(state, "approach")
        self.assertAlmostEqual(vx, 0.5, places=5)
        self.assertEqual(wz, 0.0)

    def test_approach_decelerates_near_standoff(self):
        vx_far, _, s_far = direct_motion_command(3.5, 0.0, True, standoff=1.5, max_linear=0.5)
        vx_near, _, s_near = direct_motion_command(1.7, 0.0, True, standoff=1.5, max_linear=0.5)
        self.assertEqual((s_far, s_near), ("approach", "approach"))
        self.assertLess(vx_near, vx_far)
        self.assertLessEqual(vx_far, 0.5)

    def test_hold_too_close_align_and_rotate_only(self):
        vx, wz, state = direct_motion_command(1.55, 0.0, True, standoff=1.5)
        self.assertEqual((vx, wz, state), (0.0, 0.0, "hold_distance"))

        vx, wz, state = direct_motion_command(1.0, 0.1, True, standoff=1.5)
        self.assertEqual(state, "too_close")
        self.assertEqual(vx, 0.0)
        self.assertGreater(wz, 0.0)

        vx, wz, state = direct_motion_command(3.5, 0.30, True, standoff=1.5, move_heading_limit=0.18)
        self.assertEqual(state, "align")
        self.assertEqual(vx, 0.0)
        self.assertGreater(wz, 0.0)

        vx, wz, state = direct_motion_command(3.5, -0.25, False, standoff=1.5)
        self.assertEqual(state, "rotate_only")
        self.assertEqual(vx, 0.0)
        self.assertLess(wz, 0.0)


class TestPathPlanner(unittest.TestCase):
    def test_defaults_aligned_between_node_and_launch(self):
        node = _make_planner(enable=False)
        self.assertEqual(node.cmd_vel_topic, "/cmd_vel_remote_ctrl")
        self.assertAlmostEqual(node.max_linear, 0.5)
        self.assertAlmostEqual(node.align_threshold, 0.08)
        self.assertAlmostEqual(node.replan_period, 0.8)
        self.assertAlmostEqual(node.rot_tolerance, 0.04)
        self.assertFalse(node.keep_last_goal_on_lost)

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
        self.assertEqual(launch_defaults["cmd_vel_topic"], "/cmd_vel_remote_ctrl")
        self.assertEqual(launch_defaults["max_linear_speed"], "0.5")
        self.assertEqual(launch_defaults["align_threshold"], "0.08")
        self.assertEqual(launch_defaults["replan_period"], "0.8")
        self.assertEqual(launch_defaults["rot_tolerance"], "0.04")
        self.assertEqual(launch_defaults["keep_last_goal_on_lost"], "false")

    def test_idle_gating_skips_tf_and_drains_zero_burst(self):
        clock = FakeClock(10.0)
        with patch.object(planner_mod.time, "monotonic", side_effect=clock):
            node = _make_planner(enable=False)
            # Disabled ticks must never query TF and publish status at <= 10 Hz (on change or >= 0.1s)
            node.tick()
            clock.now += 0.02
            node.tick()
            self.assertEqual(node._tfbuf.lookup_calls, 0)
            self.assertEqual(len(node.cmd_pub.messages), 0)
            statuses = [json.loads(m.data)["state"] for m in node.status_pub.messages]
            self.assertEqual(statuses, ["disabled"])

            # Enable -> disable emits 1 immediate zero cmd and queues 5 zero-burst ticks
            node._set_enabled(True)
            node._set_enabled(False)
            self.assertEqual(len(node.cmd_pub.messages), 1)
            for _ in range(7):
                clock.now += 0.05
                node.tick()
            self.assertEqual(len(node.cmd_pub.messages), 6)
            self.assertTrue(
                all(m.linear.x == 0.0 and m.angular.z == 0.0 for m in node.cmd_pub.messages)
            )
            self.assertEqual(node._tfbuf.lookup_calls, 0)

    def test_no_target_and_no_tf_publish_zero(self):
        clock = FakeClock(20.0)
        with patch.object(planner_mod.time, "monotonic", side_effect=clock):
            node = _make_planner(enable=True)
            node.tick()
            self.assertEqual(json.loads(node.status_pub.messages[-1].data)["state"], "no_target")
            self.assertEqual(node.cmd_pub.messages[-1].linear.x, 0.0)
            self.assertEqual(node.cmd_pub.messages[-1].angular.z, 0.0)

            node.on_target(PoseStamped(x=3.5, y=0.0, frame_id="odom"))
            node.on_target_box(_box_msg(590, 100, 690, 400))
            clock.now += 0.02
            node.tick()
            self.assertEqual(json.loads(node.status_pub.messages[-1].data)["state"], "no_tf")
            self.assertEqual(node.cmd_pub.messages[-1].linear.x, 0.0)
            self.assertEqual(node.cmd_pub.messages[-1].angular.z, 0.0)

    def test_approach_requires_fresh_position_and_fresh_box(self):
        clock = FakeClock(50.0)
        with patch.object(planner_mod.time, "monotonic", side_effect=clock):
            node = _make_planner(enable=True, standoff_distance=1.5, max_linear_speed=0.5)
            _set_robot_pose(node, 0.0, 0.0, 0.0)

            # Both fresh & centered -> approach capped at 0.5 m/s
            node.on_target(PoseStamped(x=3.5, y=0.0, frame_id="odom"))
            node.on_target_box(_box_msg(590, 100, 690, 400))
            node.tick()
            status = json.loads(node.status_pub.messages[-1].data)
            self.assertEqual(status["state"], "approach")
            self.assertEqual(status["heading_source"], "pixel")
            self.assertGreater(node.cmd_pub.messages[-1].linear.x, 0.0)
            self.assertLessEqual(node.cmd_pub.messages[-1].linear.x, 0.5)

            # Box goes stale while position stays fresh -> rotate_only (no blind drive!)
            clock.now += 0.26
            node.on_target(PoseStamped(x=3.5, y=0.5, frame_id="odom"))
            node.tick()
            status = json.loads(node.status_pub.messages[-1].data)
            self.assertEqual(status["state"], "rotate_only")
            self.assertEqual(status["heading_source"], "odom")
            self.assertEqual(node.cmd_pub.messages[-1].linear.x, 0.0)
            self.assertGreater(node.cmd_pub.messages[-1].angular.z, 0.0)

            # Position goes stale while box stays fresh -> position_stale (no blind drive!)
            clock.now += 0.35
            node.on_target_box(_box_msg(590, 100, 690, 400))
            node.tick()
            status = json.loads(node.status_pub.messages[-1].data)
            self.assertEqual(status["state"], "position_stale")
            self.assertEqual(status["heading_source"], "pixel")
            self.assertEqual(node.cmd_pub.messages[-1].linear.x, 0.0)

    def test_invalid_box_clears_state_and_transforms_non_odom_target(self):
        clock = FakeClock(80.0)
        with patch.object(planner_mod.time, "monotonic", side_effect=clock):
            node = _make_planner(enable=True)
            _set_robot_pose(node, 1.0, 2.0, math.pi / 2.0)

            # Target (1.0, 0.0) in base_link rotated +90 deg at (1.0, 2.0) -> (1.0, 3.0) in odom
            node.on_target(PoseStamped(x=1.0, y=0.0, frame_id="base_link"))
            self.assertAlmostEqual(node._target[0], 1.0, places=5)
            self.assertAlmostEqual(node._target[1], 3.0, places=5)

            # Missing TF for unknown frame drops the update
            prev = node._target
            node.on_target(PoseStamped(x=5.0, y=5.0, frame_id="unknown_frame"))
            self.assertEqual(node._target, prev)

            # Short box payload clears cached center & heading error
            node.on_target_box(_box_msg(500, 100, 600, 400))
            node._heading_error = 0.2
            node.on_target_box(Float32MultiArray(data=[1.0, 2.0]))
            self.assertIsNone(node._box_center)
            self.assertIsNone(node._heading_error)

    def test_services_toggle_enabled_state(self):
        node = _make_planner(enable=False)
        resp = SetBool.Response()
        node.on_enable(SetBool.Request(True), resp)
        self.assertTrue(resp.success)
        self.assertTrue(node._enabled)

        trig = Trigger.Response()
        node.on_stop(Trigger.Request(), trig)
        self.assertTrue(trig.success)
        self.assertFalse(node._enabled)
        self.assertEqual(node.cmd_pub.messages[-1].linear.x, 0.0)
        self.assertEqual(node.cmd_pub.messages[-1].angular.z, 0.0)

        trig_start = Trigger.Response()
        node.on_start(Trigger.Request(), trig_start)
        self.assertTrue(trig_start.success)
        self.assertTrue(node._enabled)

    def test_shutdown_guards_against_invalid_rclpy_context(self):
        node = _make_planner(enable=True)
        with patch.object(planner_mod.rclpy, "ok", return_value=True):
            node.shutdown()
        self.assertEqual(len(node.cmd_pub.messages), 5)
        self.assertTrue(
            all(m.linear.x == 0.0 and m.angular.z == 0.0 for m in node.cmd_pub.messages)
        )

        # Already shut down (e.g. SIGTERM) -> no publish attempt, no exception
        node.cmd_pub.messages.clear()
        with patch.object(planner_mod.rclpy, "ok", return_value=False):
            node.shutdown()
        self.assertEqual(len(node.cmd_pub.messages), 0)

        # Context invalidated mid-burst -> stops publishing cleanly
        with patch.object(planner_mod.rclpy, "ok", side_effect=[True, True, False]):
            node.shutdown()
        self.assertEqual(len(node.cmd_pub.messages), 2)


if __name__ == "__main__":
    unittest.main()
