"""Unit tests for PersonTrackerNode idle gating and lazy TF/QNN initialization."""
import json
import sys
import unittest
from pathlib import Path
from unittest.mock import patch

import numpy as np

TEST_DIR = Path(__file__).resolve().parent
if str(TEST_DIR) not in sys.path:
    sys.path.insert(0, str(TEST_DIR))

from _ros_stubs import (  # noqa: E402
    CompressedImage,
    FakeNode,
    FakeTransformListener,
    LaserScan,
    PointCloud2,
    PointField,
    SelectPerson,
    SetBool,
    install_ros_stubs,
)

install_ros_stubs()

from aid_person_follow import person_tracker_node as tracker_mod  # noqa: E402
from aid_person_follow.person_tracker_node import PersonTrackerNode  # noqa: E402


class FakeQNNTracker:
    init_count = 0
    instances = []

    def __init__(self, **kwargs):
        type(self).init_count += 1
        type(self).instances.append(self)
        self.kwargs = kwargs
        self.pending_box = None
        self.reset_calls = 0
        self.requested_boxes = []
        self.update_calls = 0
        self.closed = False

    def reset(self):
        self.reset_calls += 1
        self.pending_box = None

    def request_box(self, box, hold_seconds=5.0):
        self.pending_box = list(box)
        self.requested_boxes.append((tuple(box), hold_seconds))

    def update(self, frame):
        self.update_calls += 1
        return {
            "state": "WAITING",
            "candidates": [],
            "scores": {},
            "target_box": None,
            "target_track_id": None,
            "identity_track_id": None,
            "similarity": None,
            "model_ms": 1.0,
            "lost_seconds": 0.0,
            "lost_direction": None,
            "pending_frames": 0,
            "reselect_started": False,
            "reselect_after_lost_seconds": 30.0,
            "selection_frames": 0,
            "selection_required_frames": 10,
            "select_pending": self.pending_box is not None,
            "select_box": self.pending_box,
        }

    def close(self):
        self.closed = True


def _make_cloud_msg():
    msg = PointCloud2()
    msg.header.frame_id = "base_footprint"
    msg.width = 2
    msg.height = 1
    msg.point_step = 12
    msg.row_step = 24
    msg.fields = [
        PointField("x", 0, PointField.FLOAT32, 1),
        PointField("y", 4, PointField.FLOAT32, 1),
        PointField("z", 8, PointField.FLOAT32, 1),
    ]
    pts = np.array([[1.0, 0.0, 0.5], [1.2, 0.1, 0.6]], dtype=np.float32)
    msg.data = pts.tobytes()
    return msg


def _make_scan_msg():
    return LaserScan(ranges=[1.0, 1.1, 1.2], angle_min=-0.1, angle_increment=0.1)


def _make_tracker_node(**param_overrides):
    FakeQNNTracker.init_count = 0
    FakeQNNTracker.instances.clear()
    FakeTransformListener.init_count = 0
    FakeTransformListener.instances.clear()
    defaults = {
        "manage_camera": False,
        "enable": False,
        "preview": False,
        "camera_offset_file": "",
        "follower_enable_service": "",
    }
    defaults.update(param_overrides)
    FakeNode._param_overrides = defaults
    try:
        return PersonTrackerNode()
    finally:
        FakeNode._param_overrides = {}


class FakeClock:
    def __init__(self, start=100.0):
        self.now = float(start)

    def __call__(self):
        return self.now


class TestTrackerIdleGating(unittest.TestCase):
    def test_idle_startup_defers_qnn_and_tf_and_gates_callbacks(self):
        clock = FakeClock(100.0)
        with patch.object(tracker_mod.time, "monotonic", side_effect=clock), \
             patch.object(tracker_mod, "QNNPersonTracker", FakeQNNTracker):
            node = _make_tracker_node(enable=False, preview=False)
            self.assertIsNone(node.tracker)
            self.assertIsNone(node._tfbuf)
            self.assertIsNone(node._tfl)
            self.assertEqual(FakeQNNTracker.init_count, 0)
            self.assertEqual(FakeTransformListener.init_count, 0)

            # on_cloud and on_scan must gate before decoding when both disabled
            with patch.object(node, "_decode_cloud", side_effect=AssertionError("must not decode")):
                node.on_cloud(_make_cloud_msg())
            node.on_scan(_make_scan_msg())
            self.assertEqual(len(node._clouds), 0)
            self.assertEqual(len(node._scans), 0)

            # on_image must drop before decoding when disabled & no debug sub
            with patch.object(node, "_to_bgr", side_effect=AssertionError("must not decode")):
                node.on_image(CompressedImage(data=b"abc"))
            self.assertEqual(node._enable_dropped, 1)

            # shutdown() is safe when tracker was never loaded
            node.shutdown()

    def test_preview_enables_tf_and_idle_overlay_without_loading_qnn(self):
        clock = FakeClock(100.0)
        with patch.object(tracker_mod.time, "monotonic", side_effect=clock), \
             patch.object(tracker_mod, "QNNPersonTracker", FakeQNNTracker):
            node = _make_tracker_node(enable=False, preview=False)
            resp = SetBool.Response()
            node.on_preview(SetBool.Request(data=True), resp)
            self.assertTrue(resp.success)
            self.assertIsNotNone(node._tfbuf)
            self.assertIsNotNone(node._tfl)
            self.assertEqual(FakeTransformListener.init_count, 1)
            self.assertIsNone(node.tracker)
            self.assertEqual(FakeQNNTracker.init_count, 0)

            # With preview=True, cloud/scan buffering and idle debug overlay are permitted
            node.on_cloud(_make_cloud_msg())
            node.on_scan(_make_scan_msg())
            self.assertEqual(len(node._clouds), 1)
            self.assertEqual(len(node._scans), 1)

            node.debug_pub.sub_count = 1
            fake_frame = np.zeros((24, 32, 3), dtype=np.uint8)
            with patch.object(node, "_to_bgr", return_value=fake_frame):
                node.on_image(CompressedImage(data=b"jpg"))
            self.assertEqual(len(node.debug_pub.messages), 1)
            self.assertEqual(FakeQNNTracker.init_count, 0)

    def test_enable_instantiates_tf_and_tracker_and_shutdown_closes(self):
        clock = FakeClock(100.0)
        with patch.object(tracker_mod.time, "monotonic", side_effect=clock), \
             patch.object(tracker_mod, "QNNPersonTracker", FakeQNNTracker):
            node = _make_tracker_node(enable=False, preview=False)
            resp = SetBool.Response()
            clock.now += 2.0
            node.on_enable(SetBool.Request(data=True), resp)
            self.assertTrue(resp.success)
            self.assertEqual(FakeTransformListener.init_count, 1)
            self.assertEqual(FakeQNNTracker.init_count, 1)
            self.assertIsNotNone(node.tracker)
            self.assertEqual(node.tracker.reset_calls, 0)

            # Disable then re-enable -> reuses existing tracker and calls reset()
            node.on_enable(SetBool.Request(data=False), resp)
            self.assertFalse(node._enabled)
            clock.now += 2.0
            node.on_enable(SetBool.Request(data=True), resp)
            self.assertTrue(node._enabled)
            self.assertEqual(FakeQNNTracker.init_count, 1)
            self.assertEqual(node.tracker.reset_calls, 1)

            # Idle status JSON reflects armed state cleanly
            status = json.loads(node.status_pub.messages[-1].data)
            self.assertTrue(status["enabled"])

            node.shutdown()
            self.assertTrue(node.tracker.closed)

    def test_select_box_lazily_initializes_tracker_even_if_not_arming(self):
        clock = FakeClock(100.0)
        with patch.object(tracker_mod.time, "monotonic", side_effect=clock), \
             patch.object(tracker_mod, "QNNPersonTracker", FakeQNNTracker):
            node = _make_tracker_node(enable=False, preview=False)
            req = SelectPerson.Request(
                box=[10, 20, 80, 180],
                box_in_raw_image=False,
                enable_tracking=False,
                enable_follow=False,
            )
            resp = SelectPerson.Response()
            node.on_select_box(req, resp)
            self.assertTrue(resp.success)
            self.assertEqual(FakeTransformListener.init_count, 1)
            self.assertEqual(FakeQNNTracker.init_count, 1)
            self.assertEqual(len(node.tracker.requested_boxes), 1)
            self.assertFalse(node._enabled)


if __name__ == "__main__":
    unittest.main()
