"""Unit tests for aid_person_follow.simple_tracker."""
import sys
import unittest
from pathlib import Path

import numpy as np

PKG_ROOT = Path(__file__).resolve().parents[1]
if str(PKG_ROOT) not in sys.path:
    sys.path.insert(0, str(PKG_ROOT))

from aid_person_follow.simple_tracker import SimpleTracker, iou_matrix  # noqa: E402


def _unit_feat(idx, dim=16):
    v = np.zeros(dim, dtype=np.float32)
    v[idx % dim] = 1.0
    return v


class TestSimpleTracker(unittest.TestCase):
    def test_iou_matrix(self):
        a = np.array([[0, 0, 10, 10], [20, 20, 30, 30]], dtype=np.float32)
        b = np.array([[0, 0, 10, 10], [5, 0, 15, 10]], dtype=np.float32)
        ious = iou_matrix(a, b)
        self.assertEqual(ious.shape, (2, 2))
        self.assertAlmostEqual(float(ious[0, 0]), 1.0, places=5)
        self.assertAlmostEqual(float(ious[0, 1]), 1.0 / 3.0, places=5)
        self.assertAlmostEqual(float(ious[1, 0]), 0.0, places=5)
        self.assertEqual(iou_matrix(np.zeros((0, 4)), b).shape, (0, 2))

    def test_two_stage_association_and_velocity_prediction(self):
        tracker = SimpleTracker(
            track_high_thresh=0.50,
            track_low_thresh=0.10,
            new_track_thresh=0.60,
            match_iou=0.30,
            match_iou_low=0.20,
            max_lost=3,
        )
        f1 = _unit_feat(0)[None, :]
        # Frame 1: high-confidence detection creates track 1
        out1 = tracker.update(np.array([[10, 10, 50, 110, 0.9, 0]], np.float32), features=f1)
        self.assertEqual(out1.shape, (1, 8))
        tid = int(out1[0, 4])

        # Frame 2: shifted slightly, still high confidence -> same track id
        out2 = tracker.update(np.array([[16, 10, 56, 110, 0.85, 0]], np.float32), features=f1)
        self.assertEqual(out2.shape, (1, 8))
        self.assertEqual(int(out2[0, 4]), tid)

        # Frame 3: low-confidence detection (0.25) recovered via Stage 2 (BYTE)
        out3 = tracker.update(np.array([[20, 10, 60, 110, 0.25, 0]], np.float32), features=f1)
        self.assertEqual(out3.shape, (1, 8))
        self.assertEqual(int(out3[0, 4]), tid)

    def test_appearance_gate_relinks_low_iou_box(self):
        tracker = SimpleTracker(
            track_high_thresh=0.50,
            new_track_thresh=0.55,
            match_iou=0.40,
            appearance_gate=0.70,
        )
        f1 = _unit_feat(2)[None, :]
        out1 = tracker.update(np.array([[0, 0, 100, 100, 0.9, 0]], np.float32), features=f1)
        tid = int(out1[0, 4])

        # Shift horizontally by 85 px -> IoU = 15*100 / (20000 - 1500) = 0.081 (>= 0.05, < 0.40)
        # Same appearance feature (similarity = 1.0 >= 0.70) should re-link to same track.
        out2 = tracker.update(np.array([[85, 0, 185, 100, 0.9, 0]], np.float32), features=f1)
        self.assertEqual(out2.shape, (1, 8))
        self.assertEqual(int(out2[0, 4]), tid)

    def test_lost_track_pruning_and_max_tracks(self):
        tracker = SimpleTracker(max_lost=2, max_tracks=1, new_track_thresh=0.50)
        dets = np.array([
            [0, 0, 40, 100, 0.9, 0],
            [100, 0, 140, 100, 0.8, 0],
        ], np.float32)
        out = tracker.update(dets)
        self.assertEqual(len(out), 1)  # capped by max_tracks=1

        # Age out over max_lost + 1 empty frames
        for _ in range(3):
            out = tracker.update(np.zeros((0, 6), np.float32))
            self.assertEqual(len(out), 0)
        self.assertEqual(len(tracker.tracks), 0)


if __name__ == "__main__":
    unittest.main()
