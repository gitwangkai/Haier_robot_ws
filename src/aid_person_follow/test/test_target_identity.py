"""Unit tests for aid_person_follow.target_identity."""
import sys
import unittest
from pathlib import Path

import numpy as np

PKG_ROOT = Path(__file__).resolve().parents[1]
if str(PKG_ROOT) not in sys.path:
    sys.path.insert(0, str(PKG_ROOT))

from aid_person_follow.target_identity import (  # noqa: E402
    Candidate,
    TargetIdentity,
    box_iou,
    normalize,
)


def _feat(seed):
    vec = np.zeros(16, dtype=np.float32)
    vec[seed % 16] = 1.0
    vec[(seed + 3) % 16] = 0.25
    return normalize(vec)


class TestTargetIdentity(unittest.TestCase):
    def test_normalize_and_box_iou(self):
        unit = normalize(np.array([3.0, 4.0], dtype=np.float32))
        self.assertAlmostEqual(float(np.linalg.norm(unit)), 1.0, places=6)
        zero = normalize(np.zeros(4, dtype=np.float32))
        self.assertEqual(float(np.linalg.norm(zero)), 0.0)

        a = np.array([0.0, 0.0, 10.0, 10.0], dtype=np.float32)
        b = np.array([5.0, 0.0, 15.0, 10.0], dtype=np.float32)
        c = np.array([20.0, 20.0, 30.0, 30.0], dtype=np.float32)
        self.assertAlmostEqual(box_iou(a, a), 1.0, places=5)
        self.assertAlmostEqual(box_iou(a, b), 50.0 / 150.0, places=5)
        self.assertAlmostEqual(box_iou(a, c), 0.0, places=5)

    def test_select_track_lose_and_reacquire(self):
        ident = TargetIdentity(
            fps=10.0, reacquire_threshold=0.80, keep_threshold=0.45,
            margin=0.08, confirm_frames=3, gallery_size=20
        )
        target_feat = _feat(1)
        other_feat = _feat(7)
        c1 = Candidate(1, np.array([10, 10, 60, 160], np.float32), 0.9, target_feat, True)
        c2 = Candidate(2, np.array([200, 10, 250, 160], np.float32), 0.9, other_feat, True)

        ident.select(c1, frame=0)
        self.assertEqual(ident.state, "TRACKING")
        self.assertEqual(ident.track_id, 1)

        # Track normally across frames
        for frame in range(1, 5):
            res = ident.update([c1, c2], frame=frame)
            self.assertEqual(res["state"], "TRACKING")
            self.assertIsNotNone(res["target"])
            self.assertEqual(res["target"].track_id, 1)

        # Target disappears -> LOST
        res = ident.update([c2], frame=5)
        self.assertEqual(res["state"], "LOST")
        self.assertIsNone(res["target"])

        # Reappears with new tracker ID 9 -> CONFIRMING for confirm_frames=3, then TRACKING
        c9 = Candidate(9, np.array([12, 12, 62, 162], np.float32), 0.85, target_feat, True)
        res1 = ident.update([c9, c2], frame=6)
        self.assertEqual(res1["state"], "CONFIRMING")
        self.assertEqual(res1["pending_frames"], 1)
        res2 = ident.update([c9, c2], frame=7)
        self.assertEqual(res2["state"], "CONFIRMING")
        self.assertEqual(res2["pending_frames"], 2)
        res3 = ident.update([c9, c2], frame=8)
        self.assertEqual(res3["state"], "TRACKING")
        self.assertEqual(ident.track_id, 9)
        self.assertTrue(any(ev["event"] == "reacquired" for ev in ident.events))

    def test_reacquire_requires_clean_and_margin(self):
        ident = TargetIdentity(
            fps=10.0, reacquire_threshold=0.80, keep_threshold=0.45,
            margin=0.08, confirm_frames=2
        )
        f = _feat(2)
        c1 = Candidate(1, np.array([0, 0, 50, 120], np.float32), 0.9, f, True)
        ident.select(c1, frame=0)
        ident.update([], frame=1)  # LOST

        # Non-clean candidate cannot confirm reacquisition
        dirty = Candidate(5, np.array([0, 0, 50, 120], np.float32), 0.9, f, False)
        res = ident.update([dirty], frame=2)
        self.assertEqual(res["state"], "LOST")

        # Ambiguous competitor (identical feature -> margin == 0 < 0.08) cannot confirm
        a = Candidate(6, np.array([0, 0, 50, 120], np.float32), 0.9, f, True)
        b = Candidate(7, np.array([100, 0, 150, 120], np.float32), 0.9, f, True)
        res = ident.update([a, b], frame=3)
        self.assertEqual(res["state"], "LOST")

    def test_reset_forgets_identity(self):
        ident = TargetIdentity()
        c1 = Candidate(1, np.array([0, 0, 50, 120], np.float32), 0.9, _feat(3), True)
        ident.select(c1, frame=0)
        ident.reset()
        self.assertEqual(ident.state, "WAITING")
        self.assertIsNone(ident.track_id)
        self.assertEqual(len(ident.gallery), 0)
        res = ident.update([c1], frame=1)
        self.assertEqual(res["state"], "WAITING")


if __name__ == "__main__":
    unittest.main()
