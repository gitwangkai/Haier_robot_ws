"""Unit tests for aid_person_follow.geometry_utils."""
import math
import sys
import types
import unittest
from pathlib import Path

PKG_ROOT = Path(__file__).resolve().parents[1]
if str(PKG_ROOT) not in sys.path:
    sys.path.insert(0, str(PKG_ROOT))

from aid_person_follow.geometry_utils import (  # noqa: E402
    clamp,
    quat_rotate,
    quat_to_rot,
    transform_point,
    wrap_angle,
    yaw_from_quaternion,
)


def _quat_from_yaw(yaw):
    return types.SimpleNamespace(
        x=0.0, y=0.0, z=math.sin(yaw / 2.0), w=math.cos(yaw / 2.0)
    )


class TestGeometryUtils(unittest.TestCase):
    def test_wrap_angle_bounds_and_periodicity(self):
        self.assertAlmostEqual(wrap_angle(0.0), 0.0)
        self.assertAlmostEqual(wrap_angle(math.pi), math.pi)
        self.assertAlmostEqual(wrap_angle(3.0 * math.pi), math.pi)
        self.assertAlmostEqual(wrap_angle(-3.0 * math.pi / 2.0), math.pi / 2.0)
        self.assertAlmostEqual(wrap_angle(2.0 * math.pi - 0.1), -0.1)

    def test_yaw_from_quaternion(self):
        for yaw in (-2.4, -math.pi / 2.0, 0.0, 0.75, math.pi * 0.95):
            q = _quat_from_yaw(yaw)
            self.assertAlmostEqual(yaw_from_quaternion(q), yaw, places=6)

    def test_quat_to_rot_and_quat_rotate_consistency(self):
        q = _quat_from_yaw(math.pi / 2.0)
        rot = quat_to_rot(q)
        vec = (1.5, -0.5, 2.0)
        rotated = quat_rotate(q, vec)
        mat_rotated = tuple(
            sum(rot[r][c] * vec[c] for c in range(3)) for r in range(3)
        )
        for a, b in zip(rotated, mat_rotated):
            self.assertAlmostEqual(a, b, places=6)
        self.assertAlmostEqual(rotated[0], 0.5, places=6)
        self.assertAlmostEqual(rotated[1], 1.5, places=6)
        self.assertAlmostEqual(rotated[2], 2.0, places=6)

    def test_transform_point_applies_rotation_then_translation(self):
        tf = types.SimpleNamespace(
            transform=types.SimpleNamespace(
                translation=types.SimpleNamespace(x=10.0, y=-3.0, z=0.5),
                rotation=_quat_from_yaw(math.pi / 2.0),
            )
        )
        out = transform_point(tf, (1.0, 0.0, 0.25))
        self.assertAlmostEqual(out[0], 10.0, places=6)
        self.assertAlmostEqual(out[1], -2.0, places=6)
        self.assertAlmostEqual(out[2], 0.75, places=6)

    def test_clamp(self):
        self.assertEqual(clamp(-5.0, -1.0, 1.0), -1.0)
        self.assertEqual(clamp(5.0, -1.0, 1.0), 1.0)
        self.assertEqual(clamp(0.25, -1.0, 1.0), 0.25)


if __name__ == "__main__":
    unittest.main()
