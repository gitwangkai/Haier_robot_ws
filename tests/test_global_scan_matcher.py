import math
import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src/aid_cartographer/scripts"))
from global_scan_matcher import GridMatcher


def room():
    grid = np.zeros((110, 130), dtype=np.int8)
    grid[[0, -1], :] = 100
    grid[:, [0, -1]] = 100
    grid[30:90, 100] = 100
    grid[82, 34:70] = 100
    grid[:20, 42:48] = 100
    return grid


def corridor(periodic_doors=True):
    grid = np.zeros((60, 600), dtype=np.int8)
    grid[[0, -1], :] = 100
    grid[:, [0, -1]] = 100
    if periodic_doors:
        for column in range(120, 540, 120):
            grid[0:8, column:column + 20] = 0
            grid[0:2, column:column + 20] = 100
    return grid


def observe(grid, pose, resolution=0.05):
    bearings = np.linspace(-math.pi, math.pi, 240, endpoint=False)
    directions = np.array([np.cos(bearings + pose[2]), np.sin(bearings + pose[2])])
    distances = np.arange(0.05, 10, 0.025)
    endpoints = np.array(pose[:2])[:, None, None] + directions[:, :, None] * distances
    cols, rows = np.floor(endpoints / resolution).astype(int)
    occupied = grid[rows.clip(0, len(grid)-1), cols.clip(0, grid.shape[1]-1)] >= 65
    ranges = distances[np.argmax(occupied, axis=1)]
    return np.column_stack((np.cos(bearings), np.sin(bearings))) * ranges[:, None]


class TestGridMatcher(unittest.TestCase):
    def test_recovers_without_prior_near_yaw_wrap(self):
        grid = room()
        reference = (2.46, 3.05, math.radians(178))
        points = observe(grid, reference)
        matcher = GridMatcher(grid, 0.05)
        noisy = np.vstack((points, np.random.default_rng(7).uniform(-8, 8, size=(25, 2))))
        estimated = matcher.match(noisy)
        self.assertIsNotNone(estimated)
        self.assertLess(np.linalg.norm(np.array(reference[:2])-estimated[:2]), 0.12)
        self.assertLess(abs(math.remainder(reference[2]-estimated[2], 2*math.pi)), math.radians(4))
        self.assertGreater(matcher.score(points, estimated), 0.8)
        self.assertLess(matcher.score(points, (0.7, 3.8, 0.1)), 0.4)

    def test_refuses_equivalent_rooms(self):
        grid = room()
        points = observe(grid, (1.95, 2.825, -1.1))
        double = np.hstack((grid, np.full((len(grid), 15), -1), grid))
        self.assertIsNone(GridMatcher(double, 0.05).match(points))

    def test_refuses_periodic_corridor(self):
        grid = corridor()
        points = observe(grid, (15.0, 1.5, 0.0))
        self.assertIsNone(GridMatcher(grid, 0.05).match(points))

    def test_refuses_featureless_corridor(self):
        grid = corridor(periodic_doors=False)
        points = observe(grid, (15.0, 1.5, 0.0))
        self.assertIsNone(GridMatcher(grid, 0.05).match(points))

    def test_rejects_degenerate_and_off_map(self):
        matcher = GridMatcher(room(), 0.05)
        line = np.column_stack((np.linspace(-3, 3, 60), np.ones(60)))
        self.assertIsNone(matcher.match(line))
        points = observe(room(), (1.95, 2.825, -1.1))
        self.assertEqual(matcher.score(points, (-0.2, -0.2, 1.4)), 0.)
        self.assertIsNone(matcher.match(np.full((150, 2), np.nan)))


if __name__ == "__main__":
    unittest.main()
