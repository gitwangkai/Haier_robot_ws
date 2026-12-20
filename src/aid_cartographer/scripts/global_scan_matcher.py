"""Coarse-to-fine SE(2) correlation against a saved ROS occupancy grid."""

import math

import numpy as np
from scipy.ndimage import distance_transform_edt


class GridMatcher:
    def __init__(self, grid, resolution):
        grid = np.asarray(grid)
        if grid.ndim != 2 or not grid.size or not np.isfinite(resolution) or resolution <= 0:
            raise ValueError("invalid occupancy grid geometry")
        self.resolution = float(resolution)
        self.free = (grid >= 0) & (grid <= 25)
        occupied = grid >= 65
        if not np.any(occupied) or not np.any(self.free):
            raise ValueError("map requires both obstacles and known free space")
        distance = distance_transform_edt(~occupied) * resolution
        self.field = np.exp(-0.5 * (distance / max(0.10, resolution)) ** 2).astype('f')
        self.field[grid < 0] = 0
        rows, cols = np.nonzero(self.free)
        self.stride = max(1, round(0.20 / resolution), math.ceil(math.sqrt(len(rows) / 10000)))
        bins = (rows // self.stride) * (grid.shape[1] // self.stride + 1) + cols // self.stride
        _, first = np.unique(bins, return_index=True)
        self.centers = np.column_stack((cols[first], rows[first]))
        self.coarse_field = np.exp(-0.5 * (distance / max(0.25, self.stride * resolution)) ** 2).astype('f')
        self.coarse_field[grid < 0] = 0
        self.last_match_stats = {}

    @staticmethod
    def _points(points):
        points = np.asarray(points, dtype=float)
        if points.ndim != 2 or points.shape[1] != 2:
            return None
        points = points[np.isfinite(points).all(axis=1)]
        if len(points) < 24:
            return None
        _, unique = np.unique(np.floor(points / 0.10), axis=0, return_index=True)
        points = points[unique]
        if len(points) < 24 or np.linalg.eigvalsh(np.cov(points.T))[0] < 0.04:
            return None
        order = np.argsort(np.arctan2(points[:, 1], points[:, 0]))
        return points[order[np.linspace(0, len(order) - 1, min(len(order), 160), dtype=int)]]

    def _offsets(self, points, yaw):
        cosine, sine = math.cos(yaw), math.sin(yaw)
        return points @ np.array([[cosine, sine], [-sine, cosine]]) / self.resolution

    @staticmethod
    def _sample(field, cols, rows):
        inside = (cols >= 0) & (cols < field.shape[1]) & (rows >= 0) & (rows < field.shape[0])
        flat = rows * field.shape[1] + cols
        return field.ravel()[flat.clip(0, field.size - 1)] * inside

    def score(self, points, pose):
        """Mean endpoint likelihood at a grid-relative metric pose, between 0 and 1."""
        points = self._points(points)
        if points is None or not np.isfinite(pose).all():
            return 0.0
        center = np.asarray(pose[:2]) / self.resolution
        col, row = np.floor(center).astype(int)
        if not (0 <= row < self.free.shape[0] and 0 <= col < self.free.shape[1] and self.free[row, col]):
            return 0.0
        cells = np.floor(center + self._offsets(points, pose[2])).astype(int)
        return float(self._sample(self.field, cells[:, 0], cells[:, 1]).mean())

    def _scores(self, field, centers, offsets):
        dx, dy = np.floor(offsets + 0.5).astype(int).T
        scores = np.empty(len(centers), dtype='f')
        for start in range(0, len(centers), 512):
            group = centers[start:start + 512]
            cols = group[:, 0, None] + dx
            rows = group[:, 1, None] + dy
            scores[start:start + len(group)] = self._sample(field, cols, rows).mean(axis=1)
        return scores

    def _distinct(self, first, second, distance, angle):
        yaw_difference = math.remainder(first[2] - second[2], 2 * math.pi)
        return (math.hypot(first[0] - second[0], first[1] - second[1]) * self.resolution > distance
                or abs(yaw_difference) > angle)

    def match(self, points):
        """Return a unique (x, y, yaw) in grid coordinates, or None."""
        points = self._points(points)
        if points is None:
            self.last_match_stats = {'reason': 'insufficient_points'}
            return None
        coarse_points = points[np.linspace(0, len(points) - 1, min(64, len(points)), dtype=int)]
        seeds = []
        for degrees in range(-180, 180, 6):
            yaw = math.radians(degrees)
            scores = self._scores(self.coarse_field, self.centers, self._offsets(coarse_points, yaw))
            for _ in range(4):
                best = int(np.argmax(scores))
                col, row = self.centers[best]
                seeds.append((int(col), int(row), yaw, float(scores[best])))
                scores[np.sum((self.centers - self.centers[best]) ** 2, axis=1) <
                       (0.45 / self.resolution) ** 2] = -1
        selected = []
        for seed in sorted(seeds, key=lambda item: -item[3]):
            if all(self._distinct(seed, other, 0.35, math.radians(5)) for other in selected):
                selected.append(seed)
                if len(selected) == 24:
                    break
        refined = []
        for col, row, yaw, _ in selected:
            width = self.stride + 1
            dr, dc = np.mgrid[-width:width + 1, -width:width + 1]
            centers = np.column_stack((col + dc.ravel(), row + dr.ravel()))
            centers = centers[self._sample(self.free, *centers.T)]
            if not len(centers):
                continue
            best = (col, row, yaw, 0.)
            for angle in yaw + np.radians(np.arange(-5, 6)):
                scores = self._scores(self.field, centers, self._offsets(points, angle))
                index = int(np.argmax(scores))
                if scores[index] > best[3]:
                    best = (*centers[index], angle, float(scores[index]))
            refined.append(best)
        if not refined:
            self.last_match_stats = {'reason': 'no_candidates'}
            return None
        best = max(refined, key=lambda item: item[3])
        distinct_others = [
            other for other in refined
            if self._distinct(best, other, 0.45, math.radians(12))
        ]
        top_comp = max((other[3] for other in distinct_others), default=0.0)
        margin = best[3] - top_comp
        close_std = [other for other in distinct_others if other[3] > best[3] - 0.08]
        close_strict = [other for other in distinct_others if other[3] > best[3] - 0.10]
        # Tier 1 (standard): high absolute score >= 0.60 with >= 0.08 margin
        # Tier 2 (cluttered map strong-uniqueness): score >= 0.50 with >= 0.10 margin
        if best[3] >= 0.60 and not close_std:
            self.last_match_stats = {
                'reason': 'ok',
                'best_score': float(best[3]),
                'top_competitor': float(top_comp),
                'margin': float(margin),
                'competitors': 0,
            }
            return ((best[0] + 0.5) * self.resolution, (best[1] + 0.5) * self.resolution,
                    math.remainder(best[2], 2 * math.pi))
        if best[3] >= 0.50 and not close_strict:
            self.last_match_stats = {
                'reason': 'ok_unique',
                'best_score': float(best[3]),
                'top_competitor': float(top_comp),
                'margin': float(margin),
                'competitors': 0,
            }
            return ((best[0] + 0.5) * self.resolution, (best[1] + 0.5) * self.resolution,
                    math.remainder(best[2], 2 * math.pi))
        reason = 'low_score' if best[3] < 0.50 else 'ambiguous'
        comp_count = len(close_std) if best[3] >= 0.60 else len(close_strict)
        self.last_match_stats = {
            'reason': reason,
            'best_score': float(best[3]),
            'top_competitor': float(top_comp),
            'margin': float(margin),
            'competitors': comp_count,
        }
        return None

    def match_local(self, points, center_pose, xy_radius=0.35, yaw_radius_deg=20.0, min_score=0.45):
        """Refine a prior pose (x, y, yaw) in grid coordinates within a local neighborhood."""
        points = self._points(points)
        if points is None or not np.isfinite(center_pose).all():
            return None
        cx = int(math.floor(center_pose[0] / self.resolution))
        cy = int(math.floor(center_pose[1] / self.resolution))
        rad = max(1, int(math.ceil(xy_radius / self.resolution)))
        r0 = max(0, cy - rad)
        r1 = min(self.free.shape[0] - 1, cy + rad)
        c0 = max(0, cx - rad)
        c1 = min(self.free.shape[1] - 1, cx + rad)
        if r0 > r1 or c0 > c1:
            return None
        dr, dc = np.mgrid[r0:r1 + 1, c0:c1 + 1]
        centers = np.column_stack((dc.ravel(), dr.ravel()))
        centers = centers[self._sample(self.free, *centers.T)]
        if not len(centers):
            return None
        best = None
        step = 2.0
        n_steps = max(1, int(round(yaw_radius_deg / step)))
        for k in range(-n_steps, n_steps + 1):
            angle = center_pose[2] + math.radians(k * step)
            scores = self._scores(self.field, centers, self._offsets(points, angle))
            idx = int(np.argmax(scores))
            sc = float(scores[idx])
            if best is None or sc > best[3]:
                best = (int(centers[idx, 0]), int(centers[idx, 1]), angle, sc)
        if best is None or best[3] < min_score:
            return None
        return (
            (best[0] + 0.5) * self.resolution,
            (best[1] + 0.5) * self.resolution,
            math.remainder(best[2], 2 * math.pi),
            best[3],
        )
