import math


class PersonPositionFilter:
    def __init__(
        self,
        alpha: float = 0.35,
        reset_distance: float = 1.0,
        lost_after_frames: int = 5,
    ):
        if not 0.0 < alpha <= 1.0:
            raise ValueError("alpha must be in (0, 1]")
        if reset_distance <= 0.0:
            raise ValueError("reset_distance must be positive")
        if lost_after_frames < 1:
            raise ValueError("lost_after_frames must be at least 1")
        self.alpha = float(alpha)
        self.reset_distance = float(reset_distance)
        self.lost_after_frames = int(lost_after_frames)
        self._position = None
        self._missing_frames = 0

    @property
    def missing_frames(self) -> int:
        return self._missing_frames

    def reset(self) -> None:
        self._position = None
        self._missing_frames = 0

    def update(self, point) -> tuple[float, float, float]:
        current = tuple(float(value) for value in point)
        if len(current) != 3 or not all(math.isfinite(value) for value in current):
            raise ValueError("point must contain three finite coordinates")
        self._missing_frames = 0
        if self._position is None or math.dist(self._position, current) > self.reset_distance:
            self._position = current
        else:
            self._position = tuple(
                self.alpha * new + (1.0 - self.alpha) * old
                for old, new in zip(self._position, current)
            )
        return self._position

    def missing(self):
        self._missing_frames += 1
        if self._missing_frames < self.lost_after_frames:
            return self._position
        return None


def pixel_heading_error(
    center_x: float,
    image_width: int = 1280,
    horizontal_fov_deg: float = 60.0,
) -> float:
    if image_width <= 0:
        raise ValueError("image_width must be positive")
    if not 10.0 <= horizontal_fov_deg <= 170.0:
        raise ValueError("horizontal_fov_deg must be in [10, 170]")
    focal = (image_width / 2.0) / math.tan(math.radians(horizontal_fov_deg) / 2.0)
    return -math.atan((float(center_x) - image_width / 2.0) / focal)


def select_scan_distance(points, ranges, bearing, angular_window=0.15):
    candidates = []
    for point, distance in zip(points, ranges):
        distance = float(distance)
        if not math.isfinite(distance) or not 0.25 <= distance <= 6.0:
            continue
        angle = math.atan2(float(point[1]), float(point[0]))
        delta = math.atan2(math.sin(angle - bearing), math.cos(angle - bearing))
        if abs(delta) <= angular_window:
            candidates.append(distance)
    if len(candidates) < 2:
        return None
    candidates.sort()
    return candidates[(len(candidates) - 1) // 4]
