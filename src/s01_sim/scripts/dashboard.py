#!/usr/bin/env python3
"""Local browser monitoring dashboard node for S01 simulation.

Serves a lightweight HTML page with browser-displayable latest images for head,
wrist, and both RGB-D cameras (chassis down and up: RGB and grayscale depth) at 640x360,
plus JSON summaries for /scan, /camera/depth_down/points, /camera/depth_up/points,
/ultrasonic/range, /odom, and Nav2 status.

Does not invent sensor data: explicitly reports 'unavailable' or 'stale'
when topics have not arrived or exceed the staleness threshold.
No rear or docking camera topic exists in the live simulation graph.
"""

from http.server import BaseHTTPRequestHandler, HTTPServer
import io
import json
import math
from socketserver import ThreadingMixIn
import threading
import time
from typing import Any, Dict, Optional, Tuple

# Optional ROS 2 imports: if rclpy is missing (e.g. host test environment),
# the dashboard server and telemetry store can still run in offline/standalone mode.
try:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import (
        QoSHistoryPolicy,
        QoSProfile,
        QoSReliabilityPolicy,
        DurabilityPolicy,
        ReliabilityPolicy,
    )
    from sensor_msgs.msg import Image, LaserScan, PointCloud2, Range
    from nav_msgs.msg import Odometry
    from action_msgs.msg import GoalStatusArray
    try:
        from lifecycle_msgs.srv import GetState
        from lifecycle_msgs.msg import TransitionEvent
        HAS_LIFECYCLE_MSGS = True
    except ImportError:
        HAS_LIFECYCLE_MSGS = False
        GetState = None
        TransitionEvent = None
    HAS_ROS2 = True
except ImportError:
    HAS_ROS2 = False
    HAS_LIFECYCLE_MSGS = False
    GetState = None
    TransitionEvent = None

    class _DummyLogger:
        def info(self, msg): pass
        def debug(self, msg): pass
        def warn(self, msg): pass
        def error(self, msg): pass

    class _DummyParam:
        def __init__(self, value):
            self.value = value

    class Node:  # type: ignore
        def __init__(self, node_name: str = "browser_dashboard", **kwargs):
            self._node_name = node_name
            self._logger = _DummyLogger()
            self._params = {}
        def declare_parameter(self, name, value):
            self._params[name] = value
        def get_parameter(self, name):
            return _DummyParam(self._params.get(name))
        def get_logger(self):
            return self._logger
        def create_subscription(self, *args, **kwargs):
            return object()
        def create_client(self, *args, **kwargs):
            return object()
        def create_timer(self, *args, **kwargs):
            return object()
        def destroy_node(self): pass
        def destroy_subscription(self, sub): pass
        def destroy_client(self, client): pass
        def destroy_timer(self, timer): pass

    class QoSProfile:  # type: ignore
        def __init__(self, **kwargs): pass
    class QoSReliabilityPolicy:  # type: ignore
        BEST_EFFORT = 1
        RELIABLE = 2
    class QoSHistoryPolicy:  # type: ignore
        KEEP_LAST = 1
    class DurabilityPolicy:  # type: ignore
        TRANSIENT_LOCAL = 1
        VOLATILE = 2
    class ReliabilityPolicy:  # type: ignore
        BEST_EFFORT = 1
        RELIABLE = 2

    Image = LaserScan = PointCloud2 = Range = Odometry = GoalStatusArray = object  # type: ignore

CAMERA_KEY_ALIASES: Dict[str, str] = {
    "left_arm": "left_wrist",
    "left_arm_camera": "left_wrist",
    "left_wrist_camera": "left_wrist",
    "right_wrist": "wrist",
    "right_arm": "wrist",
    "right_arm_camera": "wrist",
    "wrist_camera": "wrist",
}

# Pure Python Image Conversion & SVG Placeholders (Zero External Dependencies)
# ------------------------------------------------------------------------------
def generate_camera_placeholder_svg(camera_name: str, status: str, detail: str) -> bytes:
    """Generates an SVG placeholder when camera image is unavailable or stale."""
    status_color = "#e53e3e" if status == "unavailable" else "#dd6b20"
    disp_name = camera_name.upper()
    if not disp_name.endswith("CAMERA"):
        disp_name = f"{disp_name} CAMERA"
    svg = f"""<svg xmlns="http://www.w3.org/2000/svg" width="640" height="360" viewBox="0 0 640 360">
  <rect width="100%" height="100%" fill="#111827"/>
  <rect x="15" y="15" width="610" height="330" rx="10" fill="#1f2937" stroke="#374151" stroke-width="2"/>
  <circle cx="320" cy="140" r="42" fill="#374151"/>
  <path d="M305 130 h30 v20 h-30 z M300 135 l-12 -9 v28 l12 -9" fill="#9ca3af"/>
  <circle cx="320" cy="140" r="14" fill="{status_color}"/>
  <text x="320" y="215" font-family="-apple-system, BlinkMacSystemFont, 'Segoe UI', Roboto, sans-serif" font-size="20" font-weight="700" fill="#f3f4f6" text-anchor="middle">{disp_name}</text>
  <text x="320" y="245" font-family="-apple-system, BlinkMacSystemFont, 'Segoe UI', Roboto, sans-serif" font-size="14" font-weight="600" fill="{status_color}" text-anchor="middle">STATUS: {status.upper()}</text>
  <text x="320" y="275" font-family="-apple-system, BlinkMacSystemFont, 'Segoe UI', Roboto, sans-serif" font-size="12" fill="#9ca3af" text-anchor="middle">{detail}</text>
</svg>"""
    return svg.encode("utf-8")


def convert_image_msg_to_jpeg_or_png(msg: Any) -> Optional[bytes]:
    """Converts a ROS Image message to displayable JPEG/PNG bytes using available libraries."""
    if not hasattr(msg, "data") or not hasattr(msg, "width") or not hasattr(msg, "height"):
        return None

    # Option 1: OpenCV if available
    try:
        import numpy as np  # type: ignore
        import cv2  # type: ignore
        channels = 1
        if msg.encoding in ("rgb8", "bgr8"):
            channels = 3
        elif msg.encoding in ("rgba8", "bgra8"):
            channels = 4
        arr = np.frombuffer(msg.data, dtype=np.uint8)
        if len(arr) == msg.height * msg.width * channels:
            arr = arr.reshape((msg.height, msg.width, channels))
            if msg.encoding == "rgb8":
                arr = cv2.cvtColor(arr, cv2.COLOR_RGB2BGR)
            elif msg.encoding == "rgba8":
                arr = cv2.cvtColor(arr, cv2.COLOR_RGBA2BGR)
            elif msg.encoding == "bgra8":
                arr = cv2.cvtColor(arr, cv2.COLOR_BGRA2BGR)
            success, enc = cv2.imencode(".jpg", arr, [int(cv2.IMWRITE_JPEG_QUALITY), 80])
            if success:
                return enc.tobytes()
    except Exception:
        pass

    # Option 2: PIL if available
    try:
        from PIL import Image as PILImage  # type: ignore
        mode = "RGB" if msg.encoding in ("rgb8", "bgr8") else ("L" if msg.encoding == "mono8" else "RGBA")
        raw_data = bytes(msg.data)
        img = PILImage.frombytes(mode, (msg.width, msg.height), raw_data)
        if msg.encoding == "bgr8":
            b, g, r = img.split()
            img = PILImage.merge("RGB", (r, g, b))
        buf = io.BytesIO()
        img.save(buf, format="JPEG", quality=80)
        return buf.getvalue()
    except Exception:
        pass

    # Option 3: Fallback PPM (widely supported by browsers or convertible)
    try:
        if msg.encoding in ("rgb8", "bgr8") and len(msg.data) >= msg.width * msg.height * 3:
            ppm_header = f"P6\n{msg.width} {msg.height}\n255\n".encode("ascii")
            return ppm_header + bytes(msg.data)
    except Exception:
        pass

    return None


def _generate_jet_lut() -> Any:
    """Generates a 256x3 uint8 Jet colormap LUT in pure numpy."""
    import numpy as np  # type: ignore
    x = np.linspace(0.0, 1.0, 256)
    r = np.clip(4.0 * x - 2.0, 0.0, 1.0)
    g = np.clip(2.0 - np.abs(4.0 * x - 2.0), 0.0, 1.0)
    b = np.clip(2.0 - 4.0 * x, 0.0, 1.0)
    return (np.column_stack([r, g, b]) * 255.0).astype(np.uint8)


def _generate_turbo_lut() -> Any:
    """Generates a 256x3 uint8 Turbo colormap LUT in pure numpy."""
    import numpy as np  # type: ignore
    x = np.linspace(0.0, 1.0, 256)
    kRedVec4 = np.array([0.13572138, 4.61539260, -42.66032258, 132.13108234])
    kRedVec5 = np.array([-152.94239396, 59.28637943])
    kGreenVec4 = np.array([0.09140261, 2.19418839, 4.84296658, -14.18503333])
    kGreenVec5 = np.array([4.27729857, 2.82956604])
    kBlueVec4 = np.array([0.10798322, 8.33644916, -37.45142615, 60.00947702])
    kBlueVec5 = np.array([-44.86873523, 14.15037213])
    v4 = np.column_stack([np.ones_like(x), x, x**2, x**3])
    v5 = np.column_stack([x**4, x**5])
    r = np.clip(np.dot(v4, kRedVec4) + np.dot(v5, kRedVec5), 0.0, 1.0)
    g = np.clip(np.dot(v4, kGreenVec4) + np.dot(v5, kGreenVec5), 0.0, 1.0)
    b = np.clip(np.dot(v4, kBlueVec4) + np.dot(v5, kBlueVec5), 0.0, 1.0)
    return (np.column_stack([r, g, b]) * 255.0).astype(np.uint8)


_JET_LUT: Optional[Any] = None
_TURBO_LUT: Optional[Any] = None


def get_colormap_lut(name: str = "jet") -> Any:
    """Returns cached 256x3 uint8 colormap lookup table."""
    global _JET_LUT, _TURBO_LUT
    if name.lower() == "turbo":
        if _TURBO_LUT is None:
            _TURBO_LUT = _generate_turbo_lut()
        return _TURBO_LUT
    if _JET_LUT is None:
        _JET_LUT = _generate_jet_lut()
    return _JET_LUT


def compute_robust_depth_range(
    depth: Any,
    valid_mask: Any,
    default_min: float = 0.1,
    default_max: float = 5.0,
    p_low: float = 2.0,
    p_high: float = 98.0,
) -> Tuple[float, float]:
    """Computes dynamic per-frame min and max depth using percentiles to eliminate noise and extreme outliers."""
    import numpy as np  # type: ignore
    valid_depths = depth[valid_mask]
    if valid_depths.size == 0:
        return default_min, default_max
    vmin = float(np.percentile(valid_depths, p_low))
    vmax = float(np.percentile(valid_depths, p_high))
    if vmax <= vmin + 0.05:
        vmax = vmin + 1.0
    return vmin, vmax


def _parse_depth_image(msg: Any, max_dist_m: float = 5.0) -> Optional[Tuple[Any, Any, int, int]]:
    """Extracts (depth_m, valid_mask, width, height) from a ROS depth Image msg."""
    if not hasattr(msg, "data") or not hasattr(msg, "width") or not hasattr(msg, "height"):
        return None
    w, h = getattr(msg, "width", 0), getattr(msg, "height", 0)
    if w <= 0 or h <= 0 or not msg.data:
        return None

    try:
        import numpy as np  # type: ignore
        raw_bytes = bytes(msg.data)
        encoding = getattr(msg, "encoding", "")

        if encoding == "32FC1":
            expected_bytes = w * h * 4
            if len(raw_bytes) < expected_bytes:
                return None
            depth = np.frombuffer(raw_bytes[:expected_bytes], dtype=np.float32).reshape((h, w))
        elif encoding in ("16UC1", "mono16"):
            expected_bytes = w * h * 2
            if len(raw_bytes) < expected_bytes:
                return None
            raw_arr = np.frombuffer(raw_bytes[:expected_bytes], dtype=np.uint16).reshape((h, w))
            depth = raw_arr.astype(np.float32) / 1000.0
        elif encoding == "mono8":
            expected_bytes = w * h
            if len(raw_bytes) < expected_bytes:
                return None
            raw_arr = np.frombuffer(raw_bytes[:expected_bytes], dtype=np.uint8).reshape((h, w))
            depth = raw_arr.astype(np.float32) * (max_dist_m / 255.0)
        else:
            return None

        valid_mask = np.isfinite(depth) & (depth >= 0.05) & (depth <= 10.0)
        return depth, valid_mask, w, h
    except Exception:
        return None


def convert_depth_msg_to_grayscale_jpeg(
    msg: Any,
    min_dist_m: float = 0.1,
    max_dist_m: float = 5.0,
    use_robust_range: bool = True,
    invert_near_bright: bool = True,
) -> Optional[bytes]:
    """Converts a ROS depth Image into a grayscale JPEG frame.

    When invert_near_bright is True:
      Valid near objects are mapped to bright white (255) down to medium-dark gray (40) for far objects.
      Invalid depth returns (non-finite, <= 0.05m, or > 10.0m) are explicitly mapped to black (0).
      This visibly distinguishes valid near depth from invalid/empty regions.
    """
    parsed = _parse_depth_image(msg, max_dist_m)
    if parsed is None:
        return None
    depth, valid_mask, w, h = parsed

    try:
        import numpy as np  # type: ignore
        if use_robust_range:
            vmin, vmax = compute_robust_depth_range(depth, valid_mask, min_dist_m, max_dist_m)
        else:
            vmin, vmax = min_dist_m, max_dist_m

        diff = max(vmax - vmin, 1e-4)
        norm = np.zeros_like(depth)
        norm[valid_mask] = np.clip((depth[valid_mask] - vmin) / diff, 0.0, 1.0)

        gray = np.zeros((h, w), dtype=np.uint8)
        if invert_near_bright:
            # Near -> 255 (bright white), Far -> 40 (distinct gray), Invalid -> 0 (black)
            gray[valid_mask] = np.clip(255.0 - norm[valid_mask] * 215.0, 40.0, 255.0).astype(np.uint8)
        else:
            # Direct mapping -> Near is 40, Far is 255, Invalid is 0
            gray[valid_mask] = np.clip(40.0 + norm[valid_mask] * 215.0, 40.0, 255.0).astype(np.uint8)

        # Option 1: OpenCV if available
        try:
            import cv2  # type: ignore
            success, enc = cv2.imencode(".jpg", gray, [int(cv2.IMWRITE_JPEG_QUALITY), 80])
            if success:
                return enc.tobytes()
        except Exception:
            pass

        # Option 2: PIL if OpenCV is unavailable
        try:
            from PIL import Image as PILImage  # type: ignore
            img = PILImage.fromarray(gray)
            buf = io.BytesIO()
            img.save(buf, format="JPEG", quality=80)
            return buf.getvalue()
        except Exception:
            pass
    except Exception:
        pass

    return None


def convert_depth_msg_to_colorized_jpeg(
    msg: Any,
    min_dist_m: float = 0.1,
    max_dist_m: float = 5.0,
    colormap: str = "jet",
    use_robust_range: bool = True,
) -> Optional[bytes]:
    """Converts a ROS depth Image into a colorized JPEG frame (e.g. Jet or Turbo colormap).

    Valid near depth is mapped to vibrant red/orange [255, 0, 0], mid-depth to yellow/green,
    and far depth to vivid blue [0, 0, 255].
    Invalid depth returns are mapped to pure black [0, 0, 0], making invalid pixels visibly distinct
    from all valid sensor data.
    """
    parsed = _parse_depth_image(msg, max_dist_m)
    if parsed is None:
        return None
    depth, valid_mask, w, h = parsed

    try:
        import numpy as np  # type: ignore
        if use_robust_range:
            vmin, vmax = compute_robust_depth_range(depth, valid_mask, min_dist_m, max_dist_m)
        else:
            vmin, vmax = min_dist_m, max_dist_m

        diff = max(vmax - vmin, 1e-4)
        norm = np.zeros_like(depth)
        norm[valid_mask] = np.clip((depth[valid_mask] - vmin) / diff, 0.0, 1.0)

        lut = get_colormap_lut(colormap)
        # Near (norm -> 0.0) maps to index 255 (Red)
        # Far (norm -> 1.0) maps to index 0 (Blue)
        indices = np.zeros((h, w), dtype=np.uint8)
        indices[valid_mask] = ((1.0 - norm[valid_mask]) * 255.0).astype(np.uint8)

        rgb = np.zeros((h, w, 3), dtype=np.uint8)
        rgb[valid_mask] = lut[indices[valid_mask]]

        # Option 1: OpenCV if available
        try:
            import cv2  # type: ignore
            bgr = rgb[:, :, ::-1]
            success, enc = cv2.imencode(".jpg", bgr, [int(cv2.IMWRITE_JPEG_QUALITY), 80])
            if success:
                return enc.tobytes()
        except Exception:
            pass

        # Option 2: PIL if OpenCV is unavailable
        try:
            from PIL import Image as PILImage  # type: ignore
            img = PILImage.fromarray(rgb)
            buf = io.BytesIO()
            img.save(buf, format="JPEG", quality=80)
            return buf.getvalue()
        except Exception:
            pass
    except Exception:
        pass

    return None


# ------------------------------------------------------------------------------
# Telemetry Data Store & State Aggregator
# ------------------------------------------------------------------------------
class TelemetryStore:
    """Thread-safe store holding the latest sensor summaries and camera frames."""

    def __init__(self, stale_timeout_s: float = 3.0):
        self.stale_timeout_s = stale_timeout_s
        self.lock = threading.Lock()
        self.start_time = time.time()

        # Camera states: All 8 confirmed simulation feeds at 640x360.
        # Head and dual wrist endpoints/data preserved; down and up RGB-D cameras added.
        # No rear/docking camera exists in the live graph.
        self.cameras: Dict[str, Dict[str, Any]] = {
            "head": {
                "topic": "/camera/head/image_raw",
                "label": "Head",
                "type": "rgb",
                "received": False,
                "stamp": None,
                "age_seconds": None,
                "status": "unavailable",
                "width": None,
                "height": None,
                "encoding": None,
                "image_bytes": None,
                "mime_type": "image/svg+xml",
            },
            "left_wrist": {
                "topic": "/camera/left_wrist/image_raw",
                "label": "Left Arm Camera",
                "type": "rgb",
                "received": False,
                "stamp": None,
                "age_seconds": None,
                "status": "unavailable",
                "width": None,
                "height": None,
                "encoding": None,
                "image_bytes": None,
                "mime_type": "image/svg+xml",
            },
            "wrist": {
                "topic": "/camera/wrist/image_raw",
                "label": "Right Arm Camera",
                "type": "rgb",
                "received": False,
                "stamp": None,
                "age_seconds": None,
                "status": "unavailable",
                "width": None,
                "height": None,
                "encoding": None,
                "image_bytes": None,
                "mime_type": "image/svg+xml",
            },
            "depth_down_rgb": {
                "topic": "/camera/depth_down/image_raw",
                "label": "Chassis Down RGB",
                "type": "rgb",
                "received": False,
                "stamp": None,
                "age_seconds": None,
                "status": "unavailable",
                "width": None,
                "height": None,
                "encoding": None,
                "image_bytes": None,
                "mime_type": "image/svg+xml",
            },
            "depth_down_depth": {
                "topic": "/camera/depth_down/depth/image_raw",
                "label": "Chassis Down Depth",
                "type": "depth",
                "received": False,
                "stamp": None,
                "age_seconds": None,
                "status": "unavailable",
                "width": None,
                "height": None,
                "encoding": None,
                "image_bytes": None,
                "mime_type": "image/svg+xml",
            },
            "depth_up_rgb": {
                "topic": "/camera/depth_up/image_raw",
                "label": "Chassis Up RGB",
                "type": "rgb",
                "received": False,
                "stamp": None,
                "age_seconds": None,
                "status": "unavailable",
                "width": None,
                "height": None,
                "encoding": None,
                "image_bytes": None,
                "mime_type": "image/svg+xml",
            },
            "depth_up_depth": {
                "topic": "/camera/depth_up/depth/image_raw",
                "label": "Chassis Up Depth",
                "type": "depth",
                "received": False,
                "stamp": None,
                "age_seconds": None,
                "status": "unavailable",
                "width": None,
                "height": None,
                "encoding": None,
                "image_bytes": None,
                "mime_type": "image/svg+xml",
            },
            "rear": {
                "topic": "/rear_camera/image_raw",
                "label": "Rear Docking RGB",
                "type": "rgb",
                "received": False,
                "stamp": None,
                "age_seconds": None,
                "status": "unavailable",
                "width": None,
                "height": None,
                "encoding": None,
                "image_bytes": None,
                "mime_type": "image/svg+xml",
            },
        }

        # Backwards compatibility attributes
        self.head_camera = self.cameras["head"]
        self.left_wrist_camera = self.cameras["left_wrist"]
        self.right_wrist_camera = self.cameras["wrist"]
        self.wrist_camera = self.cameras["wrist"]
        self.depth_down_rgb_camera = self.cameras["depth_down_rgb"]
        self.depth_down_depth_camera = self.cameras["depth_down_depth"]
        self.depth_up_rgb_camera = self.cameras["depth_up_rgb"]
        self.rear_camera = self.cameras["rear"]
        self.depth_up_depth_camera = self.cameras["depth_up_depth"]

        # Topic telemetry summaries
        self.scan = {
            "topic": "/scan",
            "received": False,
            "stamp": None,
            "age_seconds": None,
            "status": "unavailable",
            "frame_id": None,
            "angle_min": None,
            "angle_max": None,
            "angle_increment": None,
            "range_min": None,
            "range_max": None,
            "ranges_count": 0,
            "valid_count": 0,
            "closest_range": None,
            "farthest_range": None,
        }
        self.depth_down_points = {
            "topic": "/camera/depth_down/points",
            "received": False,
            "stamp": None,
            "age_seconds": None,
            "status": "unavailable",
            "frame_id": None,
            "width": None,
            "height": None,
            "points_count": 0,
            "point_step": None,
            "row_step": None,
            "is_dense": None,
            "data_bytes": 0,
        }
        self.depth_up_points = {
            "topic": "/camera/depth_up/points",
            "received": False,
            "stamp": None,
            "age_seconds": None,
            "status": "unavailable",
            "frame_id": None,
            "width": None,
            "height": None,
            "points_count": 0,
            "point_step": None,
            "row_step": None,
            "is_dense": None,
            "data_bytes": 0,
        }
        self.ultrasonic = {
            "topic": "/ultrasonic/range",
            "received": False,
            "stamp": None,
            "age_seconds": None,
            "status": "unavailable",
            "frame_id": None,
            "min_range": None,
            "max_range": None,
            "range": None,
            "field_of_view": None,
            "valid": False,
        }
        self.odom = {
            "topic": "/odom",
            "received": False,
            "stamp": None,
            "age_seconds": None,
            "status": "unavailable",
            "frame_id": None,
            "child_frame_id": None,
            "pose": {
                "x": None,
                "y": None,
                "z": None,
                "yaw_deg": None,
            },
            "twist": {
                "linear_x": None,
                "linear_y": None,
                "angular_z": None,
            },
        }
        self.nav2 = {
            # Lifecycle Health (queried from lifecycle nodes /amcl, /planner_server, /controller_server, /bt_navigator)
            "lifecycle_received": False,
            "lifecycle_stamp": None,
            "lifecycle_age_seconds": None,
            "lifecycle_status": "unavailable",
            "lifecycle_active": False,
            "lifecycle_nodes": {
                "amcl": {"id": 0, "label": "unknown", "stamp": None, "last_seen": None, "age_seconds": None},
                "planner_server": {"id": 0, "label": "unknown", "stamp": None, "last_seen": None, "age_seconds": None},
                "controller_server": {"id": 0, "label": "unknown", "stamp": None, "last_seen": None, "age_seconds": None},
                "bt_navigator": {"id": 0, "label": "unknown", "stamp": None, "last_seen": None, "age_seconds": None},
            },
            "stale_nodes": [],
            "missing_nodes": ["amcl", "bt_navigator", "controller_server", "planner_server"],
            "lifecycle_summary": "0/4 Active (missing: amcl, bt_navigator, controller_server, planner_server)",
            "lifecycle_details": "Lifecycle services not yet queried.",

            # Navigation Goal Execution (from /navigate_to_pose action status)
            "goal_received": False,
            "goal_stamp": None,
            "goal_age_seconds": None,
            "goal_active": False,
            "goal_execution_state": "UNKNOWN",
            "active_goals_count": 0,
            "goal_details": "No action status received yet.",

            # Aggregate / Standard Fields for Dashboard & Backward Compatibility
            "status": "unavailable",
            "navigation_state": "INACTIVE",
            "goal_status": None,
            "active": False,
            "received": False,
            "stamp": None,
            "age_seconds": None,
            "details": "Nav2 lifecycle services and action topics not yet received.",
        }

    def _calc_stamp_and_age(self, header_stamp: Optional[float] = None) -> Tuple[float, float]:
        now = time.time()
        msg_time = header_stamp if header_stamp is not None else now
        age = max(0.0, round(now - msg_time, 2))
        return msg_time, age

    def update_camera(self, camera_key: str, width: int, height: int, encoding: str,
                      image_bytes: Optional[bytes] = None, mime_type: str = "image/jpeg",
                      stamp: Optional[float] = None) -> None:
        with self.lock:
            resolved_key = CAMERA_KEY_ALIASES.get(camera_key, camera_key)
            target = self.cameras.get(resolved_key)
            if target is None:
                return
            now = time.time()
            target["received"] = True
            target["stamp"] = stamp if stamp is not None else now
            target["width"] = width
            target["height"] = height
            target["encoding"] = encoding
            if image_bytes is not None:
                target["image_bytes"] = image_bytes
                target["mime_type"] = mime_type

    def update_scan(self, angle_min: float, angle_max: float, angle_inc: float,
                    range_min: float, range_max: float, ranges: list,
                    frame_id: str = "laser_link", stamp: Optional[float] = None) -> None:
        with self.lock:
            now = time.time()
            self.scan["received"] = True
            self.scan["stamp"] = stamp if stamp is not None else now
            self.scan["frame_id"] = frame_id
            self.scan["angle_min"] = round(angle_min, 4)
            self.scan["angle_max"] = round(angle_max, 4)
            self.scan["angle_increment"] = round(angle_inc, 5)
            self.scan["range_min"] = round(range_min, 3)
            self.scan["range_max"] = round(range_max, 3)
            self.scan["ranges_count"] = len(ranges)

            valid = [r for r in ranges if math.isfinite(r) and range_min <= r <= range_max]
            self.scan["valid_count"] = len(valid)
            self.scan["closest_range"] = round(min(valid), 3) if valid else None
            self.scan["farthest_range"] = round(max(valid), 3) if valid else None

    def update_points(self, point_key: str, width: int, height: int,
                      point_step: int, row_step: int, is_dense: bool,
                      data_bytes: int, frame_id: str, stamp: Optional[float] = None) -> None:
        with self.lock:
            key_str = str(point_key).lower()
            target = self.depth_down_points if ("down" in key_str) else self.depth_up_points
            now = time.time()
            target["received"] = True
            target["stamp"] = stamp if stamp is not None else now
            target["frame_id"] = frame_id
            target["width"] = width
            target["height"] = height
            target["points_count"] = width * height
            target["point_step"] = point_step
            target["row_step"] = row_step
            target["is_dense"] = is_dense
            target["data_bytes"] = data_bytes

    def update_depth_points(self, point_key: str, width: int, height: int,
                            point_step: int, row_step: int, is_dense: bool,
                            data_bytes: int, frame_id: str, stamp: Optional[float] = None) -> None:
        """Update depth points telemetry (alias/canonical interface for pointcloud callbacks)."""
        self.update_points(
            point_key=point_key,
            width=width,
            height=height,
            point_step=point_step,
            row_step=row_step,
            is_dense=is_dense,
            data_bytes=data_bytes,
            frame_id=frame_id,
            stamp=stamp,
        )

    def update_ultrasonic(self, current_range: float, min_range: float, max_range: float,
                          field_of_view: float, frame_id: str = "ultrasonic_link",
                          stamp: Optional[float] = None) -> None:
        with self.lock:
            now = time.time()
            self.ultrasonic["received"] = True
            self.ultrasonic["stamp"] = stamp if stamp is not None else now
            self.ultrasonic["frame_id"] = frame_id
            self.ultrasonic["min_range"] = round(min_range, 3)
            self.ultrasonic["max_range"] = round(max_range, 3)
            is_valid = math.isfinite(current_range) and min_range <= current_range <= max_range
            self.ultrasonic["range"] = round(current_range, 3) if math.isfinite(current_range) else None
            self.ultrasonic["field_of_view"] = round(field_of_view, 4)
            self.ultrasonic["valid"] = is_valid

    def update_odom(self, x: float, y: float, z: float,
                    qx: float, qy: float, qz: float, qw: float,
                    vx: float, vy: float, wz: float,
                    frame_id: str = "odom", child_frame_id: str = "base_footprint",
                    stamp: Optional[float] = None) -> None:
        with self.lock:
            now = time.time()
            self.odom["received"] = True
            self.odom["stamp"] = stamp if stamp is not None else now
            self.odom["frame_id"] = frame_id
            self.odom["child_frame_id"] = child_frame_id

            # Calculate 2D yaw in degrees from quaternion
            siny_cosp = 2.0 * (qw * qz + qx * qy)
            cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
            yaw_rad = math.atan2(siny_cosp, cosy_cosp)
            yaw_deg = round(math.degrees(yaw_rad), 2)

            self.odom["pose"] = {
                "x": round(x, 3),
                "y": round(y, 3),
                "z": round(z, 3),
                "yaw_deg": yaw_deg,
            }
            self.odom["twist"] = {
                "linear_x": round(vx, 3),
                "linear_y": round(vy, 3),
                "angular_z": round(wz, 3),
            }

    def update_nav2_lifecycle(self, node_states: Dict[str, dict], stamp: Optional[float] = None) -> None:
        """Updates Nav2 stack readiness strictly from lifecycle node states (amcl, planner_server, controller_server, bt_navigator).
        
        node_states maps node_name to a dict with {'id': int, 'label': str, ...},
        where id == 3 or label.lower() == 'active' indicates lifecycle PRIMARY_STATE_ACTIVE.
        Stores per-node response timestamps (last_seen/stamp) and requires every required node to be
        fresh within the lifecycle threshold before aggregate lifecycle_active/OK.
        Exposes stale and missing node names.
        Never infers lifecycle health from action status.
        """
        with self.lock:
            now = time.time()
            self.nav2["lifecycle_received"] = True
            msg_stamp = stamp if stamp is not None else now
            self.nav2["lifecycle_stamp"] = msg_stamp
            self.nav2["received"] = True
            self.nav2["stamp"] = msg_stamp

            # Update per-node states with per-node timestamp
            for k, v in node_states.items():
                if k in self.nav2["lifecycle_nodes"] or k in ("amcl", "planner_server", "controller_server", "bt_navigator"):
                    node_stamp = v.get("last_seen")
                    if node_stamp is None:
                        node_stamp = v.get("stamp")
                    if node_stamp is None:
                        node_stamp = stamp if stamp is not None else now

                    self.nav2["lifecycle_nodes"][k] = {
                        "id": int(v.get("id", 0)),
                        "label": str(v.get("label", "unknown")),
                        "stamp": node_stamp,
                        "last_seen": node_stamp,
                        "age_seconds": max(0.0, round(now - node_stamp, 2)) if node_stamp is not None else None,
                    }

            required = ["amcl", "planner_server", "controller_server", "bt_navigator"]
            l_threshold = max(self.stale_timeout_s, 10.0)

            stale_nodes = []
            missing_nodes = []
            fresh_active_nodes = []
            inactive_nodes = []

            for n in required:
                info = self.nav2["lifecycle_nodes"].get(n)
                if not info or (info.get("last_seen") is None and info.get("stamp") is None):
                    missing_nodes.append(n)
                    continue
                node_time = info.get("last_seen") or info.get("stamp")
                node_age = max(0.0, round(now - node_time, 2))
                info["age_seconds"] = node_age
                is_active = (info.get("id") == 3 or str(info.get("label", "")).lower() == "active")
                if node_age > l_threshold:
                    stale_nodes.append(n)
                elif is_active:
                    fresh_active_nodes.append(n)
                else:
                    inactive_nodes.append(n)

            self.nav2["stale_nodes"] = sorted(stale_nodes)
            self.nav2["missing_nodes"] = sorted(missing_nodes)

            all_fresh_and_active = (len(fresh_active_nodes) == len(required))
            self.nav2["lifecycle_active"] = all_fresh_and_active

            if all_fresh_and_active:
                self.nav2["lifecycle_status"] = "ok"
                self.nav2["status"] = "ok"
                self.nav2["lifecycle_summary"] = f"4/4 Active ({', '.join(sorted(required))})"
                self.nav2["lifecycle_details"] = f"All {len(required)} core Nav2 lifecycle nodes active and fresh."
                if self.nav2.get("goal_active", False):
                    self.nav2["navigation_state"] = "NAVIGATING"
                else:
                    self.nav2["navigation_state"] = "IDLE"
                    if not self.nav2.get("goal_received", False):
                        self.nav2["goal_execution_state"] = "IDLE"
                        self.nav2["goal_status"] = "IDLE"
                        self.nav2["goal_details"] = "Idle (no action goal sent yet)."
                self.nav2["details"] = (
                    f"Nav2 lifecycle healthy ({self.nav2['lifecycle_summary']}). Goal state: {self.nav2['goal_execution_state']}."
                )
            else:
                if stale_nodes:
                    self.nav2["lifecycle_status"] = "stale"
                    self.nav2["status"] = "stale"
                    parts = [f"stale: {', '.join(sorted(stale_nodes))}"]
                    if missing_nodes:
                        parts.append(f"missing: {', '.join(sorted(missing_nodes))}")
                    if inactive_nodes:
                        parts.append(f"inactive: {', '.join(sorted(inactive_nodes))}")
                    self.nav2["lifecycle_summary"] = f"{len(fresh_active_nodes)}/4 Active ({'; '.join(parts)})"
                    self.nav2["lifecycle_details"] = f"Nav2 lifecycle nodes stale: {', '.join(sorted(stale_nodes))}"
                elif fresh_active_nodes or inactive_nodes:
                    self.nav2["lifecycle_status"] = "stale"
                    self.nav2["status"] = "stale"
                    parts = []
                    if missing_nodes:
                        parts.append(f"missing: {', '.join(sorted(missing_nodes))}")
                    if inactive_nodes:
                        parts.append(f"inactive: {', '.join(sorted(inactive_nodes))}")
                    suffix = f" ({'; '.join(parts)})" if parts else ""
                    self.nav2["lifecycle_summary"] = f"{len(fresh_active_nodes)}/4 Active{suffix}"
                    self.nav2["lifecycle_details"] = f"Nav2 stack transitioning: {self.nav2['lifecycle_summary']}"
                else:
                    self.nav2["lifecycle_status"] = "unavailable"
                    self.nav2["status"] = "unavailable"
                    self.nav2["lifecycle_summary"] = f"0/4 Active (missing: {', '.join(sorted(missing_nodes))})"
                    self.nav2["lifecycle_details"] = "Nav2 lifecycle nodes inactive or not found."

                if not self.nav2.get("goal_active", False):
                    if fresh_active_nodes or inactive_nodes:
                        self.nav2["navigation_state"] = "CONFIGURING"
                    else:
                        self.nav2["navigation_state"] = "INACTIVE"
                self.nav2["details"] = self.nav2["lifecycle_details"]

    def update_nav2_status(self, goal_status_list: list, stamp: Optional[float] = None) -> None:
        """Processes action_msgs/msg/GoalStatusArray status codes for navigation goal execution.
        
        Never infers lifecycle health from action status.
        """
        with self.lock:
            now = time.time()
            self.nav2["goal_received"] = True
            msg_stamp = stamp if stamp is not None else now
            self.nav2["goal_stamp"] = msg_stamp

            # Status codes in action_msgs:
            # 1: STATUS_ACCEPTED, 2: STATUS_EXECUTING, 3: STATUS_CANCELING,
            # 4: STATUS_SUCCEEDED, 5: STATUS_CANCELED, 6: STATUS_ABORTED
            status_map = {
                0: "UNKNOWN", 1: "ACCEPTED", 2: "EXECUTING",
                3: "CANCELING", 4: "SUCCEEDED", 5: "CANCELED", 6: "ABORTED"
            }
            active_goals = [g for g in goal_status_list if g in (1, 2, 3)]
            self.nav2["active_goals_count"] = len(active_goals)

            if active_goals:
                self.nav2["goal_active"] = True
                self.nav2["active"] = True
                self.nav2["goal_execution_state"] = status_map.get(active_goals[-1], "EXECUTING")
                self.nav2["goal_status"] = self.nav2["goal_execution_state"]
                self.nav2["goal_details"] = f"Executing active goal (state: {self.nav2['goal_execution_state']})"
                self.nav2["navigation_state"] = "NAVIGATING"
                self.nav2["details"] = self.nav2["goal_details"]
            elif goal_status_list:
                latest = goal_status_list[-1]
                self.nav2["goal_active"] = False
                self.nav2["active"] = False
                self.nav2["goal_execution_state"] = status_map.get(latest, "IDLE")
                self.nav2["goal_status"] = self.nav2["goal_execution_state"]
                self.nav2["goal_details"] = f"No active goal (last goal: {self.nav2['goal_execution_state']})"
                self.nav2["navigation_state"] = "IDLE"
                self.nav2["details"] = self.nav2["goal_details"]
            else:
                self.nav2["goal_active"] = False
                self.nav2["active"] = False
                self.nav2["goal_execution_state"] = "IDLE"
                self.nav2["goal_status"] = "IDLE"
                self.nav2["goal_details"] = "Action server reports zero goals."
                if self.nav2.get("lifecycle_active", False):
                    self.nav2["navigation_state"] = "IDLE"
                self.nav2["details"] = self.nav2["goal_details"]

    def get_telemetry_dict(self) -> Dict[str, Any]:
        """Generates a complete telemetry JSON snapshot with explicit staleness calculation."""
        with self.lock:
            now = time.time()

            def eval_status(entry: dict, timeout: Optional[float] = None) -> dict:
                out = dict(entry)
                threshold = timeout if timeout is not None else self.stale_timeout_s
                if not out["received"]:
                    out["status"] = "unavailable"
                    out["age_seconds"] = None
                else:
                    age = max(0.0, round(now - (out["stamp"] or now), 2))
                    out["age_seconds"] = age
                    out["status"] = "ok" if age <= threshold else "stale"
                return out

            scan_entry = eval_status(self.scan)
            dd_entry = eval_status(self.depth_down_points)
            du_entry = eval_status(self.depth_up_points)
            us_entry = eval_status(self.ultrasonic)
            odom_entry = eval_status(self.odom)

            # Evaluate Nav2 lifecycle health separately from goal execution
            nav2_out = dict(self.nav2)
            nav2_out["lifecycle_nodes"] = {k: dict(v) for k, v in self.nav2["lifecycle_nodes"].items()}

            required = ["amcl", "planner_server", "controller_server", "bt_navigator"]
            l_threshold = max(self.stale_timeout_s, 10.0)

            stale_nodes = []
            missing_nodes = []
            fresh_active_nodes = []
            inactive_nodes = []

            for n in required:
                n_info = nav2_out["lifecycle_nodes"].get(n)
                if not n_info or (n_info.get("last_seen") is None and n_info.get("stamp") is None):
                    if n_info:
                        n_info["age_seconds"] = None
                    missing_nodes.append(n)
                    continue
                node_time = n_info.get("last_seen") or n_info.get("stamp")
                node_age = max(0.0, round(now - node_time, 2))
                n_info["age_seconds"] = node_age
                is_active = (n_info.get("id") == 3 or str(n_info.get("label", "")).lower() == "active")
                if node_age > l_threshold:
                    stale_nodes.append(n)
                elif is_active:
                    fresh_active_nodes.append(n)
                else:
                    inactive_nodes.append(n)

            nav2_out["stale_nodes"] = sorted(stale_nodes)
            nav2_out["missing_nodes"] = sorted(missing_nodes)

            if not self.nav2["lifecycle_received"] or (len(missing_nodes) == len(required)):
                nav2_out["lifecycle_status"] = "unavailable"
                nav2_out["lifecycle_age_seconds"] = None
                nav2_out["status"] = "unavailable"
                nav2_out["age_seconds"] = None
                nav2_out["lifecycle_active"] = False
                nav2_out["lifecycle_summary"] = f"0/4 Active (missing: {', '.join(sorted(missing_nodes))})"
            else:
                l_age = max(0.0, round(now - (self.nav2["lifecycle_stamp"] or now), 2))
                nav2_out["lifecycle_age_seconds"] = l_age
                nav2_out["age_seconds"] = l_age

                all_fresh_and_active = (len(fresh_active_nodes) == len(required) and l_age <= l_threshold)
                nav2_out["lifecycle_active"] = all_fresh_and_active

                if all_fresh_and_active:
                    nav2_out["lifecycle_status"] = "ok"
                    nav2_out["status"] = "ok"
                    nav2_out["lifecycle_summary"] = f"4/4 Active ({', '.join(sorted(required))})"
                else:
                    if stale_nodes:
                        nav2_out["lifecycle_status"] = "stale"
                        nav2_out["status"] = "stale"
                        parts = [f"stale: {', '.join(sorted(stale_nodes))}"]
                        if missing_nodes:
                            parts.append(f"missing: {', '.join(sorted(missing_nodes))}")
                        if inactive_nodes:
                            parts.append(f"inactive: {', '.join(sorted(inactive_nodes))}")
                        nav2_out["lifecycle_summary"] = f"{len(fresh_active_nodes)}/4 Active ({'; '.join(parts)})"
                        nav2_out["lifecycle_details"] = f"Nav2 lifecycle nodes stale: {', '.join(sorted(stale_nodes))}"
                        nav2_out["details"] = nav2_out["lifecycle_details"]
                    elif fresh_active_nodes or inactive_nodes:
                        nav2_out["lifecycle_status"] = "stale"
                        nav2_out["status"] = "stale"
                        parts = []
                        if missing_nodes:
                            parts.append(f"missing: {', '.join(sorted(missing_nodes))}")
                        if inactive_nodes:
                            parts.append(f"inactive: {', '.join(sorted(inactive_nodes))}")
                        suffix = f" ({'; '.join(parts)})" if parts else ""
                        nav2_out["lifecycle_summary"] = f"{len(fresh_active_nodes)}/4 Active{suffix}"
                        nav2_out["lifecycle_details"] = f"Nav2 stack transitioning: {nav2_out['lifecycle_summary']}"
                        nav2_out["details"] = nav2_out["lifecycle_details"]
                    else:
                        nav2_out["lifecycle_status"] = "unavailable" if l_age > l_threshold else "stale"
                        nav2_out["status"] = nav2_out["lifecycle_status"]

            # Goal execution age
            if not self.nav2["goal_received"]:
                nav2_out["goal_age_seconds"] = None
            else:
                g_age = max(0.0, round(now - (self.nav2["goal_stamp"] or now), 2))
                nav2_out["goal_age_seconds"] = g_age
            nav2_entry = nav2_out

            # Clean copy of all 6 cameras without raw image bytes
            cameras_meta: Dict[str, dict] = {}
            for k, cam_data in self.cameras.items():
                c_meta = eval_status(cam_data)
                c_meta.pop("image_bytes", None)
                cameras_meta[k] = c_meta

            return {
                "system": {
                    "timestamp": round(now, 3),
                    "uptime_seconds": round(now - self.start_time, 1),
                    "stale_threshold_seconds": self.stale_timeout_s,
                    "ros2_available": HAS_ROS2,
                },
                "cameras": cameras_meta,
                "sensors": {
                    "scan": scan_entry,
                    "depth_down_points": dd_entry,
                    "depth_up_points": du_entry,
                    "ultrasonic": us_entry,
                    "odom": odom_entry,
                },
                "nav2": nav2_entry,
            }

    def get_camera_image_and_type(self, camera_key: str) -> Tuple[bytes, str]:
        """Returns the latest image bytes and MIME type, or generates an explicit placeholder SVG."""
        with self.lock:
            now = time.time()
            resolved_key = CAMERA_KEY_ALIASES.get(camera_key, camera_key)
            target = self.cameras.get(resolved_key)
            if target is None:
                return generate_camera_placeholder_svg(camera_key.upper(), "unavailable", "Unknown camera key"), "image/svg+xml"

            name = target.get("label", camera_key.upper())
            if not target["received"]:
                return generate_camera_placeholder_svg(name, "unavailable", "Topic not yet published"), "image/svg+xml"

            age = max(0.0, round(now - (target["stamp"] or now), 2))
            if age > self.stale_timeout_s:
                return generate_camera_placeholder_svg(name, "stale", f"Last frame received {age}s ago"), "image/svg+xml"

            if target["image_bytes"] is not None:
                return target["image_bytes"], target["mime_type"]

            return generate_camera_placeholder_svg(name, "unavailable", "Image payload decoding pending"), "image/svg+xml"


# ------------------------------------------------------------------------------
# Built-in Lightweight HTML Dashboard Page
# ------------------------------------------------------------------------------
HTML_DASHBOARD_TEMPLATE = """<!DOCTYPE html>
<html lang="en">
<head>
  <meta charset="UTF-8">
  <meta name="viewport" content="width=device-width, initial-scale=1.0">
  <title>S01 Simulation Local Dashboard</title>
  <style>
    :root {
      --bg: #0f172a;
      --card-bg: #1e293b;
      --border: #334155;
      --text: #f8fafc;
      --text-muted: #94a3b8;
      --primary: #38bdf8;
      --ok: #22c55e;
      --stale: #f59e0b;
      --unavailable: #ef4444;
    }
    * { box-sizing: border-box; margin: 0; padding: 0; }
    body {
      font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, sans-serif;
      background: var(--bg);
      color: var(--text);
      padding: 1.5rem;
      line-height: 1.5;
    }
    header {
      display: flex;
      justify-content: space-between;
      align-items: center;
      margin-bottom: 1.5rem;
      padding-bottom: 1rem;
      border-bottom: 1px solid var(--border);
    }
    h1 { font-size: 1.5rem; font-weight: 700; color: var(--primary); }
    .badge {
      font-size: 0.75rem;
      font-weight: 700;
      padding: 0.25rem 0.6rem;
      border-radius: 9999px;
      text-transform: uppercase;
      letter-spacing: 0.05em;
    }
    .badge-ok { background: rgba(34, 197, 94, 0.2); color: var(--ok); border: 1px solid var(--ok); }
    .badge-stale { background: rgba(245, 158, 11, 0.2); color: var(--stale); border: 1px solid var(--stale); }
    .badge-unavailable { background: rgba(239, 68, 68, 0.2); color: var(--unavailable); border: 1px solid var(--unavailable); }

    .grid-cameras {
      display: grid;
      grid-template-columns: repeat(auto-fit, minmax(400px, 1fr));
      gap: 1.25rem;
      margin-bottom: 1.5rem;
    }
    .grid-3 {
      display: grid;
      grid-template-columns: repeat(auto-fit, minmax(300px, 1fr));
      gap: 1.25rem;
    }
    .card {
      background: var(--card-bg);
      border: 1px solid var(--border);
      border-radius: 0.75rem;
      overflow: hidden;
      display: flex;
      flex-direction: column;
    }
    .card-header {
      padding: 0.85rem 1.15rem;
      border-bottom: 1px solid var(--border);
      display: flex;
      justify-content: space-between;
      align-items: center;
      font-weight: 600;
      font-size: 0.95rem;
    }
    .card-body { padding: 1.15rem; flex: 1; }
    .camera-frame-container {
      position: relative;
      background: #000;
      aspect-ratio: 16 / 9;
      display: flex;
      align-items: center;
      justify-content: center;
    }
    .camera-frame-container img {
      width: 100%;
      height: 100%;
      object-fit: cover;
    }
    .camera-meta {
      padding: 0.6rem 1rem;
      font-size: 0.8rem;
      color: var(--text-muted);
      display: flex;
      justify-content: space-between;
      background: #111827;
      border-top: 1px solid var(--border);
    }
    .stat-row {
      display: flex;
      justify-content: space-between;
      padding: 0.4rem 0;
      border-bottom: 1px dashed rgba(255,255,255,0.08);
      font-size: 0.875rem;
    }
    .stat-row:last-child { border-bottom: none; }
    .stat-label { color: var(--text-muted); }
    .stat-value { font-weight: 600; font-family: monospace; }
    .notice {
      background: rgba(56, 189, 248, 0.1);
      border-left: 4px solid var(--primary);
      padding: 0.75rem 1rem;
      margin-top: 1.5rem;
      border-radius: 0.35rem;
      font-size: 0.825rem;
      color: var(--text-muted);
    }
  </style>
</head>
<body>
  <header>
    <div>
      <h1>S01 Robot Simulation Monitor</h1>
      <span style="font-size: 0.85rem; color: var(--text-muted);">Real-time Telemetry & Confirmed Live 640x360 Camera Feeds</span>
    </div>
    <div style="display: flex; gap: 0.75rem; align-items: center;">
      <span id="ros2-indicator" class="badge badge-unavailable">ROS 2 Disconnected</span>
      <span id="refresh-time" style="font-size: 0.8rem; color: var(--text-muted);">--:--:--</span>
    </div>
  </header>

  <!-- Cameras: All 6 confirmed simulation feeds at 640x360 -->
  <section class="grid-cameras">
    <!-- 1. Head Camera -->
    <div class="card">
      <div class="card-header">
        <span>Head Camera (/camera/head/image_raw)</span>
        <span id="badge-head" class="badge badge-unavailable">UNAVAILABLE</span>
      </div>
      <div class="camera-frame-container">
        <img id="img-head" src="/image/head" alt="Head Camera View">
      </div>
      <div class="camera-meta">
        <span id="meta-head-res">Resolution: --</span>
        <span id="meta-head-age">Age: --</span>
      </div>
    </div>

    <!-- 2. Left Arm Camera -->
    <div class="card">
      <div class="card-header">
        <span>Left Arm Camera (/camera/left_wrist/image_raw)</span>
        <span id="badge-left_wrist" class="badge badge-unavailable">UNAVAILABLE</span>
      </div>
      <div class="camera-frame-container">
        <img id="img-left_wrist" src="/image/left_wrist" alt="Left Arm Camera View">
      </div>
      <div class="camera-meta">
        <span id="meta-left_wrist-res">Resolution: --</span>
        <span id="meta-left_wrist-age">Age: --</span>
      </div>
    </div>

    <!-- 3. Right Arm Camera -->
    <div class="card">
      <div class="card-header">
        <span>Right Arm Camera (/camera/wrist/image_raw)</span>
        <span id="badge-wrist" class="badge badge-unavailable">UNAVAILABLE</span>
      </div>
      <div class="camera-frame-container">
        <img id="img-wrist" src="/image/wrist" alt="Right Arm Camera View">
      </div>
      <div class="camera-meta">
        <span id="meta-wrist-res">Resolution: --</span>
        <span id="meta-wrist-age">Age: --</span>
      </div>
    </div>

    <!-- 3. Chassis Down RGB -->
    <div class="card">
      <div class="card-header">
        <span>Chassis Down RGB (/camera/depth_down/image_raw)</span>
        <span id="badge-depth_down_rgb" class="badge badge-unavailable">UNAVAILABLE</span>
      </div>
      <div class="camera-frame-container">
        <img id="img-depth_down_rgb" src="/image/depth_down_rgb" alt="Chassis Down RGB View">
      </div>
      <div class="camera-meta">
        <span id="meta-depth_down_rgb-res">Resolution: --</span>
        <span id="meta-depth_down_rgb-age">Age: --</span>
      </div>
    </div>

    <!-- 4. Chassis Down Depth (Grayscale) -->
    <div class="card">
      <div class="card-header">
        <span>Chassis Down Depth (/camera/depth_down/depth/image_raw)</span>
        <span id="badge-depth_down_depth" class="badge badge-unavailable">UNAVAILABLE</span>
      </div>
      <div class="camera-frame-container">
        <img id="img-depth_down_depth" src="/image/depth_down_depth" alt="Chassis Down Depth View">
      </div>
      <div class="camera-meta">
        <span id="meta-depth_down_depth-res">Resolution: --</span>
        <span id="meta-depth_down_depth-age">Age: --</span>
      </div>
    </div>

    <!-- 5. Chassis Up RGB -->
    <div class="card">
      <div class="card-header">
        <span>Chassis Up RGB (/camera/depth_up/image_raw)</span>
        <span id="badge-depth_up_rgb" class="badge badge-unavailable">UNAVAILABLE</span>
      </div>
      <div class="camera-frame-container">
        <img id="img-depth_up_rgb" src="/image/depth_up_rgb" alt="Chassis Up RGB View">
      </div>
      <div class="camera-meta">
        <span id="meta-depth_up_rgb-res">Resolution: --</span>
        <span id="meta-depth_up_rgb-age">Age: --</span>
      </div>
    </div>

    <!-- 6. Chassis Up Depth (Grayscale) -->
    <div class="card">
      <div class="card-header">
        <span>Chassis Up Depth (/camera/depth_up/depth/image_raw)</span>
        <span id="badge-depth_up_depth" class="badge badge-unavailable">UNAVAILABLE</span>
      </div>
      <div class="camera-frame-container">
        <img id="img-depth_up_depth" src="/image/depth_up_depth" alt="Chassis Up Depth View">
      </div>
      <div class="camera-meta">
        <span id="meta-depth_up_depth-res">Resolution: --</span>
        <span id="meta-depth_up_depth-age">Age: --</span>
      </div>
    </div>

    <!-- 7. Rear Docking RGB -->
    <div class="card">
      <div class="card-header">
        <span>Rear Docking RGB (/rear_camera/image_raw)</span>
        <span id="badge-rear" class="badge badge-unavailable">UNAVAILABLE</span>
      </div>
      <div class="camera-frame-container">
        <img id="img-rear" src="/image/rear" alt="Rear Docking RGB View">
      </div>
      <div class="camera-meta">
        <span id="meta-rear-res">Resolution: --</span>
        <span id="meta-rear-age">Age: --</span>
      </div>
    </div>
  </section>

  <!-- Telemetry Cards -->
  <section class="grid-3">
    <!-- Odometry -->
    <div class="card">
      <div class="card-header">
        <span>Odometry (/odom)</span>
        <span id="badge-odom" class="badge badge-unavailable">UNAVAILABLE</span>
      </div>
      <div class="card-body">
        <div class="stat-row"><span class="stat-label">Position X, Y, Z:</span><span class="stat-value" id="val-odom-pos">--</span></div>
        <div class="stat-row"><span class="stat-label">Yaw Angle:</span><span class="stat-value" id="val-odom-yaw">--</span></div>
        <div class="stat-row"><span class="stat-label">Linear Speed (vx):</span><span class="stat-value" id="val-odom-vx">--</span></div>
        <div class="stat-row"><span class="stat-label">Angular Speed (wz):</span><span class="stat-value" id="val-odom-wz">--</span></div>
        <div class="stat-row"><span class="stat-label">Frame ID:</span><span class="stat-value" id="val-odom-frame">--</span></div>
      </div>
    </div>

    <!-- LiDAR -->
    <div class="card">
      <div class="card-header">
        <span>2D LiDAR (/scan)</span>
        <span id="badge-scan" class="badge badge-unavailable">UNAVAILABLE</span>
      </div>
      <div class="card-body">
        <div class="stat-row"><span class="stat-label">Total Beams:</span><span class="stat-value" id="val-scan-beams">--</span></div>
        <div class="stat-row"><span class="stat-label">Valid Readings:</span><span class="stat-value" id="val-scan-valid">--</span></div>
        <div class="stat-row"><span class="stat-label">Closest Obstacle:</span><span class="stat-value" id="val-scan-closest">--</span></div>
        <div class="stat-row"><span class="stat-label">Range Limits:</span><span class="stat-value" id="val-scan-limits">--</span></div>
        <div class="stat-row"><span class="stat-label">Age:</span><span class="stat-value" id="val-scan-age">--</span></div>
      </div>
    </div>

    <!-- Ultrasonic -->
    <div class="card">
      <div class="card-header">
        <span>Ultrasonic (/ultrasonic/range)</span>
        <span id="badge-ultrasonic" class="badge badge-unavailable">UNAVAILABLE</span>
      </div>
      <div class="card-body">
        <div class="stat-row"><span class="stat-label">Distance:</span><span class="stat-value" id="val-us-dist">--</span></div>
        <div class="stat-row"><span class="stat-label">Valid Target:</span><span class="stat-value" id="val-us-valid">--</span></div>
        <div class="stat-row"><span class="stat-label">Min / Max Range:</span><span class="stat-value" id="val-us-limits">--</span></div>
        <div class="stat-row"><span class="stat-label">Field of View:</span><span class="stat-value" id="val-us-fov">--</span></div>
        <div class="stat-row"><span class="stat-label">Age:</span><span class="stat-value" id="val-us-age">--</span></div>
      </div>
    </div>

    <!-- Depth Points Down -->
    <div class="card">
      <div class="card-header">
        <span>Depth Points Down</span>
        <span id="badge-depth-down" class="badge badge-unavailable">UNAVAILABLE</span>
      </div>
      <div class="card-body">
        <div class="stat-row"><span class="stat-label">Topic:</span><span class="stat-value">/camera/depth_down/points</span></div>
        <div class="stat-row"><span class="stat-label">Point Count:</span><span class="stat-value" id="val-dd-pts">--</span></div>
        <div class="stat-row"><span class="stat-label">Resolution (W x H):</span><span class="stat-value" id="val-dd-res">--</span></div>
        <div class="stat-row"><span class="stat-label">Payload Size:</span><span class="stat-value" id="val-dd-size">--</span></div>
        <div class="stat-row"><span class="stat-label">Age:</span><span class="stat-value" id="val-dd-age">--</span></div>
      </div>
    </div>

    <!-- Depth Points Up -->
    <div class="card">
      <div class="card-header">
        <span>Depth Points Up</span>
        <span id="badge-depth-up" class="badge badge-unavailable">UNAVAILABLE</span>
      </div>
      <div class="card-body">
        <div class="stat-row"><span class="stat-label">Topic:</span><span class="stat-value">/camera/depth_up/points</span></div>
        <div class="stat-row"><span class="stat-label">Point Count:</span><span class="stat-value" id="val-du-pts">--</span></div>
        <div class="stat-row"><span class="stat-label">Resolution (W x H):</span><span class="stat-value" id="val-du-res">--</span></div>
        <div class="stat-row"><span class="stat-label">Payload Size:</span><span class="stat-value" id="val-du-size">--</span></div>
        <div class="stat-row"><span class="stat-label">Age:</span><span class="stat-value" id="val-du-age">--</span></div>
      </div>
    </div>

    <!-- Nav2 Status -->
    <div class="card">
      <div class="card-header">
        <span>Nav2 Stack Status</span>
        <span id="badge-nav2" class="badge badge-unavailable">UNAVAILABLE</span>
      </div>
      <div class="card-body">
        <div class="stat-row"><span class="stat-label">Lifecycle Health:</span><span class="stat-value" id="val-nav2-lifecycle-health">--</span></div>
        <div class="stat-row"><span class="stat-label">Lifecycle Nodes:</span><span class="stat-value" id="val-nav2-lifecycle-nodes">--</span></div>
        <div class="stat-row"><span class="stat-label">Stale Nodes:</span><span class="stat-value" id="val-nav2-stale-nodes">None</span></div>
        <div class="stat-row"><span class="stat-label">Navigation State:</span><span class="stat-value" id="val-nav2-state">--</span></div>
        <div class="stat-row"><span class="stat-label">Goal Execution:</span><span class="stat-value" id="val-nav2-goal">--</span></div>
        <div class="stat-row"><span class="stat-label">Active Goals:</span><span class="stat-value" id="val-nav2-active">--</span></div>
        <div class="stat-row"><span class="stat-label">Details:</span><span class="stat-value" id="val-nav2-details">--</span></div>
        <div class="stat-row"><span class="stat-label">Lifecycle Age:</span><span class="stat-value" id="val-nav2-age">--</span></div>
      </div>
    </div>
  </section>

  <div class="notice">
    <strong>Runtime Notice:</strong> Live camera streams and telemetry values require active ROS 2 runtime messages published inside the Humble simulation or container. When topics have not been published or exceed timeout, items strictly display <code>UNAVAILABLE</code> or <code>STALE</code>. No synthetic telemetry is invented.
  </div>

  <script>
    function updateBadge(id, status) {
      const el = document.getElementById(id);
      if (!el) return;
      el.className = 'badge badge-' + status;
      el.textContent = status.toUpperCase();
    }

    function refreshTelemetry() {
      fetch('/api/telemetry')
        .then(r => r.json())
        .then(data => {
          document.getElementById('refresh-time').textContent = new Date().toLocaleTimeString();

          const ros2Ind = document.getElementById('ros2-indicator');
          if (data.system.ros2_available) {
            const streams = [...Object.values(data.cameras), ...Object.values(data.sensors)];
            const fresh = streams.filter(stream => stream.status === 'ok').length;
            ros2Ind.className = 'badge badge-' + (fresh === streams.length ? 'ok' : 'stale');
            ros2Ind.textContent = `ROS 2 · Live streams ${fresh}/${streams.length}`;
          } else {
            ros2Ind.className = 'badge badge-stale';
            ros2Ind.textContent = 'ROS 2 Offline (Standalone Test)';
          }

          // Cameras: All confirmed simulation feeds
          const cameraKeys = ['head', 'left_wrist', 'wrist', 'depth_down_rgb', 'depth_down_depth', 'depth_up_rgb', 'depth_up_depth', 'rear'];
          cameraKeys.forEach(key => {
            const cam = data.cameras[key];
            if (!cam) return;
            updateBadge('badge-' + key, cam.status);
            const resEl = document.getElementById('meta-' + key + '-res');
            if (resEl) resEl.textContent = cam.width ? (cam.width + 'x' + cam.height) : '--';
            const ageEl = document.getElementById('meta-' + key + '-age');
            if (ageEl) ageEl.textContent = cam.age_seconds !== null ? (cam.age_seconds + 's ago') : 'Never';
            if (cam.status === 'ok') {
              const imgEl = document.getElementById('img-' + key);
              if (imgEl) imgEl.src = '/image/' + key + '?t=' + Date.now();
            }
          });

          // Odometry
          const odom = data.sensors.odom;
          updateBadge('badge-odom', odom.status);
          if (odom.received && odom.pose.x !== null) {
            document.getElementById('val-odom-pos').textContent = `X=${odom.pose.x} Y=${odom.pose.y} Z=${odom.pose.z}`;
            document.getElementById('val-odom-yaw').textContent = `${odom.pose.yaw_deg}°`;
            document.getElementById('val-odom-vx').textContent = `${odom.twist.linear_x} m/s`;
            document.getElementById('val-odom-wz').textContent = `${odom.twist.angular_z} rad/s`;
            document.getElementById('val-odom-frame').textContent = `${odom.frame_id} -> ${odom.child_frame_id}`;
          } else {
            document.getElementById('val-odom-pos').textContent = 'UNAVAILABLE';
            document.getElementById('val-odom-yaw').textContent = '--';
            document.getElementById('val-odom-vx').textContent = '--';
            document.getElementById('val-odom-wz').textContent = '--';
            document.getElementById('val-odom-frame').textContent = '--';
          }

          // Scan
          const scan = data.sensors.scan;
          updateBadge('badge-scan', scan.status);
          if (scan.received) {
            document.getElementById('val-scan-beams').textContent = scan.ranges_count;
            document.getElementById('val-scan-valid').textContent = scan.valid_count;
            document.getElementById('val-scan-closest').textContent = scan.closest_range !== null ? `${scan.closest_range} m` : 'None in range';
            document.getElementById('val-scan-limits').textContent = `[${scan.range_min}, ${scan.range_max}] m`;
            document.getElementById('val-scan-age').textContent = scan.age_seconds !== null ? `${scan.age_seconds}s` : '--';
          } else {
            document.getElementById('val-scan-beams').textContent = '0';
            document.getElementById('val-scan-valid').textContent = '0';
            document.getElementById('val-scan-closest').textContent = '--';
            document.getElementById('val-scan-limits').textContent = '--';
            document.getElementById('val-scan-age').textContent = 'Never';
          }

          // Ultrasonic
          const us = data.sensors.ultrasonic;
          updateBadge('badge-ultrasonic', us.status);
          if (us.received) {
            document.getElementById('val-us-dist').textContent = us.range !== null ? `${us.range} m` : 'Out of range';
            document.getElementById('val-us-valid').textContent = us.valid ? 'YES' : 'OUT_OF_BOUNDS';
            document.getElementById('val-us-limits').textContent = `[${us.min_range}, ${us.max_range}] m`;
            document.getElementById('val-us-fov').textContent = `${us.field_of_view} rad`;
            document.getElementById('val-us-age').textContent = us.age_seconds !== null ? `${us.age_seconds}s` : '--';
          } else {
            document.getElementById('val-us-dist').textContent = '--';
            document.getElementById('val-us-valid').textContent = '--';
            document.getElementById('val-us-limits').textContent = '--';
            document.getElementById('val-us-fov').textContent = '--';
            document.getElementById('val-us-age').textContent = 'Never';
          }

          // Depth Points Down
          const dd = data.sensors.depth_down_points;
          updateBadge('badge-depth-down', dd.status);
          document.getElementById('val-dd-pts').textContent = dd.received ? dd.points_count.toLocaleString() : '--';
          document.getElementById('val-dd-res').textContent = dd.received ? `${dd.width} x ${dd.height}` : '--';
          document.getElementById('val-dd-size').textContent = dd.received ? `${(dd.data_bytes / 1024).toFixed(1)} KB` : '--';
          document.getElementById('val-dd-age').textContent = dd.age_seconds !== null ? `${dd.age_seconds}s` : 'Never';

          // Depth Points Up
          const du = data.sensors.depth_up_points;
          updateBadge('badge-depth-up', du.status);
          document.getElementById('val-du-pts').textContent = du.received ? du.points_count.toLocaleString() : '--';
          document.getElementById('val-du-res').textContent = du.received ? `${du.width} x ${du.height}` : '--';
          document.getElementById('val-du-size').textContent = du.received ? `${(du.data_bytes / 1024).toFixed(1)} KB` : '--';
          document.getElementById('val-du-age').textContent = du.age_seconds !== null ? `${du.age_seconds}s` : 'Never';

          // Nav2
          const nav2 = data.nav2;
          updateBadge('badge-nav2', nav2.status);
          const lHealthEl = document.getElementById('val-nav2-lifecycle-health');
          if (lHealthEl) lHealthEl.textContent = (nav2.lifecycle_status || nav2.status || 'UNAVAILABLE').toUpperCase();
          const lNodesEl = document.getElementById('val-nav2-lifecycle-nodes');
          if (lNodesEl) lNodesEl.textContent = nav2.lifecycle_summary || '--';
          const staleEl = document.getElementById('val-nav2-stale-nodes');
          if (staleEl) {
            staleEl.textContent = (nav2.stale_nodes && nav2.stale_nodes.length > 0) ? nav2.stale_nodes.join(', ') : 'None';
          }
          document.getElementById('val-nav2-state').textContent = nav2.navigation_state;
          document.getElementById('val-nav2-goal').textContent = nav2.goal_execution_state || nav2.goal_status || 'IDLE';
          document.getElementById('val-nav2-active').textContent = nav2.active_goals_count;
          document.getElementById('val-nav2-details').textContent = nav2.details;
          document.getElementById('val-nav2-age').textContent = nav2.lifecycle_age_seconds !== null ? `${nav2.lifecycle_age_seconds}s` : (nav2.age_seconds !== null ? `${nav2.age_seconds}s` : 'Never');

          // Refresh camera images periodically (every 1s if ok)
          if (head && head.status === 'ok') {
            document.getElementById('img-head').src = '/image/head?t=' + Date.now();
          }
          const leftWrist = data.cameras && data.cameras.left_wrist;
          if (leftWrist && leftWrist.status === 'ok') {
            document.getElementById('img-left_wrist').src = '/image/left_wrist?t=' + Date.now();
          }
          if (wrist && wrist.status === 'ok') {
            document.getElementById('img-wrist').src = '/image/wrist?t=' + Date.now();
          }
        })
        .catch(err => {
          console.warn('Telemetry fetch error:', err);
        });
    }

    setInterval(refreshTelemetry, 800);
    refreshTelemetry();
  </script>
</body>
</html>
"""


# ------------------------------------------------------------------------------
# HTTP Request Handler & Server
# ------------------------------------------------------------------------------
class ThreadedHTTPServer(ThreadingMixIn, HTTPServer):
    daemon_threads = True
    allow_reuse_address = True


def make_dashboard_handler(telemetry_store: TelemetryStore):
    """Creates a BaseHTTPRequestHandler class bound to the given TelemetryStore."""

    class DashboardHandler(BaseHTTPRequestHandler):
        def log_message(self, format: str, *args: Any) -> None:
            # Suppress normal polling access logs to prevent console spam
            pass

        def do_GET(self) -> None:
            path = self.path.split("?")[0]

            if path in ("/", "/index.html"):
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Cache-Control", "no-cache, no-store, must-revalidate")
                self.end_headers()
                self.wfile.write(HTML_DASHBOARD_TEMPLATE.encode("utf-8"))

            elif path == "/api/telemetry":
                data = telemetry_store.get_telemetry_dict()
                body = json.dumps(data, indent=2).encode("utf-8")
                self.send_response(200)
                self.send_header("Content-Type", "application/json")
                self.send_header("Cache-Control", "no-cache, no-store, must-revalidate")
                self.end_headers()
                self.wfile.write(body)

            elif path.startswith("/image/") or path.startswith("/stream/"):
                prefix = "/image/" if path.startswith("/image/") else "/stream/"
                cam_query = path[len(prefix):]
                raw_key = cam_query.split("?")[0]
                cam_key = CAMERA_KEY_ALIASES.get(raw_key, raw_key)
                if cam_key in telemetry_store.cameras:
                    img_bytes, mime_type = telemetry_store.get_camera_image_and_type(cam_key)
                    self.send_response(200)
                    self.send_header("Content-Type", mime_type)
                    self.send_header("Cache-Control", "no-cache, no-store, must-revalidate")
                    self.end_headers()
                    self.wfile.write(img_bytes)
                else:
                    self.send_response(404)
                    self.send_header("Content-Type", "application/json")
                    self.end_headers()
                    self.wfile.write(json.dumps({"error": "Not Found", "path": path}).encode("utf-8"))

            else:
                self.send_response(404)
                self.send_header("Content-Type", "application/json")
                self.end_headers()
                self.wfile.write(json.dumps({"error": "Not Found", "path": path}).encode("utf-8"))

    return DashboardHandler


class DashboardServer:
    """Wrapper managing the background HTTP server."""

    def __init__(self, telemetry_store: TelemetryStore, host: str = "0.0.0.0", port: int = 8080):
        self.telemetry_store = telemetry_store
        self.host = host
        self.port = port
        handler_cls = make_dashboard_handler(telemetry_store)
        self.httpd = ThreadedHTTPServer((host, port), handler_cls)
        # Store actual port (useful if port 0 was passed for ephemeral port in tests)
        self.port = self.httpd.server_address[1]
        self.thread = threading.Thread(target=self.httpd.serve_forever, daemon=True)

    def start(self) -> None:
        self.thread.start()

    def stop(self) -> None:
        if self.thread.is_alive():
            self.httpd.shutdown()
        self.httpd.server_close()


# ------------------------------------------------------------------------------
# ROS 2 Node Integration (Active in Humble runtime)
# ------------------------------------------------------------------------------
class BrowserDashboardNode(Node):
    """ROS 2 node subscribing to simulation topics and updating the TelemetryStore."""

    def __init__(self, host: str = "0.0.0.0", port: int = 8080, stale_timeout_s: float = 3.0, start_server: bool = True):
        super().__init__("browser_dashboard")
        if HAS_ROS2:
            self.declare_parameter("host", host)
            self.declare_parameter("port", port)
            self.declare_parameter("stale_timeout_s", stale_timeout_s)
            host = str(self.get_parameter("host").value)
            port = int(self.get_parameter("port").value)
            stale_timeout = float(self.get_parameter("stale_timeout_s").value)
        else:
            stale_timeout = float(stale_timeout_s)

        self.telemetry_store = TelemetryStore(stale_timeout_s=stale_timeout)
        # In containerized environments, the dashboard HTTP server binds to 0.0.0.0 by default
        # so Docker port forwarding / DNAT (-p host:container) can reach the service inside.
        # Host-level security is enforced at the container runtime boundary (e.g. run.sh BIND_ADDR).
        self.server = None
        if start_server:
            self.server = DashboardServer(self.telemetry_store, host=host, port=port)
            self.server.start()

        if HAS_ROS2 and hasattr(self, "get_logger") and self.server is not None:
            self.get_logger().info(
                f"S01 Simulation Dashboard online at http://{host}:{self.server.port}/"
            )

        if HAS_ROS2:
            # Best-effort sensor QoS
            sensor_qos = QoSProfile(
                reliability=QoSReliabilityPolicy.BEST_EFFORT,
                history=QoSHistoryPolicy.KEEP_LAST,
                depth=5
            )

            # Head Camera
            self.sub_head = self.create_subscription(
                Image, "/camera/head/image_raw", self._on_head_image, sensor_qos
            )
            # Left Arm Camera
            self.sub_left_wrist = self.create_subscription(
                Image, "/camera/left_wrist/image_raw", self._on_left_wrist_image, sensor_qos
            )
            # Right Arm Camera (/camera/wrist/image_raw canonical, /camera/right_wrist/image_raw alias)
            self.sub_wrist = self.create_subscription(
                Image, "/camera/wrist/image_raw", self._on_wrist_image, sensor_qos
            )
            self.sub_right_wrist = self.create_subscription(
                Image, "/camera/right_wrist/image_raw", self._on_wrist_image, sensor_qos
            )
            # Depth Down RGB Camera
            self.sub_dd_rgb = self.create_subscription(
                Image, "/camera/depth_down/image_raw", self._on_depth_down_rgb, sensor_qos
            )
            # Depth Down Depth Camera
            self.sub_dd_depth = self.create_subscription(
                Image, "/camera/depth_down/depth/image_raw", self._on_depth_down_depth, sensor_qos
            )
            # Depth Up RGB Camera
            self.sub_du_rgb = self.create_subscription(
                Image, "/camera/depth_up/image_raw", self._on_depth_up_rgb, sensor_qos
            )
            # Depth Up Depth Camera
            self.sub_du_depth = self.create_subscription(
                Image, "/camera/depth_up/depth/image_raw", self._on_depth_up_depth, sensor_qos
            )
            # Rear Docking RGB Camera
            self.sub_rear = self.create_subscription(
                Image, "/rear_camera/image_raw", self._on_rear_image, sensor_qos
            )
            # 2D LiDAR
            self.sub_scan = self.create_subscription(
                LaserScan, "/scan", self._on_scan, sensor_qos
            )
            # Depth Down PointCloud2
            self.sub_dd = self.create_subscription(
                PointCloud2, "/camera/depth_down/points", self._on_depth_down, sensor_qos
            )
            # Depth Up PointCloud2
            self.sub_du = self.create_subscription(
                PointCloud2, "/camera/depth_up/points", self._on_depth_up, sensor_qos
            )
            # Canonical Ultrasonic Range subscription
            self.sub_ultrasonic_canonical = self.create_subscription(
                Range, "/ultrasonic/range", self._on_ultrasonic, sensor_qos
            )
            # Backward compatibility alias subscription
            self.sub_ultrasonic_front_compat_alias = self.create_subscription(
                Range, "/ultrasonic_front", self._on_ultrasonic, sensor_qos
            )
            # Backward compatibility attribute names
            self.sub_us = self.sub_ultrasonic_canonical
            self.sub_us_front = self.sub_ultrasonic_front_compat_alias

            # Odometry
            self.sub_odom = self.create_subscription(
                Odometry, "/odom", self._on_odom, 10
            )
            # Nav2 Goal Status (both NavigateToPose and NavigateThroughPoses)
            action_status_qos = QoSProfile(
                depth=10,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
            )
            self.sub_nav2 = self.create_subscription(
                GoalStatusArray, "/navigate_to_pose/_action/status", self._on_nav2_status, action_status_qos
            )
            self.sub_nav2_multi = self.create_subscription(
                GoalStatusArray, "/navigate_through_poses/_action/status", self._on_nav2_status, action_status_qos
            )

        # Nav2 Core Lifecycle Node Monitoring (/amcl, /planner_server, /controller_server, /bt_navigator)
        self.nav2_lifecycle_node_names = [
            "amcl",
            "planner_server",
            "controller_server",
            "bt_navigator",
        ]
        self.lifecycle_clients = {}
        self.lifecycle_states = {
            n: {"id": 0, "label": "unknown", "stamp": None, "last_seen": None}
            for n in self.nav2_lifecycle_node_names
        }
        self.transition_subscriptions = []
        self.pending_futures: Dict[str, Any] = {}

        if HAS_ROS2 and HAS_LIFECYCLE_MSGS and GetState is not None:
            for node_name in self.nav2_lifecycle_node_names:
                srv_name = f"/{node_name}/get_state"
                self.lifecycle_clients[node_name] = self.create_client(GetState, srv_name)
                if TransitionEvent is not None:
                    try:
                        sub = self.create_subscription(
                            TransitionEvent,
                            f"/{node_name}/transition_event",
                            lambda msg, n=node_name: self._on_lifecycle_transition(msg, n),
                            10,
                        )
                        self.transition_subscriptions.append(sub)
                    except Exception as e:
                        if hasattr(self, "get_logger"):
                            self.get_logger().debug(f"Could not subscribe to {node_name}/transition_event: {e}")

            # Poll lifecycle states asynchronously every 2.0 seconds
            self.lifecycle_timer = self.create_timer(2.0, self._poll_nav2_lifecycle)

    def _poll_nav2_lifecycle(self) -> None:
        if not HAS_LIFECYCLE_MSGS or GetState is None:
            return
        for node_name, client in self.lifecycle_clients.items():
            existing_fut = self.pending_futures.get(node_name)
            if existing_fut is not None and not existing_fut.done():
                continue
            if hasattr(client, "service_is_ready") and client.service_is_ready():
                req = GetState.Request()
                try:
                    future = client.call_async(req)
                    self.pending_futures[node_name] = future
                    future.add_done_callback(
                        lambda fut, n=node_name: self._on_get_state_response(fut, n)
                    )
                except Exception as e:
                    self.pending_futures.pop(node_name, None)
                    if hasattr(self, "get_logger"):
                        self.get_logger().debug(f"Failed to issue async GetState call for {node_name}: {e}")

    def _on_get_state_response(self, future, node_name: str) -> None:
        try:
            try:
                res = future.result()
                if res and hasattr(res, "current_state"):
                    cid = int(res.current_state.id)
                    clabel = str(res.current_state.label)
                    now_ts = time.time()
                    self.lifecycle_states[node_name] = {
                        "id": cid,
                        "label": clabel,
                        "stamp": now_ts,
                        "last_seen": now_ts,
                    }
                    self.telemetry_store.update_nav2_lifecycle(
                        {node_name: self.lifecycle_states[node_name]},
                        stamp=now_ts,
                    )
            except Exception as e:
                if hasattr(self, "get_logger"):
                    self.get_logger().debug(f"Failed to query {node_name}/get_state: {e}")
        finally:
            if self.pending_futures.get(node_name) is future or (node_name in self.pending_futures and self.pending_futures[node_name].done()):
                self.pending_futures.pop(node_name, None)

    def _on_lifecycle_transition(self, msg: Any, node_name: str) -> None:
        try:
            if hasattr(msg, "goal_state"):
                gid = int(msg.goal_state.id)
                glabel = str(msg.goal_state.label)
                now_ts = time.time()
                self.lifecycle_states[node_name] = {
                    "id": gid,
                    "label": glabel,
                    "stamp": now_ts,
                    "last_seen": now_ts,
                }
                self.telemetry_store.update_nav2_lifecycle(
                    {node_name: self.lifecycle_states[node_name]},
                    stamp=now_ts,
                )
        except Exception as e:
            if hasattr(self, "get_logger"):
                self.get_logger().debug(f"Failed to handle transition event for {node_name}: {e}")

    def _on_head_image(self, msg: Image) -> None:
        jpeg = convert_image_msg_to_jpeg_or_png(msg)
        self.telemetry_store.update_camera(
            "head", msg.width, msg.height, msg.encoding, jpeg, "image/jpeg"
        )

    def _on_left_wrist_image(self, msg: Image) -> None:
        jpeg = convert_image_msg_to_jpeg_or_png(msg)
        self.telemetry_store.update_camera(
            "left_wrist", msg.width, msg.height, msg.encoding, jpeg, "image/jpeg"
        )

    def _on_wrist_image(self, msg: Image) -> None:
        jpeg = convert_image_msg_to_jpeg_or_png(msg)
        self.telemetry_store.update_camera(
            "wrist", msg.width, msg.height, msg.encoding, jpeg, "image/jpeg"
        )

    def _on_depth_down_rgb(self, msg: Image) -> None:
        jpeg = convert_image_msg_to_jpeg_or_png(msg)
        self.telemetry_store.update_camera(
            "depth_down_rgb", msg.width, msg.height, msg.encoding, jpeg, "image/jpeg"
        )

    def _on_depth_down_depth(self, msg: Image) -> None:
        jpeg = convert_depth_msg_to_colorized_jpeg(msg)
        if jpeg is None:
            jpeg = convert_depth_msg_to_grayscale_jpeg(msg)
        self.telemetry_store.update_camera(
            "depth_down_depth", msg.width, msg.height, msg.encoding, jpeg, "image/jpeg"
        )

    def _on_depth_up_rgb(self, msg: Image) -> None:
        jpeg = convert_image_msg_to_jpeg_or_png(msg)
        self.telemetry_store.update_camera(
            "depth_up_rgb", msg.width, msg.height, msg.encoding, jpeg, "image/jpeg"
        )

    def _on_depth_up_depth(self, msg: Image) -> None:
        jpeg = convert_depth_msg_to_colorized_jpeg(msg)
        if jpeg is None:
            jpeg = convert_depth_msg_to_grayscale_jpeg(msg)
        self.telemetry_store.update_camera(
            "depth_up_depth", msg.width, msg.height, msg.encoding, jpeg, "image/jpeg"
        )

    def _on_rear_image(self, msg: Image) -> None:
        jpeg = convert_image_msg_to_jpeg_or_png(msg)
        self.telemetry_store.update_camera(
            "rear", msg.width, msg.height, msg.encoding, jpeg, "image/jpeg"
        )

    def _on_scan(self, msg: LaserScan) -> None:
        self.telemetry_store.update_scan(
            msg.angle_min, msg.angle_max, msg.angle_increment,
            msg.range_min, msg.range_max, list(msg.ranges), msg.header.frame_id
        )

    def _on_depth_down(self, msg: PointCloud2) -> None:
        try:
            self.telemetry_store.update_depth_points(
                "depth_down", msg.width, msg.height, msg.point_step, msg.row_step,
                msg.is_dense, len(msg.data), msg.header.frame_id
            )
        except Exception as e:
            if hasattr(self, "get_logger"):
                self.get_logger().error(f"Error in _on_depth_down: {e}")

    def _on_depth_up(self, msg: PointCloud2) -> None:
        try:
            self.telemetry_store.update_depth_points(
                "depth_up", msg.width, msg.height, msg.point_step, msg.row_step,
                msg.is_dense, len(msg.data), msg.header.frame_id
            )
        except Exception as e:
            if hasattr(self, "get_logger"):
                self.get_logger().error(f"Error in _on_depth_up: {e}")

    def _on_ultrasonic(self, msg: Range) -> None:
        self.telemetry_store.update_ultrasonic(
            msg.range, msg.min_range, msg.max_range, msg.field_of_view, msg.header.frame_id
        )

    def _on_odom(self, msg: Odometry) -> None:
        pos = msg.pose.pose.position
        ori = msg.pose.pose.orientation
        lin = msg.twist.twist.linear
        ang = msg.twist.twist.angular
        self.telemetry_store.update_odom(
            pos.x, pos.y, pos.z,
            ori.x, ori.y, ori.z, ori.w,
            lin.x, lin.y, ang.z,
            msg.header.frame_id, msg.child_frame_id
        )

    def _on_nav2_status(self, msg: GoalStatusArray) -> None:
        statuses = [s.status for s in msg.status_list]
        self.telemetry_store.update_nav2_status(statuses)

    def destroy_node(self) -> None:
        if hasattr(self, "server") and self.server is not None:
            self.server.stop()
        if hasattr(self, "lifecycle_timer"):
            try:
                self.destroy_timer(self.lifecycle_timer)
            except Exception:
                pass
        for sub in getattr(self, "transition_subscriptions", []):
            try:
                self.destroy_subscription(sub)
            except Exception:
                pass
        if hasattr(self, "transition_subscriptions"):
            self.transition_subscriptions.clear()
        if hasattr(self, "pending_futures"):
            for fut in list(self.pending_futures.values()):
                try:
                    is_done = False
                    if hasattr(fut, "done") and callable(fut.done):
                        is_done = fut.done()
                    if not is_done and hasattr(fut, "cancel") and callable(fut.cancel):
                        fut.cancel()
                except Exception:
                    pass
            self.pending_futures.clear()
        for client in getattr(self, "lifecycle_clients", {}).values():
            try:
                self.destroy_client(client)
            except Exception:
                pass
        if HAS_ROS2:
            super().destroy_node()


def main(args: Optional[list] = None) -> None:
    if not HAS_ROS2:
        raise RuntimeError("dashboard.py requires ROS 2; use ros2 launch s01_sim dashboard.launch.py")

    rclpy.init(args=args)
    node = BrowserDashboardNode()
    try:
        from rclpy.executors import MultiThreadedExecutor
        executor = MultiThreadedExecutor()
        executor.add_node(node)
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if "executor" in locals():
            executor.shutdown()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
