#!/usr/bin/env python3
"""Geometric range proxies. Cliff raw ADC semantics intentionally remain unavailable."""
import math
from functools import partial
from typing import Sequence, Tuple, List, Dict

# Constants strictly aligned with aid_robot_msgs/msg/BoolSensor wire protocol:
#   UNKNOWN = -1, NOT_TRIGGERED = 0, TRIGGERED = 1
CLIFF_UNKNOWN = -1
CLIFF_NOT_TRIGGERED = 0
CLIFF_TRIGGERED = 1

CLIFF_TO_BOOL_SENSOR = {
    CLIFF_UNKNOWN: -1,
    CLIFF_NOT_TRIGGERED: 0,
    CLIFF_TRIGGERED: 1,
}


def evaluate_cliff(value: float, threshold_m: float = 0.15) -> int:
    """Evaluate cliff sensor reading against distance threshold.

    Args:
        value: Measured distance in meters (finite non-negative float, or +inf for open air / cliff).
        threshold_m: Distance threshold in meters. Must be a finite positive number.

    Returns:
        CLIFF_UNKNOWN (-1): if reading is NaN, negative (finite or -inf), or out-of-bounds error.
        CLIFF_TRIGGERED (1): if reading > threshold (including +inf open air cliff).
        CLIFF_NOT_TRIGGERED (0): if normal ground detected within [0, threshold_m].

    Raises:
        ValueError: if threshold_m is not a finite positive float (<= 0, NaN, or inf).
    """
    if not math.isfinite(threshold_m) or threshold_m <= 0.0:
        raise ValueError(f"Invalid cliff threshold_m: {threshold_m}. Must be a finite positive float.")

    if math.isnan(value) or value < 0.0:
        # Negative readings (e.g. -0.1 or -inf) are invalid distance measurements -> UNKNOWN
        return CLIFF_UNKNOWN

    if value > threshold_m:
        return CLIFF_TRIGGERED

    return CLIFF_NOT_TRIGGERED


def evaluate_ultrasonic(ranges: Sequence[float]) -> float:
    """Filter out non-finite or NaN readings and return the minimum range."""
    usable = [x for x in ranges if not math.isnan(x)]
    return min(usable) if usable else float('nan')


def update_stale_tracker(now_ns: int, last_clock_ns: int, last_seen: Dict[str, int],
                         corners: Sequence[str], timeout_s: float = 0.5) -> Tuple[int, List[str]]:
    """Check for stale sensors and handle simulation clock resets.
    
    If clock jumped backwards (e.g. simulation reset), last_seen history is cleared.
    Returns (new_last_clock_ns, list_of_stale_corners).
    """
    if now_ns < last_clock_ns:
        last_seen.clear()
    stale_corners = []
    for corner in corners:
        age_s = (now_ns - last_seen.get(corner, -10**18)) / 1e9
        if age_s > timeout_s:
            stale_corners.append(corner)
    return now_ns, stale_corners


# ROS 2 node implementation (active when ROS 2 runtime is available)
try:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan, Range
    from aid_robot_msgs.msg import BoolSensor
    _ROS_AVAILABLE = True
except ImportError:
    _ROS_AVAILABLE = False

    class _DummyClock:
        class _Time:
            def __init__(self, ns: int = 1_000_000_000):
                self.nanoseconds = ns
            def to_msg(self):
                return object()
        def now(self):
            return self._Time()

    class _DummyParam:
        def __init__(self, value):
            self.value = value

    class Node:  # type: ignore
        def __init__(self, node_name: str = "s01_range_adapter", **kwargs):
            self._node_name = node_name
            self._params = {}
        def declare_parameter(self, name, value):
            self._params[name] = value
        def get_parameter(self, name):
            if name not in self._params:
                raise Exception(f"Parameter '{name}' cannot be got because it was not declared!")
            return _DummyParam(self._params.get(name))
        def create_publisher(self, msg_type, topic, qos):
            class _Pub:
                def __init__(self): self.published = []
                def publish(self, msg): self.published.append(msg)
            return _Pub()
        def create_subscription(self, msg_type, topic, callback, qos):
            return object()
        def create_timer(self, period, callback):
            return object()
        def get_clock(self):
            return _DummyClock()
        def destroy_node(self):
            pass

    class QoSProfile:  # type: ignore
        def __init__(self, **kwargs): pass
    class DurabilityPolicy:  # type: ignore
        TRANSIENT_LOCAL = 1
        VOLATILE = 2
    class ReliabilityPolicy:  # type: ignore
        BEST_EFFORT = 1
        RELIABLE = 2
    qos_profile_sensor_data = QoSProfile()

    class Header:
        def __init__(self):
            self.stamp = object()
            self.frame_id = ""

    class LaserScan:  # type: ignore
        def __init__(self, ranges=None):
            self.header = Header()
            self.angle_min = 0.0
            self.angle_max = 0.0
            self.range_min = 0.02
            self.range_max = 3.0
            self.ranges = ranges if ranges is not None else []

    class Range:  # type: ignore
        ULTRASOUND = 0
        def __init__(self):
            self.header = Header()
            self.radiation_type = 0
            self.field_of_view = 0.0
            self.min_range = 0.0
            self.max_range = 0.0
            self.range = 0.0

    class BoolSensor:  # type: ignore
        UNKNOWN = -1
        NOT_TRIGGERED = 0
        TRIGGERED = 1
        def __init__(self):
            self.header = Header()
            self.triggered = 0
            self.data = float('nan')


class RangeAdapter(Node):
    CORNERS = ('front_left', 'front_right', 'rear_left', 'rear_right')

    def __init__(self):
        super().__init__('s01_range_adapter')
        self.declare_parameter('cliff_threshold_m', 0.10)
        # Canonical ultrasonic range publisher
        self.ultrasonic_canonical = self.create_publisher(Range, '/ultrasonic/range', 10)
        # Backward compatibility alias
        self.ultrasonic_front_compat_alias = self.create_publisher(Range, '/ultrasonic_front', 10)
        self.ultrasonic_range = self.ultrasonic_canonical
        self.ultrasonic_front = self.ultrasonic_front_compat_alias
        self.ultrasonic = self.ultrasonic_canonical
        self.create_subscription(LaserScan, '/sim/ultrasonic_scan', self.on_ultrasonic, qos_profile_sensor_data)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
        self.cliffs = {}
        self.last_seen = {}
        self.last_clock = self.get_clock().now().nanoseconds
        self.create_timer(0.1, self.check_stale)
        for corner in self.CORNERS:
            self.cliffs[corner] = self.create_publisher(BoolSensor, '/cliff_' + corner, qos)
            self.create_subscription(LaserScan, '/sim/cliff_' + corner + '/scan',
                                     partial(self.on_cliff, corner), qos_profile_sensor_data)

    def on_ultrasonic(self, scan):
        output = Range()
        output.header = scan.header
        output.radiation_type = Range.ULTRASOUND
        output.field_of_view = scan.angle_max - scan.angle_min
        output.min_range, output.max_range = scan.range_min, scan.range_max
        output.range = evaluate_ultrasonic(scan.ranges)
        self.ultrasonic_canonical.publish(output)
        self.ultrasonic_front_compat_alias.publish(output)

    def on_cliff(self, corner, scan):
        self.last_seen[corner] = self.get_clock().now().nanoseconds
        output = BoolSensor()
        output.header = scan.header
        # Hardware data field is raw board output, NOT a distance in meters.
        output.data = float('nan')
        value = scan.ranges[0] if scan.ranges else float('nan')
        try:
            param = self.get_parameter('cliff_threshold_m')
            threshold = float(param.value) if param.value is not None else 0.10
        except Exception:
            threshold = 0.10
        triggered_code = evaluate_cliff(value, threshold)
        if triggered_code == CLIFF_UNKNOWN:
            output.triggered = BoolSensor.UNKNOWN
        elif triggered_code == CLIFF_TRIGGERED:
            output.triggered = BoolSensor.TRIGGERED
        else:
            output.triggered = BoolSensor.NOT_TRIGGERED
        self.cliffs[corner].publish(output)

    def check_stale(self):
        now = self.get_clock().now()
        threshold = 0.5
        self.last_clock, stale = update_stale_tracker(
            now.nanoseconds, self.last_clock, self.last_seen, self.CORNERS, threshold)
        for corner in stale:
            output = BoolSensor()
            output.header.stamp = now.to_msg()
            output.header.frame_id = 'cliff_' + corner + '_link'
            output.triggered = BoolSensor.UNKNOWN
            output.data = float('nan')
            self.cliffs[corner].publish(output)


def main():
    if not _ROS_AVAILABLE:
        raise RuntimeError('rclpy is not available in the current environment')
    rclpy.init()
    node = RangeAdapter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            try:
                rclpy.shutdown()
            except Exception:
                pass


if __name__ == '__main__':
    main()
