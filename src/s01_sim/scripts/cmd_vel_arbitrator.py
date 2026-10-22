#!/usr/bin/env python3
"""Priority-based cmd_vel arbitrator for S01 humanoid mobile chassis.

Arbitration Rules:
1. Manual Keyboard / Teleop (/cmd_vel_teleop) has Priority 1 (highest).
2. Autonomous Navigation (/cmd_vel_nav) has Priority 2.
3. If teleop command is received within teleop_timeout_s (default 0.5s),
   teleop preempts Nav2, and the arbitrator publishes teleop velocity to /cmd_vel.
4. When teleop commands cease (> teleop_timeout_s), the arbitrator falls back
   to Nav2 if active, or commands a safe zero-velocity stop to prevent runaway motion.
5. Multiple publishers are strictly prevented from contending on /cmd_vel.
"""
from dataclasses import dataclass
import sys
import time
from typing import Optional, Tuple

try:
    import rclpy
    from rclpy.node import Node
    from geometry_msgs.msg import Twist
    _HAS_ROS2 = True
except Exception:  # pragma: no cover - offline test environment
    _HAS_ROS2 = False
    Node = object
    Twist = None


@dataclass
class VelocityCommand:
    linear_x: float
    angular_z: float
    timestamp: float


class VelocityArbitrator:
    """Core pure-Python arbitration logic independent of ROS 2 runtime."""

    STATE_STOP = "STOP"
    STATE_TELEOP = "TELEOP"
    STATE_NAV = "NAV"

    def __init__(self, teleop_timeout_s: float = 0.5, nav_timeout_s: float = 0.5):
        self.teleop_timeout_s = float(teleop_timeout_s)
        self.nav_timeout_s = float(nav_timeout_s)
        self._last_teleop: Optional[VelocityCommand] = None
        self._last_nav: Optional[VelocityCommand] = None
        self._current_state = self.STATE_STOP

    def update_teleop(self, linear_x: float, angular_z: float, now: Optional[float] = None) -> None:
        t = now if now is not None else time.time()
        self._last_teleop = VelocityCommand(float(linear_x), float(angular_z), t)

    def update_nav(self, linear_x: float, angular_z: float, now: Optional[float] = None) -> None:
        t = now if now is not None else time.time()
        self._last_nav = VelocityCommand(float(linear_x), float(angular_z), t)

    def clear_teleop(self) -> None:
        self._last_teleop = None

    def clear_nav(self) -> None:
        self._last_nav = None

    def evaluate(self, now: Optional[float] = None) -> Tuple[str, float, float]:
        """Evaluate arbitration state and return (active_source, linear_x, angular_z)."""
        t = now if now is not None else time.time()

        # Priority 1: Teleop
        if self._last_teleop is not None:
            age = t - self._last_teleop.timestamp
            if 0.0 <= age <= self.teleop_timeout_s:
                self._current_state = self.STATE_TELEOP
                return (self.STATE_TELEOP, self._last_teleop.linear_x, self._last_teleop.angular_z)
            else:
                self._last_teleop = None  # Stale command expired

        # Priority 2: Autonomous Navigation
        if self._last_nav is not None:
            age = t - self._last_nav.timestamp
            if 0.0 <= age <= self.nav_timeout_s:
                self._current_state = self.STATE_NAV
                return (self.STATE_NAV, self._last_nav.linear_x, self._last_nav.angular_z)
            else:
                self._last_nav = None  # Stale command expired

        # Fallback: Zero-velocity stop
        self._current_state = self.STATE_STOP
        return (self.STATE_STOP, 0.0, 0.0)

    @property
    def current_state(self) -> str:
        return self._current_state


if _HAS_ROS2:
    class CmdVelArbitratorNode(Node):
        """ROS 2 Node wrapper for VelocityArbitrator."""

        def __init__(self):
            super().__init__('cmd_vel_arbitrator')
            self.declare_parameter('teleop_topic', '/cmd_vel_teleop')
            self.declare_parameter('nav_topic', '/cmd_vel_nav')
            self.declare_parameter('cmd_vel_out_topic', '/cmd_vel')
            self.declare_parameter('teleop_timeout_s', 0.5)
            self.declare_parameter('nav_timeout_s', 0.5)
            self.declare_parameter('publish_rate', 20.0)

            teleop_top = self.get_parameter('teleop_topic').value
            nav_top = self.get_parameter('nav_topic').value
            out_top = self.get_parameter('cmd_vel_out_topic').value
            t_timeout = float(self.get_parameter('teleop_timeout_s').value)
            n_timeout = float(self.get_parameter('nav_timeout_s').value)
            rate = float(self.get_parameter('publish_rate').value)

            self.arbitrator = VelocityArbitrator(teleop_timeout_s=t_timeout, nav_timeout_s=n_timeout)
            self.publisher_ = self.create_publisher(Twist, out_top, 10)
            self.create_subscription(Twist, teleop_top, self._on_teleop, 10)
            self.create_subscription(Twist, nav_top, self._on_nav, 10)

            period = 1.0 / max(rate, 1.0)
            self.timer = self.create_timer(period, self._on_timer)
            self._last_published_state = self.arbitrator.STATE_STOP
            self.get_logger().info(
                f"[cmd_vel_arbitrator] Running: Priority 1={teleop_top}, Priority 2={nav_top} -> Out={out_top} @ {rate}Hz"
            )

        def _get_time_sec(self) -> float:
            return self.get_clock().now().nanoseconds * 1e-9

        def _on_teleop(self, msg: Twist) -> None:
            self.arbitrator.update_teleop(msg.linear.x, msg.angular.z, now=self._get_time_sec())

        def _on_nav(self, msg: Twist) -> None:
            self.arbitrator.update_nav(msg.linear.x, msg.angular.z, now=self._get_time_sec())

        def _on_timer(self) -> None:
            state, vx, wz = self.arbitrator.evaluate(now=self._get_time_sec())
            msg = Twist()
            msg.linear.x = vx
            msg.angular.z = wz
            self.publisher_.publish(msg)
            if state != self._last_published_state:
                self.get_logger().info(f"[cmd_vel_arbitrator] State changed: {self._last_published_state} -> {state}")
                self._last_published_state = state


def main(args=None):
    if not _HAS_ROS2:
        print("[cmd_vel_arbitrator] rclpy not available in current environment.", file=sys.stderr)
        sys.exit(1)
    rclpy.init(args=args)
    node = CmdVelArbitratorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # Publish final zero velocity stop
        try:
            stop_msg = Twist()
            node.publisher_.publish(stop_msg)
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
