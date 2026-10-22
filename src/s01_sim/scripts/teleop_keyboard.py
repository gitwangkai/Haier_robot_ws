#!/usr/bin/env python3
"""Low-speed terminal keyboard teleoperation for S01 mobile chassis.

Safety Features:
1. Hard speed limits: Linear velocity is clamped to max +/-0.3 m/s (default 0.15 m/s);
   Angular velocity is clamped to max +/-0.6 rad/s (default 0.3 rad/s).
2. Key-release / watchdog timeout: If no key is received within timeout_s (default 0.25s),
   the controller automatically commands zero velocity [0.0, 0.0] to stop the chassis.
3. Clean shutdown guarantee: On exit (q / Ctrl+C), sends explicit zero velocity stop messages.
4. Publishes to /cmd_vel_teleop to feed into cmd_vel_arbitrator without contending on /cmd_vel.
"""
import argparse
import select
import sys
import termios
import time
import tty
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


class KeyboardTeleopState:
    """Core state machine for keyboard velocity command generation and safety timeouts."""

    DEFAULT_LINEAR_SPEED = 0.15
    MAX_LINEAR_SPEED = 0.30
    DEFAULT_ANGULAR_SPEED = 0.30
    MAX_ANGULAR_SPEED = 0.60
    DEFAULT_TIMEOUT_S = 0.25

    def __init__(
        self,
        linear_speed: float = DEFAULT_LINEAR_SPEED,
        angular_speed: float = DEFAULT_ANGULAR_SPEED,
        timeout_s: float = DEFAULT_TIMEOUT_S,
    ):
        self.linear_speed = min(abs(float(linear_speed)), self.MAX_LINEAR_SPEED)
        self.angular_speed = min(abs(float(angular_speed)), self.MAX_ANGULAR_SPEED)
        self.timeout_s = float(timeout_s)
        self.current_linear_x = 0.0
        self.current_angular_z = 0.0
        self.last_key_time = 0.0

    def adjust_speeds(self, linear_delta: float = 0.0, angular_delta: float = 0.0) -> Tuple[float, float]:
        """Adjust baseline speed settings within safe bounds."""
        new_lin = self.linear_speed + linear_delta
        new_ang = self.angular_speed + angular_delta
        self.linear_speed = max(0.05, min(new_lin, self.MAX_LINEAR_SPEED))
        self.angular_speed = max(0.10, min(new_ang, self.MAX_ANGULAR_SPEED))
        return (self.linear_speed, self.angular_speed)

    def process_key(self, key: str, now: Optional[float] = None) -> Optional[Tuple[float, float]]:
        """Process a single character input. Returns (linear_x, angular_z) or None if exit."""
        t = now if now is not None else time.time()
        k = key.lower()

        if k in ('w', 'i'):  # Forward
            self.current_linear_x = self.linear_speed
            self.current_angular_z = 0.0
            self.last_key_time = t
        elif k in ('s', 'k'):  # Backward
            self.current_linear_x = -self.linear_speed
            self.current_angular_z = 0.0
            self.last_key_time = t
        elif k in ('a', 'j'):  # Turn Left
            self.current_linear_x = 0.0
            self.current_angular_z = self.angular_speed
            self.last_key_time = t
        elif k in ('d', 'l'):  # Turn Right
            self.current_linear_x = 0.0
            self.current_angular_z = -self.angular_speed
            self.last_key_time = t
        elif k in (' ', 'x'):  # Immediate Stop
            self.current_linear_x = 0.0
            self.current_angular_z = 0.0
            self.last_key_time = t
        elif k in ('q', '\x03', '\x1b'):  # Quit
            self.current_linear_x = 0.0
            self.current_angular_z = 0.0
            return None
        elif k in ('u', '+', '='):  # Increase speeds
            self.adjust_speeds(0.05, 0.05)
            self.last_key_time = t
        elif k in ('m', '-', '_'):  # Decrease speeds
            self.adjust_speeds(-0.05, -0.05)
            self.last_key_time = t
        else:
            # Unknown key maintains current time or ignores
            pass

        return (self.current_linear_x, self.current_angular_z)

    def evaluate_watchdog(self, now: Optional[float] = None) -> Tuple[float, float]:
        """Check if command has timed out; if so, zero the velocity."""
        t = now if now is not None else time.time()
        if self.last_key_time > 0 and (t - self.last_key_time) > self.timeout_s:
            self.current_linear_x = 0.0
            self.current_angular_z = 0.0
        return (self.current_linear_x, self.current_angular_z)


if _HAS_ROS2:
    class KeyboardTeleopNode(Node):
        def __init__(self, topic: str = '/cmd_vel_teleop', lin_spd: float = 0.15, ang_spd: float = 0.30):
            super().__init__('teleop_keyboard')
            self.publisher_ = self.create_publisher(Twist, topic, 10)
            self.state = KeyboardTeleopState(linear_speed=lin_spd, angular_speed=ang_spd)
            self.topic = topic

        def publish_cmd(self, vx: float, wz: float) -> None:
            msg = Twist()
            msg.linear.x = float(vx)
            msg.angular.z = float(wz)
            self.publisher_.publish(msg)

        def stop(self) -> None:
            for _ in range(3):
                self.publish_cmd(0.0, 0.0)
                time.sleep(0.02)


HELP_MSG = """
================================================================================
S01 Mobile Base Low-Speed Keyboard Controller
================================================================================
Moving around:
        w / i
   a/j  s / k   d/l
        space / x : Force Stop

Speed Adjustments:
   u / + : Increase speeds (+0.05 m/s, +0.05 rad/s)
   m / - : Decrease speeds (-0.05 m/s, -0.05 rad/s)

Safe Limits:
   Max Linear:  0.30 m/s
   Max Angular: 0.60 rad/s
   Key Timeout: 0.25 s (auto-stops when key is released)

Target Topic: {topic} (Arbitrated by cmd_vel_arbitrator)
Press 'q' or Ctrl+C to safely stop and quit.
================================================================================
"""


def _get_key_nonblocking(fd: int) -> Optional[str]:
    rlist, _, _ = select.select([fd], [], [], 0.05)
    if rlist:
        return sys.stdin.read(1)
    return None


def run_interactive(topic: str = '/cmd_vel_teleop', lin: float = 0.15, ang: float = 0.30):
    if not _HAS_ROS2:
        print("[teleop_keyboard] rclpy is required for interactive operation.", file=sys.stderr)
        sys.exit(1)

    rclpy.init()
    node = KeyboardTeleopNode(topic=topic, lin_spd=lin, ang_spd=ang)
    print(HELP_MSG.format(topic=topic))

    if not sys.stdin.isatty():
        print("[teleop_keyboard] Warning: Non-interactive terminal; exiting.", file=sys.stderr)
        node.stop()
        node.destroy_node()
        rclpy.shutdown()
        return

    fd = sys.stdin.fileno()
    old_settings = termios.tcgetattr(fd)
    try:
        tty.setraw(fd)
        running = True
        while running:
            key = _get_key_nonblocking(fd)
            if key is not None:
                res = node.state.process_key(key)
                if res is None:
                    running = False
                    break
                vx, wz = res
            else:
                vx, wz = node.state.evaluate_watchdog()
            node.publish_cmd(vx, wz)
            rclpy.spin_once(node, timeout_sec=0.01)
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)
        print("\n[teleop_keyboard] Stopping chassis safely...")
        node.stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        print("[teleop_keyboard] Exited cleanly.")


def main():
    parser = argparse.ArgumentParser(description="S01 Low-speed chassis keyboard teleop")
    parser.add_argument('--topic', default='/cmd_vel_teleop', help='Topic to publish (default /cmd_vel_teleop)')
    parser.add_argument('--linear', type=float, default=0.15, help='Initial linear speed (default 0.15 m/s)')
    parser.add_argument('--angular', type=float, default=0.30, help='Initial angular speed (default 0.30 rad/s)')
    args, _ = parser.parse_known_args()
    run_interactive(topic=args.topic, lin=args.linear, ang=args.angular)


if __name__ == '__main__':
    main()
