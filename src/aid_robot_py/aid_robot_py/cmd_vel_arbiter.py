#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Central /cmd_vel safety arbiter and collision_monitor gateway.

All motion producers route through ``cmd_vel_arbiter_node`` so that:
1. Only one node (``cmd_vel_arbiter_node``) publishes on ``/cmd_vel_safe``.
2. Strict priority arbitration prevents simultaneous topic contention.
3. Normal sources flow through ``/cmd_vel_arbiter_out`` -> ``collision_monitor``
   -> ``/cmd_vel_monitored`` -> ``cmd_vel_arbiter_node`` -> ``/cmd_vel_safe``.
4. ``remote_ctrl`` preserves its 0.30 m/s / 0.50 rad/s cap and 20 Hz
   acceleration ramp (0.50 m/s^2, 1.00 rad/s^2), including ramp-down to zero on
   silence before yielding ownership, keeping ``relative_motion_server``'s
   braking-distance model intact.
5. Terminal docking contact (``owner == "dock"`` with fresh
   ``/docking_terminal_mode == True``, strict speed bounds, and
   ``/chassis_stop == 0``) can bypass ``collision_monitor`` directly to
   ``/cmd_vel_safe`` while zeroing ``/cmd_vel_arbiter_out``.
"""

from dataclasses import dataclass
import math
from typing import Dict, Optional, Sequence, Tuple

try:
    import rclpy
    from geometry_msgs.msg import Twist
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from std_msgs.msg import Bool, Int32, String
except ImportError:  # Allow importing pure-Python CmdVelArbiter without ROS 2
    rclpy = None
    Twist = None
    ExternalShutdownException = Exception
    Node = object
    DurabilityPolicy = None
    QoSProfile = None
    ReliabilityPolicy = None
    Bool = None
    Int32 = None
    String = None


DEFAULT_CHANNELS: Tuple[Tuple[str, str, float], ...] = (
    ("remote_ctrl", "/cmd_vel_remote_ctrl", 0.5),
    ("handle_op", "/cmd_vel_handle", 0.5),
    ("diag", "/cmd_vel_diag", 0.5),
    ("dock", "/cmd_vel_dock", 0.5),
    ("reloc", "/cmd_vel_reloc", 0.5),
    ("follow_pid", "/cmd_vel_follow", 0.5),
    ("nav", "/cmd_vel_nav_smoothed", 0.5),
)


def _clamp(value: float, limit: float) -> float:
    if value > limit:
        return limit
    if value < -limit:
        return -limit
    return value


def _limit_rate(current: float, target: float, max_delta: float) -> float:
    delta = target - current
    if delta > max_delta:
        delta = max_delta
    elif delta < -max_delta:
        delta = -max_delta
    return current + delta


@dataclass
class _ChannelState:
    name: str
    topic: str
    timeout_s: float
    linear_x: float = 0.0
    angular_z: float = 0.0
    last_rx_s: Optional[float] = None


@dataclass(frozen=True)
class ArbiterStepResult:
    active_source: str
    publish_arbiter_out: bool
    arbiter_out: Tuple[float, float]
    publish_safe: bool
    safe_cmd: Tuple[float, float]
    terminal_dock_active: bool
    source_changed: bool
    publish_active_source: bool


class CmdVelArbiter:
    """Pure-Python ROS-independent /cmd_vel priority arbiter & safety gate.

    Fail-closed ``/chassis_stop`` policy:
    ``chassis_stop_state`` initializes to ``-1`` (unknown). When
    ``require_chassis_stop_clear=True`` (the default on the ROS node), any state
    other than explicit ``0`` blocks ``/cmd_vel_safe`` output (emitting
    ``(0.0, 0.0)``) and blocks terminal-dock passthrough. Standalone unit tests
    that do not simulate ``/chassis_stop`` can either call
    ``update_chassis_stop(0)`` or construct ``CmdVelArbiter`` with
    ``require_chassis_stop_clear=False``.
    """

    def __init__(
        self,
        channels: Sequence[Tuple[str, str, float]] = DEFAULT_CHANNELS,
        publish_rate_hz: float = 20.0,
        remote_linear_x_limit: float = 0.30,
        remote_angular_z_limit: float = 0.50,
        remote_max_accel_lin: float = 0.50,
        remote_max_accel_ang: float = 1.00,
        remote_ramp_down_max_s: float = 1.0,
        idle_zero_duration_s: float = 0.5,
        monitored_timeout_s: float = 0.5,
        docking_terminal_timeout_s: float = 0.5,
        terminal_dock_max_linear_x: float = 0.145,
        terminal_dock_max_angular_z: float = 0.36,
        active_source_heartbeat_s: float = 1.0,
        require_chassis_stop_clear: bool = True,
    ) -> None:
        if publish_rate_hz <= 0.0:
            raise ValueError("publish_rate_hz must be > 0")
        self.publish_rate_hz = float(publish_rate_hz)
        self.remote_linear_x_limit = float(remote_linear_x_limit)
        self.remote_angular_z_limit = float(remote_angular_z_limit)
        self.remote_max_accel_lin = float(remote_max_accel_lin)
        self.remote_max_accel_ang = float(remote_max_accel_ang)
        self.remote_ramp_down_max_s = float(remote_ramp_down_max_s)
        self.idle_zero_duration_s = float(idle_zero_duration_s)
        self.monitored_timeout_s = float(monitored_timeout_s)
        self.docking_terminal_timeout_s = float(docking_terminal_timeout_s)
        self.terminal_dock_max_linear_x = float(terminal_dock_max_linear_x)
        self.terminal_dock_max_angular_z = float(terminal_dock_max_angular_z)
        self.active_source_heartbeat_s = float(active_source_heartbeat_s)
        self.require_chassis_stop_clear = bool(require_chassis_stop_clear)

        self._channel_order = [name for name, _, _ in channels]
        self._channels: Dict[str, _ChannelState] = {
            name: _ChannelState(name=name, topic=topic, timeout_s=float(timeout_s))
            for name, topic, timeout_s in channels
        }

        self._active_source: str = "idle"
        self._last_step_s: Optional[float] = None
        self._idle_zero_until_s: Optional[float] = None
        self._last_source_pub_s: Optional[float] = None

        # Remote control ramp state (20 Hz rate limiter)
        self._remote_vx: float = 0.0
        self._remote_wz: float = 0.0

        # Downstream collision_monitor feedback
        self._monitored_vx: float = 0.0
        self._monitored_wz: float = 0.0
        self._monitored_stamp_s: Optional[float] = None

        # Docking terminal contact passthrough flag + TTL
        self._docking_terminal_mode: bool = False
        self._docking_terminal_stamp_s: Optional[float] = None

        # Fail-closed chassis stop state (-1 unknown, 0 clear, 1 pressed)
        self._chassis_stop_state: int = -1

    @property
    def active_source(self) -> str:
        return self._active_source

    @property
    def chassis_stop_state(self) -> int:
        return self._chassis_stop_state

    def update_command(
        self, source: str, linear_x: float, angular_z: float, now_s: float
    ) -> bool:
        if source not in self._channels:
            raise ValueError(f"Unknown cmd_vel source: {source}")
        ch = self._channels[source]
        if not (math.isfinite(linear_x) and math.isfinite(angular_z)):
            # Drop non-finite commands; if this source was active, clear it so it
            # transitions to zero instead of replaying stale nonzero velocity.
            ch.linear_x = 0.0
            ch.angular_z = 0.0
            if self._active_source == source:
                ch.last_rx_s = float(now_s)
                if source == "remote_ctrl":
                    self._remote_vx = 0.0
                    self._remote_wz = 0.0
            else:
                ch.last_rx_s = None
            return False

        vx = float(linear_x)
        wz = float(angular_z)
        if source == "remote_ctrl":
            vx = _clamp(vx, self.remote_linear_x_limit)
            wz = _clamp(wz, self.remote_angular_z_limit)
        ch.linear_x = vx
        ch.angular_z = wz
        ch.last_rx_s = float(now_s)
        return True

    def update_monitored(
        self, linear_x: float, angular_z: float, now_s: float
    ) -> bool:
        if not (math.isfinite(linear_x) and math.isfinite(angular_z)):
            self._monitored_vx = 0.0
            self._monitored_wz = 0.0
            self._monitored_stamp_s = None
            return False
        self._monitored_vx = float(linear_x)
        self._monitored_wz = float(angular_z)
        self._monitored_stamp_s = float(now_s)
        return True

    def update_docking_terminal_mode(self, enabled: bool, now_s: float) -> None:
        self._docking_terminal_mode = bool(enabled)
        self._docking_terminal_stamp_s = float(now_s)

    def update_chassis_stop(self, state: int) -> None:
        self._chassis_stop_state = int(state)

    def _is_channel_fresh(self, ch: _ChannelState, now_s: float) -> bool:
        if ch.last_rx_s is None:
            return False
        age = now_s - ch.last_rx_s
        return 0.0 <= age <= ch.timeout_s

    def _remote_ramping_down(self, ch: _ChannelState, now_s: float) -> bool:
        if self._active_source != "remote_ctrl" or ch.last_rx_s is None:
            return False
        if abs(self._remote_vx) <= 1e-6 and abs(self._remote_wz) <= 1e-6:
            return False
        silence_elapsed = now_s - (ch.last_rx_s + ch.timeout_s)
        return 0.0 <= silence_elapsed <= self.remote_ramp_down_max_s

    def _select_winner(self, now_s: float) -> Tuple[str, bool]:
        for name in self._channel_order:
            ch = self._channels[name]
            fresh = self._is_channel_fresh(ch, now_s)
            if name == "remote_ctrl":
                if fresh:
                    return name, True
                if self._remote_ramping_down(ch, now_s):
                    return name, False
            elif fresh:
                return name, True
        return "idle", False

    def _monitored_is_fresh(self, now_s: float) -> bool:
        if self._monitored_stamp_s is None:
            return False
        age = now_s - self._monitored_stamp_s
        return (
            0.0 <= age <= self.monitored_timeout_s
            and math.isfinite(self._monitored_vx)
            and math.isfinite(self._monitored_wz)
        )

    def _chassis_stop_blocked(self) -> bool:
        return self.require_chassis_stop_clear and (self._chassis_stop_state != 0)

    def step(self, now_s: float) -> ArbiterStepResult:
        now_s = float(now_s)
        if self._last_step_s is None:
            dt = 1.0 / self.publish_rate_hz
        else:
            dt = max(0.0, min(now_s - self._last_step_s, 0.5))
        self._last_step_s = now_s

        prev_source = self._active_source
        winner, winner_fresh = self._select_winner(now_s)
        source_changed = winner != prev_source

        need_heartbeat = (
            self._last_source_pub_s is None
            or (now_s - self._last_source_pub_s) >= self.active_source_heartbeat_s
        )
        publish_active_source = source_changed or need_heartbeat
        if publish_active_source:
            self._last_source_pub_s = now_s

        # Source-switch zero flush whenever leaving a non-idle active owner
        if prev_source != "idle" and source_changed:
            self._remote_vx = 0.0
            self._remote_wz = 0.0
            self._active_source = winner
            if winner == "idle":
                self._idle_zero_until_s = now_s + self.idle_zero_duration_s
            else:
                self._idle_zero_until_s = None
            return ArbiterStepResult(
                active_source=winner,
                publish_arbiter_out=True,
                arbiter_out=(0.0, 0.0),
                publish_safe=True,
                safe_cmd=(0.0, 0.0),
                terminal_dock_active=False,
                source_changed=True,
                publish_active_source=publish_active_source,
            )

        self._active_source = winner

        if winner == "idle":
            self._remote_vx = 0.0
            self._remote_wz = 0.0
            if self._idle_zero_until_s is not None and now_s < self._idle_zero_until_s:
                return ArbiterStepResult(
                    active_source="idle",
                    publish_arbiter_out=True,
                    arbiter_out=(0.0, 0.0),
                    publish_safe=True,
                    safe_cmd=(0.0, 0.0),
                    terminal_dock_active=False,
                    source_changed=source_changed,
                    publish_active_source=publish_active_source,
                )
            self._idle_zero_until_s = None
            return ArbiterStepResult(
                active_source="idle",
                publish_arbiter_out=False,
                arbiter_out=(0.0, 0.0),
                publish_safe=False,
                safe_cmd=(0.0, 0.0),
                terminal_dock_active=False,
                source_changed=source_changed,
                publish_active_source=publish_active_source,
            )

        self._idle_zero_until_s = None
        ch = self._channels[winner]

        if winner == "remote_ctrl":
            if source_changed:
                self._remote_vx = 0.0
                self._remote_wz = 0.0
            target_vx = (
                _clamp(ch.linear_x, self.remote_linear_x_limit)
                if winner_fresh
                else 0.0
            )
            target_wz = (
                _clamp(ch.angular_z, self.remote_angular_z_limit)
                if winner_fresh
                else 0.0
            )
            self._remote_vx = _limit_rate(
                self._remote_vx, target_vx, self.remote_max_accel_lin * dt
            )
            self._remote_wz = _limit_rate(
                self._remote_wz, target_wz, self.remote_max_accel_ang * dt
            )
            if abs(self._remote_vx) < 1e-6:
                self._remote_vx = 0.0
            if abs(self._remote_wz) < 1e-6:
                self._remote_wz = 0.0
            cmd_vx, cmd_wz = self._remote_vx, self._remote_wz
        else:
            self._remote_vx = 0.0
            self._remote_wz = 0.0
            cmd_vx, cmd_wz = ch.linear_x, ch.angular_z

        if not (math.isfinite(cmd_vx) and math.isfinite(cmd_wz)):
            return ArbiterStepResult(
                active_source=winner,
                publish_arbiter_out=True,
                arbiter_out=(0.0, 0.0),
                publish_safe=True,
                safe_cmd=(0.0, 0.0),
                terminal_dock_active=False,
                source_changed=source_changed,
                publish_active_source=publish_active_source,
            )

        chassis_blocked = self._chassis_stop_blocked()
        terminal_flag_fresh = (
            self._docking_terminal_mode is True
            and self._docking_terminal_stamp_s is not None
            and 0.0 <= (now_s - self._docking_terminal_stamp_s)
            <= self.docking_terminal_timeout_s
        )
        within_terminal_bounds = (
            abs(cmd_vx) <= self.terminal_dock_max_linear_x
            and abs(cmd_wz) <= self.terminal_dock_max_angular_z
        )
        terminal_dock_active = (
            winner == "dock"
            and terminal_flag_fresh
            and within_terminal_bounds
            and not chassis_blocked
        )

        if terminal_dock_active:
            safe_vx = _clamp(cmd_vx, self.terminal_dock_max_linear_x)
            safe_wz = _clamp(cmd_wz, self.terminal_dock_max_angular_z)
            return ArbiterStepResult(
                active_source=winner,
                publish_arbiter_out=True,
                arbiter_out=(0.0, 0.0),
                publish_safe=True,
                safe_cmd=(safe_vx, safe_wz),
                terminal_dock_active=True,
                source_changed=source_changed,
                publish_active_source=publish_active_source,
            )

        if chassis_blocked:
            safe_cmd = (0.0, 0.0)
        elif self._monitored_is_fresh(now_s):
            safe_cmd = (self._monitored_vx, self._monitored_wz)
        else:
            safe_cmd = (0.0, 0.0)

        return ArbiterStepResult(
            active_source=winner,
            publish_arbiter_out=True,
            arbiter_out=(cmd_vx, cmd_wz),
            publish_safe=True,
            safe_cmd=safe_cmd,
            terminal_dock_active=False,
            source_changed=source_changed,
            publish_active_source=publish_active_source,
        )


class CmdVelArbiterNode(Node):
    """ROS 2 wrapper around CmdVelArbiter."""

    def __init__(self) -> None:
        if rclpy is None:
            raise RuntimeError("rclpy is not available")
        super().__init__("cmd_vel_arbiter")

        publish_rate = float(self.declare_parameter("publish_rate", 20.0).value)
        channel_timeout = float(self.declare_parameter("channel_timeout_s", 0.5).value)
        remote_lin_limit = float(
            self.declare_parameter("remote_linear_x_limit", 0.30).value
        )
        remote_ang_limit = float(
            self.declare_parameter("remote_angular_z_limit", 0.50).value
        )
        remote_accel_lin = float(
            self.declare_parameter("remote_max_accel_lin", 0.50).value
        )
        remote_accel_ang = float(
            self.declare_parameter("remote_max_accel_ang", 1.00).value
        )
        idle_zero_duration = float(
            self.declare_parameter("idle_zero_duration_s", 0.5).value
        )
        monitored_timeout = float(
            self.declare_parameter("monitored_timeout_s", 0.5).value
        )
        terminal_timeout = float(
            self.declare_parameter("docking_terminal_timeout_s", 0.5).value
        )
        terminal_max_vx = float(
            self.declare_parameter("terminal_dock_max_linear_x", 0.145).value
        )
        terminal_max_wz = float(
            self.declare_parameter("terminal_dock_max_angular_z", 0.36).value
        )
        require_chassis_stop = bool(
            self.declare_parameter("require_chassis_stop_clear", True).value
        )

        self.arbiter_out_topic = str(
            self.declare_parameter("arbiter_out_topic", "/cmd_vel_arbiter_out").value
        )
        self.monitored_topic = str(
            self.declare_parameter("monitored_topic", "/cmd_vel_monitored").value
        )
        self.safe_topic = str(
            self.declare_parameter("safe_topic", "/cmd_vel_safe").value
        )
        self.active_source_topic = str(
            self.declare_parameter(
                "active_source_topic", "/cmd_vel_arbiter/active_source"
            ).value
        )
        self.docking_terminal_topic = str(
            self.declare_parameter(
                "docking_terminal_topic", "/docking_terminal_mode"
            ).value
        )
        self.chassis_stop_topic = str(
            self.declare_parameter("chassis_stop_topic", "/chassis_stop").value
        )

        channels = tuple(
            (
                name,
                str(self.declare_parameter(f"channels.{name}.topic", topic).value),
                float(
                    self.declare_parameter(
                        f"channels.{name}.timeout_s", channel_timeout
                    ).value
                ),
            )
            for name, topic, _ in DEFAULT_CHANNELS
        )

        self.arbiter = CmdVelArbiter(
            channels=channels,
            publish_rate_hz=publish_rate,
            remote_linear_x_limit=remote_lin_limit,
            remote_angular_z_limit=remote_ang_limit,
            remote_max_accel_lin=remote_accel_lin,
            remote_max_accel_ang=remote_accel_ang,
            idle_zero_duration_s=idle_zero_duration,
            monitored_timeout_s=monitored_timeout,
            docking_terminal_timeout_s=terminal_timeout,
            terminal_dock_max_linear_x=terminal_max_vx,
            terminal_dock_max_angular_z=terminal_max_wz,
            require_chassis_stop_clear=require_chassis_stop,
        )

        self._arbiter_out_pub = self.create_publisher(
            Twist, self.arbiter_out_topic, 10
        )
        self._safe_pub = self.create_publisher(Twist, self.safe_topic, 10)
        self._active_source_pub = self.create_publisher(
            String, self.active_source_topic, 10
        )

        for name, topic, _ in channels:
            self.create_subscription(
                Twist,
                topic,
                lambda msg, src=name: self._on_cmd_vel(src, msg),
                10,
            )

        self.create_subscription(
            Twist, self.monitored_topic, self._on_monitored, 10
        )
        self.create_subscription(
            Bool, self.docking_terminal_topic, self._on_docking_terminal, 10
        )

        stop_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(
            Int32, self.chassis_stop_topic, self._on_chassis_stop, stop_qos
        )

        self._timer = self.create_timer(1.0 / publish_rate, self._on_timer)
        self.get_logger().info(
            f"cmd_vel_arbiter started: out={self.arbiter_out_topic}, "
            f"monitored={self.monitored_topic}, safe={self.safe_topic}, "
            f"require_chassis_stop_clear={require_chassis_stop}"
        )

    def _now_s(self) -> float:
        return self.get_clock().now().nanoseconds / 1e9

    @staticmethod
    def _make_twist(vx: float, wz: float):
        msg = Twist()
        msg.linear.x = float(vx)
        msg.angular.z = float(wz)
        return msg

    def _on_cmd_vel(self, source: str, msg) -> None:
        ok = self.arbiter.update_command(
            source, msg.linear.x, msg.angular.z, self._now_s()
        )
        if not ok:
            self.get_logger().warn(
                f"Rejected non-finite Twist on source={source}: "
                f"vx={msg.linear.x}, wz={msg.angular.z}"
            )

    def _on_monitored(self, msg) -> None:
        self.arbiter.update_monitored(
            msg.linear.x, msg.angular.z, self._now_s()
        )

    def _on_docking_terminal(self, msg) -> None:
        self.arbiter.update_docking_terminal_mode(
            bool(msg.data), self._now_s()
        )

    def _on_chassis_stop(self, msg) -> None:
        self.arbiter.update_chassis_stop(int(msg.data))

    def _on_timer(self) -> None:
        res = self.arbiter.step(self._now_s())
        if res.publish_arbiter_out:
            self._arbiter_out_pub.publish(self._make_twist(*res.arbiter_out))
        if res.publish_safe:
            self._safe_pub.publish(self._make_twist(*res.safe_cmd))
        if res.publish_active_source:
            self._active_source_pub.publish(String(data=res.active_source))
        if res.source_changed:
            self.get_logger().info(
                f"cmd_vel_arbiter active_source -> {res.active_source}"
            )

    def publish_stop(self) -> None:
        zero = self._make_twist(0.0, 0.0)
        self._arbiter_out_pub.publish(zero)
        self._safe_pub.publish(zero)


def main(args=None) -> None:
    if rclpy is None:
        raise RuntimeError("rclpy is required to run cmd_vel_arbiter_node")
    rclpy.init(args=args)
    node = CmdVelArbiterNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            node.publish_stop()
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.try_shutdown()


if __name__ == "__main__":
    main()
