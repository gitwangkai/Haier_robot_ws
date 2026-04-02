#!/usr/bin/env python3
"""MotorArmServer: a simple ROS2 server that publishes ArmState,
subscribes to ArmRtCtrlCmd, provides SetPower service and ArmRtCtrl action.

Behavior:
- Starts publishing `/<ns>/arm_state` at startup with current joint angles.
- `SetPower` must be called with True to enable accepting `ArmRtCtrlCmd`
  and `ArmRtCtrl` action goals.
- When powered off incoming commands/goals are ignored/rejected.
- `ArmRtCtrlCmd` messages received while powered and while an RT action
  is active update the current joint angles (simulated instantaneous).
- `ArmRtCtrl` action when accepted sets the server into active realtime
  mode until the goal is canceled or a Stop goal is received.
"""
from __future__ import annotations

import threading
import time
from typing import List, Optional

import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer, GoalResponse, CancelResponse

from std_msgs.msg import Header

from arm_control_interface.srv import SetPower
from arm_control_interface.msg import ArmState, ArmRtCtrlCmd
from arm_control_interface.action import ArmRtCtrl


class MotorArmServer(Node):
    def __init__(self, namespace: str = 'wy_robot1', pub_hz: float = 10.0):
        super().__init__('motor_arm_server')
        self.ns = namespace.strip('/')
        self._pub_hz = float(pub_hz)

        # state
        self._state_lock = threading.Lock()
        self._current_angles: List[float] = [0.0] * 7  # 6 joints + gripper
        # self._current_angles[1] = -1.57  # default elbow bend
        # power flag
        self._powered = False

        # realtime action state
        self._rt_active = False
        self._rt_lock = threading.Lock()
        self._rt_stop_event = threading.Event()
        self._active_goal_handle = None

        # publisher
        self._state_pub = self.create_publisher(ArmState, f'/{self.ns}/arm_state', 10)

        # subscriber for realtime commands
        self._rt_cmd_sub = self.create_subscription(
            ArmRtCtrlCmd, f'/{self.ns}/arm_rt_control_cmd', self._on_rt_cmd, 10
        )

        # services and actions
        self._power_srv = self.create_service(SetPower, f'/{self.ns}/arm_set_power', self._on_set_power)

        # action server
        self._action_server = ActionServer(
            self,
            ArmRtCtrl,
            f'/{self.ns}/arm_rt_control_action',
            execute_callback=self._execute_rt_action,
            goal_callback=self._on_goal,
            cancel_callback=self._on_cancel,
        )

        # start publishing thread
        self._pub_stop = threading.Event()
        self._pub_thread = threading.Thread(target=self._publish_loop, daemon=True)
        self._pub_thread.start()

        self.get_logger().info(f"MotorArmServer initialized in namespace /{self.ns}")

    # ---------- helpers ----------
    def _make_state_msg(self) -> ArmState:
        msg = ArmState()
        try:
            msg.header = Header()
            msg.header.stamp = self.get_clock().now().to_msg()
        except Exception:
            pass
        with self._state_lock:
            msg.arm_mode = 104
            msg.joint_angles = list(self._current_angles)
        return msg

    # ---------- publisher loop ----------
    def _publish_loop(self) -> None:
        period = 1.0 / max(1.0, float(self._pub_hz))
        while not self._pub_stop.is_set():
            msg = self._make_state_msg()
            try:
                self._state_pub.publish(msg)
            except Exception:
                pass
            time.sleep(period)

    # ---------- SetPower service ----------
    def _on_set_power(self, request: SetPower.Request, response: SetPower.Response) -> SetPower.Response:
        try:
            enable = bool(request.power_enable)
        except Exception:
            response.success = False
            response.error = 'bad_request'
            return response

        if enable:
            self._powered = True
            self.get_logger().info('Power enabled')
            response.success = True
            response.error = ''
        else:
            # disable: stop any active realtime session and ignore incoming cmds
            self._powered = False
            self.get_logger().info('Power disabled')
            # request stop of active RT action
            with self._rt_lock:
                self._rt_stop_event.set()
            response.success = True
            response.error = ''
        return response

    # ---------- ArmRtCtrlCmd subscriber ----------
    def _on_rt_cmd(self, msg: ArmRtCtrlCmd) -> None:
        # Only accept commands when powered and RT action is active
        if not self._powered:
            return
        with self._rt_lock:
            if not self._rt_active:
                return
        # print('Received ArmRtCtrlCmd:', msg)
        try:
            joints = list(msg.joint_angles)[:7]
        except Exception:
            return
        while len(joints) < 7:
            joints.append(0.0)
        with self._state_lock:
            self._current_angles = joints

    # ---------- Action server callbacks ----------
    def _on_goal(self, goal_request) -> GoalResponse:
        # goal_request.rt_control_type expected
        if not self._powered:
            self.get_logger().info('Rejecting goal: power_off')
            return GoalResponse.REJECT
        # Only accept if no active goal
        with self._rt_lock:
            if self._rt_active:
                self.get_logger().info('Rejecting goal: another RT session active')
                return GoalResponse.REJECT
            # accept
            return GoalResponse.ACCEPT

    def _on_cancel(self, goal_handle) -> CancelResponse:
        # accept cancel requests
        self.get_logger().info('RT goal cancel requested')
        with self._rt_lock:
            # signal worker to stop
            self._rt_stop_event.set()
            # proactively mark the goal canceled so client cancel futures complete
            try:
                goal_handle.canceled()
            except Exception:
                pass
        return CancelResponse.ACCEPT

    def _rt_worker(self, goal_handle, finished_event: threading.Event, result_container: dict):
        """Worker running RT session in a separate thread."""
        try:
            goal = goal_handle.request
            rt_type = goal.rt_control_type
            self.get_logger().info(f'RT worker started: {rt_type}')

            if str(rt_type).lower() == 'stop':
                with self._rt_lock:
                    self._rt_stop_event.set()
                res = ArmRtCtrl.Result()
                # zero error code
                try:
                    res.error_code.value = 0
                except Exception:
                    pass
                result_container['result'] = res
                finished_event.set()
                return

            with self._rt_lock:
                self._rt_active = True
                self._rt_stop_event.clear()
                self._active_goal_handle = goal_handle

            # loop until stop
            while rclpy.ok() and not self._rt_stop_event.is_set():
                # check cancel
                try:
                    if goal_handle.is_cancel_requested:
                        self.get_logger().info('RT worker detected cancel')
                        break
                except Exception:
                    pass
                time.sleep(0.1)

            # teardown
            with self._rt_lock:
                self._rt_active = False
                self._active_goal_handle = None

            res = ArmRtCtrl.Result()
            try:
                res.error_code.value = 0
            except Exception:
                pass
            result_container['result'] = res
        finally:
            finished_event.set()

    def _execute_rt_action(self, goal_handle):
        """Execute callback that runs the RT worker in a separate thread and waits for completion."""
        # start worker thread and wait for it to finish; handle cancel requests promptly
        finished = threading.Event()
        result_container = {}
        worker = threading.Thread(target=self._rt_worker, args=(goal_handle, finished, result_container), daemon=True)
        worker.start()

        # wait loop — use spin_once so the node processes cancel callbacks
        while not finished.is_set():
            try:
                # allow rclpy to process incoming requests (e.g. cancel callback)
                rclpy.spin_once(self, timeout_sec=0.05)
                if goal_handle.is_cancel_requested:
                    with self._rt_lock:
                        self._rt_stop_event.set()
            except Exception:
                # fallback small sleep to avoid busy loop
                time.sleep(0.05)

        # finished
        result = result_container.get('result', ArmRtCtrl.Result())
        # if cancel was requested, mark canceled
        try:
            if goal_handle.is_cancel_requested:
                goal_handle.canceled()
            else:
                goal_handle.succeed()
        except Exception:
            pass
        self.get_logger().info('RT action finished (threaded)')
        return result

    def destroy(self):
        # stop threads and cleanup
        self._pub_stop.set()
        try:
            self._pub_thread.join(timeout=1.0)
        except Exception:
            pass
        try:
            self._action_server.destroy()
        except Exception:
            pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = MotorArmServer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
