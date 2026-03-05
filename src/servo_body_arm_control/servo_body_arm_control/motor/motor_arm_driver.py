"""Motor arm driver ROS2 interface adapter.


This module is intended to be imported and used from code that already
initialised rclpy and created a Node instance.
"""

from __future__ import annotations

import threading
import copy
import time
from typing import List, Optional

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor, ExternalShutdownException

from std_msgs.msg import Header

from arm_control_interface.srv import SetPower
from arm_control_interface.msg import ArmState, ArmRtCtrlCmd
from arm_control_interface.action import ArmRtCtrl


class MotorArmDriver:
	"""Adapter exposing power, state and real-time control interfaces.

	The driver re-uses an existing ROS2 `Node` instance passed at
	construction time so it integrates into the user's node (e.g. `VRSystem`).
	"""

	def __init__(self, node: Node, namespace: str = "wy_robot1", rt_freq: float = 50.0):
		self.node = node
		self.ns = namespace.strip('/')
		self._rt_freq = float(rt_freq)

		# State storage
		self._state_lock = threading.Lock()
		self._latest_state: Optional[ArmState] = None

		# event set whenever a state message is received
		self._state_event = threading.Event()

		# Target angles (externally set) with lock
		self._target_lock = threading.Lock()
		self._target_angles: List[float] = []

		# ROS interfaces (created on start)
		self._state_sub = None
		self._rt_pub = None
		self._power_client = None
		self._rt_action_client: Optional[ActionClient] = None

		# RT publish thread
		self._rt_thread: Optional[threading.Thread] = None
		self._rt_thread_stop = threading.Event()

		# internal executor for processing node callbacks if caller doesn't spin
		self._executor: Optional[SingleThreadedExecutor] = None
		self._executor_thread: Optional[threading.Thread] = None

		# RT action lifecycle
		self._rt_goal_handle = None
		self._rt_active = False

		# Flags
		self._started = False

		# track last seen arm_mode to log changes
		self._last_arm_mode: Optional[int] = None
		self._mode_map = {
			100: '初始化',
			101: '待机',
			102: '开机中',
			103: '关机中',
			104: '空闲',
			105: 'MoveJ',
			106: 'MoveL',
			107: 'MoveCart',
			109: '实时控制',
			120: '告警',
		}
		self.__init_success = False

	def _topic(self, name: str) -> str:
		return f"/{self.ns}/{name}"

	def start(self) -> None:
		"""Create subscriptions/publishers/clients and start RT publish thread."""
		if self._started:
			return

		# If the caller hasn't arranged to spin the node, create an internal executor
		# to ensure callbacks and action/service responses are processed.
		if self._executor is None:
			self._executor = SingleThreadedExecutor()
			try:
				self._executor.add_node(self.node)
			except Exception:
				# If add_node fails (node already in another executor), drop internal executor
				self._executor = None
			else:
				self._executor_thread = threading.Thread(target=self._run_internal_executor, daemon=True)
				self._executor_thread.start()

		# subscriptions/publishers/clients
		self._state_sub = self.node.create_subscription(
			ArmState, self._topic('A6_state'), self._on_state, 10
		)
		self._rt_pub = self.node.create_publisher(ArmRtCtrlCmd, self._topic('A6_rt_control_cmd'), 10)
		self._power_client = self.node.create_client(SetPower, self._topic('A6_set_power'))
		self._rt_action_client = ActionClient(self.node, ArmRtCtrl, self._topic('A6_rt_control_action'))

		self._rt_thread_stop.clear()
		self._rt_thread = threading.Thread(target=self._rt_publish_loop, daemon=True)
		self._rt_thread.start()

		self._started = True

	def _run_internal_executor(self) -> None:
		"""Run the internal executor spin and handle shutdown cleanly."""
		try:
			if self._executor is not None:
				self._executor.spin()
		except ExternalShutdownException:
			return
		except Exception as e:
			try:
				self.node.get_logger().error(f'Internal executor stopped: {e}')
			except Exception:
				print('Internal executor stopped:', e)



	def stop(self) -> None:
		"""Stop background thread and tear down references (node-owned resources remain)."""
		if not self._started:
			return
		self.stop_rt_control()
		self._rt_thread_stop.set()
		if self._rt_thread is not None:
			self._rt_thread.join(timeout=1.0)

		if self._executor_thread is not None:
			self._executor_thread.join(timeout=1.0)
		self._executor_thread = None
		self._started = False

	def _on_state(self, msg: ArmState) -> None:
		with self._state_lock:
			self._latest_state = copy.deepcopy(msg)

		try:
			mode = int(msg.arm_mode)
		except Exception:
			mode = None
		if mode is not None and mode != self._last_arm_mode:
			prev = self._mode_map.get(self._last_arm_mode, str(self._last_arm_mode)) if self._last_arm_mode is not None else 'None'
			curr = self._mode_map.get(mode, str(mode))
			try:
				self.node.get_logger().info(f"Arm mode change: {prev} -> {curr}")
			except Exception:
				print(f"Arm mode change: {prev} -> {curr}")
			self._last_arm_mode = mode
		try:
			self._state_event.set()
		except Exception:
			pass

	def get_latest_state(self) -> Optional[ArmState]:
		with self._state_lock:
			return copy.deepcopy(self._latest_state) if self._latest_state is not None else None

	def get_current_joint_angles(self) -> List[float]:
		st = self.get_latest_state()
		if st is None:
			return []
		return list(st.joint_angles)

	# ---- Power service ----
	def set_power(self, enable: bool, timeout: float = 2.0) -> (bool, str):
		"""Call the `arm_set_power` service to enable/disable arm power.

		Returns (success, error_message).
		"""
		if self._power_client is None:
			raise RuntimeError('Driver not started; call start() first')

		self.node.get_logger().info(f'Setting power to {"ON" if enable else "OFF"} timeout={timeout:.1f}s')
		waited = 0.0
		poll = 0.05
		while not self._power_client.wait_for_service(timeout_sec=poll):
			waited += poll
			if waited >= timeout:
				return False, 'service_unavailable'

		req = SetPower.Request()
		req.power_enable = bool(enable)
		fut = self._power_client.call_async(req)

		# wait for response without calling spin functions (external spinner may run)
		done = threading.Event()
		fut.add_done_callback(lambda _f, ev=done: ev.set())
		if not done.wait(timeout):
			return False, 'call_timeout'
		if fut.result() is None:
			return False, 'call_failed'
		res = fut.result()
		# direct field access to response fields
		return bool(res.success), res.error

	def initialize_power_and_wait(self, power_enable: bool = True, timeout: float = 10.0) -> (bool, str):
		self.node.get_logger().info('Initializing power and waiting for valid state...')
		if not self._started:
			self.start()

		# clear previous event
		self._state_event.clear()

		ok, err = True, ''
		if power_enable:
			ok, err = self.set_power(True, timeout=1.0)
			if not ok:
				return False, f'set_power_failed:{err}'
			else:
				self.set_power(True, timeout=1.0)

		start = time.time()
		while rclpy.ok():
			remaining = timeout - (time.time() - start)
			if remaining <= 0:
				return False, 'state_wait_timeout'
			# wait for next state message
			if not self._state_event.wait(remaining):
				return False, 'state_wait_timeout'
			self._state_event.clear()
			st = self.get_latest_state()
			if st is None:
				continue
			valid = (len(st.joint_angles) >= 6 and st.arm_mode == 104)
			if valid:
				ok, msg = self.start_rt_control('MotionJoint')
				if not ok:
					return False, f'start_rt_failed:{msg}'
				return True, 'ok'


	def start_rt_control(self, rt_control_type: str = 'MotionJoint', timeout: float = 2.0) -> (bool, str):
		"""Send goal to ArmRtCtrl action to begin real-time control session."""
		if self._rt_action_client is None:
			raise RuntimeError('Driver not started; call start() first')

		# wait for server
		waited = 0.0
		poll = 0.05
		while not self._rt_action_client.wait_for_server(timeout_sec=poll):
			waited += poll
			if waited >= timeout:
				return False, 'action_server_unavailable'

		goal_msg = ArmRtCtrl.Goal()
		goal_msg.rt_control_type = str(rt_control_type)

		send_goal_future = self._rt_action_client.send_goal_async(goal_msg)
		# wait for send_goal_future using an event so we don't call spin while external code may be spinning
		done = threading.Event()
		send_goal_future.add_done_callback(lambda _f, ev=done: ev.set())
		if not done.wait(timeout):
			return False, 'send_goal_timeout'
		goal_handle = send_goal_future.result()
		if not goal_handle.accepted:
			return False, 'goal_rejected'
		self._rt_goal_handle = goal_handle
		self._rt_active = True
		result_future = goal_handle.get_result_async()
		result_future.add_done_callback(self._rt_result_done_cb)
		return True, 'accepted'

	def stop_rt_control(self, timeout: float = 2.0) -> (bool, str):
		"""Send a stop request for realtime control by sending a 'Stop' goal.

		The exact semantics of stopping depend on the controller implementation.
		"""
		# If there is an active goal, request cancel; otherwise request Stop goal
		if self._rt_goal_handle is not None:
			self.node.get_logger().info('Requesting real-time control cancel...')
			cancel_future = self._rt_goal_handle.cancel_goal_async()
			done = threading.Event()
			cancel_future.add_done_callback(lambda _f, ev=done: ev.set())
			if not done.wait(timeout):
				return False, 'cancel_timeout'
			self._rt_active = False
			self._rt_goal_handle = None
			self.node.get_logger().info('Real-time control cancel requested')
			return True, 'cancel_requested'
		return True, 'no_active_goal'

	def _rt_result_done_cb(self, future):
		self.node.get_logger().info('Real-time control action completed')
		try:
			res = future.result()
			self.node.get_logger().info(f'Action result error_location: {res.error_location}, error_description: {res.error_description} error_code:{res.error_code}')
		except Exception as ex:
			self.node.get_logger().info(f'control action result exception {ex}')
			res = None
		self._rt_active = False
		self._rt_goal_handle = None

	# ---- Target angles management ----
	def set_target_angles(self, angles: List[float]) -> None:
		with self._target_lock:
			self._target_angles = list(angles)

	def __get_target_angles(self) -> List[float]:
		with self._target_lock:
			return list(self._target_angles)
		
	def set_init_success(self, success: bool, angles) -> None:
		with self._target_lock:
			self._target_angles = list(angles)
		self.__init_success = success

	def _rt_publish_loop(self) -> None:
		loop_period = 1.0 / max(1.0, float(self._rt_freq))
		next_loop_time = time.perf_counter()
		while not self._rt_thread_stop.is_set():
			next_loop_time += loop_period
			now = time.perf_counter()
			sleep_time = next_loop_time - now
			if sleep_time > 0:
				time.sleep(sleep_time)
			else: 
				next_loop_time = now
			if not self._rt_active or self.__init_success is False:
				continue
			# prepare message
			angles = self.__get_target_angles()
			msg = ArmRtCtrlCmd()
			msg.header = Header()
			try:
				now = self.node.get_clock().now()
				msg.header.stamp = now.to_msg()
			except Exception:
				pass
			msg.joint_angles = list(angles)
			try:
				if self._rt_pub is not None:
					self._rt_pub.publish(msg)
			except Exception:
				pass


