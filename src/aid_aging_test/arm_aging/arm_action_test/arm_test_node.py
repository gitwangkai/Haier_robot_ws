#!/usr/bin/env python3
"""机械臂动作测试节点

提供 ROS2 服务接口，通过 SocketIO 连接到 hair_arm_control 的 Web 控制接口，
每次调用服务即可触发对应的机械臂动作。

提供的服务:
  /arm_test/start_system    - 启动系统
  /arm_test/stop_system     - 停止系统
  /arm_test/execute_action  - 执行指定动作 (request 字段传动作名，如 "HOME")
  /arm_test/stop_action     - 停止当前动作
  /arm_test/get_status      - 获取系统状态
  /arm_test/get_actions     - 获取可用动作列表
  /arm_test/home            - 快捷: 执行 HOME
  /arm_test/shake           - 快捷: 执行 SHAKE
  /arm_test/wave_hand       - 快捷: 执行 WAVE_HAND
  /arm_test/ready           - 快捷: 执行 READY
  /arm_test/pick            - 快捷: 执行 PICK

使用方法:
  ros2 run arm_action_test arm_test_node
  ros2 service call /arm_test/home aid_robot_msgs/srv/AICmd "{cmd: ''}"
  ros2 service call /arm_test/execute_action aid_robot_msgs/srv/AICmd "{cmd: 'SHAKE'}"
"""

import json
import os
import threading
import time
from typing import Any, Dict, List, Optional

import rclpy
from rclpy.node import Node
from rclpy.callback_groups import ReentrantCallbackGroup

from aid_robot_msgs.srv import AICmd

try:
    import socketio
    _SIO_AVAILABLE = True
except ImportError:
    _SIO_AVAILABLE = False

if _SIO_AVAILABLE:
    import requests
    from requests.adapters import HTTPAdapter
    from urllib3.util.retry import Retry

    def _make_http_session():
        """创建短超时、少重试的 HTTP 会话，用于 SocketIO 快速失败。"""
        session = requests.Session()
        retry = Retry(total=1, backoff_factor=0.1, status_forcelist=[])
        adapter = HTTPAdapter(max_retries=retry, pool_connections=1, pool_maxsize=1)
        session.mount('http://', adapter)
        session.mount('https://', adapter)
        return session


class SocketIOBridge:
    """封装与 hair_arm_control Web 控制接口的 SocketIO 通信。"""

    def __init__(self, server_url: str, timeout: float = 10.0, logger=None):
        if not _SIO_AVAILABLE:
            raise RuntimeError('缺少 python-socketio，请安装: pip install "python-socketio[client]"')

        self._url = server_url
        self._timeout = timeout
        self._logger = logger

        self.sio = socketio.Client(
            reconnection=True, logger=False, engineio_logger=False,
            http_session=_make_http_session(),
        )

        self.last_status: Optional[Dict[str, Any]] = None
        self.available_actions: List[Dict[str, Any]] = []
        self._connected = False

        self._ev_connected = threading.Event()
        self._ev_status = threading.Event()
        self._ev_actions = threading.Event()

        self._poll_stop = threading.Event()
        self._poll_thread: Optional[threading.Thread] = None

        self._register_handlers()

    def _log(self, msg: str):
        if self._logger:
            self._logger.info(msg)

    def _register_handlers(self):
        @self.sio.event
        def connect():
            self._connected = True
            self._ev_connected.set()
            self._log('SocketIO 已连接')

        @self.sio.event
        def disconnect():
            self._connected = False
            self._log('SocketIO 连接断开')

        @self.sio.on('status_update')
        def on_status(data):
            self.last_status = data
            self._ev_status.set()

        @self.sio.on('available_actions')
        def on_actions(data):
            actions = data.get('actions', []) if isinstance(data, dict) else []
            self.available_actions = actions
            self._ev_actions.set()

        @self.sio.on('error_message')
        def on_error(data):
            self._log(f'服务器错误: {data}')

        @self.sio.on('action_status_update')
        def on_action_status(data):
            pass

        @self.sio.on('log_update')
        def on_log(data):
            msg = data.get('message', '') if isinstance(data, dict) else str(data)
            self._log(f'远端日志: {msg}')

    def connect(self, timeout: float = None) -> bool:
        t = timeout if timeout is not None else self._timeout
        try:
            self.sio.connect(self._url, transports=['polling'], wait_timeout=t)
            if not self._ev_connected.wait(t):
                self._log('连接超时')
                return False
            self._start_poller()
            return True
        except Exception as e:
            self._log(f'连接失败: {e}')
            return False

    def disconnect(self):
        self._stop_poller()
        if self.sio.connected:
            self.sio.disconnect()

    @property
    def is_connected(self) -> bool:
        return self._connected and self.sio.connected

    def _start_poller(self):
        if self._poll_thread and self._poll_thread.is_alive():
            return
        self._poll_stop.clear()

        def _loop():
            while not self._poll_stop.is_set():
                try:
                    if self.sio.connected:
                        self.sio.emit('get_status')
                except Exception:
                    pass
                self._poll_stop.wait(1.0)

        self._poll_thread = threading.Thread(target=_loop, daemon=True)
        self._poll_thread.start()

    def _stop_poller(self):
        self._poll_stop.set()
        if self._poll_thread and self._poll_thread.is_alive():
            self._poll_thread.join(timeout=2.0)

    def _wait_event(self, event: threading.Event, timeout: float = None) -> bool:
        return event.wait(timeout or self._timeout)

    # ------------------------------------------------------------------
    # 高层接口
    # ------------------------------------------------------------------
    def start_system(self) -> str:
        if not self.is_connected:
            return json.dumps({'success': False, 'error': '未连接'})
        self.sio.emit('start_system')
        deadline = time.time() + 30.0
        while time.time() < deadline:
            self._ev_status.clear()
            self._ev_status.wait(1.0)
            if self.last_status and self.last_status.get('is_started'):
                return json.dumps({'success': True, 'status': 'started'})
        return json.dumps({'success': False, 'error': '启动超时'})

    def stop_system(self) -> str:
        if not self.is_connected:
            return json.dumps({'success': False, 'error': '未连接'})
        self.sio.emit('stop_system')
        deadline = time.time() + 30.0
        while time.time() < deadline:
            self._ev_status.clear()
            self._ev_status.wait(1.0)
            if self.last_status and not self.last_status.get('is_started'):
                return json.dumps({'success': True, 'status': 'stopped'})
        return json.dumps({'success': False, 'error': '停止超时'})

    def execute_action(self, action_name: str, loop_mode: str = 'once') -> str:
        if not self.is_connected:
            return json.dumps({'success': False, 'error': '未连接'})
        self.sio.emit('execute_action', {
            'action_name': action_name,
            'loop_mode': loop_mode,
        })
        # 等待动作被接收
        deadline = time.time() + 10.0
        while time.time() < deadline:
            self._ev_status.clear()
            self._ev_status.wait(1.0)
            if self.last_status:
                action_status = self.last_status.get('action_status') or {}
                if isinstance(action_status, dict) and action_status.get('is_executing'):
                    return json.dumps({
                        'success': True,
                        'action': action_name,
                        'status': 'executing',
                    })
        return json.dumps({'success': True, 'action': action_name, 'status': 'sent'})

    def stop_action(self) -> str:
        if not self.is_connected:
            return json.dumps({'success': False, 'error': '未连接'})
        self.sio.emit('stop_action')
        return json.dumps({'success': True, 'status': 'stop_sent'})

    def get_status(self) -> str:
        if not self.is_connected:
            return json.dumps({'success': False, 'error': '未连接'})
        self._ev_status.clear()
        self.sio.emit('get_status')
        self._wait_event(self._ev_status)
        return json.dumps({
            'success': True,
            'status': self.last_status or {},
        }, ensure_ascii=False)

    def get_available_actions(self) -> str:
        if not self.is_connected:
            return json.dumps({'success': False, 'error': '未连接'})
        self._ev_actions.clear()
        self.sio.emit('get_available_actions')
        self._wait_event(self._ev_actions)
        return json.dumps({
            'success': True,
            'actions': self.available_actions,
        }, ensure_ascii=False)

    def wait_action_completed(self, timeout: float = 120.0) -> str:
        deadline = time.time() + timeout
        while time.time() < deadline:
            self._ev_status.clear()
            self._ev_status.wait(1.0)
            action_status = (self.last_status or {}).get('action_status') or {}
            if isinstance(action_status, dict):
                if not action_status.get('is_executing') and (action_status.get('queue_length') or 0) == 0:
                    return json.dumps({'success': True, 'status': 'completed'})
        return json.dumps({'success': False, 'error': '等待完成超时'})


class ArmTestNode(Node):
    """机械臂动作测试 ROS2 节点。

    提供一组 ROS2 服务，内部通过 SocketIO 桥接到
    hair_arm_control 的 HandleFixingOperationNode。
    """

    def __init__(self):
        super().__init__('arm_test_node')

        # 参数
        self.declare_parameter('server_url', 'http://127.0.0.1:8082')
        self.declare_parameter('timeout', 10.0)
        self.declare_parameter('auto_connect', True)

        server_url = str(self.get_parameter('server_url').value)
        timeout = float(self.get_parameter('timeout').value)
        auto_connect = bool(self.get_parameter('auto_connect').value)

        if not _SIO_AVAILABLE:
            self.get_logger().fatal(
                '缺少 python-socketio，请安装: pip install "python-socketio[client]"'
            )
            raise RuntimeError('缺少 python-socketio')

        # SocketIO 桥接
        self._bridge = SocketIOBridge(
            server_url=server_url,
            timeout=timeout,
            logger=self.get_logger(),
        )

        # 回调组 - 使用 Reentrant 以支持并发服务调用
        cb_group = ReentrantCallbackGroup()

        # 核心服务
        self.create_service(
            AICmd, '/arm_test/start_system',
            self._handle_start_system, callback_group=cb_group)
        self.create_service(
            AICmd, '/arm_test/stop_system',
            self._handle_stop_system, callback_group=cb_group)
        self.create_service(
            AICmd, '/arm_test/execute_action',
            self._handle_execute_action, callback_group=cb_group)
        self.create_service(
            AICmd, '/arm_test/stop_action',
            self._handle_stop_action, callback_group=cb_group)
        self.create_service(
            AICmd, '/arm_test/get_status',
            self._handle_get_status, callback_group=cb_group)
        self.create_service(
            AICmd, '/arm_test/get_actions',
            self._handle_get_actions, callback_group=cb_group)
        self.create_service(
            AICmd, '/arm_test/wait_complete',
            self._handle_wait_complete, callback_group=cb_group)
        self.create_service(
            AICmd, '/arm_test/connect',
            self._handle_connect, callback_group=cb_group)

        # 快捷动作服务
        self._action_shortcuts = ['HOME', 'SHAKE', 'WAVE_HAND', 'READY', 'PICK']
        for action_name in self._action_shortcuts:
            srv_name = f'/arm_test/{action_name.lower()}'
            self.create_service(
                AICmd, srv_name,
                self._make_shortcut_handler(action_name),
                callback_group=cb_group)

        self.get_logger().info(f'ArmTestNode 已启动，目标服务器: {server_url}')
        self.get_logger().info('提供的服务:')
        self.get_logger().info('  /arm_test/connect         - 连接到控制服务器')
        self.get_logger().info('  /arm_test/start_system    - 启动系统')
        self.get_logger().info('  /arm_test/stop_system     - 停止系统')
        self.get_logger().info('  /arm_test/execute_action  - 执行动作 (request=动作名)')
        self.get_logger().info('  /arm_test/stop_action     - 停止当前动作')
        self.get_logger().info('  /arm_test/get_status      - 获取状态')
        self.get_logger().info('  /arm_test/get_actions     - 获取可用动作')
        self.get_logger().info('  /arm_test/wait_complete   - 等待动作完成')
        for name in self._action_shortcuts:
            self.get_logger().info(f'  /arm_test/{name.lower():16s} - 快捷执行 {name}')

        # 停止事件（用于优雅退出）
        self._stop_event = threading.Event()

        # 自动连接
        if auto_connect and _SIO_AVAILABLE:
            self._auto_connect_thread = threading.Thread(
                target=self._auto_connect, daemon=True)
            self._auto_connect_thread.start()

    def _auto_connect(self):
        """后台自动重连并启动系统（支持快速退出）。"""
        while rclpy.ok() and not self._stop_event.is_set():
            if not self._bridge.is_connected:
                self.get_logger().info('尝试连接控制服务器...')
                if self._bridge.connect(timeout=3.0):
                    self.get_logger().info('已连接到控制服务器')
                    # # 等待 30 秒后再自动启动系统
                    # self.get_logger().info('等待 30 秒后自动启动系统...')
                    # if self._stop_event.wait(30.0):
                    #     break
                    # self.get_logger().info('正在自动启动系统...')
                    # result = self._bridge.start_system()
                    # try:
                    #     data = json.loads(result)
                    #     if data.get('success'):
                    #         self.get_logger().info('系统已自动启动')
                    #     else:
                    #         self.get_logger().warn(f'系统自动启动失败: {data.get("error", "未知错误")}')
                    # except json.JSONDecodeError:
                    #     self.get_logger().warn(f'系统启动返回异常: {result}')
                else:
                    self.get_logger().warn('连接失败，5 秒后重试')
                    if self._stop_event.wait(5.0):
                        break
                    continue
            if self._stop_event.wait(3.0):
                break

    # ------------------------------------------------------------------
    # 辅助方法
    # ------------------------------------------------------------------
    def _set_response(self, response, bridge_result: str):
        """解析 bridge 返回的 JSON 并设置 AICmd 响应字段。"""
        try:
            data = json.loads(bridge_result)
            response.success = data.get('success', False)
            response.message = json.dumps(data, ensure_ascii=False)
        except (json.JSONDecodeError, TypeError):
            response.success = False
            response.message = bridge_result

    def _set_ok(self, response, message: str = ''):
        response.success = True
        response.message = message

    def _set_err(self, response, message: str):
        response.success = False
        response.message = message

    # ------------------------------------------------------------------
    # 服务回调
    # ------------------------------------------------------------------
    def _handle_connect(self, request, response):
        if self._bridge.is_connected:
            self._set_ok(response, json.dumps({'status': 'already_connected'}, ensure_ascii=False))
        elif self._bridge.connect():
            self._set_ok(response, json.dumps({'status': 'connected'}, ensure_ascii=False))
        else:
            self._set_err(response, '连接失败')
        return response

    def _handle_start_system(self, request, response):
        self.get_logger().info('收到 start_system 请求')
        self._set_response(response, self._bridge.start_system())
        return response

    def _handle_stop_system(self, request, response):
        self.get_logger().info('收到 stop_system 请求')
        self._set_response(response, self._bridge.stop_system())
        return response

    def _handle_execute_action(self, request, response):
        action_name = request.cmd.strip()
        if not action_name:
            self._set_err(response, '请在 cmd 字段指定动作名 (如 HOME, SHAKE, WAVE_HAND)')
            return response

        # 支持 JSON 格式: {"action": "HOME", "loop_mode": "once"}
        loop_mode = 'once'
        try:
            params = json.loads(action_name)
            if isinstance(params, dict):
                action_name = params.get('action', params.get('action_name', ''))
                loop_mode = params.get('loop_mode', 'once')
        except (json.JSONDecodeError, ValueError):
            pass

        self.get_logger().info(f'收到 execute_action 请求: {action_name} (mode={loop_mode})')
        self._set_response(response, self._bridge.execute_action(action_name, loop_mode))
        return response

    def _handle_stop_action(self, request, response):
        self.get_logger().info('收到 stop_action 请求')
        self._set_response(response, self._bridge.stop_action())
        return response

    def _handle_get_status(self, request, response):
        self._set_response(response, self._bridge.get_status())
        return response

    def _handle_get_actions(self, request, response):
        self._set_response(response, self._bridge.get_available_actions())
        return response

    def _handle_wait_complete(self, request, response):
        timeout = 120.0
        if request.cmd.strip():
            try:
                timeout = float(request.cmd.strip())
            except ValueError:
                pass
        self.get_logger().info(f'等待动作完成 (timeout={timeout}s)')
        self._set_response(response, self._bridge.wait_action_completed(timeout))
        return response

    def _make_shortcut_handler(self, action_name: str):
        def handler(request, response):
            self.get_logger().info(f'收到快捷动作请求: {action_name}')
            self._set_response(response, self._bridge.execute_action(action_name))
            return response
        return handler

    def destroy_node(self):
        # 停止自动重连线程
        self._stop_event.set()
        if hasattr(self, '_auto_connect_thread') and self._auto_connect_thread.is_alive():
            self._auto_connect_thread.join(timeout=5.0)
        self._bridge.disconnect()
        super().destroy_node()


def main(args=None):
    # rclpy 日志文件名通常是 python3_<pid>_<timestamp>.log，
    # 按节点名放入独立目录，便于现场直接定位。
    log_root = os.environ.get('ROS_LOG_DIR', os.path.expanduser('~/.ros/log'))
    node_log_dir = os.path.join(log_root, 'arm_test_node')
    os.makedirs(node_log_dir, exist_ok=True)
    os.environ['ROS_LOG_DIR'] = node_log_dir

    rclpy.init(args=args)
    node = ArmTestNode()
    try:
        executor = rclpy.executors.MultiThreadedExecutor(num_threads=4)
        executor.add_node(node)
        # 用 spin_once 循环替代 spin()，确保主线程能及时响应 Ctrl+C
        while rclpy.ok():
            executor.spin_once(timeout_sec=0.5)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
