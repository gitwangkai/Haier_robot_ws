#!/usr/bin/env python3
"""Socket.IO 客户端测试脚本(Web 控制接口）

覆盖事件：
- start_system
- stop_system
- get_status
- get_available_actions
- execute_action
- stop_action

使用示例：
python3 web_control_client_test.py --url http://127.0.0.1:8082 --action HOME
"""

import argparse
import json
import threading
import time
from typing import Any, Dict, List, Optional

try:
    import socketio
except ImportError as e:  # pragma: no cover
    raise SystemExit(
        "缺少依赖 python-socketio,请先安装:pip install \"python-socketio[client]\""
    ) from e


class WebControlTestClient:
    def __init__(self, server_url: str, timeout: float = 8.0) -> None:
        self.server_url = server_url
        self.timeout = timeout
        self._start_timeout = 30.0
        self._action_timeout = 30.0
        self._poll_interval = 1.0

        self.sio = socketio.Client(reconnection=True, logger=False, engineio_logger=False)

        self.last_status: Optional[Dict[str, Any]] = None
        self.available_actions: List[Dict[str, Any]] = []
        self.last_error: Optional[Dict[str, Any]] = None
        self.last_log_message: str = ""

        self.ev_connected = threading.Event()
        self.ev_status = threading.Event()
        self.ev_actions = threading.Event()
        self.ev_action_status = threading.Event()
        self.ev_log = threading.Event()

        self._poll_stop = threading.Event()
        self._poll_thread: Optional[threading.Thread] = None

        self._register_handlers()

    def _register_handlers(self) -> None:
        @self.sio.event
        def connect() -> None:
            print("✅ 已连接服务器")
            self.ev_connected.set()

        @self.sio.event
        def disconnect() -> None:
            print("⚠️ 连接已断开")

        @self.sio.on("error_message")
        def on_error(data: Dict[str, Any]) -> None:
            self.last_error = data
            msg_type = data.get("type", "error") if isinstance(data, dict) else "error"
            icon = "ℹ️" if msg_type == "info" else ("⚠️" if msg_type == "warning" else "❌")
            print(f"{icon} 服务器消息: {data}")

        @self.sio.on("status_update")
        def on_status_update(data: Dict[str, Any]) -> None:
            self.last_status = data
            # print(f"📊 status_update: {json.dumps(data, ensure_ascii=False)}")
            self.ev_status.set()

        @self.sio.on("available_actions")
        def on_available_actions(data: Dict[str, Any]) -> None:
            actions = data.get("actions", []) if isinstance(data, dict) else []
            self.available_actions = actions
            print(f"🎭 available_actions: {json.dumps(actions, ensure_ascii=False)}")
            self.ev_actions.set()

        @self.sio.on("action_status_update")
        def on_action_status_update(data: Dict[str, Any]) -> None:
            # print(f"🤖 action_status_update: {json.dumps(data, ensure_ascii=False)}")
            self.ev_action_status.set()

        @self.sio.on("log_update")
        def on_log_update(data: Dict[str, Any]) -> None:
            msg = data.get("message", "") if isinstance(data, dict) else str(data)
            self.last_log_message = msg
            self.ev_log.set()
            print(f"📝 日志: {msg}")

    def connect(self) -> None:
        self.sio.connect(self.server_url, transports=["polling"], wait_timeout=self.timeout)
        if not self.ev_connected.wait(self.timeout):
            raise TimeoutError("连接超时")
        self.start_status_poller()

    def close(self) -> None:
        self.stop_status_poller()
        if self.sio.connected:
            self.sio.disconnect()

    def start_status_poller(self) -> None:
        if self._poll_thread and self._poll_thread.is_alive():
            return

        self._poll_stop.clear()

        def _poll_loop() -> None:
            while not self._poll_stop.is_set():
                try:
                    if self.sio.connected:
                        self.sio.emit("get_status")
                except Exception:
                    pass
                self._poll_stop.wait(self._poll_interval)

        self._poll_thread = threading.Thread(target=_poll_loop, daemon=True)
        self._poll_thread.start()

    def stop_status_poller(self) -> None:
        self._poll_stop.set()
        if self._poll_thread and self._poll_thread.is_alive():
            self._poll_thread.join(timeout=1.5)

    def _wait(self, event: threading.Event, name: str, timeout: float=None) -> None:
        if timeout is None:
            timeout = self.timeout
        if not event.wait(timeout):
            raise TimeoutError(f"等待事件超时: {name}")

    def _wait_system_state(self, target_started: bool, timeout: float) -> None:
        """通过 status_update 等待系统状态。"""
        deadline = time.time() + timeout
        while time.time() < deadline:
            remain = max(0.2, min(1.0, deadline - time.time()))
            self.ev_status.clear()
            self.ev_status.wait(remain)
            if self.last_status and self.last_status.get("is_started") is target_started:
                return
        state_str = "启动" if target_started else "停止"
        raise TimeoutError(f"等待系统{state_str}状态超时")

    def _is_action_active(self, action_name: str) -> bool:
        if not self.last_status:
            return False
        action_status = self.last_status.get("action_status") or {}
        if not isinstance(action_status, dict):
            return False
        if action_status.get("is_executing"):
            return True
        if action_status.get("action_name") == action_name:
            return True
        if (action_status.get("queue_length") or 0) > 0:
            return True
        queued_actions = action_status.get("queued_actions") or []
        return action_name in queued_actions

    def _wait_action_accepted(self, action_name: str, timeout: float) -> None:
        """仅基于状态等待动作被接收（执行中或进入队列）。"""
        deadline = time.time() + timeout
        while time.time() < deadline:
            self.ev_status.clear()
            self.ev_status.wait(1.0)
            if self._is_action_active(action_name):
                return

        raise TimeoutError("等待动作接收超时（状态未反映入队/执行）")

    def wait_action_completed(self, timeout: float = 60.0) -> None:
        """仅基于状态等待动作执行完成（无执行且队列为空）。"""
        deadline = time.time() + timeout
        while time.time() < deadline:
            self.ev_status.clear()
            self.ev_status.wait(1.0)
            action_status = (self.last_status or {}).get("action_status") or {}
            if not isinstance(action_status, dict):
                continue
            is_executing = bool(action_status.get("is_executing"))
            queue_length = int(action_status.get("queue_length") or 0)
            if not is_executing and queue_length == 0:
                return
        raise TimeoutError("等待动作完成超时")

    def get_status(self) -> Dict[str, Any]:
        self.ev_status.clear()
        self.sio.emit("get_status")
        self._wait(self.ev_status, "status_update")
        return self.last_status or {}

    def get_available_actions(self) -> List[Dict[str, Any]]:
        self.ev_actions.clear()
        self.sio.emit("get_available_actions")
        self._wait(self.ev_actions, "available_actions")
        return self.available_actions

    def start_system(self) -> None:
        # 已经启动则直接返回，避免不必要等待
        if self.last_status and self.last_status.get("is_started"):
            print("ℹ️ 系统已是启动状态，跳过 start_system")
            return
        self.sio.emit("start_system")
        # 不再先盲等长超时，直接状态轮询兜底，可显著减少等待时间
        self._wait_system_state(target_started=True, timeout=self._start_timeout)

    def stop_system(self) -> None:
        # 已经停止则直接返回，避免不必要等待
        if self.last_status and (not self.last_status.get("is_started")):
            print("ℹ️ 系统已是停止状态，跳过 stop_system")
            return
        self.sio.emit("stop_system")
        # 不再先盲等长超时，直接状态轮询兜底，可显著减少等待时间
        self._wait_system_state(target_started=False, timeout=self._start_timeout)

    def execute_action(self, action_name: str, loop_mode: str = "once") -> None:
        self.ev_action_status.clear()
        self.ev_log.clear()
        self.sio.emit("execute_action", {"action_name": action_name, "loop_mode": loop_mode})
        # 仅按状态判断动作是否被接收
        self._wait_action_accepted(action_name=action_name, timeout=self._action_timeout)

    def stop_action(self) -> None:
        self.sio.emit("stop_action")


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Web 控制接口 Socket.IO 客户端测试")
    parser.add_argument("--url", default="http://127.0.0.1:8082", help="服务器地址")
    parser.add_argument("--action", default=None, help="要执行的动作名，默认自动选择第一个")
    parser.add_argument(
        "--loop-mode",
        choices=["once", "loop"],
        default="once",
        help="动作执行模式",
    )
    parser.add_argument(
        "--action-run-seconds",
        type=float,
        default=2.0,
        help="execute_action 后等待多少秒再发送 stop_action",
    )
    parser.add_argument(
        "--wait-action-complete-timeout",
        type=float,
        default=2000.0,
        help="发送 stop_action 后等待动作完成的超时时间(秒)",
    )
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    client = WebControlTestClient(server_url=args.url)

    try:
        print(f"🔌 连接 {args.url}")
        client.connect()

        print("\n[1/5] 查询 get_available_actions")
        actions = client.get_available_actions()
        action_names = [a.get("name") for a in actions if isinstance(a, dict) and a.get("name")]
        print(f"可用动作: {action_names}")

        print("\n[2/5] 调用 start_system")
        client.start_system()

        print("\n[3/5] 调用 execute_action")
        action_name = args.action or (action_names[1] if len(action_names) > 1 else None)
        if action_name:
            client.execute_action(action_name=action_name, loop_mode=args.loop_mode)
            print(f"动作已发送: {action_name} (mode={args.loop_mode})")
            if args.action_run_seconds > 0:
                time.sleep(args.action_run_seconds)


            print("等待动作完成（基于状态）...")
            client.wait_action_completed(timeout=args.wait_action_complete_timeout)
            print("✅ 动作已完成")
            print("\n[4/5] 调用 stop_action")
            client.stop_action()
            print("已发送 stop_action")
        else:
            print("⚠️ 未找到可执行动作，跳过 execute_action/stop_action")

        print("\n[5/5] 调用 stop_system")
        client.stop_system()

        print("\n🎉 测试完成")

    except Exception as e:
        print(f"\n❌ 测试失败: {e}")
        raise
    finally:
        client.close()


if __name__ == "__main__":
    main()
