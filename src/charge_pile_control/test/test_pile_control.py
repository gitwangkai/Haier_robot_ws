#!/usr/bin/env python3
"""
pile_control 集成测试（自包含）
================================

无需外部启动节点，脚本自行启动 pile_control_node 子进程，
纯 ROS2 话题层面模拟充电桩收发：
  订阅 CAN/can0/transmit  ← 节点下发的控制帧
  发布 CAN/can0/receive   → 模拟充电桩回复帧

用法：
  python3 test_pile_control.py

测试用例：
  TC1  open_pile  → 成功(1)                             → 期望 True
  TC2  close_pile → 成功(1)                             → 期望 True
  TC3  open_pile  → 失败(0)                             → 期望 False
  TC4  open_pile  → 未响应(2) × 1 → 重试 → 成功(1)      → 期望 True
  TC5  open_pile  → 未响应(2) × 1 → 重试 → 失败(0)      → 期望 False
  TC6  open_pile  → 未响应(2) × 2 → 重试两次 → 成功(1)   → 期望 True
  TC7  close_pile → 未响应(2) × 1 → 重试 → 成功(1)      → 期望 True
  TC8  open_pile  → 始终不回复 → 重试耗尽 kMaxRetries=5  → 期望 False
"""

import sys
import time
import array
import signal
import subprocess
import threading
import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from can_msgs.msg import Frame
from std_srvs.srv import Trigger

# ── CAN 协议常量 ────────────────────────────────────────────────────────────
CAN_ID_CMD  = 0x312   # pile_control_node 下发帧
CAN_ID_RESP = 0x112   # 充电桩回复帧

STATUS_SUCCESS     = 1
STATUS_FAILED      = 0
STATUS_NO_RESPONSE = 2

# kMaxRetries / kTimeoutSec 与 pile_control.cpp 保持一致
K_MAX_RETRIES = 5
K_TIMEOUT_SEC = 2.0

# 收到 CMD 帧后，延迟多少毫秒再回复（确保 pile_control_node 已进入 wait_for）
RESP_DELAY_MS = 200


# ─────────────────────────────────────────────────────────────────────────────
def start_node() -> subprocess.Popen:
    """启动 pile_control_node 子进程（直接 ros2 run，不加任何 remap）"""
    proc = subprocess.Popen(
        ['ros2', 'run', 'charge_pile_control', 'pile_control_node'],
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
    )
    return proc


def stop_node(proc: subprocess.Popen):
    """终止节点子进程"""
    if proc.poll() is None:
        proc.send_signal(signal.SIGINT)
        try:
            proc.wait(timeout=5)
        except subprocess.TimeoutExpired:
            proc.kill()


# ─────────────────────────────────────────────────────────────────────────────
class PileControlTester(Node):
    """
    测试节点：
      - 订阅 transmit 话题，按预设序列自动回复充电桩响应帧
      - 封装 call_service()，在 executor 线程外安全等待 future 完成
    """

    def __init__(self):
        super().__init__('pile_control_tester')

        # 发布充电桩回复（模拟硬件）
        self._resp_pub = self.create_publisher(Frame, 'CAN/can0/receive', 10)

        # 监听节点下发的 CAN 指令
        self._cmd_sub = self.create_subscription(
            Frame, 'CAN/can0/transmit', self._on_cmd_frame, 10)

        # Service 客户端
        self._open_cli  = self.create_client(Trigger, 'open_pile')
        self._close_cli = self.create_client(Trigger, 'close_pile')

        # 当前测试用例的回复序列 & 已消费索引
        self._resp_seq: list[int] = []
        self._resp_idx: int = 0
        self._lock = threading.Lock()

    # ── 内部：CAN 下发帧回调 ────────────────────────────────────────────────
    def _on_cmd_frame(self, msg: Frame):
        if msg.id != CAN_ID_CMD:
            return

        with self._lock:
            if self._resp_idx >= len(self._resp_seq):
                # 序列耗尽，不再回复（模拟超时场景）
                self.get_logger().warn(
                    f'[SIM] 收到 CMD 但回复序列已耗尽，不发回复 (模拟超时)')
                return
            resp_val = self._resp_seq[self._resp_idx]
            self._resp_idx += 1

        cmd_name = 'OPEN' if msg.data[0] == 1 else 'CLOSE'
        self.get_logger().info(
            f'[SIM] 收到 CMD  id=0x{msg.id:03X}  data[0]={msg.data[0]}({cmd_name})'
            f'  → 将回复 data[0]={resp_val}')

        # 延迟回复，确保 FSM 已进入 WaitResp
        threading.Timer(
            RESP_DELAY_MS / 1000.0,
            self._send_resp,
            args=[resp_val]
        ).start()

    def _send_resp(self, data0: int):
        frame = Frame()
        frame.id  = CAN_ID_RESP
        frame.dlc = 1
        frame.data = array.array('B', [data0] + [0] * 7)
        self._resp_pub.publish(frame)
        self.get_logger().info(
            f'[SIM] 已发送回复帧  id=0x{frame.id:03X}  data[0]={data0}')
    # ── 公开接口 ────────────────────────────────────────────────────────────
    def set_response_sequence(self, seq: list[int]):
        """设置本次测试的充电桩回复序列（每收到一次 CMD 消费一个值）"""
        with self._lock:
            self._resp_seq = list(seq)
            self._resp_idx = 0

    def call_service(self, client, timeout_sec: float = 60.0):
        """调用 Trigger 服务，轮询等待结果（不阻塞 executor 线程）"""
        if not client.wait_for_service(timeout_sec=5.0):
            self.get_logger().error('服务不可用！确认 pile_control_node 已启动')
            return None

        future = client.call_async(Trigger.Request())
        deadline = time.time() + timeout_sec
        while not future.done():
            if time.time() > deadline:
                self.get_logger().error('服务调用超时')
                return None
            time.sleep(0.02)
        return future.result()

    @property
    def open_cli(self):
        return self._open_cli

    @property
    def close_cli(self):
        return self._close_cli



# ─────────────────────────────────────────────────────────────────────────────
def run_test(tester: PileControlTester,
             name: str,
             client,
             resp_seq: list[int],
             expect_success: bool,
             timeout: float = 60.0) -> bool:
    """
    执行一个测试用例，返回 True 表示断言通过。
    """
    seq_str = ' → '.join(
        {STATUS_SUCCESS: '成功(1)', STATUS_FAILED: '失败(0)',
         STATUS_NO_RESPONSE: '未响应(2)'}.get(v, str(v))
        for v in resp_seq
    ) or '(不回复)'

    print(f'\n{"─" * 60}')
    print(f'  TC: {name}')
    print(f'  回复序列 : {seq_str}')
    print(f'  期望结果 : {"✓ 成功" if expect_success else "✗ 失败"}')
    print(f'{"─" * 60}')

    tester.set_response_sequence(resp_seq)
    result = tester.call_service(client, timeout_sec=timeout)

    if result is None:
        print('  ✗ 超时/服务不可用')
        return False

    ok = (result.success == expect_success)
    mark = '✓' if ok else '✗'
    print(f'  {mark} service 返回: success={result.success}')
    print(f'     message: "{result.message}"')
    if not ok:
        print(f'  ✗ 断言失败！期望 success={expect_success}，'
              f'实际 success={result.success}')
    return ok


# ─────────────────────────────────────────────────────────────────────────────
def run_all_tests(tester: PileControlTester) -> tuple[int, int]:
    """执行全部测试用例，返回 (通过数, 总数)"""
    results: list[bool] = []

    # ── TC1: open_pile 成功 ─────────────────────────────────────────────────
    results.append(run_test(
        tester, 'TC1  open_pile → 成功(1)',
        tester.open_cli,
        resp_seq=[STATUS_SUCCESS],
        expect_success=True))
    time.sleep(0.5)

    # ── TC2: close_pile 成功 ────────────────────────────────────────────────
    results.append(run_test(
        tester, 'TC2  close_pile → 成功(1)',
        tester.close_cli,
        resp_seq=[STATUS_SUCCESS],
        expect_success=True))
    time.sleep(0.5)

    # ── TC3: open_pile 充电桩每次都回复失败，kMaxRetries 次后放弃 ──────────
    results.append(run_test(
        tester, 'TC3  open_pile → 充电桩回复失败(0)',
        tester.open_cli,
        resp_seq=[STATUS_FAILED] * K_MAX_RETRIES,
        expect_success=False))
    time.sleep(0.5)

    # ── TC4: open_pile 先未响应，重试1次后成功 ─────────────────────────────
    results.append(run_test(
        tester, 'TC4  open_pile → 未响应(2)×1 → 重试 → 成功(1)',
        tester.open_cli,
        resp_seq=[STATUS_NO_RESPONSE, STATUS_SUCCESS],
        expect_success=True))
    time.sleep(0.5)

    # ── TC5: open_pile 先未响应，重试1次后仍失败 ────────────────────────────
    results.append(run_test(
        tester, 'TC5  open_pile → 未响应(2)×1 → 重试 → 失败(0)',
        tester.open_cli,
        resp_seq=[STATUS_NO_RESPONSE, STATUS_FAILED],
        expect_success=False))
    time.sleep(0.5)

    # ── TC6: open_pile 未响应 × 2，第3次成功 ───────────────────────────────
    results.append(run_test(
        tester, 'TC6  open_pile → 未响应(2)×2 → 重试两次 → 成功(1)',
        tester.open_cli,
        resp_seq=[STATUS_NO_RESPONSE, STATUS_NO_RESPONSE, STATUS_SUCCESS],
        expect_success=True))
    time.sleep(0.5)

    # ── TC7: close_pile 先未响应，重试后成功 ───────────────────────────────
    results.append(run_test(
        tester, 'TC7  close_pile → 未响应(2)×1 → 重试 → 成功(1)',
        tester.close_cli,
        resp_seq=[STATUS_NO_RESPONSE, STATUS_SUCCESS],
        expect_success=True))
    time.sleep(0.5)

    # ── TC8: 始终不回复，kMaxRetries=5 次全部超时 ───────────────────────────
    # 每次等待 kTimeoutSec=2s，共 5 次，需约 10s，留 5s 余量
    results.append(run_test(
        tester, f'TC8  open_pile → 始终不回复 → 重试耗尽 kMaxRetries={K_MAX_RETRIES} → 失败',
        tester.open_cli,
        resp_seq=[],
        expect_success=False,
        timeout=K_MAX_RETRIES * K_TIMEOUT_SEC + 5.0))

    return sum(results), len(results)


# ─────────────────────────────────────────────────────────────────────────────
def main():
    # ── 启动被测节点 ────────────────────────────────────────────────────────
    print('正在启动 pile_control_node ...')
    node_proc = start_node()
    time.sleep(2.0)   # 等节点注册服务

    rclpy.init()
    tester = PileControlTester()

    executor = MultiThreadedExecutor()
    executor.add_node(tester)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    time.sleep(0.5)

    exit_code = 0
    try:
        print('\n' + '=' * 60)
        print('  pile_control 集成测试（自包含）')
        print('=' * 60)

        passed, total = run_all_tests(tester)

        print('\n' + '=' * 60)
        if passed == total:
            print(f'  ✓ 全部通过！  {passed} / {total}')
        else:
            print(f'  ✗ 存在失败用例  {passed} / {total}')
            exit_code = 1
        print('=' * 60)

    except KeyboardInterrupt:
        print('\n已中断')
        exit_code = 1

    finally:
        executor.shutdown()
        rclpy.shutdown()
        print('\n正在停止 pile_control_node ...')
        stop_node(node_proc)
        sys.exit(exit_code)


if __name__ == '__main__':
    main()
