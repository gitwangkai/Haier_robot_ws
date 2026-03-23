#!/usr/bin/env python3
"""
pile_control 状态机逻辑集成测试
====================================

无需物理 CAN 接口，纯 ROS2 话题层面自发自收：
  订阅 CAN/can0/transmit  ← 监听 pile_control_node 下发的控制帧
  发布 CAN/can0/receive   → 模拟充电桩回复帧

前提：pile_control_node 已在同一 ROS2 域内运行
  ros2 launch charge_pile_control pile_control.launch.py

用法：
  python3 test_pile_control.py

测试用例：
  TC1  open_pile  → 成功(1)                          → 期望 True
  TC2  close_pile → 成功(1)                          → 期望 True
  TC3  open_pile  → 失败(0)                          → 期望 False
  TC4  open_pile  → 未响应(2) × 1 → 再成功(1)        → 期望 True
  TC5  open_pile  → 未响应(2) × 2 → 再失败(0)        → 期望 False
  TC6  open_pile  → 超时(不回任何帧) × kMaxRetries   → 期望 False  [跳过，耗时太长]

CAN 协议（与 pile_control_node 对应）：
  下发帧 ID = 0x312,  data[0]: 1=开, 0=关
  回复帧 ID = 0x112,  data[0]: 0=失败, 1=成功, 2=未响应
"""

import sys
import time
import array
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

# ── 查询协议 ──
CAN_ID_QUERY      = 0x311   # pile_control_node 查询充电桩状态帧
CAN_ID_QUERY_RESP = 0x111   # 充电桩查询回复帧

QUERY_NOT_CHARGING = 0   # 未在充电
QUERY_CHARGING     = 1   # 正在充电
QUERY_NO_RESPONSE  = 2   # 充电桩未响应

# 收到 CMD/QUERY 帧后，延迟多少毫秒再发回复
RESP_DELAY_MS = 200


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
        self._query_cli = self.create_client(Trigger, 'query_pile_status')

        # 当前测试用例的回复序列 & 已消费索引
        self._resp_seq: list[int] = []
        self._resp_idx: int = 0
        # 查询回复序列
        self._query_resp_seq: list[int] = []
        self._query_resp_idx: int = 0
        self._lock = threading.Lock()

    # ── 内部：CAN 下发帧回调 ────────────────────────────────────────────────
    def _on_cmd_frame(self, msg: Frame):
        # 处理查询帧 (0x311)
        if msg.id == CAN_ID_QUERY:
            self._handle_query_frame(msg)
            return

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
        self.get_logger().info(f'[SIM] 已发送回复帧  id=0x{frame.id:03X}  data[0]={data0}')
    def _handle_query_frame(self, msg: Frame):
        with self._lock:
            if self._query_resp_idx >= len(self._query_resp_seq):
                self.get_logger().warn(
                    '[SIM] 收到 QUERY 但回复序列已耗尽，不发回复 (模拟超时)')
                return
            resp_val = self._query_resp_seq[self._query_resp_idx]
            self._query_resp_idx += 1

        self.get_logger().info(
            f'[SIM] 收到查询帧 0x{msg.id:03X} → 将回复 data[0]={resp_val}')
        threading.Timer(
            RESP_DELAY_MS / 1000.0,
            self._send_query_resp,
            args=[resp_val]).start()

    def _send_query_resp(self, data0: int):
        frame = Frame()
        frame.id  = CAN_ID_QUERY_RESP
        frame.dlc = 1
        frame.data = array.array('B', [data0] + [0] * 7)
        self._resp_pub.publish(frame)
        self.get_logger().info(
            f'[SIM] 已发送查询回复帧  id=0x{frame.id:03X}  data[0]={data0}')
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

    @property
    def query_cli(self):
        return self._query_cli

    def set_query_response_sequence(self, seq: list[int]):
        """设置本次查询测试的回复序列"""
        with self._lock:
            self._query_resp_seq = list(seq)
            self._query_resp_idx = 0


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
    print(f'  {mark} service返回: success={result.success}')
    print(f'     message: "{result.message}"')
    if not ok:
        print(f'  ✗ 断言失败！期望 success={expect_success}，实际 success={result.success}')
    return ok


# ─────────────────────────────────────────────────────────────────────────────
def run_query_test(tester: PileControlTester,
                   name: str,
                   query_resp,
                   expect_success: bool,
                   expect_msg_contains: str = '',
                   timeout: float = 30.0) -> bool:
    """执行查询测试用例"""
    resp_str = {
        QUERY_NOT_CHARGING: '未在充电(0)',
        QUERY_CHARGING: '正在充电(1)',
        QUERY_NO_RESPONSE: '未响应(2)',
    }.get(query_resp, '(不回复)') if query_resp is not None else '(不回复)'

    print(f'\n{"─" * 60}')
    print(f'  TC: {name}')
    print(f'  查询回复 : {resp_str}')
    print(f'  期望结果 : {"✓ 成功" if expect_success else "✗ 失败"}')
    print(f'{"─" * 60}')

    tester.set_query_response_sequence([query_resp] if query_resp is not None else [])
    result = tester.call_service(tester.query_cli, timeout_sec=timeout)

    if result is None:
        print('  ✗ 超时/服务不可用')
        return False

    ok = (result.success == expect_success)
    if ok and expect_msg_contains:
        ok = (expect_msg_contains in result.message)
    mark = '✓' if ok else '✗'
    print(f'  {mark} service返回: success={result.success}')
    print(f'     message: "{result.message}"')
    if not ok:
        print(f'  ✗ 断言失败！期望 success={expect_success}，message含"{expect_msg_contains}"')
    return ok


# ─────────────────────────────────────────────────────────────────────────────
# ─────────────────────────────────────────────────────────────────────────────
def run_all_tests(tester: PileControlTester) -> tuple[int, int]:
    """执行全部测试用例，返回 (通过数, 总数)"""
    results: list[bool] = []

    # ── TC1: open_pile 成功 ──────────────────────────────────────────────────
    results.append(run_test(
        tester, 'TC1  open_pile → 成功',
        tester.open_cli,
        resp_seq=[STATUS_SUCCESS],
        expect_success=True))
    time.sleep(0.5)

    # ── TC2: close_pile 成功 ─────────────────────────────────────────────────
    results.append(run_test(
        tester, 'TC2  close_pile → 成功',
        tester.close_cli,
        resp_seq=[STATUS_SUCCESS],
        expect_success=True))
    time.sleep(0.5)

    # ── TC3: open_pile 充电桩明确拒绝 ────────────────────────────────────────
    results.append(run_test(
        tester, 'TC3  open_pile → 充电桩回复失败(0)',
        tester.open_cli,
        resp_seq=[STATUS_FAILED],
        expect_success=False))
    time.sleep(0.5)

    # ── TC4: open_pile 先未响应，重试1次后成功 ────────────────────────────────
    # 流程：SendCmd → WaitResp → [未响应] → Retry → WaitResp → [成功] → Success
    results.append(run_test(
        tester, 'TC4  open_pile → 未响应(2)×1 → 重试 → 成功(1)',
        tester.open_cli,
        resp_seq=[STATUS_NO_RESPONSE, STATUS_SUCCESS],
        expect_success=True))
    time.sleep(0.5)

    # ── TC5: open_pile 先未响应，重试1次后仍失败 ─────────────────────────────
    # 流程：SendCmd → WaitResp → [未响应] → Retry → WaitResp → [失败] → Failed
    results.append(run_test(
        tester, 'TC5  open_pile → 未响应(2)×1 → 重试 → 失败(0)',
        tester.open_cli,
        resp_seq=[STATUS_NO_RESPONSE, STATUS_FAILED],
        expect_success=False))
    time.sleep(0.5)

    # ── TC6: open_pile 未响应 × 2，再成功（验证多次 Retry 链） ───────────────
    # 流程：…→ Retry → WaitResp → [未响应] → Retry → WaitResp → [成功] → Success
    results.append(run_test(
        tester, 'TC6  open_pile → 未响应(2)×2 → 重试两次 → 成功(1)',
        tester.open_cli,
        resp_seq=[STATUS_NO_RESPONSE, STATUS_NO_RESPONSE, STATUS_SUCCESS],
        expect_success=True))
    time.sleep(0.5)

    # ── TC7: close_pile 先未响应，重试后成功 ─────────────────────────────────
    results.append(run_test(
        tester, 'TC7  close_pile → 未响应(2)×1 → 重试 → 成功(1)',
        tester.close_cli,
        resp_seq=[STATUS_NO_RESPONSE, STATUS_SUCCESS],
        expect_success=True))
    time.sleep(0.5)

    # ── TC8: 超出最大重试次数 → 期望失败 ────────────────────────────────────
    # 不回复任何帧，全程靠 2s 超时触发 Retry
    # kMaxRetries=10，流程：SendCmd + 10次Retry，共11次2s超时 ≈ 22s
    results.append(run_test(
        tester, 'TC8  open_pile → 始终不回复 → 重试耗尽 kMaxRetries=10 → 失败',
        tester.open_cli,
        resp_seq=[],
        expect_success=False,
        timeout=60.0))
    time.sleep(0.5)

    # ── TC9: 查询充电桩状态 → 未在充电 ──────────────────────────────────
    results.append(run_query_test(
        tester, 'TC9   query_pile_status → 未在充电(0)',
        query_resp=QUERY_NOT_CHARGING,
        expect_success=True,
        expect_msg_contains='未在充电'))
    time.sleep(0.5)

    # ── TC10: 查询充电桩状态 → 正在充电 ─────────────────────────────────
    results.append(run_query_test(
        tester, 'TC10  query_pile_status → 正在充电(1)',
        query_resp=QUERY_CHARGING,
        expect_success=True,
        expect_msg_contains='正在充电'))
    time.sleep(0.5)

    # ── TC11: 查询充电桩状态 → 充电桩未响应 ──────────────────────────────
    results.append(run_query_test(
        tester, 'TC11  query_pile_status → 充电桩未响应(2)',
        query_resp=QUERY_NO_RESPONSE,
        expect_success=False,
        expect_msg_contains='未响应'))
    time.sleep(0.5)

    # ── TC12: 查询充电桩状态 → 超时(不回复) ──────────────────────────────
    results.append(run_query_test(
        tester, 'TC12  query_pile_status → 不回复 → 超时',
        query_resp=None,
        expect_success=False,
        expect_msg_contains='超时'))

    return sum(results), len(results)


# ─────────────────────────────────────────────────────────────────────────────
def main():
    rclpy.init()
    tester = PileControlTester()

    # 用独立线程 spin，主线程执行测试逻辑
    executor = MultiThreadedExecutor()
    executor.add_node(tester)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    # 等待节点稳定 & 服务注册完成
    time.sleep(1.5)

    round_num = 0
    total_passed = 0
    total_count = 0

    try:
        while True:
            round_num += 1
            print('\n' + '=' * 60)
            print(f'  pile_control 状态机逻辑测试  ─  第 {round_num} 轮')
            print(f'  注意：pile_control_node 必须已在运行')
            print(f'  按 Ctrl+C 停止循环')
            print('=' * 60)

            passed, total = run_all_tests(tester)
            total_passed += passed
            total_count += total

            # 本轮汇总
            print('\n' + '=' * 60)
            print(f'  第 {round_num} 轮结果: {passed} / {total} 通过')
            if passed == total:
                print('  ✓ 所有用例通过！')
            else:
                failed_ids = [i + 1 for i in range(total) if i >= passed]
                print(f'  ✗ 存在失败用例')
            print(f'  累计: {total_passed} / {total_count} 通过 ({round_num} 轮)')
            print('=' * 60)

            # 轮间等待
            print('\n  ⏳ 2 秒后开始下一轮 ... (Ctrl+C 退出)\n')
            time.sleep(2.0)

    except KeyboardInterrupt:
        print('\n\n' + '=' * 60)
        print(f'  🛑 用户中断 (Ctrl+C)')
        print(f'  共执行 {round_num} 轮，累计: {total_passed} / {total_count} 通过')
        print('=' * 60 + '\n')

    executor.shutdown()
    rclpy.shutdown()
    sys.exit(0 if total_count > 0 and total_passed == total_count else 1)


if __name__ == '__main__':
    main()
