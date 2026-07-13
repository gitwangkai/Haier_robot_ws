#!/usr/bin/env python3
"""导航巡逻 + 自动回充循环测试.

每个循环:
  1. 从 /get_map_waypoint_list 加载当前地图巡逻点, 发布 /patrol_path 启动循环巡逻
     (调用 waypoint_manage.py 的接口)
  2. 通过 /base_link_pose 计数巡逻圈数, 完成 patrol_rounds 圈后用
     /patrol_control(cancel) 停止巡逻
  3. 调用 /cmd_dock(dock) (auto_docking.cpp 接口) 回充, 等待 dock_state=charging
  4. 充电 charge_seconds 秒
  5. 调用 /cmd_dock(undock) 出桩, 等待 dock_state=undock
  6. 回到步骤 1, 依次循环

运行: ros2 run aid_robot_py patrol_dock_test
可选参数 (ros2 run ... --ros-args -p patrol_rounds:=2 -p charge_seconds:=300)
"""
import json
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import ReentrantCallbackGroup
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from std_msgs.msg import String
from aid_robot_msgs.msg import AidTaskStatus
from aid_robot_msgs.srv import (
    GetCurrentMap,
    MapLinkedDataList,
    PatrolControl,
    SetString,
)

# AidTaskStatus.status
TASK_IDLE = 0
TASK_WORKING = 1
TASK_SUCCESS = 2
TASK_FAILED = 3
TASK_SUSPEND = 4
TASK_CANCEL = 5


class PatrolDockTest(Node):
    def __init__(self):
        super().__init__('patrol_dock_test')

        self.declare_parameter('patrol_rounds', 2)
        self.declare_parameter('charge_seconds', 60)
        self.declare_parameter('patrol_data_type', 'waypoint')
        self.declare_parameter('dock_retry_count', 3)
        self.declare_parameter('service_timeout', 10.0)
        self.declare_parameter('patrol_start_timeout', 30.0)
        self.declare_parameter('dock_result_timeout', 180.0)
        self.declare_parameter('undock_timeout', 30.0)
        self.declare_parameter('round_timeout', 1800.0)

        self.patrol_rounds = int(self.get_parameter('patrol_rounds').value)
        self.charge_seconds = int(self.get_parameter('charge_seconds').value)
        self.patrol_data_type = str(self.get_parameter('patrol_data_type').value)
        self.dock_retry_count = int(self.get_parameter('dock_retry_count').value)
        self.service_timeout = float(self.get_parameter('service_timeout').value)
        self.patrol_start_timeout = float(
            self.get_parameter('patrol_start_timeout').value)
        self.dock_result_timeout = float(
            self.get_parameter('dock_result_timeout').value)
        self.undock_timeout = float(self.get_parameter('undock_timeout').value)
        self.round_timeout = float(self.get_parameter('round_timeout').value)

        self._lock = threading.Lock()
        self._cb_group = ReentrantCallbackGroup()

        # 共享状态 (由回调更新, worker 线程读取)
        self._path_poses = []          # 当前巡逻路径 PoseStamped 列表
        self._round_count = 0          # 已完成圈数
        self._reached_last = False     # 是否已到达最后一个航点
        self._task_status = TASK_IDLE
        self._dock_state = 'undock'
        self._dock_result = ''
        self._running = True

        # 订阅
        self.create_subscription(
            PoseStamped, '/base_link_pose', self._robot_pose_cb, 10,
            callback_group=self._cb_group)
        self.create_subscription(
            String, '/dock_state', self._dock_state_cb, 10,
            callback_group=self._cb_group)
        self.create_subscription(
            String, '/dock_result', self._dock_result_cb, 10,
            callback_group=self._cb_group)
        self.create_subscription(
            AidTaskStatus, '/task_status', self._task_status_cb, 10,
            callback_group=self._cb_group)

        # 发布
        self._patrol_path_pub = self.create_publisher(Path, '/patrol_path', 10)

        # 服务客户端
        self._cmd_dock_client = self.create_client(
            SetString, '/cmd_dock', callback_group=self._cb_group)
        self._patrol_control_client = self.create_client(
            PatrolControl, '/patrol_control', callback_group=self._cb_group)
        self._get_current_map_client = self.create_client(
            GetCurrentMap, '/get_current_map_id', callback_group=self._cb_group)
        self._get_waypoint_list_client = self.create_client(
            MapLinkedDataList, '/get_map_waypoint_list',
            callback_group=self._cb_group)

        self.get_logger().info(
            f'PatrolDockTest 启动: 巡逻{self.patrol_rounds}圈 -> 回充 -> '
            f'充电{self.charge_seconds}s -> 出桩, 循环执行')

        self._worker = threading.Thread(target=self._run_cycle, daemon=True)
        self._worker.start()

    # ------------------ 回调 ------------------
    def _robot_pose_cb(self, msg):
        with self._lock:
            self._update_round_count(msg)

    def _dock_state_cb(self, msg):
        with self._lock:
            self._dock_state = msg.data

    def _dock_result_cb(self, msg):
        with self._lock:
            self._dock_result = msg.data
        self.get_logger().info(f'[dock] dock_result: {msg.data}')

    def _task_status_cb(self, msg):
        with self._lock:
            self._task_status = msg.status

    # ------------------ 圈数计数 ------------------
    def _nearest_index(self, pose):
        """返回距离 pose 最近的航点索引 (仅用 x, y)."""
        best = 0
        best_d = None
        for i, p in enumerate(self._path_poses):
            dx = p.pose.position.x - pose.position.x
            dy = p.pose.position.y - pose.position.y
            d = dx * dx + dy * dy
            if best_d is None or d < best_d:
                best_d = d
                best = i
        return best

    def _update_round_count(self, msg):
        """通过最近航点索引的回绕 (最后一个 -> 第一个) 计数圈数."""
        n = len(self._path_poses)
        if n < 2:
            return
        idx = self._nearest_index(msg.pose)
        if idx >= n - 1:
            self._reached_last = True
        if self._reached_last and idx <= 0:
            self._round_count += 1
            self._reached_last = False
            self.get_logger().info(
                f'[patrol] 完成第 {self._round_count}/{self.patrol_rounds} 圈')

    # ------------------ 服务调用 ------------------
    def _call_service(self, client, request, description='service'):
        if not client.wait_for_service(timeout_sec=self.service_timeout):
            self.get_logger().error(f'{description} 不可用')
            return None
        future = client.call_async(request)
        start = time.time()
        while not future.done() and time.time() - start < self.service_timeout:
            time.sleep(0.05)
        if future.done():
            return future.result()
        self.get_logger().error(f'{description} 调用超时')
        return None

    # ------------------ 航点加载 ------------------
    def _load_patrol_poses(self):
        resp = self._call_service(
            self._get_current_map_client, GetCurrentMap.Request(),
            '/get_current_map_id')
        if resp is None or not resp.success:
            self.get_logger().error('获取当前地图 ID 失败')
            return []
        map_id = resp.map_id
        self.get_logger().info(f'[patrol] 当前 map_id={map_id}')

        req = MapLinkedDataList.Request()
        req.map_id = map_id
        req.data_type = self.patrol_data_type
        resp = self._call_service(
            self._get_waypoint_list_client, req, '/get_map_waypoint_list')
        if resp is None or not resp.success:
            self.get_logger().error('获取巡逻航点列表失败')
            return []
        return self._parse_waypoints(resp.message)

    def _parse_waypoints(self, message):
        poses = []
        try:
            rows = json.loads(message)
        except (json.JSONDecodeError, TypeError) as e:
            self.get_logger().error(f'[patrol] 解析航点 JSON 失败: {e}')
            return poses
        if not isinstance(rows, list):
            return poses
        for row in rows:
            if not isinstance(row, dict) or 'point_list' not in row:
                continue
            frame_id = row.get('frame_id', 'map')
            try:
                points = json.loads(row['point_list'])
            except (json.JSONDecodeError, TypeError):
                continue
            if not isinstance(points, list):
                continue
            for pt in points:
                pose = PoseStamped()
                pose.header.frame_id = frame_id
                pose.header.stamp = self.get_clock().now().to_msg()
                pose.pose.position.x = float(pt.get('x', 0.0))
                pose.pose.position.y = float(pt.get('y', 0.0))
                pose.pose.position.z = float(pt.get('z', 0.0))
                pose.pose.orientation.w = 1.0
                poses.append(pose)
        return poses

    # ------------------ 巡逻控制 ------------------
    def _start_patrol(self, poses):
        path = Path()
        path.header.stamp = self.get_clock().now().to_msg()
        path.header.frame_id = 'map'
        path.poses = poses
        with self._lock:
            self._path_poses = poses
            self._round_count = 0
            self._reached_last = False
            self._task_status = TASK_IDLE
        self._patrol_path_pub.publish(path)
        self.get_logger().info(
            f'[patrol] 发布 /patrol_path, 共 {len(poses)} 个航点')

    def _cancel_patrol(self):
        req = PatrolControl.Request()
        req.cmd = 'cancel'
        resp = self._call_service(
            self._patrol_control_client, req, '/patrol_control(cancel)')
        if resp is not None and resp.success:
            self.get_logger().info('[patrol] 巡逻已取消')
        else:
            self.get_logger().warn('[patrol] 取消巡逻失败/无响应')

    def _wait_patrol_started(self):
        start = time.time()
        while time.time() - start < self.patrol_start_timeout:
            if not rclpy.ok():
                return False
            with self._lock:
                status = self._task_status
            if status == TASK_WORKING:
                return True
            time.sleep(0.2)
        return False

    def _wait_rounds(self):
        last_round = 0
        last_progress = time.time()
        while rclpy.ok():
            with self._lock:
                rounds = self._round_count
                status = self._task_status
            if rounds >= self.patrol_rounds:
                return True
            if rounds > last_round:
                last_round = rounds
                last_progress = time.time()
            if time.time() - last_progress > self.round_timeout:
                self.get_logger().warn(
                    f'[patrol] {self.round_timeout}s 内无圈数进展, 终止巡逻')
                return False
            if status in (TASK_CANCEL, TASK_FAILED):
                self.get_logger().warn(
                    f'[patrol] 巡逻提前结束 (status={status}, rounds={rounds})')
                return False
            time.sleep(0.5)
        return False

    # ------------------ 回充 / 充电 / 出桩 ------------------
    def _send_dock_cmd(self, cmd):
        req = SetString.Request()
        req.data = cmd
        return self._call_service(
            self._cmd_dock_client, req, f'/cmd_dock({cmd})')

    def _dock_and_charge(self):
        for attempt in range(1, self.dock_retry_count + 1):
            if not rclpy.ok():
                return False
            self.get_logger().info(
                f'[dock] 回充尝试 {attempt}/{self.dock_retry_count}')
            with self._lock:
                self._dock_result = ''
                self._dock_state = 'undock'
            resp = self._send_dock_cmd('dock')
            if resp is None or not resp.success:
                self.get_logger().warn('[dock] 回充服务调用失败')
                time.sleep(2.0)
                continue
            if self._wait_dock_success():
                self.get_logger().info('[dock] 回充成功, 开始充电')
                self._charge()
                return True
            self.get_logger().warn('[dock] 回充失败, 重试...')
            time.sleep(2.0)
        self.get_logger().error('[dock] 回充重试次数耗尽')
        return False

    def _wait_dock_success(self):
        start = time.time()
        while time.time() - start < self.dock_result_timeout:
            if not rclpy.ok():
                return False
            with self._lock:
                result = self._dock_result
                state = self._dock_state
            if result == 'dock_succeeded' or state == 'charging':
                return True
            if result in ('dock_failed', 'detect_dock_failed',
                          'set_dock_pose_failed'):
                return False
            time.sleep(0.5)
        self.get_logger().warn(
            f'[dock] 等待回充结果超时 ({self.dock_result_timeout}s)')
        return False

    def _charge(self):
        self.get_logger().info(f'[charge] 充电 {self.charge_seconds}s ...')
        slept = 0
        while slept < self.charge_seconds:
            if not rclpy.ok():
                return
            time.sleep(1.0)
            slept += 1
            if slept % 60 == 0:
                with self._lock:
                    state = self._dock_state
                self.get_logger().info(
                    f'[charge] {slept}/{self.charge_seconds}s (dock_state={state})')
        self.get_logger().info('[charge] 充电完成')

    def _undock(self):
        self.get_logger().info('[dock] 出桩...')
        resp = self._send_dock_cmd('undock')
        if resp is None or not resp.success:
            self.get_logger().warn('[dock] 出桩服务调用失败')
            return False
        start = time.time()
        while time.time() - start < self.undock_timeout:
            if not rclpy.ok():
                return False
            with self._lock:
                state = self._dock_state
            if state == 'undock':
                self.get_logger().info('[dock] 出桩完成')
                return True
            time.sleep(0.5)
        self.get_logger().warn('[dock] 出桩超时')
        return False

    # ------------------ 主循环 ------------------
    def _run_cycle(self):
        time.sleep(1.0)  # 等待 ROS 就绪
        cycle = 0
        while rclpy.ok() and self._running:
            cycle += 1
            self.get_logger().info(f'======== 循环 {cycle} 开始 ========')

            poses = self._load_patrol_poses()
            if len(poses) < 2:
                self.get_logger().error(
                    f'[patrol] 巡逻航点不足 ({len(poses)}), 循环巡逻需 >= 2 个, '
                    '10s 后重试')
                time.sleep(10.0)
                continue

            # 1. 巡逻 patrol_rounds 圈
            self._start_patrol(poses)
            if not self._wait_patrol_started():
                self.get_logger().warn('[patrol] 巡逻未启动, 跳过本次循环')
                self._cancel_patrol()
                time.sleep(5.0)
                continue
            if self._wait_rounds():
                self.get_logger().info(
                    f'[patrol] 已完成 {self.patrol_rounds} 圈巡逻')
            else:
                self.get_logger().warn('[patrol] 巡逻圈数未完成')
            self._cancel_patrol()
            time.sleep(2.0)

            # 2. 回充 + 充电
            if not self._dock_and_charge():
                self.get_logger().error('[dock] 回充失败, 跳过充电')
                time.sleep(5.0)
                continue

            # 3. 出桩
            self._undock()
            time.sleep(2.0)
            self.get_logger().info(f'======== 循环 {cycle} 结束 ========')

        self.get_logger().info('PatrolDockTest worker 退出')


def main(args=None):
    rclpy.init(args=args)
    node = PatrolDockTest()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        node.get_logger().info('KeyboardInterrupt, 关闭中...')
    finally:
        node._running = False
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
