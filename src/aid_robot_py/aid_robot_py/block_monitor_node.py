#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""外围阻挡监测节点.

功能
----
**导航过程中**持续检测机器人外围 ``block_radius`` (默认 1.0 m) 环带内是否
有障碍物/人员; 若持续阻挡时间超过 ``block_hold_time`` (默认 3.0 s), 则把
``/block_status`` 置为 ``STATUS_BLOCKED``; 一旦绕障成功或障碍物离开, 恢复
为 ``STATUS_CLEAR``.

话题
----
    /block_status   aid_robot_msgs/msg/BlockStatus  (TRANSIENT_LOCAL, latched)

数据源
------
    scan_topic            sensor_msgs/LaserScan            默认 /scan_undistortion
    cloud_topics          sensor_msgs/PointCloud2          默认 [/aurora_2/points2_filted]
                          设为空列表即可关闭点云, 只用激光
    plan_topics           nav_msgs/Path                    默认 [/plan]  (nav2 全局路径)
    action_status_topics  action_msgs/GoalStatusArray      默认
                          [/navigate_to_pose/_action/status,
                           /navigate_through_poses/_action/status,
                           /follow_path/_action/status]

    扫描点按各自 header.frame_id 经 TF 变换到 ``base_frame`` 后, 用水平距离
    做环带判定. 点云额外按 ``min_height``/``max_height`` 做高度裁剪 (相对
    base_frame 的 z), 过滤地面与天花板.

    设计意图是"任何障碍物都算阻挡"(人只是最常见的一种), 因此不依赖
    person_tracker. 激光与点云任一报告有点即视为 ``obstacles_present``.

触发条件 (导航中才判定)
----------------------
    ``require_global_plan`` 为 true 时, 满足下列任一条件才算"导航中":

      * ``plan_timeout`` 秒内收到过 nav2 全局路径 (``plan_topics``, 默认
        /plan), 且该路径点数 >= ``min_plan_poses``; 全局路径被不断重新
        规划 (障碍物把路径判为无效 -> BT 1 Hz 重规划) 时, 该条件持续成立;
      * 任一 ``action_status_topics`` 上存在 ACCEPTED / EXECUTING 的导航
        目标 (NavigateToPose / NavigateThroughPoses / 直接把录制路径交给
        控制器的 FollowPath), 覆盖不经过 planner_server 的路径巡逻模式.

    不在导航中 (空闲待机 / 遥控 / 任务已结束) 时, 即使有人在 1 m 内也输出
    ``STATUS_CLEAR``, 并清零阻挡计时 —— 避免"导航结束了旁边还站个人"被
    误报为阻挡.

状态机
------
    CLEAR   --(导航中且有点连续 block_hold_time 秒)-->  BLOCKED
    BLOCKED --(无点连续 clear_hold_time 秒)-->  CLEAR
    BLOCKED --(全局路径失效 / 导航结束)-->  CLEAR (立即)

    去抖是双向的: 短暂闪断 (单帧丢失/单点噪声) 不会立刻翻转, 避免上层
    收到 BLOCKED/CLEAR 抖动. 传感器数据超时 (stale_timeout) 时发布
    STATUS_UNKNOWN.

    各数据源按自身频率独立刷新观测, 由定时器统一决策, 因此激光 10 Hz +
    点云 5 Hz 混跑不会互相打断计时.

参数
----
    block_radius         1.0    检测半径(m), 以 base_frame 原点为圆心
    block_hold_time      3.0    导航中连续有点多久判定为阻挡(s)
    clear_hold_time      0.5    连续没点多久恢复无阻挡(s)
    min_height           0.10   参与判定的最低高度(m), 滤除地面
    max_height           2.00   参与判定的最高高度(m), 滤除天花板
    near_deadband        0.12   小于该距离的点忽略(车体自身/裙边/线缆)
    stale_timeout        1.0    超过该时间无数据则状态置 UNKNOWN(s)
    publish_rate         5.0    状态发布频率(Hz)
    min_obstacle_points  3      环内点数少于该值视为噪声, 不算阻挡
    require_global_plan  true   只有导航中才报阻挡(设 false 则纯几何判定)
    plan_timeout         3.0    全局路径超过该秒数未刷新视为已无导航任务(s)
    min_plan_poses       2      全局路径点数少于此值视为无效路径
    base_frame           base_footprint
    scan_topic           /scan_undistortion
    cloud_topics         [/aurora_2/points2_filted]
    plan_topics          [/plan]
    action_status_topics [/navigate_to_pose/_action/status,
                          /navigate_through_poses/_action/status,
                          /follow_path/_action/status]
    status_topic         /block_status

用法
----
    ros2 run aid_robot_py block_monitor_node
    ros2 topic echo /block_status
"""

import math
import time
from functools import partial

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import (
    QoSDurabilityPolicy,
    QoSHistoryPolicy,
    QoSProfile,
    QoSReliabilityPolicy,
)
from rclpy.time import Time

from aid_robot_msgs.msg import BlockStatus
from action_msgs.msg import GoalStatusArray
from nav_msgs.msg import Path
from sensor_msgs.msg import LaserScan, PointCloud2
from sensor_msgs_py import point_cloud2 as pc2
from tf2_ros import Buffer, TransformException, TransformListener


# action_msgs/msg/GoalStatus 常量 (避免额外 import 分支)
_GOAL_ACTIVE_STATES = (1, 2)   # STATUS_ACCEPTED=1, STATUS_EXECUTING=2


class _SourceState:
    """单个传感器数据源的最近一次观测."""

    __slots__ = ('present', 'nearest', 'count', 'stamp')

    def __init__(self):
        self.present = False
        self.nearest = -1.0
        self.count = 0
        self.stamp = 0.0


class BlockMonitorNode(Node):
    """外围阻挡监测: 1 m 环带有人/障碍持续 3 s -> BLOCKED."""

    def __init__(self):
        super().__init__('block_monitor_node')

        # ------------------ 参数 ------------------
        self.block_radius_ = float(
            self.declare_parameter('block_radius', 1.0).value)
        self.block_hold_time_ = float(
            self.declare_parameter('block_hold_time', 3.0).value)
        self.clear_hold_time_ = float(
            self.declare_parameter('clear_hold_time', 0.5).value)
        self.min_height_ = float(
            self.declare_parameter('min_height', 0.10).value)
        self.max_height_ = float(
            self.declare_parameter('max_height', 2.0).value)
        self.near_deadband_ = float(
            self.declare_parameter('near_deadband', 0.12).value)
        self.stale_timeout_ = float(
            self.declare_parameter('stale_timeout', 1.0).value)
        self.publish_rate_ = float(
            self.declare_parameter('publish_rate', 5.0).value)
        self.min_obstacle_points_ = int(
            self.declare_parameter('min_obstacle_points', 3).value)
        self.require_global_plan_ = bool(
            self.declare_parameter('require_global_plan', True).value)
        self.plan_timeout_ = float(
            self.declare_parameter('plan_timeout', 3.0).value)
        self.min_plan_poses_ = int(
            self.declare_parameter('min_plan_poses', 2).value)
        self.base_frame_ = str(
            self.declare_parameter('base_frame', 'base_footprint').value)
        self.scan_topic_ = str(
            self.declare_parameter('scan_topic', '/scan_undistortion').value)
        cloud_topics = self.declare_parameter(
            'cloud_topics', ['/aurora_2/points2_filted']).value
        plan_topics = self.declare_parameter(
            'plan_topics', ['/plan']).value
        action_status_topics = self.declare_parameter(
            'action_status_topics',
            ['/navigate_to_pose/_action/status',
             '/navigate_through_poses/_action/status',
             '/follow_path/_action/status']).value
        self.status_topic_ = str(
            self.declare_parameter('status_topic', '/block_status').value)

        if self.block_radius_ <= self.near_deadband_:
            self.get_logger().warn(
                'block_radius %.2f <= near_deadband %.2f, 自动缩小 deadband'
                % (self.block_radius_, self.near_deadband_))
            self.near_deadband_ = self.block_radius_ * 0.5

        # ------------------ 状态机 ------------------
        self._blocked = False
        self._span_start = None       # 当前"连续有点/没点"区段的起点
        self._span_has_obstacle = False
        self._blocked_since = None    # 进入 BLOCKED 的时刻

        # ------------------ 导航上下文 ------------------
        # 全局路径: 最近一次 /plan 的时间与点数 (planner_server 每重规划一次刷新)
        self._plan_stamp = 0.0
        self._plan_poses = 0
        # 导航 action 是否在执行
        self._nav_active_states = {}   # topic -> bool
        self._navigating = False

        # ------------------ 发布缓存 ------------------
        self._obstacles_present = False
        self._nearest = -1.0
        self._count = 0
        self._last_pub = 0.0
        self._last_code = None

        # ------------------ 观测缓存 ------------------
        self._scan_state = _SourceState() if self.scan_topic_ else None
        cloud_topic_list = [str(t).strip() for t in cloud_topics]
        cloud_topic_list = [t for t in cloud_topic_list if t]
        self._cloud_states = [_SourceState() for _ in cloud_topic_list]

        # ------------------ TF ------------------
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)

        # ------------------ 接口 ------------------
        # TRANSIENT_LOCAL: 后订阅者立刻拿到当前状态
        status_qos = QoSProfile(
            depth=1,
            history=QoSHistoryPolicy.KEEP_LAST,
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._status_pub = self.create_publisher(
            BlockStatus, self.status_topic_, status_qos)

        sensor_qos = QoSProfile(
            depth=5,
            history=QoSHistoryPolicy.KEEP_LAST,
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            durability=QoSDurabilityPolicy.VOLATILE,
        )

        self._scan_sub = None
        if self._scan_state is not None:
            self._scan_sub = self.create_subscription(
                LaserScan, self.scan_topic_, self._on_scan, sensor_qos)

        # 每路点云绑定自己的缓存
        self._cloud_subs = []
        for topic, state in zip(cloud_topic_list, self._cloud_states):
            self._cloud_subs.append(self.create_subscription(
                PointCloud2, topic,
                partial(self._on_cloud, state=state), sensor_qos))

        # ---- 导航上下文订阅: 全局路径 + 导航 action 状态 ----
        # plan 必须用 VOLATILE: nav2 planner_server 的 /plan 是
        # RELIABLE + KEEP_LAST(1) + VOLATILE, 用 TRANSIENT_LOCAL 订阅会
        # QoS 不兼容 (收不到任何消息). 这里只关心"最近是否在出路径",
        # 掉几帧无影响 (plan_timeout 有 3 s 余量).
        plan_qos = QoSProfile(
            depth=1,
            history=QoSHistoryPolicy.KEEP_LAST,
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.VOLATILE,
        )
        plan_topic_list = [str(t).strip() for t in plan_topics]
        plan_topic_list = [t for t in plan_topic_list if t]
        self._plan_subs = [self.create_subscription(
            Path, topic, self._on_plan, plan_qos) for topic in plan_topic_list]

        action_topic_list = [str(t).strip() for t in action_status_topics]
        action_topic_list = [t for t in action_topic_list if t]
        self._action_subs = []
        for topic in action_topic_list:
            self._nav_active_states[topic] = False
            self._action_subs.append(self.create_subscription(
                GoalStatusArray, topic,
                partial(self._on_action_status, topic=topic),
                QoSProfile(
                    depth=1,
                    history=QoSHistoryPolicy.KEEP_LAST,
                    reliability=QoSReliabilityPolicy.RELIABLE,
                    durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
                )))

        self._timer = self.create_timer(
            1.0 / max(self.publish_rate_, 1.0), self._on_timer)

        self.get_logger().info(
            'block_monitor_node 已启动: radius=%.2fm hold=%.1fs clear=%.1fs '
            'scan=%s cloud=%s plan=%s nav_only=%s -> %s'
            % (self.block_radius_, self.block_hold_time_,
               self.clear_hold_time_, self.scan_topic_ or '(off)',
               cloud_topic_list if cloud_topic_list else '(off)',
               plan_topic_list if plan_topic_list else '(off)',
               self.require_global_plan_, self.status_topic_))
        self._publish(BlockStatus.STATUS_UNKNOWN, force=True)

    # ================== 工具 ==================
    @staticmethod
    def _now():
        return time.monotonic()

    @staticmethod
    def _quaternion_matrix(x, y, z, w):
        """四元数 -> 3x3 旋转矩阵."""
        n = x * x + y * y + z * z + w * w
        if n < 1e-12:
            return np.eye(3)
        s = 2.0 / n
        return np.array([
            [1.0 - s * (y * y + z * z), s * (x * y - z * w),
             s * (x * z + y * w)],
            [s * (x * y + z * w), 1.0 - s * (x * x + z * z),
             s * (y * z - x * w)],
            [s * (x * z - y * w), s * (y * z + x * w),
             1.0 - s * (x * x + y * y)],
        ])

    # ================== 传感器回调 (只更新缓存) ==================
    def _on_scan(self, msg: LaserScan):
        state = self._scan_state
        if state is None:
            return
        try:
            tf = self._tf_buffer.lookup_transform(
                self.base_frame_, msg.header.frame_id, Time())
        except TransformException as exc:
            self.get_logger().debug(
                'scan TF %s -> %s 失败: %s'
                % (msg.header.frame_id, self.base_frame_, exc))
            return

        tx = tf.transform.translation.x
        ty = tf.transform.translation.y
        r_min = max(self.near_deadband_, 0.0)
        r_max = self.block_radius_

        nearest = -1.0
        count = 0
        angle = msg.angle_min
        for r in msg.ranges:
            a = angle
            angle += msg.angle_increment
            if r != r or r <= 0.0:      # nan / 无效
                continue
            if not math.isfinite(r):
                continue
            if r < msg.range_min or r > msg.range_max:
                continue
            # 转到 base_footprint 平面后按极坐标判定
            d = math.hypot(r * math.cos(a) + tx, r * math.sin(a) + ty)
            if d < r_min or d > r_max:
                continue
            count += 1
            if nearest < 0.0 or d < nearest:
                nearest = d

        self._update_source(state, count, nearest if count else -1.0)

    def _on_cloud(self, msg: PointCloud2, state=None):
        if state is None:
            state = self._cloud_states[0] if self._cloud_states else None
        if state is None:
            return

        try:
            tf = self._tf_buffer.lookup_transform(
                self.base_frame_, msg.header.frame_id, Time())
        except TransformException as exc:
            self.get_logger().debug(
                'cloud TF %s -> %s 失败: %s'
                % (msg.header.frame_id, self.base_frame_, exc))
            return

        try:
            points = pc2.read_points_numpy(
                msg, field_names=('x', 'y', 'z'), skip_nans=True)
        except Exception as exc:  # noqa: BLE001 - 保持监测存活
            self.get_logger().debug('点云读取失败: %s' % exc)
            return

        points = np.asarray(points, dtype=np.float64).reshape(-1, 3)
        if len(points) == 0:
            self._update_source(state, 0, -1.0)
            return

        q = tf.transform.rotation
        t = tf.transform.translation
        rot = self._quaternion_matrix(q.x, q.y, q.z, q.w)
        transformed = points @ rot.T + np.array(
            [t.x, t.y, t.z], dtype=np.float64)

        z = transformed[:, 2]
        z_mask = (z >= self.min_height_) & (z <= self.max_height_)
        if not np.any(z_mask):
            self._update_source(state, 0, -1.0)
            return

        xy = transformed[z_mask][:, :2]
        dist = np.hypot(xy[:, 0], xy[:, 1])
        ring = (dist >= max(self.near_deadband_, 0.0)) & (
            dist <= self.block_radius_)
        count = int(np.count_nonzero(ring))
        nearest = float(np.min(dist[ring])) if count > 0 else -1.0
        self._update_source(state, count, nearest)

    def _update_source(self, state, count, nearest):
        state.present = count >= max(self.min_obstacle_points_, 1)
        state.count = count
        state.nearest = nearest
        state.stamp = self._now()

    # ================== 导航上下文回调 ==================
    def _on_plan(self, msg: Path):
        """收 nav2 全局路径: 记录刷新时刻与点数.

        导航中 BT 每隔 1 s 重规划一次 (路径被判无效时立即重规划), 因此
        /plan 持续刷新说明"机器人正在跟踪一条有效全局路径". 导航结束或
        规划持续失败后 /plan 不再刷新, 该时间戳自然变旧.
        """
        self._plan_stamp = self._now()
        self._plan_poses = len(msg.poses)

    def _on_action_status(self, msg: GoalStatusArray, topic=''):
        """收导航 action 状态: 有 ACCEPTED/EXECUTING 目标即为导航中."""
        active = any(
            s.status in _GOAL_ACTIVE_STATES for s in msg.status_list)
        self._nav_active_states[topic] = active

    def _plan_is_fresh(self, now):
        """最近是否有有效的全局路径."""
        if self._plan_stamp <= 0.0 or self._plan_poses < max(
                self.min_plan_poses_, 2):
            return False
        return (now - self._plan_stamp) <= self.plan_timeout_

    def _is_navigating(self, now):
        """是否处于导航任务中.

        ``require_global_plan`` 为 false 时退化为纯几何判定 (始终视为导航中),
        便于只想要"1 m 内有人就报"的场景.
        """
        if not self.require_global_plan_:
            return True
        # 1) nav2 全局路径新鲜: NavigateToPose / 巡逻路点 等经过 planner 的模式
        if self._plan_is_fresh(now):
            return True
        # 2) 导航 action 在执行: 覆盖直接 FollowPath 跟踪录制路径的模式
        return any(self._nav_active_states.values())

    # ================== 定时器: 统一决策 ==================
    def _on_timer(self):
        now = self._now()

        all_states = []
        if self._scan_state is not None:
            all_states.append(self._scan_state)
        all_states.extend(self._cloud_states)
        seen = [s for s in all_states if s.stamp > 0.0]

        # ---- 导航上下文: 无全局路径 / 无导航任务时不判定阻挡 ----
        navigating = self._is_navigating(now)
        if navigating != self._navigating:
            self._navigating = navigating
            # 进入/退出导航都重置计时区段, 避免跨越任务边界累计时间
            self._span_start = None
            self._span_has_obstacle = False

        if not navigating:
            if self._blocked:
                self.get_logger().info(
                    '全局路径失效/导航结束 -> 阻挡判定退出, 状态置 CLEAR')
            self._blocked = False
            self._blocked_since = None
            self._span_start = None
            # 瞬时量仍按最新传感器刷新, 供上层观察, 但不参与状态判定
            fresh = [s for s in seen
                     if (now - s.stamp) <= self.stale_timeout_]
            self._obstacles_present = any(s.present for s in fresh)
            candidates = [s.nearest for s in fresh if s.nearest >= 0.0]
            self._nearest = min(candidates) if candidates else -1.0
            self._count = sum(s.count for s in fresh)
            self._publish(BlockStatus.STATUS_CLEAR)
            return

        # 从未收到数据 / 全部断流: 无法判断
        fresh = [s for s in seen
                 if (now - s.stamp) <= self.stale_timeout_]
        if not fresh:
            if self._blocked:
                self.get_logger().warn('传感器数据断流, 阻挡状态置 UNKNOWN')
            self._blocked = False
            self._blocked_since = None
            self._span_start = None
            self._obstacles_present = False
            self._nearest = -1.0
            self._count = 0
            self._publish(BlockStatus.STATUS_UNKNOWN)
            return

        present = any(s.present for s in fresh)
        candidates = [s.nearest for s in fresh if s.nearest >= 0.0]
        nearest = min(candidates) if candidates else -1.0
        count = sum(s.count for s in fresh)

        # ---- 双向去抖状态机 ----
        if self._span_start is None:
            self._span_start = now
            self._span_has_obstacle = present
        elif present != self._span_has_obstacle:
            span = now - self._span_start
            if self._span_has_obstacle:
                self._maybe_block(span, now, nearest, count)
            else:
                self._maybe_clear(span)
            self._span_start = now
            self._span_has_obstacle = present
        else:
            span = now - self._span_start
            if present:
                self._maybe_block(span, now, nearest, count)
            else:
                self._maybe_clear(span)

        self._obstacles_present = present
        self._nearest = nearest
        self._count = count

        self._publish(
            BlockStatus.STATUS_BLOCKED if self._blocked
            else BlockStatus.STATUS_CLEAR)

    def _maybe_block(self, span, now, nearest, count):
        if self._blocked or span + 1e-9 < self.block_hold_time_:
            return
        self._blocked = True
        self._blocked_since = now - span
        self.get_logger().warn(
            '导航中持续阻挡 %.2fs (最近 %.2fm, %d 点) -> BLOCKED'
            % (span, nearest, count))

    def _maybe_clear(self, span):
        if not self._blocked or span + 1e-9 < self.clear_hold_time_:
            return
        self._blocked = False
        self._blocked_since = None
        self.get_logger().info('阻挡解除 (无障 %.2fs) -> CLEAR' % span)

    # ================== 发布 ==================
    def _publish(self, status_code, force=False):
        # 状态未变时降到 1 Hz, 变化时立即发布
        now = self._now()
        if not force and self._last_code == status_code and \
                (now - self._last_pub) < 1.0:
            return

        was_blocked = self._last_code == BlockStatus.STATUS_BLOCKED
        msg = BlockStatus()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.base_frame_
        msg.block_status = int(status_code)
        msg.obstacles_present = bool(self._obstacles_present)
        msg.navigating = bool(self._is_navigating(now))
        msg.nearest_distance = float(self._nearest)
        msg.obstacle_count = int(self._count)
        if self._blocked and self._blocked_since is not None:
            msg.blocked_seconds = float(now - self._blocked_since)
        else:
            msg.blocked_seconds = 0.0
        self._status_pub.publish(msg)
        self._last_pub = now
        if self._last_code != status_code:
            self.get_logger().debug(
                'block_status: %s -> %s'
                % ('BLOCKED' if was_blocked else 'CLEAR/UNKNOWN',
                   status_code))
        self._last_code = status_code


def main(args=None):
    rclpy.init(args=args)
    node = BlockMonitorNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        # Ctrl-C 或 launch 发 SIGTERM, 正常退出
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
