#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""相对运动原语节点: 精确旋转 / 前进 / 后退 / 取消.

服务
----
    /relative_move      aid_robot_msgs/srv/RelativeMove
    /relative_motion_status   std_msgs/String (JSON, 供非阻塞模式轮询)

用法示例
--------
    # 原地左转 90 度 (阻塞直到到位)
    ros2 service call /relative_move aid_robot_msgs/srv/RelativeMove \
        "{mode: 0, value: 90.0, blocking: true}"

    # 前进 1.0 米 (阻塞)
    ros2 service call /relative_move aid_robot_msgs/srv/RelativeMove \
        "{mode: 1, value: 1.0, blocking: true}"

    # 后退 0.5 米, 最高 0.1 m/s (非阻塞)
    ros2 service call /relative_move aid_robot_msgs/srv/RelativeMove \
        "{mode: 2, value: 0.5, max_speed: 0.1, blocking: false}"

    # 取消当前运动
    ros2 service call /relative_move aid_robot_msgs/srv/RelativeMove "{mode: 3}"

设计说明
--------
反馈源
    使用 /odom (nav_msgs/Odometry, frame: odom -> base_footprint)。
    底盘 use_imu_for_yaw=true 时 yaw 来自 IMU, 短距离动作精度足够;
    刻意不使用 map 下的 /base_link_pose, 避免 AMCL 重定位跳变污染精确动作。

执行通道
    发布到 /cmd_vel_remote_ctrl (经 collision_monitor -> /cmd_vel_remote_ctrl_safe)。
    选择该通道的原因(见 zlac_diff_drive_controller/differential_drive_node.cpp):
      1. remoteCmdVelCallback 只写入 target_cmd_, 由 controlLoop 按
         max_accel_lin / max_accel_ang 做加速度斜坡, 动作平滑;
      2. cmdVelCallback 在 remote_cmd_timeout 内会屏蔽 nav 的 /cmd_vel,
         因此本节点与 nav2 天然互斥, 无需额外仲裁;
      3. 该通道经过 collision_monitor, 具备避障保护;
      4. 底盘只在 remote_cmd_timeout/2 内保留目标, 必须固定频率持续重发。

控制律
    梯形速度规划 + 到位判定:
        v = clamp(sqrt(2 * a * |err|), v_min, v_max)
    平移时附加航向保持, 抑制差速底盘直线漂移。

注意
    动作结束(含超时/取消)后仍会在 ~remote_cmd_timeout(默认 2s) 内屏蔽 nav2
    的 /cmd_vel, 属于底盘通道优先级设计, 上层需预期该窗口。

默认参数(保守档, 安全优先)
    default_linear_speed      0.10 m/s   (底盘上限 0.3)
    default_angular_speed     0.25 rad/s (底盘上限 0.5)
    max_linear_speed          0.20 m/s   硬上限
    max_angular_speed         0.35 rad/s 硬上限
    profile_decel_ratio       0.4        制动规划只按 40% 能力规划, 留足余量
    brake_decel_ratio         0.6        滑行距离按 60% 减速能力估算(更早切零速)
    default_linear_tolerance  0.015 m
    default_angular_tolerance 1.5 deg
    max_overshoot_linear/ang  0.25 m / 30 deg  (超出即判失败停车)
    default_timeout           20 s

    精度与容差的关系: 最终误差约等于 tolerance*arrival_tolerance_ratio(0.5),
    即默认约 7.5 mm / 0.75°。要更高精度就调小 tolerance(如 0.005 m / 0.5°),
    但要留意底盘最小可执行速度(0.01 m/s / 0.05 rad/s)带来的分辨率下限。
    速度越低, 制动滑行越短, 实际精度越好。
"""

import json
import math
import threading
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.callback_groups import (
    MutuallyExclusiveCallbackGroup,
    ReentrantCallbackGroup,
)
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import (
    QoSDurabilityPolicy,
    QoSHistoryPolicy,
    QoSProfile,
    QoSReliabilityPolicy,
)
from std_msgs.msg import String

from aid_robot_msgs.srv import RelativeMove


def wrap_angle(angle):
    """归一化角度到 [-pi, pi)."""
    return math.atan2(math.sin(angle), math.cos(angle))


def yaw_from_quaternion(q):
    """从四元数提取 yaw (ZYX 欧拉角)."""
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


class State(object):
    """运动状态机."""

    IDLE = 0      # 空闲, 不发布任何 cmd_vel
    RUNNING = 1   # 执行中
    STOPPING = 2  # 已到位/失败/取消, 正在发零速让底盘彻底停下


class RelativeMotionServer(Node):
    """基于 odom 闭环的相对运动原语服务节点."""

    def __init__(self, **kwargs):
        super().__init__('relative_motion_node', **kwargs)

        # ------------------ 参数 ------------------
        # 话题/服务名均可覆盖, 便于离线测试完全隔离(绝不碰实机)
        self.declare_parameter('service_name', '/relative_move')
        self.declare_parameter('cmd_vel_topic', '/cmd_vel_remote_ctrl')
        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter('status_topic', '/relative_motion_status')
        self.declare_parameter('publish_rate', 20.0)              # Hz
        # 速度默认值取保守档: 更低速度 -> 制动滑行更短, 精度更好且更安全
        self.declare_parameter('default_linear_speed', 0.10)      # m/s  (保守)
        self.declare_parameter('default_angular_speed', 0.25)     # rad/s(保守)
        self.declare_parameter('min_linear_speed', 0.03)          # m/s
        self.declare_parameter('min_angular_speed', 0.08)         # rad/s
        # 硬上限, 不应超过底盘 remote_linear_x_limit / remote_angular_z_limit
        # 取保守档(远低于底盘 0.3 / 0.5), 缩小异常时的动能与位移
        self.declare_parameter('max_linear_speed', 0.20)          # m/s  (保守)
        self.declare_parameter('max_angular_speed', 0.35)         # rad/s(保守)
        # 与底盘 max_accel_lin / max_accel_ang 保持一致(勿改, 用于制动距离预测)
        self.declare_parameter('max_accel_lin', 0.50)             # m/s^2
        self.declare_parameter('max_accel_ang', 1.00)             # rad/s^2
        # 速度规划用的保守制动能力比例(<1): 规划保守, 底盘实际制动能力留有余量,
        # 否则指令速度贴合制动极限, 斜坡滞后会造成明显过冲
        self.declare_parameter('profile_decel_ratio', 0.4)        # 更保守
        # 制动距离预测用的保守系数(<1): 预测滑行距离按 a*ratio 估算(即预测更长),
        # 使节点更早切零速, 把方向不对称/驱动延迟造成的过冲转为安全的欠走
        self.declare_parameter('brake_decel_ratio', 0.6)          # 更保守
        # 到位判据使用的容差比例: 目标停在 tolerance*ratio 处, 给制动估计误差留余量,
        # 使最终误差稳定落在 tolerance 内(而不是贴在容差边界)
        self.declare_parameter('arrival_tolerance_ratio', 0.5)
        # 过冲硬限(安全网): 实测超过目标该值则判失败并停车,
        # 防止测量异常/打滑导致的正反馈跑飞
        self.declare_parameter('max_overshoot_linear', 0.25)      # m  (保守)
        self.declare_parameter('max_overshoot_angular', 30.0)     # deg(保守)
        # 默认容差取"安全带"档: 到位更快、不激进追差, 实际精度仍约为此值的一半
        self.declare_parameter('default_linear_tolerance', 0.015)  # m   (保守)
        self.declare_parameter('default_angular_tolerance', 1.5)   # deg (保守)
        # 动作超时(安全网): 低速下 1 m 约需 10 s, 20 s 足够且能限制异常位移
        self.declare_parameter('default_timeout', 20.0)           # s
        # 底盘 CAN 反馈偶发 ~0.5s 停顿, 会导致 /odom 短暂断流:
        #   age > odom_stale_timeout: 发零速等待(不累积/不判失败), 恢复后继续
        #   age > odom_lost_timeout : 判定 odom 丢失, 失败停止
        # stale 取小值: 断流期间仍会按原速前进, 收紧可减少超调注入
        self.declare_parameter('odom_stale_timeout', 0.30)        # s
        self.declare_parameter('odom_lost_timeout', 2.0)          # s
        # 停机阶段: 至少发零速 stop_publish_time, 之后等实测速度降到
        # stop_settle_speed 以下才认为真正停稳(用于统计最终到位误差),
        # 但不超过 stop_max_time
        self.declare_parameter('stop_publish_time', 0.30)         # s
        self.declare_parameter('stop_settle_speed', 0.02)         # rad/s 或 m/s
        self.declare_parameter('stop_max_time', 1.50)             # s
        # 平移时的航向保持(抑制直线漂移)
        self.declare_parameter('heading_hold_enabled', True)
        self.declare_parameter('heading_kp', 1.5)
        self.declare_parameter('heading_max_correction', 0.20)    # rad/s
        # 状态话题发布周期(供非阻塞模式轮询)
        self.declare_parameter('status_publish_period', 0.2)      # s

        self.service_name_ = str(self.get_parameter('service_name').value)
        self.cmd_vel_topic_ = str(self.get_parameter('cmd_vel_topic').value)
        self.odom_topic_ = str(self.get_parameter('odom_topic').value)
        self.status_topic_ = str(self.get_parameter('status_topic').value)
        self.publish_rate_ = float(self.get_parameter('publish_rate').value)
        self.default_linear_speed_ = float(
            self.get_parameter('default_linear_speed').value)
        self.default_angular_speed_ = float(
            self.get_parameter('default_angular_speed').value)
        self.min_linear_speed_ = float(self.get_parameter('min_linear_speed').value)
        self.min_angular_speed_ = float(self.get_parameter('min_angular_speed').value)
        self.max_linear_speed_ = float(self.get_parameter('max_linear_speed').value)
        self.max_angular_speed_ = float(self.get_parameter('max_angular_speed').value)
        self.max_accel_lin_ = float(self.get_parameter('max_accel_lin').value)
        self.max_accel_ang_ = float(self.get_parameter('max_accel_ang').value)
        self.profile_decel_ratio_ = float(
            self.get_parameter('profile_decel_ratio').value)
        self.brake_decel_ratio_ = float(
            self.get_parameter('brake_decel_ratio').value)
        self.arrival_tolerance_ratio_ = float(
            self.get_parameter('arrival_tolerance_ratio').value)
        self.max_overshoot_linear_ = float(
            self.get_parameter('max_overshoot_linear').value)
        self.max_overshoot_angular_ = math.radians(float(
            self.get_parameter('max_overshoot_angular').value))
        self.default_linear_tolerance_ = float(
            self.get_parameter('default_linear_tolerance').value)
        self.default_angular_tolerance_deg_ = float(
            self.get_parameter('default_angular_tolerance').value)
        self.default_timeout_ = float(self.get_parameter('default_timeout').value)
        self.odom_stale_timeout_ = float(
            self.get_parameter('odom_stale_timeout').value)
        self.odom_lost_timeout_ = float(
            self.get_parameter('odom_lost_timeout').value)
        self.stop_publish_time_ = float(
            self.get_parameter('stop_publish_time').value)
        self.stop_settle_speed_ = float(
            self.get_parameter('stop_settle_speed').value)
        self.stop_max_time_ = float(self.get_parameter('stop_max_time').value)
        self.heading_hold_enabled_ = bool(
            self.get_parameter('heading_hold_enabled').value)
        self.heading_kp_ = float(self.get_parameter('heading_kp').value)
        self.heading_max_correction_ = float(
            self.get_parameter('heading_max_correction').value)
        self.status_publish_period_ = float(
            self.get_parameter('status_publish_period').value)

        if self.publish_rate_ <= 0.0:
            raise ValueError('publish_rate 必须 > 0')
        if self.max_accel_lin_ <= 0.0 or self.max_accel_ang_ <= 0.0:
            raise ValueError('max_accel_lin / max_accel_ang 必须 > 0')
        if not 0.0 < self.profile_decel_ratio_ <= 1.0:
            raise ValueError('profile_decel_ratio 必须在 (0, 1] 内')
        if self.odom_lost_timeout_ <= self.odom_stale_timeout_:
            raise ValueError('odom_lost_timeout 必须大于 odom_stale_timeout')
        if not 0.0 < self.arrival_tolerance_ratio_ <= 1.0:
            raise ValueError('arrival_tolerance_ratio 必须在 (0, 1] 内')
        if self.max_overshoot_linear_ <= 0.0 or self.max_overshoot_angular_ <= 0.0:
            raise ValueError('max_overshoot_* 必须 > 0')
        if not 0.0 < self.brake_decel_ratio_ <= 1.0:
            raise ValueError('brake_decel_ratio 必须在 (0, 1] 内')

        # ------------------ 状态 ------------------
        self._lock = threading.Lock()
        self._done_event = threading.Event()

        self._state = State.IDLE
        self._mode = RelativeMove.Request.FORWARD
        self._target = 0.0          # SI: ROTATE 为 rad, 平移为 m
        self._tolerance = 0.0       # SI
        self._timeout = self.default_timeout_
        self._motion_max_speed = 0.0  # SI
        self._traveled_dist = 0.0
        self._traveled_angle = 0.0
        self._start_time = 0.0
        self._stop_start = 0.0
        self._start_yaw = 0.0
        self._start_x = 0.0
        self._start_y = 0.0
        self._result = (False, float('nan'), 'idle')
        self._last_status_time = 0.0

        # odom 快照
        self._have_odom = False
        self._odom_x = 0.0
        self._odom_y = 0.0
        self._odom_yaw = 0.0
        self._odom_vx = 0.0   # odom 实测线速度(m/s)
        self._odom_wz = 0.0   # odom 实测角速度(rad/s)
        self._odom_rx_time = 0.0
        self._odom_initialized = False
        self._last_x = 0.0
        self._last_y = 0.0
        self._last_yaw = 0.0

        # ------------------ ROS 接口 ------------------
        # 服务可能与定时器并发阻塞, 必须分属不同回调组 + 多线程执行器,
        # 否则阻塞式服务会饿死控制定时器(默认组为 MutuallyExclusive).
        self._service_group = ReentrantCallbackGroup()
        self._control_group = MutuallyExclusiveCallbackGroup()

        self._cmd_pub = self.create_publisher(Twist, self.cmd_vel_topic_, 10)
        # TRANSIENT_LOCAL: 后订阅者也能立刻拿到最后一次状态; 同时周期发布便于轮询
        self._status_qos = QoSProfile(
            depth=1,
            history=QoSHistoryPolicy.KEEP_LAST,
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._status_pub = self.create_publisher(
            String, self.status_topic_, self._status_qos)

        self._odom_sub = self.create_subscription(
            Odometry, self.odom_topic_, self._on_odom, 10,
            callback_group=self._control_group)

        self._srv = self.create_service(
            RelativeMove, self.service_name_, self._on_relative_move,
            callback_group=self._service_group)

        self._timer = self.create_timer(
            1.0 / self.publish_rate_, self._control_tick,
            callback_group=self._control_group)

        self.get_logger().info(
            'relative_motion_node 已启动: service=%s cmd_vel=%s odom=%s %.1f Hz' % (
                self.service_name_, self.cmd_vel_topic_, self.odom_topic_,
                self.publish_rate_))
        # 初始状态, 便于 TRANSIENT_LOCAL 后订阅者立刻拿到
        self._publish_status('idle')

    # ================== 工具 ==================
    def _now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def _publish_cmd(self, vx, wz):
        msg = Twist()
        msg.linear.x = float(vx)
        msg.angular.z = float(wz)
        self._cmd_pub.publish(msg)

    def _measured(self):
        """当前观测量 (SI, 有符号), 与 _target 同量纲.

        平移用"沿起始朝向的有符号位移"而不是路径长度: 路径长度只增不减,
        一旦过冲会让 |err| 继续变大而同方向继续驱动 -> 正反馈跑飞.
        """
        if self._mode == RelativeMove.Request.ROTATE:
            return self._traveled_angle
        return self._signed_progress_locked()

    def _signed_progress_locked(self):
        """沿起始朝向的位移(前进为正, 可负), 允许超调后反向回退."""
        along = ((self._odom_x - self._start_x) * math.cos(self._start_yaw) +
                 (self._odom_y - self._start_y) * math.sin(self._start_yaw))
        if self._mode == RelativeMove.Request.BACKWARD:
            return -along
        return along

    def _to_user_error(self, err_si):
        """SI 误差 -> 服务返回单位 (ROTATE: 度, 平移: 米)."""
        if self._mode == RelativeMove.Request.ROTATE:
            return math.degrees(err_si)
        return err_si

    def _publish_status(self, state_str):
        payload = {
            'state': state_str,
            'mode': int(self._mode),
            'target': round(self._target, 4),
            'traveled': round(self._measured(), 4),
            'error': round(abs(self._target - self._measured()), 4),
        }
        msg = String()
        msg.data = json.dumps(payload)
        self._status_pub.publish(msg)
        self._last_status_time = self._now()

    def _publish_status_throttled(self, state_str):
        """周期发布状态, 供非阻塞模式轮询(调用方需持锁)."""
        if (self._now() - self._last_status_time) >= self.status_publish_period_:
            self._publish_status(state_str)

    @staticmethod
    def _trapezoid_speed(err_abs, v_max, a_max, v_min):
        """梯形速度规划: v = sqrt(2*a*d), 并做上下限幅.

        a_max 传入的是保守制动能力(已乘 profile_decel_ratio), 因此实际底盘
        制动能力总是强于规划值, 到位前不会因斜坡滞后而过冲.
        """
        v = math.sqrt(max(0.0, 2.0 * a_max * err_abs))
        v = min(v, v_max)
        if v < v_min:
            v = v_min
        return v

    # ================== odom 回调 ==================
    def _on_odom(self, msg):
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        yaw = yaw_from_quaternion(msg.pose.pose.orientation)
        with self._lock:
            self._odom_x = x
            self._odom_y = y
            self._odom_yaw = yaw
            self._odom_vx = msg.twist.twist.linear.x
            self._odom_wz = msg.twist.twist.angular.z
            self._odom_rx_time = self._now()
            self._have_odom = True

    def _odom_age_locked(self):
        """距最近一次 odom 的时间(秒); 从未收到则为 inf."""
        if not self._have_odom:
            return float('inf')
        return self._now() - self._odom_rx_time

    # ================== 状态迁移 ==================
    def _accumulate_odom_locked(self):
        """把 odom 增量并入累计里程(调用方需持锁)."""
        dx = self._odom_x - self._last_x
        dy = self._odom_y - self._last_y
        dyaw = wrap_angle(self._odom_yaw - self._last_yaw)
        self._traveled_dist += math.hypot(dx, dy)
        self._traveled_angle += dyaw
        self._last_x = self._odom_x
        self._last_y = self._odom_y
        self._last_yaw = self._odom_yaw

    def _snapshot_odom_locked(self):
        self._last_x = self._odom_x
        self._last_y = self._odom_y
        self._last_yaw = self._odom_yaw
        self._start_yaw = self._odom_yaw
        self._start_x = self._odom_x
        self._start_y = self._odom_y
        self._traveled_dist = 0.0
        self._traveled_angle = 0.0
        self._odom_initialized = True

    def _start_motion_locked(self, mode, target_si, max_speed_si, tol_si, timeout):
        self._mode = mode
        self._target = target_si
        self._motion_max_speed = max_speed_si
        self._tolerance = tol_si
        self._timeout = timeout

        self._traveled_dist = 0.0
        self._traveled_angle = 0.0
        self._odom_initialized = False
        self._start_time = self._now()
        self._done_event.clear()
        self._result = (False, float('nan'), 'running')
        self._state = State.RUNNING
        self._publish_status('running')

    def _finish_locked(self, success, error_user, message):
        """进入 STOPPING, 持续发零速直到停稳, 然后回 IDLE.

        error_user 仅为决策时刻的剩余误差; 最终误差在停稳后重新计算,
        因为制动滑行会继续改变实际到位量.
        """
        self._result = (bool(success), float(error_user), message)
        self._publish_cmd(0.0, 0.0)
        self._state = State.STOPPING
        self._stop_start = self._now()
        self._publish_status('success' if success else ('failed: ' + message))

    def _cancel_locked(self):
        if self._state == State.IDLE:
            return
        err_user = self._to_user_error(abs(self._target - self._measured()))
        self._result = (False, err_user, '已取消')
        self._publish_cmd(0.0, 0.0)
        self._state = State.STOPPING
        self._stop_start = self._now()
        self._publish_status('cancelled')

    def _measured_speed_locked(self):
        """实测速度大小 (rad/s 或 m/s)."""
        if self._mode == RelativeMove.Request.ROTATE:
            return abs(self._odom_wz)
        return abs(self._odom_vx)

    # ================== 控制循环 ==================
    def _control_tick(self):
        with self._lock:
            if self._state == State.IDLE:
                return

            now = self._now()

            # ---- STOPPING: 发零速, 制动期间继续累计 odom, 停稳后统计最终误差 ----
            if self._state == State.STOPPING:
                if (self._odom_initialized and
                        self._odom_age_locked() <= self.odom_stale_timeout_):
                    self._accumulate_odom_locked()
                self._publish_cmd(0.0, 0.0)
                self._publish_status_throttled('stopping')

                elapsed = now - self._stop_start
                settled = (not self._odom_initialized or
                           self._measured_speed_locked() < self.stop_settle_speed_)
                if ((settled and elapsed >= self.stop_publish_time_) or
                        elapsed >= self.stop_max_time_):
                    self._state = State.IDLE
                    # 用停稳后的实际位姿覆盖决策时刻的误差
                    if self._odom_initialized:
                        final_err = abs(self._target - self._measured())
                        self._result = (self._result[0],
                                        self._to_user_error(final_err),
                                        self._result[2])
                    self._publish_status('idle')
                    self._done_event.set()
                return

            # ---- RUNNING ----
            odom_age = self._odom_age_locked()
            if odom_age > self.odom_lost_timeout_:
                self._finish_locked(
                    False, float('nan'),
                    'odom 丢失 %.2fs, 已停止' % odom_age)
                return
            if odom_age > self.odom_stale_timeout_:
                # 底盘偶发反馈停顿: 先停车等待, 不累积也不判失败
                self._publish_cmd(0.0, 0.0)
                self._publish_status_throttled('odom_stale')
                return

            if (now - self._start_time) > self._timeout:
                err_user = self._to_user_error(abs(self._target - self._measured()))
                self._finish_locked(False, err_user, '运动超时(%ss), 已停止' % self._timeout)
                return

            # 首次拿到 odom 时建立积分基准
            if not self._odom_initialized:
                self._snapshot_odom_locked()
                self._publish_cmd(0.0, 0.0)
                return

            # 累计里程: 沿路径积分, 而非首末直线距离, 避免走弧线时欠走
            self._accumulate_odom_locked()

            err = self._target - self._measured()

            # 过冲安全网: 沿目标方向的进度超过 |目标| 过多 -> 立即失败停车.
            # 必须按目标符号归一化, 否则负目标(右转/后退)会立刻误触发.
            progress = math.copysign(1.0, self._target) * self._measured()
            overshoot = progress - abs(self._target)
            overshoot_limit = (self.max_overshoot_angular_
                               if self._mode == RelativeMove.Request.ROTATE
                               else self.max_overshoot_linear_)
            if overshoot > overshoot_limit:
                self._finish_locked(
                    False, self._to_user_error(abs(err)),
                    '过冲 %.3f 超过上限 %.3f, 已停止' % (overshoot, overshoot_limit))
                return

            # 到位判据必须扣除底盘斜坡造成的制动滑行距离 v^2/(2a),
            # 否则一进入容差就切零速, 会额外冲过约一个容差(实测约 2 倍).
            # 注意: 不能用 err<=tol 提前返回, 否则该判据永远不会生效.
            # 目标停在 tolerance*ratio 处, 给制动估计误差留余量.
            stop_band = self._tolerance * self.arrival_tolerance_ratio_
            # 用保守减速能力估算滑行距离: brake = v^2 / (2*a*ratio), ratio<1 使
            # 预测更保守(滑行更远) -> 更早切零速, 抑制过冲
            if self._mode == RelativeMove.Request.ROTATE:
                brake = (self._odom_wz * self._odom_wz /
                         (2.0 * self.max_accel_ang_ * self.brake_decel_ratio_))
            else:
                brake = (self._odom_vx * self._odom_vx /
                         (2.0 * self.max_accel_lin_ * self.brake_decel_ratio_))
            if abs(err) <= stop_band + brake:
                self._finish_locked(True, self._to_user_error(abs(err)), '到位')
                return

            if self._mode == RelativeMove.Request.ROTATE:
                v = self._trapezoid_speed(
                    abs(err), self._motion_max_speed,
                    self.profile_decel_ratio_ * self.max_accel_ang_,
                    self.min_angular_speed_)
                self._publish_cmd(0.0, math.copysign(v, err))
                self._publish_status_throttled('running')
                return

            # 平移: 叠加航向保持
            v = self._trapezoid_speed(
                abs(err), self._motion_max_speed,
                self.profile_decel_ratio_ * self.max_accel_lin_,
                self.min_linear_speed_)
            direction = (1.0 if self._mode == RelativeMove.Request.FORWARD
                         else -1.0)
            wz = 0.0
            if self.heading_hold_enabled_:
                head_err = wrap_angle(self._odom_yaw - self._start_yaw)
                wz = max(-self.heading_max_correction_,
                         min(self.heading_max_correction_,
                             -self.heading_kp_ * head_err))
            # math.copysign(v, err): err<0(过冲)时反向回退, 而不是继续远离
            self._publish_cmd(direction * math.copysign(v, err), wz)
            self._publish_status_throttled('running')

    # ================== 服务 ==================
    def _validate(self, request):
        """校验并换算参数.

        返回 (ok, message, target_si, max_speed_si, tol_si, timeout)
        """
        mode = int(request.mode)
        if mode not in (RelativeMove.Request.ROTATE,
                        RelativeMove.Request.FORWARD,
                        RelativeMove.Request.BACKWARD):
            return False, 'mode 无效: %d' % mode, 0.0, 0.0, 0.0, 0.0

        if mode == RelativeMove.Request.ROTATE:
            if abs(request.value) < 1e-9:
                return False, 'value(角度) 不能为 0', 0.0, 0.0, 0.0, 0.0
            # 保留符号: 正 = 逆时针
            target_si = math.radians(request.value)
            default_speed = self.default_angular_speed_
            hard_max_speed = self.max_angular_speed_
            default_tol = math.radians(self.default_angular_tolerance_deg_)
            tol_si = (math.radians(request.tolerance)
                      if request.tolerance > 0.0 else default_tol)
        else:
            if abs(request.value) < 1e-9:
                return False, 'value(距离) 不能为 0', 0.0, 0.0, 0.0, 0.0
            # 方向由 mode 决定, 取绝对值
            target_si = abs(request.value)
            default_speed = self.default_linear_speed_
            hard_max_speed = self.max_linear_speed_
            default_tol = self.default_linear_tolerance_
            tol_si = (request.tolerance
                      if request.tolerance > 0.0 else default_tol)

        max_speed_si = (request.max_speed if request.max_speed > 0.0
                        else default_speed)
        max_speed_si = min(max_speed_si, hard_max_speed)
        if max_speed_si <= 0.0:
            return False, 'max_speed 无效', 0.0, 0.0, 0.0, 0.0

        timeout = (request.timeout if request.timeout > 0.0
                   else self.default_timeout_)
        return True, '', target_si, max_speed_si, tol_si, timeout

    def _on_relative_move(self, request, response):
        mode = int(request.mode)

        # ---- 取消 ----
        if mode == RelativeMove.Request.CANCEL:
            with self._lock:
                if self._state == State.IDLE:
                    response.success = True
                    response.error = 0.0
                    response.message = '当前无运动'
                    return response
                self._cancel_locked()
            response.success = True
            response.error = 0.0
            response.message = '已取消当前运动'
            return response

        # ---- 参数校验 ----
        ok, msg, target_si, max_speed_si, tol_si, timeout = self._validate(request)
        if not ok:
            response.success = False
            response.error = float('nan')
            response.message = msg
            self.get_logger().warn('拒绝 /relative_move: %s' % msg)
            return response

        # ---- 占用检查 + 启动 ----
        with self._lock:
            if self._state != State.IDLE:
                response.success = False
                response.error = float('nan')
                response.message = '节点正忙, 请先完成或取消(mode=3)当前运动'
                return response
            odom_age = self._odom_age_locked()
            if odom_age > self.odom_lost_timeout_:
                response.success = False
                response.error = float('nan')
                response.message = 'odom 不可用(已断流 %.2fs), 拒绝执行' % odom_age
                self.get_logger().error('拒绝 /relative_move: odom 不可用')
                return response
            self._start_motion_locked(mode, target_si, max_speed_si, tol_si, timeout)
            unit = '度' if mode == RelativeMove.Request.ROTATE else '米'
            self.get_logger().info(
                '开始相对运动: mode=%d target=%.4f%s speed<=%.3f tol<=%.4f timeout=%.1fs' % (
                    mode, request.value, unit, max_speed_si, tol_si, timeout))

        # ---- 非阻塞: 立即返回 ----
        if not request.blocking:
            response.success = True
            response.error = float('nan')
            response.message = '已接受, 非阻塞执行中(状态见 %s)' % self.status_topic_
            return response

        # ---- 阻塞: 等待 STOPPING 结束时置位的完成事件 ----
        wait_budget = timeout + self.stop_max_time_ + 2.0
        if not self._done_event.wait(wait_budget):
            with self._lock:
                self._cancel_locked()
            response.success = False
            response.error = float('nan')
            response.message = '等待运动完成超时'
            return response

        success, error, message = self._result
        response.success = success
        response.error = error
        response.message = message
        self.get_logger().info(
            '相对运动结束: success=%s error=%.4f msg=%s' % (
                success, error, message))
        return response

    # ================== 关闭 ==================
    def stop_and_shutdown(self):
        """节点退出前确保发零速, 避免底盘保持最后一条速度指令."""
        with self._lock:
            if self._state != State.IDLE:
                self._state = State.STOPPING
        for _ in range(10):
            self._publish_cmd(0.0, 0.0)
            time.sleep(0.02)


def main(args=None):
    rclpy.init(args=args)
    node = RelativeMotionServer()
    executor = MultiThreadedExecutor()
    executor.add_node(node)

    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.get_logger().info('relative_motion_node 退出中, 发送零速...')
        node.stop_and_shutdown()
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
