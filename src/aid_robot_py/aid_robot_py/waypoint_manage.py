import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from aid_robot_msgs.srv import (
    PatrolControl, GetCurrentMap, PathSave, PathGet, PathDelete
)
from aid_robot_msgs.msg import AidTaskStatus
from nav2_msgs.action import NavigateToPose, FollowPath
from action_msgs.msg import GoalStatus
from threading import Lock
import math
import time


class WaypointFollower(Node):

    TASK_IDLE = 0
    TASK_WORKING = 1
    TASK_SUCCESS = 2
    TASK_FAILED = 3
    TASK_SUSPEND = 4
    TASK_CANCEL = 5

    TASK_POINT = 0   # 单点导航
    TASK_CIRCLE = 1  # 路点巡逻(逐点 NavigateToPose)
    TASK_PATH = 2    # 路径巡逻(FollowPath 跟踪整条录制路径, 控制器绕障)

    def __init__(self):
        super().__init__('waypoint_manage_node')

        # 状态
        self.task_status = AidTaskStatus()
        self.task_status.status = self.TASK_IDLE
        self.task_status.task_type = self.TASK_POINT
        self.status_lock = Lock()

        # 控制标志
        self.is_pause = False
        self.new_goal = False

        # 内部任务队列
        self.current_goal_list = []
        self.current_index = 0
        self._goal_handle = None  # 保存当前 goal handle
        self._goal_generation = 0
        self._retry_timer = None
        self._retry_count = 0
        self._max_retry_count = 10
        self._retry_delay_sec = 1.0
        self._latest_robot_pose = None
        self._restart_skip_distance = 0.2

        # 巡逻配置: -1 表示无限制
        self._patrol_count_limit = -1
        self._patrol_duration_limit = -1.0
        self._patrol_completed_loops = 0
        self._patrol_start_time = None
        self._patrol_active = False
        self._last_patrol_task_type = self.TASK_CIRCLE

        # 路径巡逻状态
        self._patrol_path_poses = None       # 当前路径巡逻使用的整条路径
        self._patrol_path_is_closed = False  # 首尾闭合则绕圈巡逻, 否则往返巡逻
        self._patrol_direction = 1           # 开路径行进方向: 1 正向 / -1 反向
        self._patrol_progress = 0            # 开路径进度索引(原始路径坐标)
        self._patrol_index_window = 20       # 进度搜索窗口(索引数), 加载路径时重算
        self._patrol_search_window_m = 2.0   # 进度搜索窗口(米), 限制最近点搜索范围
        self._path_goal_handle = None
        self._path_goal_generation = 0
        # 跟踪终点与机器人需保持的最小距离, 必须大于控制器目标检查容差(0.10m),
        # 否则终点就在脚下时 FollowPath 会被立即判定成功
        self._path_goal_clearance_m = 0.5
        self._path_join_distance_m = 2.0

        # 路径录制状态: 每 5cm 采样一个点
        self._record_interval_m = 0.05
        self._is_recording = False
        self._recorded_points = []
        self._recorded_path_msg = Path()
        self._last_record_pose = None
        self._record_frame_id = 'map'

        # 订阅 & 发布
        self.nav_pose_sub = self.create_subscription(
            PoseStamped,
            '/nav_to_pose',
            self.nav_pose_callback,
            10
        )
        self.navi_path_sub = self.create_subscription(
            Path,
            '/patrol_path',
            self.navi_path_callback,
            1
        )
        self.robot_pose_sub = self.create_subscription(
            PoseStamped,
            '/base_link_pose',
            self.robot_pose_callback,
            10
        )
        self.task_status_pub = self.create_publisher(
            AidTaskStatus,
            '/task_status',
            5
        )

        # 录制路径可视化发布
        self.recorded_path_pub = self.create_publisher(
            Path,
            '/recorded_path',
            1
        )

        # 服务
        self.patrol_control_srv = self.create_service(
            PatrolControl,
            '/patrol_control',
            self.patrol_control_callback
        )

        # 数据库存取统一由 map_manager 服务提供
        self.database_client_group = ReentrantCallbackGroup()
        self.get_current_map_client = self.create_client(
            GetCurrentMap, '/get_current_map_id',
            callback_group=self.database_client_group)
        self.save_path_client = self.create_client(
            PathSave, '/save_path', callback_group=self.database_client_group)
        self.get_path_client = self.create_client(
            PathGet, '/get_path', callback_group=self.database_client_group)
        self.delete_path_client = self.create_client(
            PathDelete, '/delete_path', callback_group=self.database_client_group)

        # Action Client
        self.callback_group = MutuallyExclusiveCallbackGroup()
        self.nav_to_pose_client = ActionClient(
            self,
            NavigateToPose,
            'navigate_to_pose',
            callback_group=self.callback_group
        )
        # FollowPath Action Client: 把录制路径直接交给控制器跟踪
        self.follow_path_client = ActionClient(
            self,
            FollowPath,
            'follow_path',
            callback_group=self.callback_group
        )

        # 定时器发布任务状态
        self.create_timer(1.0, self.publish_status)

        self.get_logger().info('WaypointFollower node started.')

    # ------------------ 状态发布 ------------------
    def publish_status(self):
        with self.status_lock:
            self.task_status_pub.publish(self.task_status)
    def quaternion_from_euler(self,ai, aj, ak):
        """
        欧拉角转四元数（绕 x=roll(ai), y=pitch(aj), z=yaw(ak)）
        输入：ai, aj, ak 单位弧度
        返回：[x, y, z, w]
        """
        ai /= 2.0
        aj /= 2.0
        ak /= 2.0

        ci = math.cos(ai)
        si = math.sin(ai)
        cj = math.cos(aj)
        sj = math.sin(aj)
        ck = math.cos(ak)
        sk = math.sin(ak)

        # 标准公式
        qw = ci * cj * ck + si * sj * sk
        qx = si * cj * ck - ci * sj * sk
        qy = ci * sj * ck + si * cj * sk
        qz = ci * cj * sk - si * sj * ck

        return [qx, qy, qz, qw]
    # ------------------ 方向计算 ------------------
    def calculate_orientation(self, from_pose, to_pose):
        dx = to_pose.position.x - from_pose.position.x
        dy = to_pose.position.y - from_pose.position.y
        yaw = math.atan2(dy, dx)
        q = self.quaternion_from_euler(0, 0, yaw)
        pose_orientation = PoseStamped().pose.orientation
        pose_orientation.x = q[0]
        pose_orientation.y = q[1]
        pose_orientation.z = q[2]
        pose_orientation.w = q[3]
        return pose_orientation

    def _is_valid_quaternion(self,q, eps=1e-6):
        """检查四元数是否合法（是否归一化，是否包含 NaN，是否全 0）"""
        # 检查是否包含 NaN
        if any(math.isnan(v) for v in [q.x, q.y, q.z, q.w]):
            return False

        # 检查是否全 0（一个全 0 四元数不是合法旋转）
        if abs(q.x) < eps and abs(q.y) < eps and abs(q.z) < eps and abs(q.w) < eps:
            return False

        # 检查是否单位长度
        norm = math.sqrt(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w)
        return abs(norm - 1.0) < eps
    # ------------------ 订阅回调 ------------------
    def nav_pose_callback(self, msg: PoseStamped):
        with self.status_lock:
            replace_paused_task = self.task_status.status == self.TASK_SUSPEND
            if self.task_status.status == self.TASK_WORKING:
                self.get_logger().info('Nav task already running')
                return
            # if self._is_valid_quaternion(msg.pose.orientation) == False:
            #     self.get_logger().info('Nav task pose quaternion invaild')
            #     return
            self.task_status.task_type = self.TASK_POINT
            if not replace_paused_task:
                self.task_status.status = self.TASK_WORKING
        # return
        if replace_paused_task:
            self.get_logger().info('Nav task pose updated while paused')
        else:
            self.get_logger().info('Nav task pose received')
        self.current_goal_list = [msg]
        self.current_index = 0
        self.new_goal = True
        if not replace_paused_task:
            self.is_pause = False
            self.send_next_goal()

    def robot_pose_callback(self, msg: PoseStamped):
        self._latest_robot_pose = msg
        if self._is_recording:
            self._record_pose(msg)
        self._update_patrol_progress()

    # ------------------ 路径录制 ------------------
    def _record_pose(self, msg: PoseStamped):
        pose = msg.pose
        if self._last_record_pose is not None:
            dx = pose.position.x - self._last_record_pose.position.x
            dy = pose.position.y - self._last_record_pose.position.y
            if math.hypot(dx, dy) < self._record_interval_m:
                return
        self._last_record_pose = pose
        if msg.header.frame_id:
            self._record_frame_id = msg.header.frame_id
        self._recorded_points.append({
            'position': {
                'x': pose.position.x,
                'y': pose.position.y,
                'z': pose.position.z
            },
            'orientation': {
                'x': pose.orientation.x,
                'y': pose.orientation.y,
                'z': pose.orientation.z,
                'w': pose.orientation.w
            }
        })
        pose_msg = PoseStamped()
        pose_msg.header.frame_id = self._record_frame_id
        pose_msg.header.stamp = msg.header.stamp
        pose_msg.pose = pose
        self._recorded_path_msg.header.frame_id = self._record_frame_id
        self._recorded_path_msg.poses.append(pose_msg)
        self.recorded_path_pub.publish(self._recorded_path_msg)

    def _call_service(self, client, request, service_name, timeout_sec=5.0):
        if not client.wait_for_service(timeout_sec=timeout_sec):
            self.get_logger().error(f'{service_name} is unavailable')
            return None
        future = client.call_async(request)
        deadline = time.monotonic() + timeout_sec
        while not future.done() and time.monotonic() < deadline:
            time.sleep(0.02)
        if not future.done():
            self.get_logger().error(f'{service_name} call timed out')
            return None
        try:
            return future.result()
        except Exception as e:
            self.get_logger().error(f'{service_name} call failed: {e}')
            return None

    def _get_current_map_id(self):
        result = self._call_service(
            self.get_current_map_client,
            GetCurrentMap.Request(),
            '/get_current_map_id')
        if result is not None and result.success:
            return result.map_id
        return None

    def _handle_record_start(self, response):
        if self._is_recording:
            response.success = False
            response.message = 'Path recording already running'
            return response
        self._is_recording = True
        self._recorded_points = []
        self._recorded_path_msg = Path()
        self._last_record_pose = None
        self._record_frame_id = (
            self._latest_robot_pose.header.frame_id
            if self._latest_robot_pose is not None
            and self._latest_robot_pose.header.frame_id else 'map'
        )
        self.get_logger().info(
            f'Path recording started, interval {self._record_interval_m}m'
        )
        response.success = True
        response.message = f'Recording started, interval {self._record_interval_m}m'
        return response

    def _handle_record_stop(self, request, response):
        self._is_recording = False
        if len(self._recorded_points) < 2:
            response.success = False
            response.message = f'Recorded path too short: {len(self._recorded_points)} points'
            return response
        map_id = self._get_current_map_id()
        if map_id is None:
            response.success = False
            response.message = 'Current map not set, cannot save path'
            return response
        save_request = PathSave.Request()
        save_request.map_id = map_id
        save_request.name = (request.path_name or '').strip()
        self._recorded_path_msg.header.frame_id = self._record_frame_id
        self._recorded_path_msg.header.stamp = self.get_clock().now().to_msg()
        save_request.path = self._recorded_path_msg
        result = self._call_service(
            self.save_path_client, save_request, '/save_path')
        if result is None or not result.success:
            response.success = False
            response.message = result.message if result is not None else 'Save path service failed'
            self.get_logger().error(response.message)
            return response
        self.get_logger().info(
            f'Path saved: id={result.id}, name={result.message}, '
            f'{len(self._recorded_points)} points, map_id={map_id}'
        )
        self._set_patrol_path(self._recorded_path_msg)
        # 刚录完机器人停在终点, 返程方向
        self._patrol_direction = -1
        self._patrol_progress = len(self._recorded_path_msg.poses) - 1
        self._last_patrol_task_type = self.TASK_PATH
        response.success = True
        response.message = (
            f'Path saved: id={result.id}, name={result.message}, '
            f'{len(self._recorded_points)} points')
        return response

    def _handle_record_cancel(self, response):
        self._is_recording = False
        count = len(self._recorded_points)
        self._recorded_points = []
        self._recorded_path_msg = Path()
        self._last_record_pose = None
        response.success = True
        response.message = f'Recording cancelled, discarded {count} points'
        return response

    def _pose_distance(self, pose_a, pose_b):
        dx = pose_a.position.x - pose_b.position.x
        dy = pose_a.position.y - pose_b.position.y
        return math.hypot(dx, dy)

    def _select_start_index(self, poses):
        if not poses or self._latest_robot_pose is None:
            return 0

        distances = [
            self._pose_distance(self._latest_robot_pose.pose, pose.pose)
            for pose in poses
        ]
        nearest_index = min(range(len(distances)), key=distances.__getitem__)
        nearest_distance = distances[nearest_index]

        if nearest_distance >= self._restart_skip_distance:
            self.get_logger().info(
                f'Start patrol from nearest waypoint {nearest_index}, distance: {nearest_distance:.3f}'
            )
            return nearest_index

        next_index = (nearest_index + 1) % len(poses)
        self.get_logger().info(
            f'Skip nearby waypoint {nearest_index}, distance: {nearest_distance:.3f}, '
            f'start from {next_index}'
        )
        return next_index

    def navi_path_callback(self, msg: Path):
        with self.status_lock:
            replace_paused_task = self.task_status.status == self.TASK_SUSPEND
            if self.task_status.status == self.TASK_WORKING:
                self.get_logger().info('Nav task already running')
                return
            if len(msg.poses) == 0:
                self.get_logger().info(f'Nav task path received empty')
                return
            # for idx, pose_info in enumerate(msg.poses):
            #     if not self._is_valid_quaternion(pose_info.pose.orientation):
            #         self.get_logger().info(f'Nav task path Invalid quaternion at index {idx}')
            #         return
            self.task_status.task_type = self.TASK_CIRCLE
            if not replace_paused_task:
                self.task_status.status = self.TASK_WORKING

        if replace_paused_task:
            self.get_logger().info(f'Nav task path updated while paused, size: {len(msg.poses)}')
        else:
            self.get_logger().info(f'Nav task path received, size: {len(msg.poses)}')
        # return
        # 计算每段方向
        for i in range(len(msg.poses)):
            next_index = (i + 1) % len(msg.poses)
            msg.poses[i].pose.orientation = self.calculate_orientation(
                msg.poses[i].pose, msg.poses[next_index].pose
            )
        self.current_goal_list = msg.poses
        self.current_index = self._select_start_index(msg.poses)
        self.new_goal = True
        self._patrol_path_poses = None
        self._last_patrol_task_type = self.TASK_CIRCLE
        if not replace_paused_task:
            self.is_pause = False
            self._reset_patrol_counters()
            self.send_next_goal()

    # ------------------ 路径巡逻 ------------------
    def _load_patrol_path(self, name):
        map_id = self._get_current_map_id()
        if map_id is None:
            return None, 'Current map not set'
        get_request = PathGet.Request()
        get_request.map_id = map_id
        get_request.name = name
        result = self._call_service(
            self.get_path_client, get_request, '/get_path')
        if result is None:
            return None, 'Get path service failed'
        if not result.success:
            return None, result.message
        if len(result.path.poses) < 2:
            return None, 'Recorded path invalid'
        return result.path, None

    def _handle_path_delete(self, request, response):
        name = (request.path_name or '').strip()
        if not name:
            response.success = False
            response.message = 'path_name is required'
            return response
        map_id = self._get_current_map_id()
        if map_id is None:
            response.success = False
            response.message = 'Current map not set'
            return response
        delete_request = PathDelete.Request()
        delete_request.map_id = map_id
        delete_request.name = name
        result = self._call_service(
            self.delete_path_client, delete_request, '/delete_path')
        response.success = result is not None and result.success
        response.message = result.message if result is not None else 'Delete path service failed'
        return response

    def _start_path_patrol(self, path_msg, request):
        self.cancel_all_goals()
        self._set_patrol_path(path_msg)
        if not self._patrol_path_is_closed and self._latest_robot_pose is not None:
            # 起始方向取距机器人较近的一端
            start_dist = self._pose_distance(
                self._latest_robot_pose.pose, path_msg.poses[0].pose)
            end_dist = self._pose_distance(
                self._latest_robot_pose.pose, path_msg.poses[-1].pose)
            self._patrol_direction = 1 if start_dist <= end_dist else -1
            self._patrol_progress = (
                0 if self._patrol_direction > 0 else len(path_msg.poses) - 1)
        self.get_logger().info(
            f'Path patrol path: {len(path_msg.poses)} poses, '
            f'closed={self._patrol_path_is_closed}, '
            f'direction={self._patrol_direction}')
        self._last_patrol_task_type = self.TASK_PATH
        self.current_goal_list = []
        self.current_index = 0
        with self.status_lock:
            self._patrol_count_limit = request.patrol_count
            self._patrol_duration_limit = request.patrol_duration
            self.task_status.status = self.TASK_WORKING
            self.task_status.task_type = self.TASK_PATH
        self.is_pause = False
        self._reset_patrol_counters()
        self.new_goal = True
        self._send_path_goal()

    def _handle_path_patrol(self, request, response):
        with self.status_lock:
            status = self.task_status.status
        if status == self.TASK_WORKING:
            response.success = False
            response.message = 'Task already running'
            return response
        name = (request.path_name or '').strip()
        path_msg, err = self._load_patrol_path(name)
        if path_msg is None:
            response.success = False
            response.message = err
            return response
        self._start_path_patrol(path_msg, request)
        response.success = True
        response.message = (
            f'Path patrol started with {len(path_msg.poses)} points, '
            f'count={request.patrol_count}, duration={request.patrol_duration}'
        )
        return response

    # ------------------ 控制服务 ------------------
    def _reset_patrol_counters(self):
        self._patrol_completed_loops = 0
        self._patrol_start_time = self.get_clock().now()
        self._patrol_active = True

    def _stop_patrol_by_limit(self):
        """检查是否到达巡逻次数/时长限制"""
        if not self._patrol_active:
            return False
        # 次数限制
        if (self._patrol_count_limit >= 0 and
                self._patrol_completed_loops >= self._patrol_count_limit):
            self.get_logger().info(
                f'Patrol finished: reached count limit {self._patrol_count_limit}'
            )
            return True
        # 时长限制
        if (self._patrol_duration_limit >= 0.0 and
                self._patrol_start_time is not None):
            elapsed = (self.get_clock().now() - self._patrol_start_time).nanoseconds / 1e9
            if elapsed >= self._patrol_duration_limit:
                self.get_logger().info(
                    f'Patrol finished: reached duration limit '
                    f'{self._patrol_duration_limit:.2f}s (elapsed {elapsed:.2f}s)'
                )
                return True
        return False

    def _finish_patrol(self):
        self._patrol_active = False
        self._patrol_start_time = None
        with self.status_lock:
            self.task_status.status = self.TASK_SUCCESS
            self.task_status.task_type = self.TASK_POINT

    def patrol_control_callback(self, request, response):
        cmd = request.cmd.lower()
        self.get_logger().info(f'PatrolControlCallback: {cmd}')

        supported_cmds = [
            'cancel', 'pause', 'resume',
            'record_start', 'record_stop', 'record_cancel',
            'path_patrol', 'path_delete'
        ]
        if cmd not in supported_cmds:
            response.success = False
            response.message = f'Unsupported command: {request.cmd}'
            return response

        # 路径录制与路径巡逻命令
        if cmd == 'record_start':
            return self._handle_record_start(response)
        if cmd == 'record_stop':
            return self._handle_record_stop(request, response)
        if cmd == 'record_cancel':
            return self._handle_record_cancel(response)
        if cmd == 'path_patrol':
            return self._handle_path_patrol(request, response)
        if cmd == 'path_delete':
            return self._handle_path_delete(request, response)

        with self.status_lock:
            current_status = self.task_status.status

        # 允许 resume 命令在巡逻完成/取消后重新启动 (IDLE 状态下无路径则忽略)
        if cmd == 'resume' and current_status in [self.TASK_SUCCESS, self.TASK_CANCEL]:
            path_task_available = (self._last_patrol_task_type == self.TASK_PATH
                                   and self._patrol_path_poses is not None)
            if not path_task_available and not self.current_goal_list:
                self.get_logger().warn('No patrol path available, cannot restart')
                response.success = False
                response.message = 'No patrol path available'
                return response
            with self.status_lock:
                self._patrol_count_limit = request.patrol_count
                self._patrol_duration_limit = request.patrol_duration
                self.task_status.status = self.TASK_WORKING
                self.task_status.task_type = self.TASK_PATH if path_task_available else self.TASK_CIRCLE
            self.get_logger().info(
                f'Patrol restarted with config: count={self._patrol_count_limit}, '
                f'duration={self._patrol_duration_limit:.2f}s'
            )
            self.is_pause = False
            self._reset_patrol_counters()
            if path_task_available:
                self.new_goal = True
                self._send_path_goal()
            else:
                # 重新选择起始点，避免从当前位置立即成功
                self.current_index = self._select_start_index(self.current_goal_list)
                self.new_goal = True
                self.send_next_goal()
            response.success = True
            return response

        with self.status_lock:
            if self.task_status.status not in [self.TASK_WORKING, self.TASK_SUSPEND]:
                response.success = True
                return response

        if cmd == 'cancel':
            self.new_goal = False
            self.cancel_all_goals()
            with self.status_lock:
                self.task_status.status = self.TASK_CANCEL
            self._patrol_active = False
            self._patrol_start_time = None
            self.is_pause = False
        elif cmd == 'pause':
            with self.status_lock:
                self.task_status.status = self.TASK_SUSPEND
            self.is_pause = True
            self.new_goal = False
            self.cancel_all_goals()
        elif cmd == 'resume':
            with self.status_lock:
                self._patrol_count_limit = request.patrol_count
                self._patrol_duration_limit = request.patrol_duration
                self.task_status.status = self.TASK_WORKING
                task_type = self.task_status.task_type
            self.get_logger().info(
                f'Patrol resume with config: count={self._patrol_count_limit}, '
                f'duration={self._patrol_duration_limit:.2f}s'
            )
            self.is_pause = False
            self.new_goal = True
            if task_type == self.TASK_PATH:
                self._send_path_goal()
            else:
                self.send_next_goal()

        response.success = True
        return response

    # ------------------ Action Client ------------------
    def send_next_goal(self):
        # 等待当前 goal 完成
        if self.is_pause or not self.new_goal or self.current_index >= len(self.current_goal_list):
            return

        if self._goal_handle is not None:
            self.get_logger().warn(f'Goal {self.current_index} still in progress, skipping send_next_goal')
            return

        goal_msg = NavigateToPose.Goal()
        goal_msg.pose = self.current_goal_list[self.current_index]
        self.new_goal = False

        if not self.nav_to_pose_client.wait_for_server(timeout_sec=1.0):
            self.get_logger().warn('navigate_to_pose action server is unavailable, retrying current goal')
            self.new_goal = True
            self._schedule_goal_retry()
            return

        self._send_goal_future = self.nav_to_pose_client.send_goal_async(
            goal_msg,
            feedback_callback=self.feedback_callback
        )
        goal_generation = self._goal_generation
        self._send_goal_future.add_done_callback(
            lambda future: self.goal_response_callback(future, goal_generation)
        )

    def goal_response_callback(self, future, goal_generation):
        goal_handle = future.result()
        if goal_generation != self._goal_generation:
            if goal_handle.accepted:
                goal_handle.cancel_goal_async()
            return

        self._goal_handle = goal_handle
        if not self._goal_handle.accepted:
            self.get_logger().error('Goal rejected')
            self._goal_handle = None
            if self._should_retry_goal():
                self.new_goal = True
                self._schedule_goal_retry()
                return
            with self.status_lock:
                self.task_status.status = self.TASK_FAILED
            return

        self._clear_goal_retry()
        self._get_result_future = self._goal_handle.get_result_async()
        self._get_result_future.add_done_callback(
            lambda future: self.result_callback(future, goal_generation)
        )

    def feedback_callback(self, feedback_msg):
        pass  # 可处理 feedback

    # ------------------ FollowPath 路径跟踪 ------------------
    def _nearest_path_index(self, poses, start=0, end=None):
        """在 poses[start:end] 范围内找距机器人最近的点索引"""
        if not poses or self._latest_robot_pose is None:
            return 0
        end = len(poses) if end is None else min(end, len(poses))
        if start >= end:
            start, end = 0, len(poses)
        distances = [
            self._pose_distance(self._latest_robot_pose.pose, poses[i].pose)
            for i in range(start, end)
        ]
        return start + min(range(len(distances)), key=distances.__getitem__)

    def _copy_pose(self, pose):
        copy_msg = PoseStamped()
        copy_msg.header.frame_id = pose.header.frame_id
        copy_msg.pose.position.x = pose.pose.position.x
        copy_msg.pose.position.y = pose.pose.position.y
        copy_msg.pose.position.z = pose.pose.position.z
        copy_msg.pose.orientation.x = pose.pose.orientation.x
        copy_msg.pose.orientation.y = pose.pose.orientation.y
        copy_msg.pose.orientation.z = pose.pose.orientation.z
        copy_msg.pose.orientation.w = pose.pose.orientation.w
        return copy_msg

    def _apply_path_orientations(self, poses):
        # 按相邻点几何方向重算朝向(反向跟踪时朝向需反转)
        for i in range(len(poses) - 1):
            poses[i].pose.orientation = self.calculate_orientation(
                poses[i].pose, poses[i + 1].pose)
        if len(poses) >= 2:
            poses[-1].pose.orientation = self.calculate_orientation(
                poses[-2].pose, poses[-1].pose)
        return poses

    def _segment_length(self, poses):
        total = 0.0
        for i in range(len(poses) - 1):
            total += self._pose_distance(poses[i].pose, poses[i + 1].pose)
        return total

    # ------------------ 巡逻进度跟踪 ------------------
    def _set_patrol_path(self, path_msg):
        """设置当前巡逻路径, 并重置进度跟踪状态"""
        self._patrol_path_poses = path_msg
        start_pose = path_msg.poses[0].pose.position
        end_pose = path_msg.poses[-1].pose.position
        self._patrol_path_is_closed = math.hypot(
            start_pose.x - end_pose.x, start_pose.y - end_pose.y) <= 0.5
        n = len(path_msg.poses)
        spacing = (self._segment_length(path_msg.poses) / max(n - 1, 1)
                   if n >= 2 else self._record_interval_m)
        if spacing > 1e-3:
            self._patrol_index_window = max(
                1, int(self._patrol_search_window_m / spacing))
        else:
            self._patrol_index_window = max(1, n // 4)
        self._patrol_progress = 0
        self._patrol_direction = 1

    def _path_forward_indices(self, start_idx, direction):
        """从 start_idx 沿 direction 返回原始路径索引序列(含起点)"""
        n = len(self._patrol_path_poses.poses)
        if n == 0:
            return []
        if self._patrol_path_is_closed:
            return [(start_idx + direction * i) % n for i in range(n)]
        if direction > 0:
            return list(range(start_idx, n))
        return list(range(start_idx, -1, -1))

    def _update_patrol_progress(self):
        """在进度附近窗口内更新开路径进度索引.
        路径自相交时不能全局找最近点, 否则进度会跳到相交的另一分支;
        另一分支在索引上很远, 不会落进局部窗口, 因此按进度连续性跟踪是可靠的."""
        path = self._patrol_path_poses
        if (path is None or self._latest_robot_pose is None
                or self._patrol_path_is_closed or len(path.poses) < 2):
            return
        n = len(path.poses)
        window = max(1, min(self._patrol_index_window, n - 1))
        lo = max(0, self._patrol_progress - window)
        hi = min(n, self._patrol_progress + window + 1)
        robot_pose = self._latest_robot_pose.pose
        best_idx = self._patrol_progress
        best_distance = None
        for i in range(lo, hi):
            d = self._pose_distance(robot_pose, path.poses[i].pose)
            if best_distance is None or d < best_distance:
                best_distance = d
                best_idx = i
        # 仅在匹配足够近时推进, 避免噪声把进度带偏
        if best_distance is not None and best_distance <= self._patrol_search_window_m:
            self._patrol_progress = best_idx

    def _open_path_forward_indices(self):
        """以已跟踪的进度为锚点, 沿当前行进方向返回原始路径索引序列.
        直接信任进度而不再全局重搜, 从根本避免自交处跳分支."""
        src = self._patrol_path_poses.poses
        n = len(src)
        if n < 2 or self._latest_robot_pose is None:
            return None
        robot_pose = self._latest_robot_pose.pose
        anchor = max(0, min(self._patrol_progress, n - 1))
        anchor_distance = self._pose_distance(robot_pose, src[anchor].pose)
        if anchor_distance > self._patrol_search_window_m:
            # 进度丢失(机器人可能被搬动), 退回全局最近点重新锚定
            anchor = self._nearest_path_index(src)
            self._patrol_progress = anchor
            self.get_logger().warn(
                f'Patrol progress lost (anchor {anchor_distance:.2f}m), '
                f're-anchor at nearest path point {anchor}'
            )
        return self._path_forward_indices(anchor, self._patrol_direction)

    def _build_follow_path(self):
        """按机器人当前位置裁剪出实际下发的跟踪路径.
        闭环: 从最近点起绕行, 终点沿环路回退一段安全距离;
        开路径: 前方剩余过短(如刚录完停在终点)则反向跟踪, 形成往返巡逻."""
        src = self._patrol_path_poses.poses
        n = len(src)
        if n < 2 or self._latest_robot_pose is None:
            return self._patrol_path_poses

        if self._patrol_path_is_closed:
            k = self._nearest_path_index(src)
            back = 0.0
            goal_idx = (k - 1) % n
            for step in range(1, n):
                idx = (k - step) % n
                back += self._pose_distance(src[(idx + 1) % n].pose, src[idx].pose)
                goal_idx = idx
                if (back >= self._path_goal_clearance_m and
                        self._pose_distance(
                            self._latest_robot_pose.pose, src[idx].pose) >= 0.2):
                    break
                if step * 2 >= n:
                    break
            follow = []
            idx = k
            while True:
                follow.append(src[idx])
                if idx == goal_idx:
                    break
                idx = (idx + 1) % n
        else:
            follow_indices = self._open_path_forward_indices()
            if follow_indices is None:
                return self._patrol_path_poses
            follow = [src[i] for i in follow_indices]
            remaining = self._segment_length(follow)
            if remaining < self._path_goal_clearance_m:
                # 当前方向剩余过短, 调头反向跟踪, 形成完整往返
                self._patrol_direction = -self._patrol_direction
                follow_indices = self._open_path_forward_indices()
                follow = [src[i] for i in follow_indices]
                remaining = self._segment_length(follow)
                self.get_logger().info(
                    f'Open path end reached, reverse direction '
                    f'(remaining {remaining:.2f}m)')
            if self._patrol_direction < 0:
                # 反向跟踪: 用副本重算朝向, 避免污染原始录制路径的朝向
                follow = self._apply_path_orientations(
                    [self._copy_pose(p) for p in follow])

        if len(follow) < 2 or self._segment_length(follow) < 0.15:
            self.get_logger().warn(
                f'Follow path too short: {len(follow)} poses, '
                f'{self._segment_length(follow):.3f}m')
            return None

        path_msg = Path()
        path_msg.header.frame_id = self._patrol_path_poses.header.frame_id
        stamp = self.get_clock().now().to_msg()
        path_msg.header.stamp = stamp
        path_msg.poses = [self._copy_pose(pose) for pose in follow]
        for pose in path_msg.poses:
            pose.header.frame_id = pose.header.frame_id or path_msg.header.frame_id
            pose.header.stamp = stamp
        return path_msg

    def _send_path_approach_goal(self, target_pose, distance):
        if self._goal_handle is not None:
            return

        goal_msg = NavigateToPose.Goal()
        goal_msg.pose = self._copy_pose(target_pose)
        goal_msg.pose.header.frame_id = (
            goal_msg.pose.header.frame_id
            or self._patrol_path_poses.header.frame_id
        )
        goal_msg.pose.header.stamp = self.get_clock().now().to_msg()
        self.new_goal = False

        if not self.nav_to_pose_client.wait_for_server(timeout_sec=1.0):
            self.get_logger().warn(
                'navigate_to_pose action server is unavailable, retrying path approach'
            )
            self.new_goal = True
            self._schedule_goal_retry()
            return

        self.get_logger().info(
            f'Path is {distance:.2f}m away, navigating to its nearest point first'
        )
        send_future = self.nav_to_pose_client.send_goal_async(goal_msg)
        goal_generation = self._goal_generation
        send_future.add_done_callback(
            lambda future: self._path_approach_response_callback(
                future, goal_generation)
        )

    def _path_approach_response_callback(self, future, goal_generation):
        goal_handle = future.result()
        if goal_generation != self._goal_generation:
            if goal_handle.accepted:
                goal_handle.cancel_goal_async()
            return

        self._goal_handle = goal_handle
        if not goal_handle.accepted:
            self.get_logger().error('Path approach goal rejected')
            self._goal_handle = None
            if self._should_retry_goal():
                self.new_goal = True
                self._schedule_goal_retry()
                return
            with self.status_lock:
                self.task_status.status = self.TASK_FAILED
            return

        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(
            lambda future: self._path_approach_result_callback(
                future, goal_generation)
        )

    def _path_approach_result_callback(self, future, goal_generation):
        if goal_generation != self._goal_generation:
            return

        goal_status = future.result().status
        self._goal_handle = None
        if self.is_pause:
            return

        if goal_status == GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().info('Reached recorded path, starting path tracking')
            self._clear_goal_retry()
            self.new_goal = True
            self._send_path_goal()
        elif goal_status == GoalStatus.STATUS_ABORTED:
            self.get_logger().warn('Failed to navigate to recorded path')
            if self._should_retry_goal():
                self.new_goal = True
                self._schedule_goal_retry()
                return
            with self.status_lock:
                self.task_status.status = self.TASK_FAILED
        elif goal_status == GoalStatus.STATUS_CANCELED:
            with self.status_lock:
                self.task_status.status = self.TASK_CANCEL
        else:
            self.get_logger().warn(
                f'Unknown path approach goal status: {goal_status}'
            )
            with self.status_lock:
                self.task_status.status = self.TASK_FAILED

    def _send_path_goal(self):
        if self.is_pause or not self.new_goal or self._patrol_path_poses is None:
            return

        if self._path_goal_handle is not None:
            self.get_logger().warn('Path goal still in progress, skipping send_path_goal')
            return

        if self._goal_handle is not None:
            self.get_logger().warn('Path approach goal still in progress, skipping send_path_goal')
            return

        # 录制路径按当前位置裁剪后交给控制器, 控制器(MPPI)自行从最近点跟踪并绕障
        path_msg = self._build_follow_path()
        if path_msg is None:
            self.get_logger().warn('No followable path segment left, finish path patrol')
            self._finish_patrol()
            return
        start_distance = self._pose_distance(
            self._latest_robot_pose.pose, path_msg.poses[0].pose
        ) if self._latest_robot_pose is not None else 0.0
        if start_distance > self._path_join_distance_m:
            self._send_path_approach_goal(path_msg.poses[0], start_distance)
            return
        goal_msg = FollowPath.Goal()
        goal_msg.path = path_msg
        self.new_goal = False

        if not self.follow_path_client.wait_for_server(timeout_sec=1.0):
            self.get_logger().warn('follow_path action server is unavailable, retrying path goal')
            self.new_goal = True
            self._schedule_goal_retry()
            return

        send_future = self.follow_path_client.send_goal_async(goal_msg)
        goal_generation = self._path_goal_generation
        send_future.add_done_callback(
            lambda future: self._path_goal_response_callback(future, goal_generation)
        )

    def _path_goal_response_callback(self, future, goal_generation):
        goal_handle = future.result()
        if goal_generation != self._path_goal_generation:
            if goal_handle.accepted:
                goal_handle.cancel_goal_async()
            return

        self._path_goal_handle = goal_handle
        if not self._path_goal_handle.accepted:
            self.get_logger().error('Path goal rejected')
            self._path_goal_handle = None
            if self._should_retry_goal():
                self.new_goal = True
                self._schedule_goal_retry()
                return
            with self.status_lock:
                self.task_status.status = self.TASK_FAILED
            return

        result_future = self._path_goal_handle.get_result_async()
        result_future.add_done_callback(
            lambda future: self._path_result_callback(future, goal_generation)
        )

    def _path_result_callback(self, future, goal_generation):
        if goal_generation != self._path_goal_generation:
            return

        goal_status = future.result().status
        self.get_logger().info(f'Path goal status: {goal_status}')

        self._path_goal_handle = None
        if self.is_pause:
            return

        if goal_status == GoalStatus.STATUS_SUCCEEDED:
            self._clear_goal_retry()
            self._patrol_completed_loops += 1
            self.get_logger().info(
                f'Path patrol loop completed: {self._patrol_completed_loops}/'
                f'{self._patrol_count_limit if self._patrol_count_limit >= 0 else "inf"}'
            )
            # 闭环绕圈巡逻, 开路径往返巡逻(方向由 _build_follow_path 按当前位置决定)
            if self._stop_patrol_by_limit():
                self._finish_patrol()
                return
            self.new_goal = True
            self._send_path_goal()
        elif goal_status == GoalStatus.STATUS_ABORTED:
            # 路径被障碍物长时间阻挡等导致控制器中止, 重试等待环境恢复
            self.get_logger().warn('Path goal aborted, controller could not track path')
            if self._should_retry_goal():
                self.new_goal = True
                self._schedule_goal_retry()
                return
            with self.status_lock:
                self.task_status.status = self.TASK_FAILED
        elif goal_status == GoalStatus.STATUS_CANCELED:
            with self.status_lock:
                self.task_status.status = self.TASK_CANCEL
            self.get_logger().info('Path goal canceled')
        else:
            self.get_logger().warn(f'Unknown path goal status: {goal_status}')
            with self.status_lock:
                self.task_status.status = self.TASK_FAILED

    def __CirclePathPoint(self):
        if self.current_index >= len(self.current_goal_list) - 1:
            self.current_index = 0
            self._patrol_completed_loops += 1
            self.get_logger().info(
                f'Patrol loop completed: {self._patrol_completed_loops}/'
                f'{self._patrol_count_limit if self._patrol_count_limit >= 0 else "inf"}'
            )
            if self._stop_patrol_by_limit():
                self._finish_patrol()
                return
            self.new_goal = True
            self.send_next_goal()
        else:
            self.current_index += 1
            self.new_goal = True
            self.send_next_goal()

    def result_callback(self, future, goal_generation):
        if goal_generation != self._goal_generation:
            return

        result = future.result()
        goal_status = result.status
        self.get_logger().info(f'Goal {self.current_index} status: {goal_status}')

        # 当前 goal 已完成，清空 handle
        self._goal_handle = None
        if self.is_pause == True:
            return

        with self.status_lock:
            task_type = self.task_status.task_type

        if goal_status == GoalStatus.STATUS_ABORTED:
            if task_type == self.TASK_CIRCLE:
                self.get_logger().warn(f'Navigation circle to goal {self.current_index} failed')
                self.__CirclePathPoint()
            else:
                with self.status_lock:
                    self.task_status.status = self.TASK_FAILED
                self.get_logger().warn(f'Navigation point to goal {self.current_index} failed')
        elif goal_status == GoalStatus.STATUS_CANCELED:
            with self.status_lock:
                self.task_status.status = self.TASK_CANCEL
            self.get_logger().info(f'Navigation to goal {self.current_index} canceled')
        elif goal_status == GoalStatus.STATUS_SUCCEEDED:
            self._clear_goal_retry()
            if task_type == self.TASK_POINT:
                with self.status_lock:
                    self.task_status.status = self.TASK_SUCCESS
                self.get_logger().info('Completed all nav pose actions')
            else:
                self.__CirclePathPoint()
        else:
            if task_type == self.TASK_CIRCLE:
                self.get_logger().warn(f'Unknown circle goal status {goal_status} failed')
                self.__CirclePathPoint()
            else:
                with self.status_lock:
                    self.task_status.status = self.TASK_FAILED
                self.get_logger().warn(f'Unknown goal status: {goal_status}')

    def _clear_goal_retry(self):
        self._retry_count = 0
        if self._retry_timer is not None:
            self._retry_timer.cancel()
            self._retry_timer = None

    def _should_retry_goal(self):
        with self.status_lock:
            if self.task_status.status not in [self.TASK_WORKING, self.TASK_SUSPEND]:
                return False

        return self._retry_count < self._max_retry_count

    def _schedule_goal_retry(self):
        if self._retry_timer is not None:
            return

        if not self._should_retry_goal():
            self.get_logger().error('Goal retry limit reached')
            with self.status_lock:
                self.task_status.status = self.TASK_FAILED
            return

        self._retry_count += 1
        self.get_logger().warn(
            f'Retrying goal {self.current_index} in {self._retry_delay_sec:.1f}s '
            f'({self._retry_count}/{self._max_retry_count})'
        )
        self._retry_timer = self.create_timer(self._retry_delay_sec, self._retry_current_goal)

    def _retry_current_goal(self):
        if self._retry_timer is not None:
            self._retry_timer.cancel()
            self._retry_timer = None

        if self.is_pause:
            return

        with self.status_lock:
            if self.task_status.status != self.TASK_WORKING:
                return
            task_type = self.task_status.task_type

        self.new_goal = True
        if task_type == self.TASK_PATH:
            self._send_path_goal()
        else:
            self.send_next_goal()


    # ------------------ 取消目标 ------------------
    def cancel_all_goals(self):
        self._clear_goal_retry()
        goal_handle = self._goal_handle
        self._goal_generation += 1
        self._goal_handle = None
        if goal_handle is not None and goal_handle.accepted:
            cancel_future = goal_handle.cancel_goal_async()
            cancel_future.add_done_callback(lambda f: self.get_logger().info('Cancelled current goal'))
            self.get_logger().info('Cancelling current goal...')

        path_goal_handle = self._path_goal_handle
        self._path_goal_generation += 1
        self._path_goal_handle = None
        if path_goal_handle is not None and path_goal_handle.accepted:
            cancel_future = path_goal_handle.cancel_goal_async()
            cancel_future.add_done_callback(lambda f: self.get_logger().info('Cancelled current path goal'))
            self.get_logger().info('Cancelling current path goal...')

def main(args=None):
    rclpy.init(args=args)
    node = WaypointFollower()
    executor = MultiThreadedExecutor()
    executor.add_node(node)

    try:
        while rclpy.ok():
            executor.spin_once(timeout_sec=0.1)
    except KeyboardInterrupt:
        executor.shutdown()
        node.get_logger().info("KeyboardInterrupt received, shutting down...")
        node.destroy_node()
    except ExternalShutdownException:
        # 外部(进程组/launch)已触发 shutdown，属正常退出
        executor.shutdown()
        node.destroy_node()

if __name__ == "__main__":
    main()
