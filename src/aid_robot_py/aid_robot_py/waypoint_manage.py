import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from aid_robot_msgs.srv import PatrolControl
from aid_robot_msgs.msg import AidTaskStatus
from nav2_msgs.action import NavigateToPose
from action_msgs.msg import GoalStatus
from threading import Lock
import math


class WaypointFollower(Node):

    TASK_IDLE = 0
    TASK_WORKING = 1
    TASK_SUCCESS = 2
    TASK_FAILED = 3
    TASK_SUSPEND = 4
    TASK_CANCEL = 5

    TASK_POINT = 0
    TASK_CIRCLE = 1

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

        # 服务
        self.patrol_control_srv = self.create_service(
            PatrolControl,
            '/patrol_control',
            self.patrol_control_callback
        )

        # Action Client
        self.callback_group = MutuallyExclusiveCallbackGroup()
        self.nav_to_pose_client = ActionClient(
            self,
            NavigateToPose,
            'navigate_to_pose',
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
        if not replace_paused_task:
            self.is_pause = False
            self._reset_patrol_counters()
            self.send_next_goal()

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

        if cmd not in ['cancel', 'pause', 'resume']:
            response.success = False
            response.message = f'Unsupported command: {request.cmd}'
            return response

        with self.status_lock:
            current_status = self.task_status.status

        # 允许 resume 命令在巡逻完成/取消后重新启动 (IDLE 状态下无路径则忽略)
        if cmd == 'resume' and current_status in [self.TASK_SUCCESS, self.TASK_CANCEL]:
            if not self.current_goal_list:
                self.get_logger().warn('No patrol path available, cannot restart')
                response.success = False
                response.message = 'No patrol path available'
                return response
            with self.status_lock:
                self._patrol_count_limit = request.patrol_count
                self._patrol_duration_limit = request.patrol_duration
                self.task_status.status = self.TASK_WORKING
                self.task_status.task_type = self.TASK_CIRCLE  # 恢复为巡逻模式
            self.get_logger().info(
                f'Patrol restarted with config: count={self._patrol_count_limit}, '
                f'duration={self._patrol_duration_limit:.2f}s'
            )
            self.is_pause = False
            # 重新选择起始点，避免从当前位置立即成功
            self.current_index = self._select_start_index(self.current_goal_list)
            self.new_goal = True
            self._reset_patrol_counters()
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
            self.get_logger().info(
                f'Patrol resume with config: count={self._patrol_count_limit}, '
                f'duration={self._patrol_duration_limit:.2f}s'
            )
            self.is_pause = False
            self.new_goal = True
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

        self.new_goal = True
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
        # with self.status_lock:
        #     self.task_status.status = self.TASK_CANCEL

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

if __name__ == "__main__":
    main()
