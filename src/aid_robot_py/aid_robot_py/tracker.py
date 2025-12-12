#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import json
import math
import os
import time
from threading import Thread

import cv2
import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.duration import Duration
from rclpy.node import Node
from tf2_ros import Buffer, TransformListener

from aid_robot_msgs.srv import AICmd

from .pose_processor import yolo_pose


def yaw_from_quat(q):
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    )


class BodyTracker(Node):
    def __init__(self):
        super().__init__("body_tracker")
        # self.declare_parameter("device_index", 4)
        # self.device_index = int(self.get_parameter("device_index").value)
        self.device_index = '/dev/video_header'
        self.declare_parameter("fps", 24.0)
        self.fps = float(self.get_parameter("fps").value)
        self.declare_parameter("debug_mode", False)
        self.debug_mode = bool(self.get_parameter("debug_mode").value)
        # 中心区域左右边界（像素，基于你640宽、原来使用的 230/410）
        self.declare_parameter("center_band_left_px", 230)
        self.declare_parameter("center_band_right_px", 410)
        self.center_band_left_px = int(self.get_parameter("center_band_left_px").value)
        self.center_band_right_px = int(
            self.get_parameter("center_band_right_px").value
        )
        # 左/右前方的固定偏角（度），用于离散到“前/斜前”
        self.declare_parameter("side_yaw_deg", 20.0)
        self.side_yaw_deg = float(self.get_parameter("side_yaw_deg").value)
        # 停止阈值（米）：接近目标/障碍时保持的最小距离
        self.declare_parameter("target_stop_distance", 0.7)
        self.declare_parameter("obstacle_stop_distance", 0.5)
        self.target_stop_distance = float(
            self.get_parameter("target_stop_distance").value
        )
        self.obstacle_stop_distance = float(
            self.get_parameter("obstacle_stop_distance").value
        )
        # 目标点参考坐标系（通常 'base_link' 或 'camera_link'）
        self.declare_parameter("target_frame", "base_link")
        self.target_frame = str(self.get_parameter("target_frame").value)
        # PoseStamped 发布器（按你的要求的话题名）
        # self.nav_pose_pub = self.create_publisher(PoseStamped, "/nav_to_pose", 10)

        # 旋转控制参数（不在中心时用 cmd_vel 原地转向）
        self.declare_parameter("turn_kp", 1.5)  # 像素误差归一化后的比例增益
        self.declare_parameter("turn_speed_max", 0.8)  # 最大角速度 rad/s
        self.turn_kp = float(self.get_parameter("turn_kp").value)
        self.turn_speed_max = float(self.get_parameter("turn_speed_max").value)
        # 跟随直行速度与加速度限幅，避免“走停”抖动
        self.declare_parameter("follow_linear_speed", 0.35)  # m/s
        self.declare_parameter("follow_accel", 1.0)  # m/s^2
        self.follow_linear_speed = float(
            self.get_parameter("follow_linear_speed").value
        )
        self.follow_accel = float(self.get_parameter("follow_accel").value)
        # 丢失目标时搜索策略
        self.declare_parameter("search_spin_speed", 0.5)  # rad/s
        self.declare_parameter("search_full_rotation", True)
        self.search_spin_speed = float(self.get_parameter("search_spin_speed").value)
        self.search_full_rotation = bool(
            self.get_parameter("search_full_rotation").value
        )

        # costmap 相关参数（OccupancyGrid）
        self.declare_parameter("costmap_topic", "/local_costmap/costmap")
        self.costmap_topic = str(self.get_parameter("costmap_topic").value)
        self.declare_parameter("corridor_width", 0.30)  # 走廊宽度 m
        self.declare_parameter("unknown_is_blocking", False)
        self.declare_parameter("occ_lethal_threshold", 100)  # 认为 >= 该值为障碍
        self.corridor_width = float(self.get_parameter("corridor_width").value)
        self.unknown_is_blocking = bool(self.get_parameter("unknown_is_blocking").value)
        self.occ_lethal_threshold = int(
            self.get_parameter("occ_lethal_threshold").value
        )

        self.callback_group = MutuallyExclusiveCallbackGroup()
        self.nav_to_pose_client = ActionClient(
            self, NavigateToPose, "navigate_to_pose", callback_group=self.callback_group
        )
        self._nav_server_ready = False
        # 运动与搜索状态
        self._current_vx = 0.0
        self._last_loop_time = None
        self._searching = False
        self._search_accum_angle = 0.0

        # cmd_vel 发布器（用于转向/紧急停）
        self.control_publisher = self.create_publisher(Twist, "/cmd_vel", 1)

        # costmap 订阅 + TF
        self.costmap_meta = None  # (frame_id, res, W, H, ox, oy, oyaw)
        self.costmap_data = None  # np.ndarray[int]
        self.create_subscription(OccupancyGrid, self.costmap_topic, self.cb_costmap, 10)
        self.tfbuf = Buffer()
        self.tfl = TransformListener(self.tfbuf, self)

        # 防止频繁下发目标（冷却时间）——当前逻辑使用 cmd_vel 跟随，仅保留参数占位
        self.declare_parameter("goal_cooldown", 0.0)
        self._last_goal_ts = 0.0
        self._goal_cooldown = float(self.get_parameter("goal_cooldown").value)

        self._worker_thread = None

        self.create_service(AICmd, "cam_stop", self.cam_stop)
        self.create_service(AICmd, "cam_start", self.cam_start)
        # 启动开关
        self.cam_on_flag = False

        self.img_w = 640
        model_dir = get_package_share_directory("aid_robot_py")
        model_path = os.path.join(model_dir, "11s-poseint8.bin")
        self.tracker = yolo_pose(
            model_path=model_path,
            width=self.img_w,
            height=self.img_w,
            conf_threshold=0.25,
            iou_threshold=0.45,
            show_time=True,  # 只有在开启调试打印时才计算耗时
        )

        self.cap = cv2.VideoCapture(self.device_index)
        if not self.cap.isOpened():
            self.get_logger().error(
                f"Failed to open camera {self.device_index}"
            )
        else:
            self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.img_w)
            # 缩小缓冲区，减少延迟
            self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
            ret, frame = self.cap.read()
            if not ret or frame is None:
                self.get_logger().warn("Failed to read first frame from camera")
                self.frame_h = 400  # fallback
            else:
                self.frame_h = frame.shape[0]
            self.video_writer = None
            if self.debug_mode:
                fourcc = cv2.VideoWriter_fourcc(*"mp4v")
                from datetime import datetime

                out_path = rf"/home/aidlux/{datetime.now()}.mp4"
                # 录制 fps 取相机实际 fps（若不可用则用配置值），避免回放过快
                out_fps = float(self.cap.get(cv2.CAP_PROP_FPS))
                if out_fps <= 1.0:
                    out_fps = self.fps
                self.video_writer = cv2.VideoWriter(
                    out_path, fourcc, out_fps, (self.img_w, self.frame_h)
                )
                if not self.video_writer.isOpened():
                    self.get_logger().warn(f"Failed to open VideoWriter for {out_path}")

            self.get_logger().info(
                f"Camera {self.device_index} opened, "
                f"size=({self.img_w}x{self.frame_h}), fps={self.fps}"
            )

    def run(self):
        try:
            rclpy.spin(self)
        except KeyboardInterrupt:
            pass
        finally:
            rclpy.shutdown()

    def cam_stop(self, request, response):
        # todo: 停止算法
        self.cam_on_flag = False
        # 停止运动
        self.publish_cmd(0.0, 0.0)

        response.success = True
        response.message = ""
        return response

    def cam_start(self, request, response):
        self.cam_on_flag = True
        if self._worker_thread is None or not self._worker_thread.is_alive():
            self._worker_thread = Thread(target=self.process_frame, daemon=True)
            self._worker_thread.start()
        response.success = True
        response.message = json.dumps(
            {"w": self.img_w, "h": getattr(self, "frame_h", 400)}
        )
        return response

    def cb_costmap(self, msg: OccupancyGrid):
        oyaw = yaw_from_quat(msg.info.origin.orientation)
        self.costmap_meta = (
            msg.header.frame_id,
            float(msg.info.resolution),
            int(msg.info.width),
            int(msg.info.height),
            float(msg.info.origin.position.x),
            float(msg.info.origin.position.y),
            float(oyaw),
        )
        # 保存成 numpy 便于索引
        self.costmap_data = np.array(msg.data, dtype=np.int16)

    def world_to_map(self, x, y):
        if self.costmap_meta is None:
            return False, 0, 0
        _, res, W, H, ox, oy, oyaw = self.costmap_meta
        dx, dy = x - ox, y - oy
        c, s = math.cos(-oyaw), math.sin(-oyaw)
        mx_f = (c * dx - s * dy) / res
        my_f = (s * dx + c * dy) / res
        mx, my = int(math.floor(mx_f)), int(math.floor(my_f))
        return (0 <= mx < W) and (0 <= my < H), mx, my

    def cell_blocked(self, mx, my):
        if self.costmap_meta is None or self.costmap_data is None:
            return True
        _, _, W, H, _, _, _ = self.costmap_meta
        idx = my * W + mx
        if idx < 0 or idx >= self.costmap_data.size:
            return True
        v = int(self.costmap_data[idx])
        if v == -1:
            return self.unknown_is_blocking
        return v >= self.occ_lethal_threshold

    def wait_nav_server_once(self) -> bool:
        """确保 Nav2 action server 就绪，仅等待一次，避免在处理帧时阻塞。"""
        if self._nav_server_ready:
            return True
        ready = self.nav_to_pose_client.wait_for_server(timeout_sec=2.0)
        if not ready:
            self.get_logger().warn("navigate_to_pose action server not ready")
        self._nav_server_ready = ready
        return ready

    def corridor_clear_ahead(self, now_msg, length_m: float, width_m: float) -> bool:
        """检查 base_link 前方 [0,length]×[-width/2,width/2] 是否无障碍"""
        if self.costmap_meta is None or self.costmap_data is None:
            return False
        cm_frame = self.costmap_meta[0]
        try:
            tf = self.tfbuf.lookup_transform(
                target_frame=cm_frame,
                source_frame=self.target_frame,  # base_link
                time=now_msg,
                timeout=Duration(seconds=0.1),
            )
        except Exception as e:
            self.get_logger().warn(f"No TF {cm_frame}<-{self.target_frame}: {e}")
            return False

        x0 = tf.transform.translation.x
        y0 = tf.transform.translation.y
        yaw = yaw_from_quat(tf.transform.rotation)

        res = self.costmap_meta[1]
        step = max(res, 0.05)
        xs = np.arange(0.0, length_m + step, step)
        ys = np.arange(-width_m / 2.0, width_m / 2.0 + step, step)

        c, s = math.cos(yaw), math.sin(yaw)
        for xf in xs:
            for yf in ys:
                wx = x0 + c * xf - s * yf
                wy = y0 + s * xf + c * yf
                inb, mx, my = self.world_to_map(wx, wy)
                if not inb or self.cell_blocked(mx, my):
                    return False
        return True

    #
    def publish_cmd(self, vx, wz):
        msg = Twist()
        msg.linear.x = float(vx)
        msg.angular.z = float(wz)
        self.control_publisher.publish(msg)

    def publish_cmd_smooth(self, desired_vx, desired_wz, dt):
        """按加速度限幅平滑线速度，减少走停抖动。"""
        max_delta = self.follow_accel * dt
        delta = desired_vx - self._current_vx
        if abs(delta) > max_delta:
            desired_vx = self._current_vx + math.copysign(max_delta, delta)
        self._current_vx = desired_vx
        self.publish_cmd(desired_vx, desired_wz)

    def write_debug(
        self,
        frame,
        left_px: int,
        right_px: int,
        status_text: str,
        box=None,
        center=None,
        text_color=(0, 255, 0),
    ):
        """Debug 打印与视频落盘：统一绘制中心带、目标框、中心点和状态文字。"""
        if not self.debug_mode or self.video_writer is None:
            return
        debug_frame = frame.copy()
        band_color = (0, 215, 255)  # gold
        cv2.rectangle(
            debug_frame,
            (left_px, 0),
            (right_px, debug_frame.shape[0] - 1),
            band_color,
            2,
        )
        if box is not None:
            cv2.rectangle(debug_frame, box[0], box[1], (0, 255, 0), 2)
        if center is not None:
            cv2.circle(debug_frame, center, 5, band_color, -1)
        if box is not None:
            anchor = (box[0][0], max(0, box[0][1] - 10))
        else:
            anchor = (20, 40)
        cv2.putText(
            debug_frame,
            status_text,
            anchor,
            cv2.FONT_HERSHEY_SIMPLEX,
            0.6,
            text_color,
            2,
        )
        self.video_writer.write(debug_frame)

    def process_frame(self):
        """主循环：读帧 -> 检测 -> 转向/避障 -> 下发目标。"""
        # 读取可配置的停止距离，便于动态调整接近目标/障碍的阈值
        target_d = float(self.target_stop_distance)
        stop_d = float(self.obstacle_stop_distance)
        # 尝试一次性等待导航服务，避免在每帧阻塞
        self.wait_nav_server_once()
        side_yaw_rad = math.radians(self.side_yaw_deg)
        left_px = self.center_band_left_px
        right_px = self.center_band_right_px
        while self.cam_on_flag and self.cap is not None and self.cap.isOpened():
            now_ts = time.time()
            dt = (
                0.0
                if self._last_loop_time is None
                else max(0.0, now_ts - self._last_loop_time)
            )
            self._last_loop_time = now_ts
            ok, frame = self.cap.read()
            if not ok or frame is None:
                continue
            frame = cv2.flip(frame, 0)
            self.tracker.reset_tracker(self.fps)
            res_dict = self.tracker.process_frame_and_track(frame)

            # 未检测到目标对象，直接停住
            if res_dict is None:
                self._searching = True
                spin_wz = self.search_spin_speed if self.search_full_rotation else 0.0
                if (
                    self.search_full_rotation
                    and self._search_accum_angle >= 2.0 * math.pi
                ):
                    spin_wz = 0.0
                self._search_accum_angle += abs(spin_wz) * dt
                self.publish_cmd_smooth(0.0, spin_wz, dt)
                self.write_debug(
                    frame, left_px, right_px, "NO TARGET", text_color=(0, 0, 255)
                )
                continue
            self._searching = False
            self._search_accum_angle = 0.0

            x1, y1 = res_dict["x1"], res_dict["y1"]
            x2, y2 = res_dict["x2"], res_dict["y2"]

            cx = 0.5 * (float(x1) + float(x2))  # 计算框中心点 x 坐标
            cx = float(np.clip(cx, 0, self.img_w - 1))  # 保护边界数据
            # 判断是否落在中心区域
            in_center = (cx > left_px) and (cx < right_px)
            cx_int = int(cx)
            cy_int = int(0.5 * (float(y1) + float(y2)))
            box_pts = ((x1, y1), (x2, y2))

            # 不在中心区域：原地转向
            if not in_center:
                # 左右误差：-1..1（左负右正）
                err = (cx - (self.img_w / 2.0)) / (self.img_w / 2.0)
                wz = self.turn_kp * err
                wz = max(-self.turn_speed_max, min(self.turn_speed_max, wz))
                self.publish_cmd_smooth(0.0, wz, dt)  # 转向，不走
                # 不下发导航目标，进入下一帧
                self.write_debug(
                    frame,
                    left_px,
                    right_px,
                    "TURNING",
                    box=box_pts,
                    center=(cx_int, cy_int),
                    text_color=(0, 255, 255),
                )
                continue

            # 在中心区域：先做前方走廊检测（防撞）
            now_msg = self.get_clock().now().to_msg()
            safe = self.corridor_clear_ahead(
                now_msg, length_m=stop_d, width_m=self.corridor_width
            )
            if not safe:
                # 前方有障碍，立刻停住
                self.publish_cmd_smooth(0.0, 0.0, dt)
                self.write_debug(
                    frame,
                    left_px,
                    right_px,
                    "OBSTACLE",
                    box=box_pts,
                    center=(cx_int, cy_int),
                    text_color=(0, 0, 255),
                )
                continue

            # 根据中心带决定偏角（离散为三档：前/左前/右前）
            if cx <= left_px:
                yaw_rad = +side_yaw_rad  # 左前（y>0）
            elif cx >= right_px:
                yaw_rad = -side_yaw_rad  # 右前（y<0）
            else:
                yaw_rad = 0.0  # 正前

            # 在 base_link 下的目标点（x前、y左、z上）
            target_x = target_d * math.cos(yaw_rad)
            target_y = target_d * math.sin(yaw_rad)

            # 四元数（仅绕Z轴偏航）
            qz = math.sin(yaw_rad * 0.5)
            qw = math.cos(yaw_rad * 0.5)
            # 组装 PoseStamped
            pose = PoseStamped()
            pose.header.stamp = now_msg
            pose.header.frame_id = self.target_frame
            pose.pose.position.x = float(target_x)
            pose.pose.position.y = float(target_y)
            pose.pose.position.z = 0.0
            pose.pose.orientation.x = 0.0
            pose.pose.orientation.y = 0.0
            pose.pose.orientation.z = float(qz)
            pose.pose.orientation.w = float(qw)

            now_ts = time.time()
            # 连续平滑前进，不再交替停-走
            self.publish_cmd_smooth(self.follow_linear_speed, 0.0, dt)
            self._last_goal_ts = now_ts

            self.write_debug(
                frame,
                left_px,
                right_px,
                "TRACKED",
                box=box_pts,
                center=(cx_int, cy_int),
                text_color=(0, 255, 0),
            )

            if self.debug_mode:
                self.get_logger().info(f"(x1, y1), (x2, y2): {(x1, y1), (x2, y2)}")
                self.get_logger().info(f"pose: {pose}")

    def feedback_callback(self, feedback_msg):
        pass  # 可处理 feedback

    def destroy_node(self):
        self.cam_on_flag = False
        if (
            getattr(self, "_worker_thread", None) is not None
            and self._worker_thread.is_alive()
        ):
            self._worker_thread.join(timeout=1.0)

        if getattr(self, "video_writer", None) is not None:
            self.video_writer.release()

        if self.cap is not None and self.cap.isOpened():
            self.cap.release()
            self.get_logger().info("Camera released")

        super().destroy_node()


def main():
    rclpy.init()
    node = BodyTracker()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
