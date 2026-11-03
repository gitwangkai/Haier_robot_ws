#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import json
import math
import os
import re
import subprocess
import time
from pathlib import Path
from threading import Thread, current_thread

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
from AidLux import Aashmem

from aid_robot_msgs.srv import AICmd

try:
    from .model_paths import detector_model as default_detector_model
    from .model_paths import reid_model as default_reid_model
    from .qnn_person_tracker import QNNPersonTracker
except ImportError:
    from model_paths import detector_model as default_detector_model
    from model_paths import reid_model as default_reid_model
    from qnn_person_tracker import QNNPersonTracker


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
        # 中心区域左右边界（像素，基于 reference_width 标定）
        self.declare_parameter("center_band_left_px", 230)
        self.declare_parameter("center_band_right_px", 410)
        self.declare_parameter("center_band_reference_width", 640)
        self.center_band_left_px = int(self.get_parameter("center_band_left_px").value)
        self.center_band_right_px = int(
            self.get_parameter("center_band_right_px").value
        )
        self.center_band_reference_width = int(
            self.get_parameter("center_band_reference_width").value
        )
        # 左/右前方的固定偏角（度），用于离散到“前/斜前”
        self.declare_parameter("side_yaw_deg", 20.0)
        self.side_yaw_deg = float(self.get_parameter("side_yaw_deg").value)
        # 没有深度相机时，单目人体框不能可靠换算为米。以人体框高度作为
        # 可标定的近距离停止条件；0 表示关闭此条件。
        self.declare_parameter("target_stop_box_height_px", 0)
        self.declare_parameter("obstacle_stop_distance", 0.5)
        self.target_stop_box_height_px = int(
            self.get_parameter("target_stop_box_height_px").value
        )
        self.obstacle_stop_distance = float(
            self.get_parameter("obstacle_stop_distance").value
        )
        # 目标点参考坐标系（通常 'base_link' 或 'camera_link'）
        self.declare_parameter("target_frame", "base_link")
        self.target_frame = str(self.get_parameter("target_frame").value)
        # PoseStamped 发布器（按你的要求的话题名）
        # self.nav_pose_pub = self.create_publisher(PoseStamped, "/nav_to_pose", 10)

        # 旋转控制参数（不在中心时用 cmd_vel_remote_ctrl 原地转向）
        self.declare_parameter("turn_kp", 1.5)  # 像素误差归一化后的比例增益
        self.declare_parameter("turn_speed_max", 0.8)  # 最大角速度 rad/s
        # 标准 ROS 坐标：目标在画面左侧时需正 angular.z（左转）。如果底盘
        # 驱动方向相反，可在启动时设置 turn_sign:=1.0。
        self.declare_parameter("turn_sign", -1.0)
        self.turn_kp = float(self.get_parameter("turn_kp").value)
        self.turn_speed_max = float(self.get_parameter("turn_speed_max").value)
        self.turn_sign = float(self.get_parameter("turn_sign").value)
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

        # cmd_vel_remote_ctrl 发布器（用于转向/紧急停）
        self.control_publisher = self.create_publisher(Twist, "/cmd_vel_remote_ctrl", 1)

        # costmap 订阅 + TF
        self.costmap_meta = None  # (frame_id, res, W, H, ox, oy, oyaw)
        self.costmap_data = None  # np.ndarray[int]
        self.create_subscription(OccupancyGrid, self.costmap_topic, self.cb_costmap, 10)
        self.tfbuf = Buffer()
        self.tfl = TransformListener(self.tfbuf, self)

        # 防止频繁下发目标（冷却时间）——当前逻辑使用 cmd_vel_remote_ctrl 跟随，仅保留参数占位
        self.declare_parameter("goal_cooldown", 0.0)
        self._last_goal_ts = 0.0
        self._goal_cooldown = float(self.get_parameter("goal_cooldown").value)

        self._worker_thread = None

        self.create_service(AICmd, "cam_stop", self.cam_stop)
        self.create_service(AICmd, "cam_start", self.cam_start)
        # 启动开关
        self.cam_on_flag = False

        self.img_w = 640
        self.declare_parameter("backend", "qnn")
        self.declare_parameter("detector_model", default_detector_model())
        self.declare_parameter("reid_model", default_reid_model())
        # 仅用于 BoxMOT 的运动模型；QNN 模式下不参与神经网络推理。
        self.declare_parameter("tracker_device", "cpu")
        self.declare_parameter("imgsz", 640)
        self.declare_parameter("reacquire_threshold", 0.82)
        self.declare_parameter("keep_threshold", 0.45)
        self.declare_parameter("identity_margin", 0.08)
        self.declare_parameter("confirm_frames", 8)
        self.declare_parameter("reid_batch_size", 5)
        # 启动时指定目标人所在框内的一点；x/y 均为负时保留“最大人体框”策略。
        self.declare_parameter("target_point_x", -1.0)
        self.declare_parameter("target_point_y", -1.0)
        self.person_tracker = None
        self.image_kv = None
        self._last_aashmem_log_time = 0.0

        # Keep the node alive without opening the camera. The V4L2 device is
        # opened only by cam_start so an idle tracker does not reserve USB bandwidth.
        self.cap = None
        self.frame_w = self.img_w
        self.frame_h = 400
        self.video_writer = None

    def _ensure_person_tracker(self):
        if self.person_tracker is not None:
            return
        point_x = float(self.get_parameter("target_point_x").value)
        point_y = float(self.get_parameter("target_point_y").value)
        target_point = (point_x, point_y) if point_x >= 0 and point_y >= 0 else None
        self.person_tracker = QNNPersonTracker(
            detector_model=self.get_parameter("detector_model").value,
            reid_model=self.get_parameter("reid_model").value,
            imgsz=int(self.get_parameter("imgsz").value),
            fps=self.fps,
            initial_select_seconds=2.0,
            point=target_point,
            reacquire_threshold=float(self.get_parameter("reacquire_threshold").value),
            keep_threshold=float(self.get_parameter("keep_threshold").value),
            margin=float(self.get_parameter("identity_margin").value),
            confirm_frames=int(self.get_parameter("confirm_frames").value),
            reid_batch_size=int(self.get_parameter("reid_batch_size").value),
        )

    def run(self):
        try:
            rclpy.spin(self)
        except KeyboardInterrupt:
            pass
        finally:
            rclpy.shutdown()

    def cam_stop(self, request, response):
        self.cam_on_flag = False
        if (
            self._worker_thread is not None
            and self._worker_thread.is_alive()
            and self._worker_thread is not current_thread()
        ):
            self._worker_thread.join(timeout=1.0)
        self._release_camera()
        # 停止运动
        self.stop_robot()

        response.success = True
        response.message = ""
        return response

    def cam_start(self, request, response):
        if self.cap is None or not self.cap.isOpened():
            if not self._open_camera():
                response.success = False
                response.message = f"Failed to open camera {self.device_index}"
                return response
        self.cam_on_flag = True
        self._last_loop_time = None
        self._current_vx = 0.0
        if self._worker_thread is None or not self._worker_thread.is_alive():
            self._worker_thread = Thread(target=self.process_frame, daemon=True)
            self._worker_thread.start()
        response.success = True
        response.message = json.dumps(
            {"w": self.frame_w, "h": self.frame_h}
        )
        return response

    def _open_camera(self):
        self.cap = cv2.VideoCapture(self.device_index, cv2.CAP_V4L2)
        if not self.cap.isOpened():
            self.get_logger().error(f"Failed to open camera {self.device_index}")
            self.cap.release()
            self.cap = None
            return False

        requested = (
            (cv2.CAP_PROP_FRAME_WIDTH, self.img_w, "width"),
            (cv2.CAP_PROP_FRAME_HEIGHT, 480, "height"),
            (cv2.CAP_PROP_FPS, self.fps, "fps"),
            (cv2.CAP_PROP_BUFFERSIZE, 1, "buffer size"),
        )
        for prop, value, label in requested:
            if not self.cap.set(prop, value):
                self.get_logger().warning(
                    f"Camera rejected requested {label}={value}; using negotiated value"
                )

        frame, initial_mean = self._read_camera_warmup(15)
        if frame is None:
            self.get_logger().error("Failed to read first frame from camera")
            self._release_camera()
            return False

        # Some UVC devices retain picture controls written by Android/HAL across
        # close/open. Only recover when the live image is actually very dark, and
        # use this device's advertised defaults instead of model-specific values.
        if initial_mean < 25.0:
            controls = self._query_v4l2_controls()
            originals = self._restore_safe_control_defaults(controls)
            if originals:
                recovered_frame, recovered_mean = self._read_camera_warmup(20)
                if recovered_frame is not None and recovered_mean >= max(
                    initial_mean + 5.0, initial_mean * 1.15
                ):
                    frame = recovered_frame
                    self.get_logger().warning(
                        "Recovered underexposed camera using its advertised V4L2 "
                        f"defaults: mean_luma={initial_mean:.1f}->{recovered_mean:.1f}"
                    )
                else:
                    self._set_v4l2_controls(originals)
                    self.get_logger().warning(
                        "V4L2 defaults did not improve the image; restored original "
                        f"controls (mean_luma={initial_mean:.1f}, "
                        f"retry={recovered_mean:.1f})"
                    )

        self.frame_w = frame.shape[1]
        self.frame_h = frame.shape[0]
        actual_fps = float(self.cap.get(cv2.CAP_PROP_FPS))
        if actual_fps > 1.0:
            self.fps = actual_fps
        self.video_writer = None
        if self.debug_mode:
            fourcc = cv2.VideoWriter_fourcc(*"mp4v")
            from datetime import datetime

            out_path = rf"/home/aidlux/{datetime.now()}.mp4"
            out_fps = float(self.cap.get(cv2.CAP_PROP_FPS))
            if out_fps <= 1.0:
                out_fps = self.fps
            self.video_writer = cv2.VideoWriter(
                out_path, fourcc, out_fps, (self.frame_w, self.frame_h)
            )
            if not self.video_writer.isOpened():
                self.get_logger().warning(f"Failed to open VideoWriter for {out_path}")
                self.video_writer.release()
                self.video_writer = None

        self.get_logger().info(
            f"Camera {self.device_index} opened, "
            f"size=({self.frame_w}x{self.frame_h}), fps={self.fps:.2f}, "
            f"fourcc={self._capture_fourcc()}"
        )
        return True

    def _read_camera_warmup(self, count):
        """Drain stale frames and return the newest frame plus mean luminance."""
        newest = None
        means = []
        for _ in range(count):
            ok, frame = self.cap.read()
            if not ok or frame is None:
                continue
            newest = frame
            means.append(float(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY).mean()))
        if newest is None:
            return None, 0.0
        recent = means[-min(5, len(means)) :]
        return newest, float(sum(recent) / len(recent))

    def _capture_fourcc(self):
        value = int(self.cap.get(cv2.CAP_PROP_FOURCC))
        return "".join(chr((value >> (8 * index)) & 0xFF) for index in range(4))

    def _query_v4l2_controls(self):
        """Return active integer/bool controls and their device defaults."""
        try:
            result = subprocess.run(
                ["v4l2-ctl", "-d", self.device_index, "--list-ctrls"],
                capture_output=True,
                text=True,
                timeout=3.0,
                check=False,
            )
        except (OSError, subprocess.SubprocessError) as exc:
            self.get_logger().warning(f"Unable to query V4L2 controls: {exc}")
            return {}
        if result.returncode != 0:
            self.get_logger().warning(
                f"Unable to query V4L2 controls: {result.stderr.strip()}"
            )
            return {}

        controls = {}
        pattern = re.compile(
            r"^\s*([a-zA-Z0-9_]+)\s+0x[0-9a-fA-F]+\s+\([^)]+\)\s*:\s*(.*)$"
        )
        for line in result.stdout.splitlines():
            match = pattern.match(line)
            if not match or "inactive" in match.group(2):
                continue
            values = {
                key: int(value)
                for key, value in re.findall(
                    r"\b(min|max|default|value)=(-?\d+)", match.group(2)
                )
            }
            if "default" in values and "value" in values:
                controls[match.group(1)] = values
        return controls

    def _restore_safe_control_defaults(self, controls):
        """Recover only portable picture/3A controls; return original values."""
        safe_names = {
            "brightness",
            "contrast",
            "saturation",
            "hue",
            "gamma",
            "sharpness",
            "backlight_compensation",
            "white_balance_automatic",
            "auto_white_balance",
            "auto_exposure",
            "exposure_auto",
        }
        defaults = {
            name: info["default"]
            for name, info in controls.items()
            if name in safe_names and info["value"] != info["default"]
        }
        originals = {name: controls[name]["value"] for name in defaults}
        if defaults and self._set_v4l2_controls(defaults):
            return originals
        return {}

    def _set_v4l2_controls(self, values):
        if not values:
            return False
        assignments = ",".join(f"{name}={value}" for name, value in values.items())
        try:
            result = subprocess.run(
                ["v4l2-ctl", "-d", self.device_index, "-c", assignments],
                capture_output=True,
                text=True,
                timeout=3.0,
                check=False,
            )
        except (OSError, subprocess.SubprocessError) as exc:
            self.get_logger().warning(f"Unable to set V4L2 controls: {exc}")
            return False
        if result.returncode != 0:
            self.get_logger().warning(
                f"Unable to set V4L2 controls: {result.stderr.strip()}"
            )
            return False
        self.get_logger().info(f"Applied V4L2 controls: {assignments}")
        return True

    def _release_camera(self):
        if self.video_writer is not None:
            self.video_writer.release()
            self.video_writer = None
        if self.cap is not None:
            self.cap.release()
            self.cap = None
            self.get_logger().info("Camera released")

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

    def stop_robot(self):
        """Immediately clear commanded forward speed for loss/error/obstacle cases."""
        self._current_vx = 0.0
        self.publish_cmd(0.0, 0.0)

    def center_band_for_width(self, frame_width):
        """Scale legacy 640-pixel center-band settings to the real camera width."""
        reference = max(1, self.center_band_reference_width)
        scale = float(frame_width) / reference
        left = int(round(self.center_band_left_px * scale))
        right = int(round(self.center_band_right_px * scale))
        left = int(np.clip(left, 0, max(0, frame_width - 1)))
        right = int(np.clip(right, left + 1, max(left + 1, frame_width - 1)))
        return left, right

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
        rgb_frame = debug_frame[:, :, ::-1].copy()
        image_bytes = rgb_frame.tobytes()
        try:
            if self.image_kv is None:
                self.image_kv = Aashmem("/tmp/mmkv/tmp_ipc_display_0")
            self.image_kv.set_bytes(image_bytes, len(image_bytes), 8)
            now = time.monotonic()
            if now - self._last_aashmem_log_time >= 5.0:
                self.get_logger().info(
                    f"Aashmem write ok: path=/tmp/mmkv/tmp_ipc_display_0 slot=8 bytes={len(image_bytes)}"
                )
                self._last_aashmem_log_time = now
        except Exception as exc:
            self.image_kv = None
            now = time.monotonic()
            if now - self._last_aashmem_log_time >= 5.0:
                self.get_logger().warning(
                    f"Aashmem write unavailable: path=/tmp/mmkv/tmp_ipc_display_0 slot=8 "
                    f"bytes={len(image_bytes)} error={exc}"
                )
                self._last_aashmem_log_time = now
        if self.debug_mode and self.video_writer is not None:
            self.video_writer.write(debug_frame)

    def process_frame(self):
        """主循环：读帧 -> 检测 -> 转向/避障 -> 下发目标。"""
        stop_d = float(self.obstacle_stop_distance)
        self._ensure_person_tracker()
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
                self.stop_robot()
                self.get_logger().error("Camera frame read failed; robot stopped")
                break
            frame = cv2.flip(frame, 0)
            left_px, right_px = self.center_band_for_width(frame.shape[1])
            try:
                track_result = self.person_tracker.update(frame)
            except Exception as exc:
                self.stop_robot()
                self.get_logger().error(f"Person tracker failed; robot stopped: {exc}")
                break

            # 未检测到已确认目标：停止前进后原地搜索，最多一整圈。
            if track_result["target_box"] is None:
                self._searching = True
                spin_wz = self.search_spin_speed if self.search_full_rotation else 0.0
                if (
                    self.search_full_rotation
                    and self._search_accum_angle >= 2.0 * math.pi
                ):
                    spin_wz = 0.0
                self._search_accum_angle += abs(spin_wz) * dt
                self._current_vx = 0.0
                self.publish_cmd(0.0, spin_wz)
                self.write_debug(
                    frame, left_px, right_px, "NO TARGET", text_color=(0, 0, 255)
                )
                continue
            self._searching = False
            self._search_accum_angle = 0.0

            x1, y1, x2, y2 = [int(v) for v in track_result["target_box"]]

            cx = 0.5 * (float(x1) + float(x2))  # 计算框中心点 x 坐标
            frame_width = frame.shape[1]
            cx = float(np.clip(cx, 0, frame_width - 1))  # 保护边界数据
            # 判断是否落在中心区域
            in_center = (cx > left_px) and (cx < right_px)
            cx_int = int(cx)
            cy_int = int(0.5 * (float(y1) + float(y2)))
            box_pts = ((x1, y1), (x2, y2))

            # 单目场景以人体框高度作近距离停止阈值。须在实机按摄像头高度和
            # 期望跟随距离标定；默认 0 表示不启用此规则。
            box_height = max(0, y2 - y1)
            if (
                self.target_stop_box_height_px > 0
                and box_height >= self.target_stop_box_height_px
            ):
                self.stop_robot()
                self.write_debug(
                    frame,
                    left_px,
                    right_px,
                    "TARGET CLOSE",
                    box=box_pts,
                    center=(cx_int, cy_int),
                    text_color=(0, 0, 255),
                )
                continue

            # 不在中心区域：原地转向
            if not in_center:
                # 左右误差：-1..1（左负右正）
                err = (cx - (frame_width / 2.0)) / (frame_width / 2.0)
                wz = self.turn_sign * self.turn_kp * err
                wz = max(-self.turn_speed_max, min(self.turn_speed_max, wz))
                self._current_vx = 0.0
                self.publish_cmd(0.0, wz)  # 转向，不走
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
                self.stop_robot()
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

    def feedback_callback(self, feedback_msg):
        pass  # 可处理 feedback

    def destroy_node(self):
        self.cam_on_flag = False
        if (
            getattr(self, "_worker_thread", None) is not None
            and self._worker_thread.is_alive()
        ):
            self._worker_thread.join(timeout=1.0)

        self.stop_robot()
        self._release_camera()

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
