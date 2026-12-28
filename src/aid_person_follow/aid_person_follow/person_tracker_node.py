#!/usr/bin/env python3
"""ROS 2 node: QNN person detection + ReID tracking from a camera image topic.

Subscribes to a camera topic that is either ``sensor_msgs/Image`` (raw, e.g.
``/aurora_1/rgb/image_raw``) or ``sensor_msgs/CompressedImage`` (e.g.
``/header_camera/image_raw/compressed``). Decodes the frame, runs YOLOv8
 detection and OSNet ReID on the Qualcomm QNN DSP (``aidlite``), associates
detections with a NumPy-only tracker and maintains a single locked target
identity. ``image_type`` picks the message type and defaults to ``auto``, which
resolves it from the topic's declared type (retrying until the topic appears).

Published topics (relative to the node namespace, default ``/person_tracker``)::

    ~/target_box         std_msgs/Float32MultiArray  [x1, y1, x2, y2]; empty when no target
    ~/target_track_id    std_msgs/Int32              stable track id; -1 when no target
    ~/similarity         std_msgs/Float32            ReID similarity; -1 when unavailable
    ~/status             std_msgs/String             JSON state snapshot
    ~/target_position    geometry_msgs/PoseStamped   person centroid in ``target_frame`` (odom)
    ~/target_points      sensor_msgs/PointCloud2     the cloud points that landed in the box
    ~/debug/compressed   sensor_msgs/CompressedImage annotated JPEG

``~/debug/compressed`` is produced only while somebody subscribes (set
``debug_always_publish`` to stream continuously). It also works while tracking
is disarmed (``debug_when_disabled``, no detection runs), so the front end's
box-drawing page gets a picture as soon as it subscribes after launch.

Services::

    ~/enable       std_srvs/SetBool    arm/disarm tracking (also arms the follower)
    ~/start        std_srvs/Trigger    = enable true
    ~/stop         std_srvs/Trigger    = enable false
    ~/select_box   aid_robot_msgs/SelectPerson
                   interactive selection: the operator draws a box around one
                   person on the video, this enrolls that person (ReID) and can
                   arm tracking + the follower in the same call. The box is
                   matched against the next frame's candidates (best IoU), so
                   the front end does not have to hit a particular frame.
    ~/preview      std_srvs/SetBool   keep the head camera running without
                   arming tracking (the app's "draw a box" page needs frames).

Camera lifecycle: the USB head camera is a shared resource, so the node does
not hold it while person following is idle. With ``manage_camera`` (default)
and a valid ``camera_launch_file`` the camera launch is started through
launch_manager (``/start_launch``) the first time tracking or the preview is
requested, and stopped (``/stop_launch``) once both are off.

3D position: the fused point cloud (``/merged_points`` from
``aid_pointcloud_filter/cloud_merge_node``: upper RGBD + lower RGBD + lidar,
already in ``base_footprint``) is projected into the camera image with the
camera intrinsics and the extrinsic from TF. The points that fall inside the
tracked person box are averaged into a centroid, which is transformed into
``target_frame`` (``odom``) and published for the follower node.

Image/cloud time sync: every image is matched to the cloud whose stamp is
closest to the image stamp (not simply the newest one), the robot's own motion
between the two stamps is compensated through ``sync_frame``, and a frame whose
nearest cloud is outside ``pointcloud_sync_tolerance`` is deferred until a
better cloud arrives. Without this a walking person and the cloud drift apart.

Ankle laser filter: the 2D lidar (``/scan``) sits at ankle height, so a person
appears as a short arc. Following TeamSOBITS/2d_lidar_person_detection
(humble-devel, ``generate_pseudo_labels``), the scan points projected into the
bottom half of the person box are split with k-means (k=2) on the range and the
near cluster is refined by mean-shift; that arc is published on
``~/ankle_points``.

Position-source priority: the fused depth cloud is authoritative. When it finds
the person, the lidar returns inside the same box are ignored for that frame
(``pointcloud_priority``, the ankle filter is not even run); the arc is only a
fallback for when the cloud has too few points in the box or no time-aligned
frame. The lidar only sees the front of the ankles, so mixing it in would pull
the centroid nearer and down to z ~ 0.15 m.

Neck motor: while a person is tracked the node drives ``/target_head_position``
to put the neck at its lowest angle. NOTE the command is inverted w.r.t. the
physical direction: ``head_upper_limit`` lowers the head, ``head_lower_limit``
raises it fully (``head_track_target`` selects which one). The command is not
repeated on a timer: dm_motor_node releases torque once the command is reached
and the base is idle, so the neck rests on its gravity stop, and re-commanding
only after ``head_hold_tolerance`` (feedback from ``/joint_states``) is what
keeps it from nodding up and down.

This node only detects and tracks; it does not command the chassis.

Example::

    ros2 run aid_person_follow person_tracker_node --ros-args \\
        -p image_topic:=/header_camera/image_raw/compressed \\
        -p pointcloud_topic:=/merged_points
"""
import json
import math
import os
import time
from collections import deque

# numpy here is backed by OpenBLAS, whose worker threads busy-wait between
# calls. The identity tracker performs many tiny 512-D matmuls (feature
# similarity), which kept a 7-thread BLAS pool spinning and pushed this node to
# ~380% CPU. Cap every BLAS/OpenMP pool to one thread BEFORE numpy is imported:
# for matrices this small, extra threads only add overhead.
for _var in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS",
             "NUMEXPR_NUM_THREADS"):
    os.environ.setdefault(_var, "1")

import cv2
import numpy as np
import rclpy
import tf2_ros
from geometry_msgs.msg import PoseStamped, Vector3
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile,
                       ReliabilityPolicy, qos_profile_sensor_data)
from rclpy.time import Time
from sensor_msgs.msg import (CameraInfo, CompressedImage, Image, JointState,
                             LaserScan, PointCloud2, PointField)
from std_msgs.msg import Float32, Float32MultiArray, Int32, String
from std_srvs.srv import SetBool, Trigger

from aid_robot_msgs.srv import ControlLaunch, SelectPerson

try:
    from .person_follow_filter import (
        PersonPositionFilter, pixel_heading_error, select_scan_distance)
    from .geometry_utils import quat_rotate, quat_to_rot
    from .model_paths import detector_model as default_detector_model
    from .model_paths import reid_model as default_reid_model
    from .qnn_person_tracker import QNNPersonTracker
except ImportError:  # pragma: no cover - script style import fallback
    from person_follow_filter import (
        PersonPositionFilter, pixel_heading_error, select_scan_distance)
    from geometry_utils import quat_rotate, quat_to_rot
    from model_paths import detector_model as default_detector_model
    from model_paths import reid_model as default_reid_model
    from qnn_person_tracker import QNNPersonTracker


def default_camera_launch_file():
    """``robot_bringup``'s ``camera_r04m.launch.py``, or '' when absent.

    Used as the default of ``camera_launch_file``: the node starts/stops this
    launch through ``launch_manager`` so the USB camera is only held while
    somebody actually needs frames.
    """
    try:
        from ament_index_python.packages import get_package_share_directory
        path = os.path.join(get_package_share_directory("robot_bringup"),
                            "launch", "camera_r04m.launch.py")
        return path if os.path.exists(path) else ""
    except Exception:  # noqa: BLE001 - optional dependency
        return ""


class PersonTrackerNode(Node):
    """Detect + track one person from a compressed image topic using QNN."""
    #: type used when ``image_type=auto`` cannot resolve the topic from the graph
    _AUTO_FALLBACK = "compressed"
    #: how many 0.5 s detection attempts before falling back (~4 s)
    _AUTO_DETECT_ATTEMPTS = 8
    def __init__(self):
        super().__init__("person_tracker")

        self.image_topic = str(self.declare_parameter(
            "image_topic", "/header_camera/image_raw/compressed").value)
        # auto | raw (sensor_msgs/Image) | compressed (sensor_msgs/CompressedImage)
        self.image_type = str(self.declare_parameter("image_type", "auto").value).lower()
        self.detector_model = str(self.declare_parameter(
            "detector_model", default_detector_model()).value)
        self.reid_model = str(self.declare_parameter(
            "reid_model", default_reid_model()).value)
        self.imgsz = int(self.declare_parameter("imgsz", 640).value)
        self.fps = float(self.declare_parameter("fps", 30.0).value)
        self.reid_batch_size = int(self.declare_parameter("reid_batch_size", 5).value)
        self.initial_select_seconds = float(self.declare_parameter(
            "initial_select_seconds", 2.0).value)
        self.reselect_after_lost_seconds = float(self.declare_parameter(
            "reselect_after_lost_seconds", 30.0).value)
        self.reacquire_threshold = float(self.declare_parameter(
            "reacquire_threshold", 0.82).value)
        self.keep_threshold = float(self.declare_parameter("keep_threshold", 0.45).value)
        self.identity_margin = float(self.declare_parameter("identity_margin", 0.08).value)
        self.confirm_frames = int(self.declare_parameter("confirm_frames", 8).value)
        self.track_buffer_seconds = float(self.declare_parameter(
            "track_buffer_seconds", 3.0).value)
        self.max_tracks = int(self.declare_parameter("max_tracks", 32).value)
        point_x = float(self.declare_parameter("target_point_x", -1.0).value)
        point_y = float(self.declare_parameter("target_point_y", -1.0).value)
        # Interactive selection (APP / rqt draws a box on the video feed and
        # calls ~/select_box). hold_seconds is how long that box stays pending
        # while no matching person is detected; min_iou is the IoU below which
        # the box is matched by "contains the box centre" instead.
        self.select_box_hold_seconds = float(self.declare_parameter(
            "select_box_hold_seconds", 5.0).value)
        self.select_box_min_iou = float(self.declare_parameter(
            "select_box_min_iou", 0.10).value)
        self.publish_debug_image = bool(self.declare_parameter(
            "publish_debug_image", True).value)
        self.debug_image_topic = str(self.declare_parameter(
            "debug_image_topic", "~/debug/compressed").value)
        # The annotated JPEG used to be produced only while somebody subscribed
        # and only while tracking was armed, so ~/debug/compressed stayed silent
        # until the app enabled tracking. Now:
        #   debug_always_publish : false (default) = render only for real
        #                          subscribers, so an idle node costs nothing;
        #                          true = stream continuously (ros2 topic hz)
        #   debug_when_disabled  : annotate frames while tracking is disarmed,
        #                          so the box-drawing page gets a picture as
        #                          soon as it subscribes (no detection runs)
        self.debug_always_publish = bool(self.declare_parameter(
            "debug_always_publish", False).value)
        self.debug_when_disabled = bool(self.declare_parameter(
            "debug_when_disabled", True).value)
        self.debug_jpeg_quality = int(self.declare_parameter("debug_jpeg_quality", 70).value)
        # CPU control. The QNN calls below busy-wait on the CPU (~17 ms detector +
        # ~7 ms ReID per frame on this board), so the cost scales with how often we
        # run the pipeline, not with the camera rate. process_fps caps that rate
        # (0 = process every received frame). debug_fps separately caps the
        # annotated JPEG stream, which is only for humans to watch.
        self.process_fps = float(self.declare_parameter("process_fps", 15.0).value)
        self.debug_fps = float(self.declare_parameter("debug_fps", 5.0).value)
        # The camera rate is known, so realise process_fps as an integer stride of
        # received frames. That yields a perfectly uniform rate (30 fps / 2 = 15)
        # instead of a jittery "at most N per second" gate.
        self._stride = 1
        if self.process_fps > 0.0:
            self._stride = max(1, int(round(self.fps / self.process_fps)))
        # The R04M "header" camera is mounted upside down and mirrored
        # left-right, so both flips are applied by default (together they equal a
        # 180 degree rotation). Set either to false if your mounting differs.
        self.flip_vertical = bool(self.declare_parameter("flip_vertical", True).value)
        self.flip_horizontal = bool(self.declare_parameter("flip_horizontal", True).value)
        self.projection_rotate_180 = bool(self.declare_parameter(
            "projection_rotate_180", False).value)
        self.event_logs = bool(self.declare_parameter("event_logs", False).value)

        # ---- runtime arming ------------------------------------------------
        # Tracking starts DISABLED so the bringup can keep the node (and its
        # services) alive without spending DSP/CPU on the QNN pipeline. While
        # disabled every frame is dropped before decoding and no target is
        # published, so nobody can follow a stale person.
        #
        #   ros2 service call /person_tracker/enable std_srvs/srv/SetBool "{data: true}"
        #   ros2 service call /person_tracker/start  std_srvs/srv/Trigger
        #   ros2 service call /person_tracker/stop   std_srvs/srv/Trigger
        self.enable = bool(self.declare_parameter("enable", False).value)
        # Enabling the tracker also arms the path planner ("start everything")
        # unless this is set to an empty string. The service is looked up
        # lazily, so it does not matter whether the follower started first.
        self.follower_enable_service = str(self.declare_parameter(
            "follower_enable_service", "/person_path_planner/enable").value)
        # The planner needs a few seconds to come up (ros2 run + TF listeners), so
        # keep the request queued this long before giving up on it.
        self.follower_retry_seconds = float(self.declare_parameter(
            "follower_retry_seconds", 20.0).value)

        # ---- camera lifecycle ----------------------------------------------
        # The R04M head camera is a USB device that other programs also want and
        # that stays busy as long as a node holds it. Do not keep it open while
        # person following is idle: start the camera launch when tracking (or
        # the app's selection preview) needs frames and stop it afterwards.
        #
        # Started/stopped through launch_manager's /start_launch, /stop_launch,
        # so the camera runs as its own process group (stopping it really
        # releases /dev/video_header).
        self.manage_camera = bool(self.declare_parameter(
            "manage_camera", True).value)
        self.camera_launch_file = str(self.declare_parameter(
            "camera_launch_file", default_camera_launch_file()).value)
        self.camera_start_service = str(self.declare_parameter(
            "camera_start_service", "/start_launch").value)
        self.camera_stop_service = str(self.declare_parameter(
            "camera_stop_service", "/stop_launch").value)
        self.camera_wait_seconds = float(self.declare_parameter(
            "camera_wait_seconds", 20.0).value)
        # Camera on without tracking: the app's selection page needs a live
        # picture to draw a box on, but must not start following.
        self.preview = bool(self.declare_parameter("preview", False).value)

        # ---- 3D position: fused point cloud -------------------------------
        # Primary source. /merged_points (aid_pointcloud_filter's
        # cloud_merge_node: upper RGBD + lower RGBD + lidar, already in
        # base_footprint) is projected into this image with the intrinsics and
        # the camera extrinsic from TF; the points inside the person box are
        # averaged into a centroid.
        self.pointcloud_enable = bool(self.declare_parameter(
            "pointcloud_enable", True).value)
        self.pointcloud_topic = str(self.declare_parameter(
            "pointcloud_topic", "/merged_points").value)
        self.pointcloud_max_age = float(self.declare_parameter(
            "pointcloud_max_age", 0.5).value)
        self.pointcloud_min_points = int(self.declare_parameter(
            "pointcloud_min_points", 8).value)
        # Valid forward range from the camera (m) for candidate points.
        self.pointcloud_min_range = float(self.declare_parameter(
            "pointcloud_min_range", 0.3).value)
        self.pointcloud_max_range = float(self.declare_parameter(
            "pointcloud_max_range", 10.0).value)
        # Shrink the box before selecting points (1.0 = full box); box edges
        # catch background and inflate the centroid.
        self.pointcloud_box_scale = float(self.declare_parameter(
            "pointcloud_box_scale", 0.9).value)
        # Keep only the nearest dense depth slice of the box, so points from
        # the wall / a person behind the target do not drag the centroid away.
        # <=0 disables the clustering.
        self.pointcloud_depth_window = float(self.declare_parameter(
            "pointcloud_depth_window", 1.0).value)
        self.pointcloud_depth_bin = float(self.declare_parameter(
            "pointcloud_depth_bin", 0.1).value)
        self.publish_target_points = bool(self.declare_parameter(
            "publish_target_points", True).value)
        self.target_points_topic = str(self.declare_parameter(
            "target_points_topic", "~/target_points").value)

        # ---- ankle laser filter (2D lidar at ankle height) -----------------
        # The 2D lidar sits ~0.15 m above the floor, so it sees the person's
        # ankles as a short arc. Selecting that arc is much more reliable than
        # averaging every cloud point in the box. The selection follows
        # TeamSOBITS/2d_lidar_person_detection (humble-devel):
        # ``dr_spaam/utils/utils.py:generate_pseudo_labels`` -
        #   * keep scan points that project into the BOTTOM HALF of the box,
        #   * k-means (k=2) on the range to split near (person) / far (bg),
        #   * mean-shift on xy with a radius, seeded from the near cluster,
        #     which leaves exactly the ankle arc of that person.
        self.ankle_enable = bool(self.declare_parameter(
            "ankle_enable", True).value)
        self.ankle_scan_topic = str(self.declare_parameter(
            "ankle_scan_topic", "/scan").value)
        self.ankle_scan_max_age = float(self.declare_parameter(
            "ankle_scan_max_age", 0.5).value)
        # Only the bottom fraction of the box can contain ankle returns
        # (0.5 = lower half, as in the reference implementation).
        self.ankle_bottom_fraction = float(self.declare_parameter(
            "ankle_bottom_fraction", 0.5).value)
        # Points farther than this are background / no-return padding.
        self.ankle_max_range = float(self.declare_parameter(
            "ankle_max_range", 20.0).value)
        self.ankle_min_points = int(self.declare_parameter(
            "ankle_min_points", 3).value)
        # Mean-shift radius (m): ~0.5 m matches the ankle arc width.
        self.ankle_mean_shift_radius = float(self.declare_parameter(
            "ankle_mean_shift_radius", 0.5).value)
        self.ankle_converge = float(self.declare_parameter(
            "ankle_converge", 0.1).value)
        # Reject ankle arcs wider than this (m): a long flat run is a wall, not
        # a pair of legs. The mean-shift radius already bounds the cluster, so
        # this only catches boxes that happen to sit on a wall edge. <=0 disables.
        self.ankle_max_width = float(self.declare_parameter(
            "ankle_max_width", 1.2).value)
        # Use the ankle centroid (not the whole-box cloud centroid) as the
        # published target position when the filter succeeds.
        self.ankle_use_for_position = bool(self.declare_parameter(
            "ankle_use_for_position", True).value)

        # ---- source priority: depth point cloud wins over the lidar --------
        # The fused depth cloud carries the real 3D shape of the person, so when
        # it yields a usable centroid it is the position source and the 2D lidar
        # returns that fall inside the same box are IGNORED for that frame (the
        # ankle filter is not even run, so no ~/ankle_points and no green
        # overlay). The lidar only acts as a fallback: too few cloud points in
        # the box (person closer than the RGBD minimum range), or no
        # time-aligned cloud available.
        # Set false to restore the old "ankle arc always wins" behaviour.
        self.pointcloud_priority = bool(self.declare_parameter(
            "pointcloud_priority", True).value)
        # Keep measuring/drawing the ankle arc even when the cloud wins (useful
        # while tuning); the position still comes from the cloud.
        self.ankle_debug_when_cloud = bool(self.declare_parameter(
            "ankle_debug_when_cloud", False).value)
        # The fused cloud also contains the 2D lidar ring (cloud_merge_node adds
        # /scan to /merged_points). Those returns sit on a thin plane at ankle
        # height and are inside the person box, so averaging them into the
        # centroid drags it towards the ankles' front surface. When the depth
        # cloud is the source, drop the points that lie on the scan plane; the
        # plane is derived from TF (base_scan origin + z axis) so it keeps
        # working if the lidar is remounted.
        self.pointcloud_drop_lidar_ring = bool(self.declare_parameter(
            "pointcloud_drop_lidar_ring", True).value)
        self.pointcloud_lidar_ring_tolerance = float(self.declare_parameter(
            "pointcloud_lidar_ring_tolerance", 0.03).value)
        self.lidar_frame = str(self.declare_parameter(
            "lidar_frame", "base_scan").value)
        self.publish_ankle_points = bool(self.declare_parameter(
            "publish_ankle_points", True).value)
        self.ankle_points_topic = str(self.declare_parameter(
            "ankle_points_topic", "~/ankle_points").value)
        # Draw every projected scan point (dim) so the filter is easy to tune.
        self.debug_project_scan = bool(self.declare_parameter(
            "debug_project_scan", True).value)

        # ---- neck motor: look down while tracking -------------------------
        # dm_motor_node moves the neck (bozi_joint) with std_msgs/Float32 on
        # /target_head_position, and the value is INVERTED w.r.t. the physical
        # direction (motor_control_node: target_motor = upper + lower - value):
        #   value = head_upper_limit  -> motor at its low stop -> joint +0.32
        #         -> camera axis level  = the LOWEST the head physically goes
        #   value = head_lower_limit  -> motor at its high stop -> joint -0.30
        #         -> camera axis 36 deg UP = the HIGHEST position
        # (verified on the robot; sensor_diagnostics uses the same convention:
        # its ``header_down`` service publishes head_upper_limit - 0.05.)
        # head_track_margin keeps the command inside [lower, upper]: the motor
        # node drops anything outside and the Float32 round-trip of a limit
        # itself lands marginally outside.
        self.head_track_enable = bool(self.declare_parameter(
            "head_track_enable", True).value)
        self.head_position_topic = str(self.declare_parameter(
            "head_position_topic", "/target_head_position").value)
        self.head_lower_limit_topic = str(self.declare_parameter(
            "head_lower_limit_topic", "/head_lower_limit").value)
        self.head_upper_limit_topic = str(self.declare_parameter(
            "head_upper_limit_topic", "/head_upper_limit").value)
        # "down" (default) = lowest head angle, "up" = highest.
        self.head_track_target = str(self.declare_parameter(
            "head_track_target", "down").value).lower()
        self.head_track_margin = float(self.declare_parameter(
            "head_track_margin", 0.02).value)
        # Explicit command override; 0 = derive from the received limits.
        self.head_track_position = float(self.declare_parameter(
            "head_track_position", 0.0).value)
        self.head_restore_on_lost = bool(self.declare_parameter(
            "head_restore_on_lost", False).value)
        # dm_motor_node drops torque once a command is reached AND the base is
        # idle (``should_hold_position = robot_is_moving_ || command_in_progress_``).
        # Torque-free the neck rests at its gravity angle, which is ~0.03 rad
        # beyond the lowest commanded position, so re-commanding on a timer only
        # produces a lift->drop limit cycle (measured: 610 cycles at 0.6-1.0 s).
        # Instead the joint angle is read back from /joint_states and the command
        # is only re-issued when the head drifted past ``head_hold_tolerance``.
        self.head_joint_topic = str(self.declare_parameter(
            "head_joint_topic", "/joint_states").value)
        self.head_joint_name = str(self.declare_parameter(
            "head_joint_name", "bozi_joint").value)
        self.head_hold_tolerance = float(self.declare_parameter(
            "head_hold_tolerance", 0.06).value)
        # Minimum spacing between two head commands (also the refresh period used
        # when no joint feedback is available at all).
        self.head_command_interval = float(self.declare_parameter(
            "head_command_interval", 0.3).value)
        # Report per-stage timings in ~/status (diagnosing frame-rate drops).
        self.debug_timing = bool(self.declare_parameter(
            "debug_timing", False).value)

        # ---- time synchronization: image frame <-> point cloud -------------
        # The cloud and the image come from different sensors at different
        # rates. Projecting the *latest* cloud onto a newer image makes a
        # walking person and the cloud smear apart, so every frame is matched
        # to the cloud whose stamp is closest to the image stamp.
        self.pointcloud_sync = bool(self.declare_parameter(
            "pointcloud_sync", True).value)
        # Accept a cloud at most this far (s) from the image stamp; when the
        # nearest cloud is outside this window the estimate waits briefly for
        # the next frame instead of publishing a smeared position.
        self.pointcloud_sync_tolerance = float(self.declare_parameter(
            "pointcloud_sync_tolerance", 0.08).value)
        # How long (s, wall clock) to wait for a better cloud before giving up.
        self.pointcloud_sync_wait = float(self.declare_parameter(
            "pointcloud_sync_wait", 0.15).value)
        # Number of clouds kept for matching (10 Hz x 30 = 3 s).
        self.pointcloud_history_size = int(self.declare_parameter(
            "pointcloud_history_size", 30).value)
        # Compensate the robot's own motion between the cloud and the image by
        # cascading cloud -> sync_frame(cloud time) -> camera(image time).
        self.pointcloud_motion_compensate = bool(self.declare_parameter(
            "pointcloud_motion_compensate", True).value)
        self.sync_frame = str(self.declare_parameter("sync_frame", "odom").value)
        # TF lookup timeout for the per-frame projections (s). Short on purpose:
        # a missed lookup only costs one frame, and a long timeout here throttles
        # the whole pipeline (each projection does up to four lookups).
        self.tf_timeout = float(self.declare_parameter("tf_timeout", 0.01).value)
        # Larger offsets mean the two topics use different clocks; sync is then
        # disabled so the node keeps working (with the old, unsynced behaviour).
        self.sync_max_offset = float(self.declare_parameter(
            "sync_max_offset", 2.0).value)

        # ---- debug overlay: project the WHOLE cloud onto the image --------
        # The lidar ring and the walls are only visible on the debug image if
        # all points are drawn, not just the ones inside the person box, which
        # makes this the fastest way to tune the camera pitch.
        self.debug_project_cloud = bool(self.declare_parameter(
            "debug_project_cloud", True).value)
        self.debug_cloud_max_range = float(self.declare_parameter(
            "debug_cloud_max_range", 15.0).value)

        # ---- live extrinsic correction ------------------------------------
        # Vector3 (degrees): x=roll, y=pitch, z=yaw of an extra rotation applied
        # in the camera *link* frame on top of camera_rpy_deg, so the head pitch
        # can be tuned online while watching ~/debug/compressed. Whatever is
        # published here is saved to camera_offset_file and reloaded on start.
        self.extrinsic_correction_topic = str(self.declare_parameter(
            "extrinsic_correction_topic", "~/camera_extrinsic_correction").value)
        # Same offset as a launch/ros param, so the value can also come from the
        # command line: camera_offset_deg:='0 -19 0'.
        self._camera_offset_rpy = self._parse_rpy(
            self.declare_parameter("camera_offset_deg", "0 0 0").value)
        # Persistence: every offset published on the correction topic is written
        # to this file and restored on the next start, so a value tuned live
        # survives a restart without editing the launch file. Set
        # camera_offset_file:='' to disable the feature, or delete the file to
        # fall back to the camera_offset_deg launch argument.
        self.camera_offset_file = os.path.expanduser(str(self.declare_parameter(
            "camera_offset_file",
            "~/.ros/aid_person_follow/camera_offset.yaml").value).strip())
        self.camera_offset_autoload = bool(self.declare_parameter(
            "camera_offset_autoload", True).value)
        # Degrees last written to disk, so republishing the same offset does not
        # keep rewriting the file.
        self._camera_offset_saved_deg = None
        saved_offset = self._load_camera_offset()
        if saved_offset is not None:
            self._camera_offset_rpy = saved_offset
            self._camera_offset_saved_deg = tuple(
                round(math.degrees(a), 3) for a in saved_offset)
            self._update_camera_offset_param(saved_offset)
            self.get_logger().info(
                f"camera offset loaded from {self.camera_offset_file}: "
                f"roll={self._camera_offset_saved_deg[0]:.2f} "
                f"pitch={self._camera_offset_saved_deg[1]:.2f} "
                f"yaw={self._camera_offset_saved_deg[2]:.2f} deg")

        # ---- 3D position: depth image (legacy, off by default) ------------
        # Averages the depth image inside the target box and deprojects it.
        self.depth_enable = bool(self.declare_parameter("depth_enable", False).value)
        self.depth_topic = str(self.declare_parameter(
            "depth_topic", "/aurora_1/depth/image_raw").value)
        self.depth_scale = float(self.declare_parameter("depth_scale", 0.001).value)
        self.depth_stat = str(self.declare_parameter("depth_stat", "mean").value).lower()
        self.depth_roi_scale = float(self.declare_parameter("depth_roi_scale", 0.5).value)
        self.depth_min = float(self.declare_parameter("depth_min", 0.1).value)
        self.depth_max = float(self.declare_parameter("depth_max", 10.0).value)
        self.depth_min_pixels = int(self.declare_parameter("depth_min_pixels", 12).value)
        self.depth_max_age = float(self.declare_parameter("depth_max_age", 0.5).value)
        self.publish_depth_debug = bool(self.declare_parameter(
            "publish_depth_debug", True).value)
        self.depth_debug_topic = str(self.declare_parameter(
            "depth_debug_topic", "~/depth_debug/compressed").value)

        # ---- camera model -------------------------------------------------
        # camera_info gives fx/fy/cx/cy; the R04M publishes an *uncalibrated*
        # CameraInfo, so when it never arrives (or is all zeros) the intrinsics
        # are estimated from the horizontal FOV of the lens.
        self.camera_info_topic = str(self.declare_parameter(
            "camera_info_topic", "/header_camera/camera_info").value)
        self.camera_frame = str(self.declare_parameter(
            "camera_frame", "head_camera_link").value)
        self.camera_hfov_deg = float(self.declare_parameter(
            "camera_hfov_deg", 60.0).value)
        # Extra rotation between the URDF camera link and the optical frame
        # (REP103: x right, y down, z forward), as "roll pitch yaw" degrees.
        # This robot's URDF head link is a *body* frame (x forward, y left,
        # z up), so the default below rotates it into the optical convention.
        # Set "0 0 0" if your TF frame is already an optical frame.
        self._camera_rpy = self._parse_rpy(
            self.declare_parameter("camera_rpy_deg", "0 -90 90").value)
        self._camera_correction_cache = None
        self._camera_correction_key = None
        self._camera_lookup_block_until = 0.0
        self._ext_cache_key = None
        self._ext_cache_val = None
        # Live roll/pitch/yaw offset (radians) from the correction topic.
        self._extrinsic_correction = self._camera_offset_rpy
        self._cloud_uv = None
        self._cloud_debug_points = 0
        self._cloud_sync_ms = None
        # Per-frame cache of the projected scan (used by both the ankle filter
        # and the debug overlay) so TF is only consulted once per image.
        self._scan_proj_key = None
        self._scan_proj = None
        # Cache for the lidar ring plane in the cloud frame, plus the number of
        # ring points dropped from the last centroid computation.
        self._lidar_plane_key = None
        self._lidar_plane_val = None
        self._cloud_ring_dropped = 0
        # Frame stamped on the incoming images; used as a fallback when the
        # configured camera_frame is not in TF (this robot's URDF spells the
        # head link "head_camer_Link" while usb_cam stamps "head_camera_link").
        self._image_frame = ""
        self._resolved_camera_frame = None
        self.target_frame = str(self.declare_parameter("target_frame", "odom").value)
        # Explicit intrinsics override camera_info (0 = take it from camera_info).
        _fx = float(self.declare_parameter("fx", 0.0).value)
        _fy = float(self.declare_parameter("fy", 0.0).value)
        _cx = float(self.declare_parameter("cx", 0.0).value)
        _cy = float(self.declare_parameter("cy", 0.0).value)
        self._intrinsics = (_fx, _fy, _cx, _cy) if min(_fx, _fy) > 0.0 else None
        # Resolution the intrinsics were measured at (scaled to the frame).
        self._intrinsics_size = None
        self._intrinsics_locked = self._intrinsics is not None
        self._intrinsics_logged = False
        self._warned_intrinsics = False

        self._target_point = (point_x, point_y) if point_x >= 0 and point_y >= 0 else None
        self._identity_fps = self.fps / self._stride
        self.tracker = None
        self._tfbuf = None
        self._tfl = None

        # Private ("~") names expand to /<namespace>/<node_name>/..., i.e.
        # /person_tracker/target_box, /person_tracker/status, ...
        self.box_pub = self.create_publisher(Float32MultiArray, "~/target_box", 10)
        self.track_id_pub = self.create_publisher(Int32, "~/target_track_id", 10)
        self.similarity_pub = self.create_publisher(Float32, "~/similarity", 10)
        self.status_pub = self.create_publisher(String, "~/status", 10)
        self.debug_pub = None
        if self.publish_debug_image:
            self.debug_pub = self.create_publisher(CompressedImage, self.debug_image_topic, 1)
            self.get_logger().info(
                f"Debug image: {self.debug_image_topic} "
                f"({'continuous' if self.debug_always_publish else 'on subscriber'}, "
                f"when_disabled={self.debug_when_disabled}, "
                f"cap={self.debug_fps:.1f} fps)")
        self.position_pub = self.create_publisher(PoseStamped, "~/target_position", 10)
        self.target_points_pub = None
        if self.publish_target_points:
            self.target_points_pub = self.create_publisher(
                PointCloud2, self.target_points_topic, 1)
        self.depth_debug_pub = None
        if self.publish_depth_debug and self.depth_enable:
            self.depth_debug_pub = self.create_publisher(
                CompressedImage, self.depth_debug_topic, 1)

        # A BEST_EFFORT depth-1 subscriber is compatible with both BEST_EFFORT and
        # RELIABLE publishers, and drops stale frames instead of queueing them
        # while the DSP inference runs.
        self.subscription = None
        self._image_kind = None
        self._detect_timer = None
        self._detect_attempts = 0
        if self.image_type in ("raw", "compressed"):
            self._subscribe(self.image_type)
        elif self.image_type == "auto":
            kind = self._detect_image_type()
            if kind is None:
                self.get_logger().info(
                    f"{self.image_topic} is not on the graph yet; waiting for it to appear...")
                self._detect_timer = self.create_timer(0.5, self._try_detect_and_subscribe)
            else:
                self._subscribe(kind)
        else:
            self.get_logger().error(
                f"image_type must be 'auto', 'raw' or 'compressed' (got '{self.image_type}')")

        # --- 3D position sources + TF ---------------------------------------
        self._depth = None            # raw depth view (uint16 mm or float32 m)
        self._depth_unit = None
        self._depth_header = None
        self._depth_recv_time = 0.0
        self._last_depth_debug_time = 0.0
        # Fused cloud history: (stamp_ns, frame_id, Nx3 points), newest last.
        self._clouds = deque(maxlen=max(2, self.pointcloud_history_size))
        self._cloud = None            # newest cloud (debug/legacy accessors)
        self._cloud_frame = ""
        self._cloud_stamp = None
        self._cloud_recv_time = 0.0
        # Set when an image had no cloud close enough in time: the estimate is
        # retried as soon as a matching cloud arrives.
        self._pending_position = None
        self._position_filter = PersonPositionFilter()
        self._last_position_log_time = 0.0
        self._sync_disabled = False
        # Projected points of the last successful estimate (display pixels),
        # drawn on the debug image so the extrinsic can be verified by eye.
        self._person_uv = None
        # Ankle laser filter state: scan history for time matching plus the
        # debug pixels of the selected arc.
        self._scans = deque(maxlen=max(2, self.pointcloud_history_size))
        self._scan_uv = None            # every projected scan point
        self._ankle_uv = None           # selected ankle arc points
        self._ankle_points = None       # selected arc, scan frame (Nx3)
        self._ankle_range = None
        self._ankle_sync_ms = None
        self._ankle_frame = ""
        self._ankle_stamp_ns = 0
        self._ankle_ignored = False
        self._scan_recv_time = 0.0
        self._stage_ms = {}
        self._tf_ms = 0.0
        self._tf_calls = 0
        # Neck-motor state: the received limits, the last value seen on the
        # command topic (to restore it later) and our own last command.
        self._head_lower_limit = None
        self._head_upper_limit = None
        self._head_last_seen = None
        self._head_own_value = None
        self._head_restore_value = None
        self._head_tracking = False
        self._head_last_pub = 0.0
        self._head_warned = False
        # Latest measured joint angle (rad) of the neck, from /joint_states.
        self._head_joint = None
        self._head_joint_recv = 0.0

        if self.pointcloud_enable:
            if self.pointcloud_topic:
                # cloud_merge_node publishes with SensorDataQoS (best effort).
                self.create_subscription(
                    PointCloud2, self.pointcloud_topic, self.on_cloud,
                    qos_profile_sensor_data)
                self.get_logger().info(
                    f"Point cloud: {self.pointcloud_topic} -> {self.target_frame} "
                    f"(camera frame '{self.camera_frame}', "
                    f"box_scale={self.pointcloud_box_scale}, "
                    f"depth_window={self.pointcloud_depth_window} m)")
            else:
                self.get_logger().warning("pointcloud_enable is set but pointcloud_topic is empty")
            if self.extrinsic_correction_topic:
                self.create_subscription(
                    Vector3, self.extrinsic_correction_topic,
                    self.on_extrinsic_correction, 10)
                self.get_logger().info(
                    f"Live camera extrinsic correction on "
                    f"{self.extrinsic_correction_topic} "
                    f"(Vector3: x=roll, y=pitch, z=yaw in degrees)")

        self.ankle_points_pub = None
        if self.ankle_enable and self.ankle_scan_topic:
            self.create_subscription(LaserScan, self.ankle_scan_topic, self.on_scan,
                                     qos_profile_sensor_data)
            if self.publish_ankle_points:
                self.ankle_points_pub = self.create_publisher(
                    PointCloud2, self.ankle_points_topic, 1)
            self.get_logger().info(
                f"Ankle laser filter: {self.ankle_scan_topic} (2D scan projected "
                f"into the image, bottom {self.ankle_bottom_fraction:.0%} of the "
                f"box, k-means(k=2)+mean-shift r={self.ankle_mean_shift_radius:.2f} m)"
                f" -> {self.ankle_points_topic}")

        # --- neck motor: look down while tracking ---------------------------
        self.head_pub = None
        if self.head_track_enable and self.head_position_topic:
            self.head_pub = self.create_publisher(
                Float32, self.head_position_topic, 10)
            # dm_motor_node publishes the limits latched, so subscribe the same
            # way to get them even when we start after the motor node.
            limit_qos = QoSProfile(depth=1,
                                   reliability=ReliabilityPolicy.RELIABLE,
                                   durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.create_subscription(Float32, self.head_lower_limit_topic,
                                     self.on_head_lower_limit, limit_qos)
            self.create_subscription(Float32, self.head_upper_limit_topic,
                                     self.on_head_upper_limit, limit_qos)
            self.create_subscription(Float32, self.head_position_topic,
                                     self.on_head_position, 10)
            # Neck angle feedback: without it the hold would have to fall back to
            # blind periodic re-commanding, which makes the head bounce.
            self.create_subscription(JointState, self.head_joint_topic,
                                     self.on_head_joint_state, 10)
            self.get_logger().info(
                f"Neck motor: while tracking put the head at its "
                f"{self.head_track_target} position via "
                f"{self.head_position_topic} ("
                + ("explicit %.3f)" % self.head_track_position
                   if self.head_track_position else
                   "%s %s %.3f)" % (
                       self.head_upper_limit_topic if self.head_track_target == "down"
                       else self.head_lower_limit_topic,
                       "-" if self.head_track_target == "down" else "+",
                       self.head_track_margin))
                + (f", restore on loss: {self.head_restore_on_lost}"
                   if self.head_restore_on_lost else ""))

        if self.camera_info_topic:
            self.create_subscription(
                CameraInfo, self.camera_info_topic, self.on_camera_info, 1)

        if self.depth_enable:
            depth_qos = QoSProfile(
                depth=1,
                reliability=ReliabilityPolicy.BEST_EFFORT,
                history=HistoryPolicy.KEEP_LAST,
            )
            self.create_subscription(Image, self.depth_topic, self.on_depth, depth_qos)
            self.get_logger().info(
                f"Depth (legacy): {self.depth_topic} -> {self.target_frame} "
                f"(camera frame '{self.camera_frame}', roi_scale={self.depth_roi_scale})")

        self._frame_count = 0
        self._recv_count = 0
        self._dropped = 0
        # (width, height) of the last tracked (flipped) frame: needed to map a
        # box drawn on the raw camera preview onto the tracked image.
        self._frame_wh = None
        self._debug_period = (1.0 / self.debug_fps) if self.debug_fps > 0.0 else 0.0
        self._last_debug_time = 0.0
        self._last_log_time = time.monotonic()
        self._last_fps_time = time.monotonic()
        self._fps_window_start = time.monotonic()
        self._fps_window_frames = 0
        self._measured_fps = 0.0
        self._last_warn_time = 0.0

        # --- arming: services + follower hand-off ---------------------------
        self._enabled = bool(self.enable)
        self._enable_dropped = 0
        self._gate_log_time = 0.0
        self._follower_client = None
        self._follower_client_failed = False
        # Pending follower request: (enabled, deadline). Forwarding is done from
        # a timer instead of inside the service callback, so /person_tracker/enable
        # always answers immediately even when the planner is still starting up
        # (calling wait_for_service() here used to stall the reply).
        self._follower_pending = None
        # Camera lifecycle: want == (tracking armed) or (preview requested).
        self._preview = bool(self.preview)
        self._camera_on = None          # None = unknown (first sync at startup)
        self._camera_clients = {}       # service name -> rclpy client
        self._camera_pending = None     # (start, deadline)
        self.enable_srv = self.create_service(SetBool, "~/enable", self.on_enable)
        self.start_srv = self.create_service(Trigger, "~/start", self.on_start)
        self.stop_srv = self.create_service(Trigger, "~/stop", self.on_stop)
        # Interactive selection: the front end draws a box around a person on
        # the video and calls this once. It enrolls that person, and can arm
        # the tracker and the follower in the same request.
        self.select_box_srv = self.create_service(
            SelectPerson, "~/select_box", self.on_select_box)
        # Camera without tracking, for the app's "draw a box" page.
        self.preview_srv = self.create_service(SetBool, "~/preview", self.on_preview)
        # While nothing is processed (disarmed, or armed but the camera is
        # silent) the pipeline publishes no status. Keep a slow one going anyway:
        # operators (and the app) poll ~/status to see whether tracking is on.
        self._last_status_time = 0.0
        if self._enabled or self._preview:
            self._ensure_tf()
        if self._enabled:
            self._ensure_tracker()
        self._gate_status_timer = self.create_timer(0.5, self._publish_idle_status)
        self._publish_idle_status()
        if self.follower_enable_service:
            self.create_timer(0.2, self._flush_follower_request)
        if self.manage_camera and self.camera_launch_file:
            self.create_timer(0.2, self._flush_camera_request)
            self.get_logger().info(
                "Head camera is managed on demand "
                f"({self.camera_launch_file}); it is started by ~/enable or "
                "~/preview and stopped when neither is set")
            # Sync once: stops a camera left running by a previous session.
            self._update_camera("startup")
        elif self.manage_camera:
            self.get_logger().info(
                "manage_camera is set but camera_launch_file is empty; the head "
                "camera is not managed by this node")
        if self._enabled:
            self.get_logger().info(
                "Tracking is ARMED (enable:=true): processing frames from the start")
        else:
            self.get_logger().info(
                "Tracking is DISARMED (enable:=false): frames are dropped before "
                "decoding and no target is published.\n"
                "  arm   : ros2 service call /person_tracker/enable "
                "std_srvs/srv/SetBool \"{data: true}\"\n"
                "          ros2 service call /person_tracker/start "
                "std_srvs/srv/Trigger\n"
                "  disarm: ros2 service call /person_tracker/stop "
                "std_srvs/srv/Trigger")
        # Say it once, at the very end of __init__: models are loaded and the
        # services are advertised, so a call made before this line just waits on
        # ROS graph discovery and looks like a hang.
        self.get_logger().info(
            "Person tracker READY (services: ~/enable, ~/start, ~/stop, "
            "~/select_box, ~/preview; "
            f"state: {'ARMED' if self._enabled else 'DISARMED'})")

    # -- lazy initialization & arming ----------------------------------------
    def _ensure_tf(self):
        """Lazily create the TF buffer and listener when frames/TF are needed."""
        if self._tfbuf is None:
            self._tfbuf = tf2_ros.Buffer()
        if self._tfl is None:
            self._tfl = tf2_ros.TransformListener(self._tfbuf, self)

    def _ensure_tracker(self):
        """Lazily instantiate QNNPersonTracker on first arming or selection."""
        if self.tracker is not None:
            return self.tracker
        identity_fps = getattr(self, "_identity_fps", self.fps / max(1, self._stride))
        target_point = getattr(self, "_target_point", None)
        self.get_logger().info(
            "Initialising QNN tracker\n"
            f"  detector : {self.detector_model}\n"
            f"  reid     : {self.reid_model}\n"
            f"  topic    : {self.image_topic}\n"
            f"  process  : {identity_fps:.1f} fps (1 of every {self._stride} frames "
            f"of the {self.fps:.0f} fps camera)")
        self.tracker = QNNPersonTracker(
            detector_model=self.detector_model,
            reid_model=self.reid_model,
            imgsz=self.imgsz,
            fps=identity_fps,
            initial_select_seconds=self.initial_select_seconds,
            reselect_after_lost_seconds=self.reselect_after_lost_seconds,
            event_logs=self.event_logs,
            point=target_point,
            reacquire_threshold=self.reacquire_threshold,
            keep_threshold=self.keep_threshold,
            margin=self.identity_margin,
            confirm_frames=self.confirm_frames,
            track_buffer_seconds=self.track_buffer_seconds,
            reid_batch_size=self.reid_batch_size,
            max_tracks=self.max_tracks,
            select_box_min_iou=self.select_box_min_iou,
        )
        return self.tracker

    def _set_enabled(self, enabled):
        """Apply an arm/disarm request; returns the resulting state."""
        enabled = bool(enabled)
        if enabled == self._enabled:
            if enabled:
                self._ensure_tf()
                self._ensure_tracker()
            return self._enabled
        self._enabled = enabled
        self._position_filter.reset()
        if enabled:
            self._ensure_tf()
            was_uninitialized = self.tracker is None
            self._ensure_tracker()
            # Re-arming must enroll whoever is in front of the camera NOW, not
            # re-acquire the person that was being tracked before.
            if not was_uninitialized:
                try:
                    self.tracker.reset()
                except Exception as exc:  # noqa: BLE001 - never kill the node here
                    self._warn_throttled(f"tracker reset failed: {exc}")
            self._pending_position = None
            self._person_uv = None
            self._head_tracking = False
            self._fps_window_start = time.monotonic()
            self._fps_window_frames = 0
            self.get_logger().info("Tracking ARMED")
        else:
            self._pending_position = None
            self._person_uv = None
            self._ankle_uv = None
            self._fps_window_frames = 0
            self._measured_fps = 0.0
            # Release the neck, so a head that was driven down while tracking
            # does not stay there after the person is no longer followed.
            try:
                self._head_follow(False)
            except Exception:  # noqa: BLE001 - optional hardware
                pass
            self.get_logger().info("Tracking DISARMED")
        self._request_follower(enabled)
        # The camera is only held while somebody needs frames.
        self._update_camera("tracking armed" if enabled else "tracking disarmed")
        self._publish_idle_status()
        return self._enabled

    def on_preview(self, request, response):
        """Keep the head camera running without arming tracking.

        The app's "draw a box" page needs a live picture; this starts the
        camera (through launch_manager) without enrolling anybody or arming the
        follower. Disabling it releases the camera unless tracking is armed.
        """
        self._preview = bool(request.data)
        if self._preview:
            self._ensure_tf()
        self._update_camera("preview on" if self._preview else "preview off")
        response.success = True
        response.message = ("head camera preview requested" if self._preview
                            else "head camera preview released")
        return response

    # -- camera lifecycle ----------------------------------------------------
    def _camera_wanted(self):
        return bool(self._enabled or self._preview)

    def _update_camera(self, reason=""):
        """Start/stop the camera launch when the demand changes."""
        if not (self.manage_camera and self.camera_launch_file):
            return
        want = self._camera_wanted()
        if want == self._camera_on:
            return
        self._camera_on = want
        self._camera_pending = (want, time.monotonic()
                                + max(2.0, self.camera_wait_seconds))
        self.get_logger().info(
            f"{'starting' if want else 'stopping'} the head camera ({reason})")

    def _flush_camera_request(self):
        """Send the queued camera start/stop once launch_manager is reachable."""
        pending = self._camera_pending
        if pending is None:
            return
        start, deadline = pending
        service = self.camera_start_service if start else self.camera_stop_service
        if not service:
            self._camera_pending = None
            return
        try:
            client = self._camera_clients.get(service)
            if client is None:
                client = self.create_client(ControlLaunch, service)
                self._camera_clients[service] = client
            if not client.service_is_ready():
                if time.monotonic() > deadline:
                    self._camera_pending = None
                    self._warn_throttled(
                        f"{service} is not available; the head camera was not "
                        f"{'started' if start else 'stopped'} "
                        "(start launch_manager or pass manage_camera:=false)")
                return                     # keep waiting until the deadline
            self._camera_pending = None
            request = ControlLaunch.Request()
            request.launch_file = self.camera_launch_file
            future = client.call_async(request)
            future.add_done_callback(
                lambda done, started=start: self._on_camera_response(done, started))
        except Exception as exc:           # noqa: BLE001 - never kill the node
            self._camera_pending = None
            self._warn_throttled(f"could not reach {service}: {exc}")

    def _on_camera_response(self, future, started):
        try:
            response = future.result()
        except Exception as exc:           # noqa: BLE001 - reported below
            self._warn_throttled(f"camera launch call failed: {exc}")
            return
        if response is None:
            return
        message = (f"head camera {'started' if started else 'stopped'}"
                   if response.success else
                   f"head camera {'start' if started else 'stop'}: "
                   f"{response.message}")
        self.get_logger().info(message)

    def _request_follower(self, enabled):
        """Queue the follower arm/disarm; sent by ``_flush_follower_request``.

        Never blocks: /person_tracker/enable must answer in milliseconds even
        when the planner node is still loading (it needs the Nav2 stack).
        """
        if not self.follower_enable_service:
            return
        self._follower_pending = (bool(enabled),
                                  time.monotonic()
                                  + max(2.0, self.follower_retry_seconds))

    def _flush_follower_request(self):
        """Send a queued arm/disarm to the planner as soon as it is reachable."""
        pending = self._follower_pending
        if pending is None:
            return
        enabled, deadline = pending
        service = self.follower_enable_service
        try:
            if self._follower_client is None:
                self._follower_client = self.create_client(SetBool, service)
            client = self._follower_client
            if not client.service_is_ready():
                if time.monotonic() > deadline:
                    self._follower_pending = None
                    if not self._follower_client_failed:
                        self._follower_client_failed = True
                        self.get_logger().info(
                            f"{service} did not appear within "
                            f"{max(2.0, self.follower_retry_seconds):.1f} s; "
                            f"only tracking was "
                            f"{'armed' if enabled else 'disarmed'}")
                return               # keep waiting until the deadline
            self._follower_client_failed = False
            self._follower_pending = None
            request = SetBool.Request()
            request.data = bool(enabled)
            client.call_async(request)
            self.get_logger().info(
                f"{'armed' if enabled else 'disarmed'} the follower via {service}")
        except Exception as exc:  # noqa: BLE001 - optional dependency
            self._follower_pending = None
            self._warn_throttled(f"could not call {service}: {exc}")

    def _publish_idle_status(self):
        """Keep ``~/status`` alive when no frames are being processed.

        Covers both "disarmed" and "armed but the camera is silent", so a
        caller polling the status topic always sees the current flag instead of
        a stale message from the last processed frame.
        """
        if self._enabled and (time.monotonic() - self._last_status_time) < 1.0:
            return
        try:
            # A box may be queued while no frame is being processed (e.g. the
            # camera is still starting), so report it from the tracker rather
            # than assuming nothing is pending.
            pending_box = (self.tracker.pending_box
                           if (self._enabled and self.tracker is not None) else None)
            offset_roll, offset_pitch, offset_yaw = (
                round(math.degrees(a), 2) for a in self._extrinsic_correction)
            status = {
                "enabled": bool(self._enabled),
                "enable_dropped": int(self._enable_dropped),
                "state": "WAITING_FRAMES" if self._enabled else "DISABLED",
                "target_track_id": None,
                "target_box": None,
                "target_position": None,
                "position_frame": self.target_frame,
                "node_fps": 0.0,
                "head_tracking": False,
                "select_pending": pending_box is not None,
                "select_box": pending_box,
                "preview": bool(self._preview),
                "camera_managed": bool(self.manage_camera and self.camera_launch_file),
                "camera_on": self._camera_on,
                # The app's cross buttons step these values, so they must be
                # available while tracking is still disarmed (preview only).
                "camera_extrinsic_correction_deg": [offset_roll, offset_pitch,
                                                    offset_yaw],
                "camera_offset_file": self.camera_offset_file or None,
            }
            self.status_pub.publish(String(data=json.dumps(status, ensure_ascii=False)))
            self._last_status_time = time.monotonic()
        except Exception:  # noqa: BLE001 - status is advisory only
            pass

    def _call_follower(self, enabled):
        """Deprecated shim kept for callers of the old blocking helper."""
        self._request_follower(enabled)

    def on_enable(self, request, response):
        state = self._set_enabled(request.data)
        response.success = True
        response.message = "person tracking enabled" if state else "person tracking disabled"
        return response

    def on_start(self, _request, response):
        self._set_enabled(True)
        response.success = True
        response.message = "person tracking enabled (follower armed as well)"
        return response

    def on_stop(self, _request, response):
        self._set_enabled(False)
        response.success = True
        response.message = "person tracking disabled (follower disarmed as well)"
        return response

    def on_select_box(self, request, response):
        """Follow the person the operator drew a box around.

        Selection is not applied here: the box is queued on the tracker and
        matched against the candidates of the next processed frame (best IoU,
        with a "contains the box centre" fallback), so the operator never has
        to hit a specific frame. ``box_in_raw_image`` says whether the box
        comes from the raw camera topic instead of ``~/debug/compressed``; the
        frame is flipped 180 degrees before tracking, so such a box is rotated
        the same way.

        Arming happens first because ``_set_enabled(True)`` resets the tracker
        (and would drop a box queued before it).
        """
        try:
            x1, y1, x2, y2 = (float(v) for v in request.box)
        except (TypeError, ValueError):
            response.success = False
            response.message = "box must be [x1, y1, x2, y2] in pixels"
            response.track_id = -1
            return response
        x1, x2 = sorted((x1, x2))
        y1, y2 = sorted((y1, y2))
        if request.box_in_raw_image:
            width, height = self._frame_wh or (0, 0)
            if width <= 0 or height <= 0:
                response.success = False
                response.message = ("no frame received yet; cannot map raw-image "
                                    "coordinates onto the tracked image")
                response.track_id = -1
                return response
            x1, y1, x2, y2 = (width - 1 - x2, height - 1 - y2,
                              width - 1 - x1, height - 1 - y1)
        if x2 - x1 < 4.0 or y2 - y1 < 8.0:
            response.success = False
            response.message = f"selection box too small: {x2 - x1:.0f}x{y2 - y1:.0f} px"
            response.track_id = -1
            return response

        if request.enable_tracking and not self._enabled:
            self._set_enabled(True)
        self._ensure_tf()
        self._ensure_tracker()
        try:
            self.tracker.request_box((x1, y1, x2, y2), self.select_box_hold_seconds)
        except ValueError as exc:
            response.success = False
            response.message = str(exc)
            response.track_id = -1
            return response
        if request.enable_follow:
            self._request_follower(True)

        self.get_logger().info(
            f"Interactive selection queued: box ({x1:.0f},{y1:.0f})-"
            f"({x2:.0f},{y2:.0f}) px, hold {self.select_box_hold_seconds:.1f} s, "
            f"tracking={'ARMED' if self._enabled else 'DISARMED'}, "
            f"follow={'on' if request.enable_follow else 'unchanged'}")
        response.success = True
        response.message = ("box accepted; it is matched against the next "
                            "frame's detections")
        if not self._enabled:
            response.message += " (tracking is still DISARMED: set enable_tracking)"
        response.track_id = -1
        return response

    # -- subscription helpers ------------------------------------------------
    def _detect_image_type(self):
        """Return 'compressed'/'raw' for self.image_topic, or None if absent."""
        for name, types in self.get_topic_names_and_types():
            if name != self.image_topic:
                continue
            # Check CompressedImage first: "CompressedImage".endswith("Image").
            if any(t.endswith("CompressedImage") for t in types):
                return "compressed"
            if any(t.endswith("Image") for t in types):
                return "raw"
        return None

    def _stop_detect_timer(self):
        if self._detect_timer is not None:
            self.destroy_timer(self._detect_timer)
            self._detect_timer = None

    def _try_detect_and_subscribe(self):
        kind = self._detect_image_type()
        if kind is not None:
            self._stop_detect_timer()
            self._subscribe(kind)
            return
        self._detect_attempts += 1
        if self._detect_attempts < self._AUTO_DETECT_ATTEMPTS:
            return
        # Some drivers (the R04M usb_cam, for one) only create their publisher
        # once somebody subscribes, so the topic never appears in the graph and
        # waiting is pointless. Fall back to a default and say so.
        self._stop_detect_timer()
        self.get_logger().warning(
            f"{self.image_topic} never appeared on the graph; falling back to "
            f"image_type:='{self._AUTO_FALLBACK}'. Pass image_type:=raw|compressed "
            "explicitly if that is wrong.")
        self._subscribe(self._AUTO_FALLBACK)

    def _subscribe(self, kind):
        qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
        )
        msg_type = Image if kind == "raw" else CompressedImage
        self.subscription = self.create_subscription(
            msg_type, self.image_topic, self.on_image, qos)
        self._image_kind = kind
        self.get_logger().info(
            f"Subscribed to {self.image_topic} as {msg_type.__module__}.{msg_type.__name__}; "
            "waiting for frames...")

    # -- helpers -------------------------------------------------------------
    def _warn_throttled(self, message, period=5.0):
        now = time.monotonic()
        if now - self._last_warn_time >= period:
            self._last_warn_time = now
            self.get_logger().warning(message)

    def _to_bgr(self, msg):
        """Convert either message type into a contiguous OpenCV BGR frame."""
        if isinstance(msg, CompressedImage):
            return cv2.imdecode(np.frombuffer(bytes(msg.data), dtype=np.uint8), cv2.IMREAD_COLOR)
        encoding = getattr(msg, "encoding", "")
        height, width, step = int(msg.height), int(msg.width), int(msg.step)
        if height <= 0 or width <= 0:
            return None
        channels = {"bgr8": 3, "rgb8": 3, "bgra8": 4, "rgba8": 4, "mono8": 1}.get(encoding)
        if channels is None:
            self._warn_throttled(f"unsupported image encoding '{encoding}'")
            return None
        buf = np.frombuffer(bytes(msg.data), dtype=np.uint8)
        row = step if step >= width * channels else width * channels
        try:
            planar = buf[: height * row].reshape(height, row)
        except ValueError:
            return None
        pixels = planar[:, : width * channels].reshape(height, width, channels)
        if encoding == "bgr8":
            return np.array(pixels)                      # writable copy of the view
        if encoding == "rgb8":
            return cv2.cvtColor(pixels, cv2.COLOR_RGB2BGR)
        if encoding == "bgra8":
            return cv2.cvtColor(pixels, cv2.COLOR_BGRA2BGR)
        if encoding == "rgba8":
            return cv2.cvtColor(pixels, cv2.COLOR_RGBA2BGR)
        return cv2.cvtColor(pixels.reshape(height, width), cv2.COLOR_GRAY2BGR)

    # -- camera model ---------------------------------------------------------
    def on_camera_info(self, msg):
        """Keep the intrinsics that match the camera resolution."""
        if self._intrinsics_locked:
            return
        k = msg.k
        # usb_cam publishes an identity/zero K when camera_info_url is empty, so
        # require plausible focal lengths before trusting the message.
        if k[0] > 10.0 and k[4] > 10.0:
            self._intrinsics = (float(k[0]), float(k[4]), float(k[2]), float(k[5]))
            self._intrinsics_size = (int(msg.width), int(msg.height))
            if not self._intrinsics_logged:
                self._intrinsics_logged = True
                self.get_logger().info(
                    f"Intrinsics from {self.camera_info_topic}: fx={k[0]:.1f} "
                    f"fy={k[4]:.1f} cx={k[2]:.1f} cy={k[5]:.1f} "
                    f"({msg.width}x{msg.height})")
            return
        if not self._warned_intrinsics:
            self._warned_intrinsics = True
            self.get_logger().warning(
                f"{self.camera_info_topic} is uncalibrated (fx={k[0]:.1f}); "
                f"estimating intrinsics from camera_hfov_deg={self.camera_hfov_deg:.1f}")

    def _intrinsics_for(self, frame_shape):
        """Intrinsics matching the sensor image size of ``frame_shape``."""
        height, width = frame_shape
        if self._intrinsics is not None:
            fx, fy, cx, cy = self._intrinsics
            ref = self._intrinsics_size
            if ref and ref[0] > 0 and width > 0 and ref[0] != width:
                scale = float(width) / float(ref[0])
                fx, fy, cx, cy = fx * scale, fy * scale, cx * scale, cy * scale
            return fx, fy, cx, cy
        # No usable camera_info: pinhole model from the horizontal FOV.
        hfov = math.radians(min(170.0, max(10.0, self.camera_hfov_deg)))
        fx = fy = (width / 2.0) / max(math.tan(hfov / 2.0), 1e-6)
        return fx, fy, (width - 1) / 2.0, (height - 1) / 2.0

    @staticmethod
    def _parse_rpy(value):
        """'r p y' (degrees) -> (r, p, y) in radians; unparsable -> zeros."""
        parts = str(value).replace(",", " ").split()
        try:
            roll, pitch, yaw = (float(parts[i]) for i in range(3))
        except (IndexError, ValueError):
            return (0.0, 0.0, 0.0)
        return (math.radians(roll), math.radians(pitch), math.radians(yaw))

    @staticmethod
    def _rpy_matrix(rpy):
        """(roll, pitch, yaw) radians -> Rz @ Ry @ Rx (body-frame convention)."""
        roll, pitch, yaw = rpy
        if not any(abs(a) > 1e-9 for a in rpy):
            return np.eye(3)
        cr, sr = math.cos(roll), math.sin(roll)
        cp, sp = math.cos(pitch), math.sin(pitch)
        cy, sy = math.cos(yaw), math.sin(yaw)
        rx = np.array([[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]])
        ry = np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]])
        rz = np.array([[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]])
        return rz @ ry @ rx

    def on_extrinsic_correction(self, msg):
        """Update the camera offset (degrees) at runtime and store it on disk."""
        correction = (math.radians(float(msg.x)), math.radians(float(msg.y)),
                      math.radians(float(msg.z)))
        self._extrinsic_correction = correction
        self._camera_correction_cache = None       # force a recompute
        self.get_logger().info(
            f"camera extrinsic correction: roll={msg.x:.2f} pitch={msg.y:.2f} "
            f"yaw={msg.z:.2f} deg (applied on top of camera_rpy_deg)")
        # Keep ros2 param get/set and the next start in sync with what is used.
        self._update_camera_offset_param(correction)
        self._save_camera_offset(correction)

    def _load_camera_offset(self):
        """Read (roll, pitch, yaw) radians from camera_offset_file, or None."""
        if not self.camera_offset_file or not self.camera_offset_autoload:
            return None
        try:
            with open(self.camera_offset_file, "r", encoding="utf-8") as handle:
                text = handle.read()
        except OSError:
            return None
        values = {}
        for line in text.splitlines():
            line = line.split("#", 1)[0].strip()
            if ":" not in line:
                continue
            key, _, raw = line.partition(":")
            key = key.strip()
            if key not in ("roll_deg", "pitch_deg", "yaw_deg"):
                continue
            try:
                values[key] = float(raw.strip().strip("'\""))
            except ValueError:
                self.get_logger().warning(
                    f"ignoring malformed camera offset file "
                    f"{self.camera_offset_file}: bad {key}")
                return None
        if len(values) != 3:
            return None
        return tuple(math.radians(values[key]) for key in
                     ("roll_deg", "pitch_deg", "yaw_deg"))

    def _save_camera_offset(self, rpy_rad):
        """Write the offset (radians) to camera_offset_file for the next start."""
        if not self.camera_offset_file:
            return
        degrees = tuple(round(math.degrees(a), 3) for a in rpy_rad)
        if self._camera_offset_saved_deg == degrees:
            return
        path = self.camera_offset_file
        body = (
            "# aid_person_follow person_tracker camera extrinsic offset (degrees)\n"
            "# Written by /person_tracker/camera_extrinsic_correction and loaded\n"
            "# automatically on the next start. Delete this file to fall back to\n"
            "# the camera_offset_deg launch argument.\n"
            f"roll_deg: {degrees[0]:.3f}\n"
            f"pitch_deg: {degrees[1]:.3f}\n"
            f"yaw_deg: {degrees[2]:.3f}\n"
            f"updated: {time.strftime('%Y-%m-%dT%H:%M:%S')}\n")
        tmp_path = path + ".tmp"
        try:
            directory = os.path.dirname(path)
            if directory:
                os.makedirs(directory, exist_ok=True)
            with open(tmp_path, "w", encoding="utf-8") as handle:
                handle.write(body)
            os.replace(tmp_path, path)     # atomic: never leaves a torn file
        except OSError as exc:
            self.get_logger().warning(
                f"cannot save camera offset to {path}: {exc}")
            return
        self._camera_offset_saved_deg = degrees
        self.get_logger().info(
            f"camera offset saved to {path} (roll={degrees[0]:+.2f} "
            f"pitch={degrees[1]:+.2f} yaw={degrees[2]:+.2f} deg)")

    def _update_camera_offset_param(self, rpy_rad):
        """Mirror the effective offset into the camera_offset_deg parameter."""
        text = " ".join(f"{math.degrees(a):.3f}" for a in rpy_rad)
        try:
            self.set_parameters([Parameter("camera_offset_deg", value=text)])
        except Exception:  # noqa: BLE001 - read-only/fixed type is not fatal
            pass

    def _camera_correction(self):
        """Rotation from the URDF camera link to the optical frame (REP103).

        Composed as ``optical_from_link @ link_offset`` where ``link_offset``
        comes from the correction topic, so a live pitch tweak rotates the
        camera like a real gimbal.
        """
        key = self._extrinsic_correction
        if self._camera_correction_cache is None or self._camera_correction_key != key:
            self._camera_correction_key = key
            self._camera_correction_cache = (
                self._rpy_matrix(self._camera_rpy) @ self._rpy_matrix(key))
        return self._camera_correction_cache


    def _lookup_matrix(self, parent, child, stamp=None, warn=True):
        """TF ``parent <- child`` as (R, t) numpy pair, or None."""
        candidates = [stamp, Time()] if stamp is not None else [Time()]
        t_start = time.perf_counter()
        try:
            return self._lookup_matrix_impl(parent, child, candidates, warn=warn)
        finally:
            if self.debug_timing:
                self._tf_ms += (time.perf_counter() - t_start) * 1e3
                self._tf_calls += 1

    def _lookup_matrix_impl(self, parent, child, candidates, warn=True):
        if self._tfbuf is None:
            return None
        last_exc = None
        for candidate in candidates:
            try:
                # A stamped lookup against a transform that does not cover that
                # instant blocks for the whole timeout before throwing. Ask
                # can_transform with a zero timeout first: it returns instantly,
                # so falling back to the latest transform costs nothing.
                if not self._tfbuf.can_transform(parent, child, candidate,
                                                 Duration(seconds=0.0)):
                    continue
                tf = self._tfbuf.lookup_transform(
                    parent, child, candidate, Duration(seconds=self.tf_timeout))
            except Exception as exc:            # noqa: BLE001 - reported below
                last_exc = exc
                continue
            return (np.array(quat_to_rot(tf.transform.rotation)),
                    np.array([tf.transform.translation.x,
                              tf.transform.translation.y,
                              tf.transform.translation.z]))
        if warn:
            self._warn_throttled(f"TF {parent} <- {child} unavailable: {last_exc}")
        return None

    def _display_projection(self, u, v, frame_shape):
        if self.projection_rotate_180:
            height, width = frame_shape
            return width - 1.0 - u, height - 1.0 - v
        return u, v

    def _box_to_sensor(self, box, frame_shape):
        """Target box in *sensor* pixel coordinates (display flips undone).

        Only the legacy depth path needs this: the depth image is raw sensor
        data, while the detector's box is in the flipped display frame.
        """
        fh, fw = frame_shape
        x1, y1, x2, y2 = (float(v) for v in box)
        if self.flip_horizontal:
            x1, x2 = fw - 1.0 - x2, fw - 1.0 - x1
        if self.flip_vertical:
            y1, y2 = fh - 1.0 - y2, fh - 1.0 - y1
        return x1, y1, x2, y2

    # -- fused point cloud -> 3D position --------------------------------------
    #: PointField.datatype -> numpy type character
    _POINT_FIELD_TYPES = {1: "i1", 2: "u1", 3: "i2", 4: "u2",
                          5: "i4", 6: "u4", 7: "f4", 8: "f8"}
    #: Returned by ``_target_position_cloud`` when the cloud is not time-aligned.
    _NEEDS_SYNC = object()

    def _lidar_plane(self, entry):
        """The 2D lidar scan plane as ``(normal, origin)`` in the cloud frame.

        ``base_scan``'s own z axis is the plane normal and its origin lies in
        the plane, so a point ``p`` is a lidar return when
        ``|dot(p - origin, normal)|`` is ~0. Taking both from TF means the test
        survives a remount of the scanner. Returns ``None`` when TF is missing
        or the ring filter is disabled.
        """
        if not self.pointcloud_drop_lidar_ring or not self.lidar_frame:
            return None
        if self.lidar_frame == entry[1]:
            return np.array([0.0, 0.0, 1.0]), np.zeros(3)
        key = (entry[1], entry[0])
        if self._lidar_plane_key == key:
            return self._lidar_plane_val
        tf = self._lookup_matrix_at(entry[1], self.lidar_frame, entry[0], warn=False)
        value = None
        if tf is not None:
            rot, origin = tf
            value = (rot[:, 2].copy(), origin.copy())
        self._lidar_plane_key = key
        self._lidar_plane_val = value
        return value

    def _lidar_plane_z(self, entry):
        """Height of the scan plane in the cloud frame (m), or None."""
        plane = self._lidar_plane(entry)
        return None if plane is None else float(plane[1][2])

    def _drop_lidar_ring(self, points, entry):
        """Remove the cloud points that belong to the 2D lidar ring.

        ``cloud_merge_node`` merges ``/scan`` into ``/merged_points``; the ring
        is a thin plane at ankle height, so those returns fall inside the person
        box and would drag the centroid down and towards the ankles' front
        surface. Returns ``(kept_points, dropped_count)``.
        """
        plane = self._lidar_plane(entry)
        if plane is None or points.size == 0:
            return points, 0
        normal, origin = plane
        distance = np.abs((points - origin) @ normal)
        keep = distance > abs(self.pointcloud_lidar_ring_tolerance)
        dropped = int((~keep).sum())
        if dropped == 0:
            return points, 0
        return points[keep], dropped

    def on_cloud(self, msg):
        if not (self._enabled or self._preview):
            return
        points = self._decode_cloud(msg)
        if points is None or points.size == 0:
            return
        stamp_ns = self._stamp_ns(msg.header.stamp)
        frame = str(msg.header.frame_id)
        self._clouds.append((stamp_ns, frame, points))
        self._cloud = points
        self._cloud_frame = frame
        self._cloud_stamp = msg.header.stamp
        self._cloud_recv_time = time.monotonic()
        # An image may be waiting for exactly this cloud (see _publish).
        self._resolve_pending_position()

    @staticmethod
    def _stamp_ns(stamp):
        """builtin_interfaces/Time -> nanoseconds (0 when unset)."""
        try:
            return int(Time.from_msg(stamp).nanoseconds)
        except Exception:  # noqa: BLE001 - hand-built messages in tests
            return (int(getattr(stamp, "sec", 0)) * 1_000_000_000
                    + int(getattr(stamp, "nanosec", 0)))

    def _select_cloud(self, image_stamp_ns):
        """Cloud whose stamp is closest to the image stamp -> (entry, dt_ms).

        ``dt_ms`` is ``cloud_stamp - image_stamp``: negative means the cloud is
        older than the picture. Returns ``(None, None)`` when no cloud exists.
        """
        if not self._clouds:
            return None, None
        latest = self._clouds[-1]
        if not self.pointcloud_sync or not image_stamp_ns or self._sync_disabled:
            dt = (latest[0] - image_stamp_ns) / 1e6 if image_stamp_ns else None
            return latest, dt
        entry = min(self._clouds, key=lambda item: abs(item[0] - image_stamp_ns))
        dt_ms = (entry[0] - image_stamp_ns) / 1e6
        if abs(dt_ms) > self.sync_max_offset * 1e3:
            # The image and the cloud are stamped from different clocks; syncing
            # would drop every frame, so fall back to "latest" and say so once.
            self._sync_disabled = True
            self.get_logger().warning(
                f"image/cloud stamps differ by {dt_ms / 1e3:.2f} s "
                f"(> sync_max_offset={self.sync_max_offset:.2f} s); "
                f"timestamp sync disabled for {self.pointcloud_topic}")
            return latest, (latest[0] - image_stamp_ns) / 1e6
        return entry, dt_ms

    def _lookup_matrix_at(self, parent, child, stamp_ns, warn=False):
        """``_lookup_matrix`` at an absolute stamp given in nanoseconds."""
        if not stamp_ns:
            return self._lookup_matrix(parent, child, None, warn=warn)
        return self._lookup_matrix(parent, child, Time(nanoseconds=int(stamp_ns)),
                                   warn=warn)

    def _decode_cloud(self, msg):
        """Return an (N, 3) float64 array of the x/y/z fields, or None.

        The cloud is reinterpreted straight from the wire buffer with a numpy
        structured dtype, which is ~10x faster than iterating in Python.
        """
        count = int(msg.width) * int(msg.height)
        if count <= 0:
            return None
        fields = {field.name: field for field in msg.fields}
        endian = ">" if msg.is_bigendian else "<"
        offsets, formats = [], []
        for name in ("x", "y", "z"):
            field = fields.get(name)
            if field is None:
                self._warn_throttled(f"point cloud on {self.pointcloud_topic} has no '{name}' field")
                return None
            base = self._POINT_FIELD_TYPES.get(int(field.datatype))
            if base is None:
                self._warn_throttled(
                    f"point cloud field '{name}' has unsupported datatype {field.datatype}")
                return None
            offsets.append(int(field.offset))
            formats.append(base if base in ("i1", "u1") else endian + base)
        dtype = np.dtype({"names": ["x", "y", "z"], "formats": formats,
                          "offsets": offsets, "itemsize": int(msg.point_step)})
        try:
            raw = np.frombuffer(msg.data, dtype=dtype, count=count)
        except (TypeError, ValueError):
            return None
        points = np.stack([raw["x"], raw["y"], raw["z"]], axis=1).astype(np.float64)
        finite = np.isfinite(points).all(axis=1)
        if not finite.all():
            points = points[finite]
        return points

    def _camera_extrinsic(self, entry, image_stamp_ns=None):
        """(R, t) mapping cloud/scan points into the camera optical frame.

        ``entry`` is a ``(stamp_ns, frame_id, points[, ranges])`` item. With
        motion compensation the robot's own movement between the sensor stamp
        and the image stamp is taken out by cascading through ``sync_frame``:

            T_cam <- sensor = T_cam <- sync(image) @ T_sync <- sensor(stamp)

        The result is memoised for the current frame, because the cloud
        estimate, the ankle filter and the debug overlay all need it and each
        lookup costs a TF query.
        """
        key = (entry[0], entry[1], image_stamp_ns)
        if self._ext_cache_key == key:
            return self._ext_cache_val
        value = self._camera_extrinsic_uncached(entry, image_stamp_ns)
        self._ext_cache_key = key
        self._ext_cache_val = value
        return value

    def _camera_extrinsic_uncached(self, entry, image_stamp_ns=None):
        """Uncached body of :meth:`_camera_extrinsic`."""
        if time.monotonic() < self._camera_lookup_block_until:
            return None
        # Entries are (stamp_ns, frame_id, points[, extra]) for both clouds and
        # scans, so index instead of unpacking.
        cloud_stamp_ns, cloud_frame = entry[0], entry[1]
        candidates = []
        if self._resolved_camera_frame:
            candidates.append(self._resolved_camera_frame)
        else:
            for frame in (self.camera_frame, self._image_frame):
                if frame and frame not in candidates:
                    candidates.append(frame)
        for frame in candidates:
            rot = trans = None
            if (self.pointcloud_motion_compensate and image_stamp_ns
                    and self.sync_frame and self.sync_frame != cloud_frame):
                head = self._lookup_matrix_at(frame, self.sync_frame, image_stamp_ns)
                tail = self._lookup_matrix_at(self.sync_frame, cloud_frame,
                                              cloud_stamp_ns)
                if head is not None and tail is not None:
                    rot = head[0] @ tail[0]
                    trans = head[0] @ tail[1] + head[1]
            if rot is None:
                tf = self._lookup_matrix_at(frame, cloud_frame, cloud_stamp_ns)
                if tf is None:
                    continue
                rot, trans = tf
            if frame != self._resolved_camera_frame:
                self._resolved_camera_frame = frame
                self.get_logger().info(
                    f"Camera frame for the projection: '{frame}' "
                    f"(configured camera_frame='{self.camera_frame}')")
            correction = self._camera_correction()
            # Both the rotation and the translation live in the link frame, so
            # the correction has to be applied to both.
            return correction @ rot, correction @ trans
        # Do not pay the lookup timeouts on every frame while TF is missing.
        self._camera_lookup_block_until = time.monotonic() + 2.0
        self._warn_throttled(
            f"no TF {cloud_frame} <- {' / '.join(candidates) or 'camera'}; "
            "cannot project the point cloud")
        return None

    def _projected_cloud(self, frame_shape, image_stamp_ns=None):
        """Project the whole fused cloud into image pixels.

        Returns ``(u, v, depth)`` arrays of the points that land inside the
        image, or ``None``. Used for the debug overlay only: drawing every
        point (walls, floor, lidar ring) is what makes a mis-tuned camera pitch
        obvious, whereas the target estimate only looks inside the person box.
        """
        if not self.debug_project_cloud:
            return None
        entry, dt_ms = self._select_cloud(image_stamp_ns or 0)
        if entry is None:
            return None
        self._cloud_sync_ms = dt_ms
        cam_tf = self._camera_extrinsic(entry, image_stamp_ns)
        if cam_tf is None:
            return None
        rot, trans = cam_tf
        cam = entry[2] @ rot.T + trans

        depth = cam[:, 2]
        max_range = min(self.debug_cloud_max_range, self.pointcloud_max_range)
        ok = (depth > self.pointcloud_min_range) & (depth < max_range)
        if not np.any(ok):
            return None
        cam, depth = cam[ok], depth[ok]

        height, width = frame_shape
        fx, fy, cx, cy = self._intrinsics_for(frame_shape)
        u = fx * cam[:, 0] / depth + cx
        v = fy * cam[:, 1] / depth + cy
        u, v = self._display_projection(u, v, frame_shape)
        inside = (u >= 0.0) & (u < width) & (v >= 0.0) & (v < height)
        if not np.any(inside):
            return None
        return u[inside], v[inside], depth[inside]

    def _target_position_cloud(self, box, frame_shape, image_stamp_ns=None):
        """Centroid of the cloud points that project inside the person box.

        Returns ``None`` when there is no usable cloud, and the sentinel
        ``self._NEEDS_SYNC`` when the nearest cloud is further from the image
        stamp than ``pointcloud_sync_tolerance`` (the caller then waits for the
        next cloud instead of publishing a smeared position).
        """
        entry, dt_ms = self._select_cloud(image_stamp_ns or 0)
        if entry is None:
            self._warn_throttled(
                f"no point cloud on {self.pointcloud_topic} yet; cannot compute a 3D position")
            return None
        self._cloud_sync_ms = dt_ms
        self._cloud_frame = entry[1]
        self._cloud_stamp = Time(nanoseconds=int(entry[0])).to_msg()
        if time.monotonic() - self._cloud_recv_time > self.pointcloud_max_age:
            self._warn_throttled(
                f"point cloud on {self.pointcloud_topic} is older than "
                f"{self.pointcloud_max_age:.2f} s; skipping")
            return None
        if (self.pointcloud_sync and dt_ms is not None
                and abs(dt_ms) > self.pointcloud_sync_tolerance * 1e3):
            return self._NEEDS_SYNC
        # Extrinsic: camera <- cloud (from TF, optional optical-frame correction).
        cam_tf = self._camera_extrinsic(entry, image_stamp_ns)
        if cam_tf is None:
            return None
        rot, trans = cam_tf
        # The fused cloud also carries the 2D lidar ring; those returns are the
        # same person's ankles and must not be averaged into the centroid.
        points = entry[2]
        points, dropped = self._drop_lidar_ring(points, entry)
        self._cloud_ring_dropped = dropped
        if points.size == 0:
            return None
        cam = points @ rot.T + trans               # (N, 3) in camera coordinates

        depth = cam[:, 2]
        z_ok = (depth > self.pointcloud_min_range) & (depth < self.pointcloud_max_range)
        if not np.any(z_ok):
            return None
        cam, depth = cam[z_ok], depth[z_ok]

        # Intrinsics project the 3D points onto the same pixels the detector saw.
        # A pinhole model yields the geometric (upright, unmirrored) pixel, which
        # is exactly the processed frame the detector/box live in: the flip_*
        # settings undo the mounting, so no extra mapping is needed here.
        fx, fy, cx, cy = self._intrinsics_for(frame_shape)
        u = fx * cam[:, 0] / depth + cx
        v = fy * cam[:, 1] / depth + cy
        u, v = self._display_projection(u, v, frame_shape)

        x1, y1, x2, y2 = (float(value) for value in box)
        scale = min(1.0, max(0.05, self.pointcloud_box_scale))
        if scale < 1.0:
            half_w, half_h = (x2 - x1) * scale / 2.0, (y2 - y1) * scale / 2.0
            mid_u, mid_v = (x1 + x2) / 2.0, (y1 + y2) / 2.0
            x1, y1, x2, y2 = mid_u - half_w, mid_v - half_h, mid_u + half_w, mid_v + half_h

        inside = (u >= x1) & (u <= x2) & (v >= y1) & (v <= y2)
        if int(inside.sum()) < self.pointcloud_min_points:
            self._warn_throttled(
                f"only {int(inside.sum())} cloud points inside the target box "
                f"(need {self.pointcloud_min_points}); no 3D position")
            return None
        cam, u, v, depth = cam[inside], u[inside], v[inside], depth[inside]

        # Keep the nearest dense depth slice: the person is the closest blob in
        # the box, everything behind it (wall, another person) is background.
        if self.pointcloud_depth_window > 0.0:
            bin_size = max(self.pointcloud_depth_bin, 0.02)
            span = max(self.pointcloud_max_range - self.pointcloud_min_range, bin_size)
            bins = int(min(1000, max(1, round(span / bin_size))))
            hist, edges = np.histogram(depth, bins=bins,
                                       range=(self.pointcloud_min_range,
                                              self.pointcloud_min_range + span))
            dense = np.nonzero(hist >= max(1, self.pointcloud_min_points))[0]
            if dense.size:
                nearest = 0.5 * (edges[dense[0]] + edges[dense[0] + 1])
                keep = np.abs(depth - nearest) <= self.pointcloud_depth_window
                if int(keep.sum()) >= self.pointcloud_min_points:
                    cam, u, v, depth = cam[keep], u[keep], v[keep], depth[keep]

        # Centroid, expressed back in the cloud frame (the projection used an
        # optical-frame correction, which must not leak into the target frame).
        centroid_cloud = (cam.mean(axis=0) - trans) @ rot
        target_tf = self._lookup_matrix_at(self.target_frame, entry[1], entry[0])
        if target_tf is None:
            return None
        point = target_tf[0] @ centroid_cloud + target_tf[1]
        centroid_cam = cam.mean(axis=0)

        # Debug aids: draw the selected pixels and publish the selected points.
        step = max(1, u.size // 400)
        self._person_uv = np.stack([u[::step], v[::step]], axis=1)
        self._publish_target_points(cam, (rot, trans))

        return {
            "source": "pointcloud",
            "point": (float(point[0]), float(point[1]), float(point[2])),
            "camera_point": (float(centroid_cam[0]), float(centroid_cam[1]),
                             float(centroid_cam[2])),
            "distance": float(centroid_cam[2]),
            "points": int(cam.shape[0]),
            "uv": (float(u.mean()), float(v.mean())),
        }

    def _publish_target_points(self, cam, cam_tf):
        """Publish the selected points (in the cloud frame) for rviz."""
        if self.target_points_pub is None or not self._cloud_frame:
            return
        if self.target_points_pub.get_subscription_count() == 0:
            return
        try:
            rot, trans = cam_tf
            points = (cam - trans) @ rot          # R^T (p - t): camera -> cloud
            self._publish_cloud_msg(points, self._cloud_frame, self._cloud_stamp,
                                    self.target_points_pub)
        except Exception as exc:  # noqa: BLE001 - debug output must never kill tracking
            self._warn_throttled(f"failed to publish {self.target_points_topic}: {exc}")

    def _publish_cloud_msg(self, points, frame_id, stamp, publisher):
        """Publish an (N, 3) array as PointCloud2 on ``publisher``."""
        cloud = np.ascontiguousarray(np.asarray(points, dtype=np.float32))
        msg = PointCloud2()
        msg.header.frame_id = frame_id
        if stamp is not None:
            msg.header.stamp = stamp
        msg.height = 1
        msg.width = int(cloud.shape[0])
        msg.fields = [
            PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
        ]
        msg.is_bigendian = False
        msg.point_step = 12
        msg.row_step = 12 * msg.width
        msg.is_dense = True
        msg.data = cloud.tobytes()
        publisher.publish(msg)

    # -- ankle laser filter (2D lidar) -----------------------------------------
    # Reference: TeamSOBITS/2d_lidar_person_detection (humble-devel),
    # ``dr_spaam/dr_spaam/utils/utils.py::generate_pseudo_labels``. The 2D lidar
    # only sees the person as an arc at ankle height; that arc is isolated with
    # (a) the bottom half of the detection box, (b) k-means with k=2 on the
    # range to split near person / far background, and (c) mean-shift on xy.
    def on_scan(self, msg):
        if not (self._enabled or self._preview):
            return
        ranges = np.asarray(msg.ranges, dtype=np.float64)
        if ranges.size == 0:
            return
        increment = float(msg.angle_increment)
        if not math.isfinite(increment) or increment == 0.0:
            return
        angles = float(msg.angle_min) + increment * np.arange(ranges.size)
        range_min = max(0.0, float(msg.range_min))
        range_max = float(msg.range_max) if msg.range_max > range_min else np.inf
        # Invalid returns (inf/NaN/0) are dropped here; a scan point with no
        # return must never become a "person" at 0 m.
        valid = np.isfinite(ranges) & (ranges > range_min) & (ranges <= range_max)
        if not np.any(valid):
            return
        ranges = ranges[valid]
        angles = angles[valid]
        points = np.stack([ranges * np.cos(angles), ranges * np.sin(angles),
                           np.zeros_like(ranges)], axis=1)
        self._scans.append((self._stamp_ns(msg.header.stamp),
                            str(msg.header.frame_id), points, ranges))
        self._scan_recv_time = time.monotonic()

    def _select_scan(self, image_stamp_ns):
        """Scan whose stamp is closest to the image stamp -> (entry, dt_ms)."""
        if not self._scans:
            return None, None
        latest = self._scans[-1]
        if not self.pointcloud_sync or not image_stamp_ns or self._sync_disabled:
            dt = ((latest[0] - image_stamp_ns) / 1e6) if image_stamp_ns else None
            return latest, dt
        entry = min(self._scans, key=lambda item: abs(item[0] - image_stamp_ns))
        return entry, (entry[0] - image_stamp_ns) / 1e6

    @staticmethod
    def _kmeans_range_split(values, converge=0.1, max_iter=50):
        """k-means with k=2 on the 1-D range -> mask of the *close* cluster.

        Mirrors the hand-written two-centre loop of the reference
        implementation (``c0``/``c1`` on ``laser_r_inside``).
        """
        if values.size < 2:
            return np.ones(values.size, dtype=bool)
        c0, c1 = float(values.min()), float(values.max())
        if abs(c1 - c0) <= converge:
            return np.ones(values.size, dtype=bool)
        mask = np.abs(values - c0) < np.abs(values - c1)
        for _ in range(max_iter):
            prev0, prev1 = c0, c1
            mask = np.abs(values - c0) < np.abs(values - c1)
            if not mask.any() or mask.all():
                return mask
            c0 = float(values[mask].mean())
            c1 = float(values[~mask].mean())
            if abs(c0 - prev0) <= converge and abs(c1 - prev1) <= converge:
                break
        return np.abs(values - c0) < np.abs(values - c1)

    def _mean_shift_cluster(self, xy, seed, radius, converge=0.1, max_iter=50):
        """Mean-shift on xy; returns (center, mask) of the converged cluster."""
        center = np.asarray(seed, dtype=np.float64)
        mask = np.linalg.norm(xy - center, axis=1) < radius
        for _ in range(max_iter):
            mask = np.linalg.norm(xy - center, axis=1) < radius
            if not mask.any():
                return center, mask
            new_center = xy[mask].mean(axis=0)
            if np.linalg.norm(new_center - center) <= converge:
                center = new_center
                break
            center = new_center
        return center, np.linalg.norm(xy - center, axis=1) < radius

    def _projected_scan(self, image_stamp_ns, frame_shape):
        """Project the selected scan into the image.

        Returns a dict with the projected pixels (``u``/``v``) and the index of
        the corresponding scan points, or ``None``.
        """
        entry, dt_ms = self._select_scan(image_stamp_ns)
        if entry is None:
            return None
        self._ankle_sync_ms = dt_ms
        stamp_ns, frame, points, ranges = entry
        cam_tf = self._camera_extrinsic(entry, image_stamp_ns)
        if cam_tf is None:
            return None
        rot, trans = cam_tf
        cam = points @ rot.T + trans
        depth = cam[:, 2]
        keep = depth > 1e-3
        if not np.any(keep):
            return None
        height, width = frame_shape
        fx, fy, cx, cy = self._intrinsics_for(frame_shape)
        u = fx * cam[:, 0] / np.where(keep, depth, 1.0) + cx
        v = fy * cam[:, 1] / np.where(keep, depth, 1.0) + cy
        u, v = self._display_projection(u, v, frame_shape)
        keep &= (u >= 0) & (u < width) & (v >= 0) & (v < height)
        if not np.any(keep):
            return None
        return {"u": u[keep], "v": v[keep], "index": np.nonzero(keep)[0],
                "entry": entry, "dt_ms": dt_ms}

    def _projected_scan_cached(self, image_stamp_ns, frame_shape):
        """``_projected_scan`` memoised for the current image frame.

        The ankle filter and the debug overlay both need the projection; the
        memo keeps the TF lookups at one set per frame instead of two, which
        matters because a missed lookup blocks for ``tf_timeout``.
        """
        key = (image_stamp_ns, frame_shape)
        if self._scan_proj_key != key:
            self._scan_proj_key = key
            self._scan_proj = self._projected_scan(image_stamp_ns, frame_shape)
        return self._scan_proj

    def _ankle_cluster(self, box, image_stamp_ns, frame_shape):
        """Isolate the ankle arc of the tracked person.

        Steps follow ``generate_pseudo_labels`` from the reference repo:
        keep the scan points that project into the bottom part of the box, drop
        far returns, split near/far with k-means (k=2) on the range, then
        mean-shift from the near cluster to end up with one person's ankles.
        """
        projected = self._projected_scan_cached(image_stamp_ns, frame_shape)
        if projected is None:
            return None
        stamp_ns, frame, points, ranges = projected["entry"]
        if (self.ankle_scan_max_age > 0.0 and self._scan_recv_time > 0.0
                and time.monotonic() - self._scan_recv_time > self.ankle_scan_max_age):
            self._warn_throttled(
                f"no recent scan on {self.ankle_scan_topic}; ankle filter skipped")
            return None

        u, v = projected["u"], projected["v"]
        index = projected["index"]
        x1, y1, x2, y2 = (float(value) for value in box)
        bottom = y1 + min(0.95, max(0.0, self.ankle_bottom_fraction)) * (y2 - y1)
        inside = (u >= x1) & (u <= x2) & (v >= bottom) & (v <= y2)
        # Same "no return" guard as the reference (< 20 m instead of the 26 m
        # padding value their dataset uses).
        inside &= ranges[index] < self.ankle_max_range
        count = int(inside.sum())
        if count < max(2, self.ankle_min_points):
            return None

        sel = index[inside]
        sel_ranges = ranges[sel]
        xy = points[sel, :2]

        near = self._kmeans_range_split(sel_ranges, converge=self.ankle_converge)
        if not near.any() or near.all():
            near = np.ones(sel_ranges.size, dtype=bool)
        seed = xy[near].mean(axis=0)
        center, cluster = self._mean_shift_cluster(
            xy, seed, self.ankle_mean_shift_radius, converge=self.ankle_converge)
        if int(cluster.sum()) < max(2, self.ankle_min_points):
            return None
        extent = float(max(np.ptp(xy[cluster, 0]), np.ptp(xy[cluster, 1])))
        if self.ankle_max_width > 0.0 and extent > self.ankle_max_width:
            # A long, flat run is a wall/furniture edge, not a pair of ankles.
            return None

        centroid_scan = np.array([center[0], center[1], 0.0])
        target_tf = self._lookup_matrix_at(self.target_frame, frame, stamp_ns)
        if target_tf is None:
            return None
        point = target_tf[0] @ centroid_scan + target_tf[1]

        self._ankle_uv = np.stack([projected["u"][inside][cluster],
                                   projected["v"][inside][cluster]], axis=1)
        self._ankle_points = points[sel][cluster].copy()
        self._ankle_range = float(np.mean(sel_ranges[cluster]))
        self._ankle_frame = frame
        self._ankle_stamp_ns = stamp_ns
        self._publish_ankle_points()

        return {
            "source": "ankle",
            "point": (float(point[0]), float(point[1]), float(point[2])),
            "points": int(cluster.sum()),
            "distance": self._ankle_range,
            "range": self._ankle_range,
            "uv": (float(self._ankle_uv[:, 0].mean()),
                   float(self._ankle_uv[:, 1].mean())),
        }

    def _publish_ankle_points(self):
        """Publish the selected ankle arc (scan frame) for rviz/inspection."""
        if self.ankle_points_pub is None or self._ankle_points is None:
            return
        if self.ankle_points_pub.get_subscription_count() == 0:
            return
        try:
            stamp = Time(nanoseconds=int(self._ankle_stamp_ns)).to_msg()
            self._publish_cloud_msg(self._ankle_points, self._ankle_frame, stamp,
                                    self.ankle_points_pub)
        except Exception as exc:  # noqa: BLE001 - debug output never kills tracking
            self._warn_throttled(f"failed to publish {self.ankle_points_topic}: {exc}")

    # -- depth image -> 3D position (legacy) -----------------------------------
    def on_depth(self, msg):
        depth, unit = self._decode_depth(msg)
        if depth is None:
            return
        self._depth = depth
        self._depth_unit = unit
        self._depth_header = msg.header
        self._depth_recv_time = time.monotonic()

    def _decode_depth(self, msg):
        """Return (view of the depth frame, 'mm'|'m'), or (None, None).

        The frame is kept in its native dtype and only the sampled ROI is
        converted, so a 640x400 depth frame costs almost nothing per callback.
        """
        height, width, step = int(msg.height), int(msg.width), int(msg.step)
        if height <= 0 or width <= 0:
            return None, None
        try:
            if msg.encoding in ("16UC1", "mono16"):
                raw = np.frombuffer(msg.data, dtype=np.uint16)
                row = max(step // 2, width)
                return raw[: height * row].reshape(height, row)[:, :width], "mm"
            if msg.encoding == "32FC1":
                raw = np.frombuffer(msg.data, dtype=np.float32)
                row = max(step // 4, width)
                return raw[: height * row].reshape(height, row)[:, :width], "m"
        except ValueError:
            return None, None
        self._warn_throttled(f"unsupported depth encoding '{msg.encoding}'")
        return None, None

    def _target_position_depth(self, box, frame_shape):
        """Average depth inside the target box -> 3D point in ``target_frame``."""
        if self._depth is None or self._intrinsics is None:
            return None
        if time.monotonic() - self._depth_recv_time > self.depth_max_age:
            self._warn_throttled("no recent depth frame; cannot compute a 3D position")
            return None
        depth = self._depth
        dh, dw = depth.shape
        fh, fw = frame_shape
        # Undo the display flips so the box matches the sensor image again.
        x1, y1, x2, y2 = self._box_to_sensor(box, frame_shape)
        # Scale from the processed frame to the depth image (both 640x400 on the
        # Aurora pair, but do not rely on it).
        x1, x2 = x1 * dw / fw, x2 * dw / fw
        y1, y2 = y1 * dh / fh, y2 * dh / fh
        bx1 = int(np.clip(np.floor(x1), 0, dw - 1))
        by1 = int(np.clip(np.floor(y1), 0, dh - 1))
        bx2 = int(np.clip(np.ceil(x2), bx1 + 1, dw))
        by2 = int(np.clip(np.ceil(y2), by1 + 1, dh))
        # Sample only the central part: box edges catch background and skew the mean.
        cu, cvv = (x1 + x2) / 2.0, (y1 + y2) / 2.0
        half_w = (x2 - x1) * self.depth_roi_scale / 2.0
        half_h = (y2 - y1) * self.depth_roi_scale / 2.0
        u1 = int(np.clip(cu - half_w, 0, dw - 1))
        u2 = int(np.clip(cu + half_w, u1 + 1, dw))
        v1 = int(np.clip(cvv - half_h, 0, dh - 1))
        v2 = int(np.clip(cvv + half_h, v1 + 1, dh))
        roi = depth[v1:v2, u1:u2]
        if roi.size == 0:
            return None
        roi_m = roi.astype(np.float32)
        if self._depth_unit == "mm":
            roi_m *= self.depth_scale
        valid = roi_m[(roi_m >= self.depth_min) & (roi_m <= self.depth_max)]
        if valid.size < self.depth_min_pixels:
            self._warn_throttled(
                f"only {valid.size} valid depth pixels in the target box "
                f"(need {self.depth_min_pixels}); no 3D position")
            return None
        depth_m = float(valid.mean()) if self.depth_stat == "mean" else float(np.median(valid))
        fx, fy, cx, cy = self._intrinsics_for(frame_shape)
        u = (u1 + u2 - 1) / 2.0
        v = (v1 + v2 - 1) / 2.0
        camera_point = ((u - cx) * depth_m / fx, (v - cy) * depth_m / fy, depth_m)
        point = self._to_target_frame(camera_point)
        if point is None:
            return None
        return {
            "source": "depth",
            "depth_m": depth_m,
            "valid_ratio": float(valid.size) / float(roi.size),
            "camera_point": camera_point,
            "point": point,
            "box_depth": (bx1, by1, bx2, by2),
            "roi": (u1, v1, u2, v2),
        }

    def _to_target_frame(self, point):
        if self._tfbuf is None:
            return None
        try:
            tf = self._tfbuf.lookup_transform(
                self.target_frame, self.camera_frame, Time(), Duration(seconds=0.05))
        except Exception as exc:
            self._warn_throttled(
                f"TF {self.target_frame} <- {self.camera_frame} unavailable: {exc}")
            return None
        t = tf.transform.translation
        rx, ry, rz = quat_rotate(tf.transform.rotation, point)
        return (rx + t.x, ry + t.y, rz + t.z)

    def _publish_depth_debug(self, info):
        """Draw the target box on a colourised depth image."""
        if self.depth_debug_pub is None:
            return
        if self.depth_debug_pub.get_subscription_count() == 0:
            return
        now = time.monotonic()
        if now - self._last_depth_debug_time < self._debug_period:
            return
        self._last_depth_debug_time = now
        depth_m = self._depth.astype(np.float32)
        if self._depth_unit == "mm":
            depth_m *= self.depth_scale
        scaled = np.clip(depth_m / max(self.depth_max, 1e-6), 0.0, 1.0)
        vis = cv2.applyColorMap((scaled * 255.0).astype(np.uint8), cv2.COLORMAP_JET)
        bx1, by1, bx2, by2 = info["box_depth"]
        cv2.rectangle(vis, (bx1, by1), (bx2 - 1, by2 - 1), (255, 255, 255), 2)
        u1, v1, u2, v2 = info["roi"]
        cv2.rectangle(vis, (u1, v1), (u2 - 1, v2 - 1), (0, 0, 0), 1)
        cv2.putText(vis, f"{info['depth_m']:.2f} m", (bx1, max(16, by1 - 6)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
        ok, encoded = cv2.imencode(
            ".jpg", vis, [int(cv2.IMWRITE_JPEG_QUALITY), self.debug_jpeg_quality])
        if not ok:
            return
        msg = CompressedImage()
        msg.header = self._depth_header
        msg.format = "jpeg"
        msg.data = encoded.tobytes()
        self.depth_debug_pub.publish(msg)

    def on_image(self, msg):
        # Disarmed: drop the frame before anything expensive happens. This is
        # the difference between ~0 % and ~60 % of one CPU core plus the DSP.
        if not self._enabled:
            self._enable_dropped += 1
            now = time.monotonic()
            if now - self._gate_log_time > 30.0:
                self._gate_log_time = now
                self.get_logger().info(
                    "Tracking is disabled; dropping frames before detection "
                    f"({self._enable_dropped} so far). Arm it with "
                    "/person_tracker/enable or /person_tracker/start")
            # ... but keep the annotated preview alive (no detection runs here).
            self._publish_idle_debug(msg)
            return
        # Throttle before decoding: skipping a frame here is essentially free,
        # whereas the pipeline below costs ~25-33 ms of CPU per processed frame.
        self._recv_count += 1
        if self._stride > 1 and (self._recv_count - 1) % self._stride != 0:
            self._dropped += 1
            return

        callback_started = time.perf_counter()
        image_stamp_ns = self._stamp_ns(msg.header.stamp)
        camera_to_callback_ms = (time.time_ns() - image_stamp_ns) / 1e6
        stage = time.perf_counter()
        frame = self._to_bgr(msg)
        decode_ms = (time.perf_counter() - stage) * 1000.0
        if frame is None:
            self._warn_throttled(
                f"failed to decode frame from {self.image_topic} "
                f"(type={getattr(msg, 'encoding', type(msg).__name__)})")
            return
        if msg.header.frame_id:
            self._image_frame = str(msg.header.frame_id)
        stage = time.perf_counter()
        frame = self._flip_frame(frame)
        orientation_ms = (time.perf_counter() - stage) * 1000.0
        self._frame_wh = (int(frame.shape[1]), int(frame.shape[0]))

        started = time.perf_counter()
        try:
            self._ensure_tracker()
            result = self.tracker.update(frame)
        except Exception as exc:  # keep the node alive on a bad frame
            self._warn_throttled(f"tracker update failed: {exc}")
            return
        latency_ms = (time.perf_counter() - started) * 1000.0
        callback_to_inference_ms = (time.perf_counter() - callback_started) * 1000.0
        self._pipeline_timing_ms = {
            "camera_stamp_to_callback": camera_to_callback_ms,
            "image_decode": decode_ms,
            "orientation": orientation_ms,
            "tracker_update": latency_ms,
            "callback_to_inference_complete": callback_to_inference_ms,
            "camera_stamp_to_inference_complete": (
                camera_to_callback_ms + callback_to_inference_ms),
        }

        self._frame_count += 1
        self._fps_window_frames += 1
        now = time.monotonic()
        elapsed = now - self._fps_window_start
        if elapsed >= 1.0:
            self._measured_fps = self._fps_window_frames / elapsed
            self._fps_window_start = now
            self._fps_window_frames = 0

        self._publish(result, frame, msg.header, latency_ms)

    def _publish(self, result, frame, header, latency_ms):
        target_box = result["target_box"]
        track_id = result["target_track_id"]
        similarity = result["similarity"]
        offset_roll, offset_pitch, offset_yaw = (
            round(math.degrees(a), 2) for a in self._extrinsic_correction)

        box_msg = Float32MultiArray()
        box_msg.data = [float(v) for v in target_box] if target_box is not None else []
        self.box_pub.publish(box_msg)

        self.track_id_pub.publish(Int32(data=int(track_id) if track_id is not None else -1))
        self.similarity_pub.publish(Float32(data=float(similarity) if similarity is not None else -1.0))

        # 3D position of the target: fused cloud (default) or depth image (legacy).
        self._person_uv = None
        self._ankle_uv = None
        self._ankle_ignored = False
        position_info = None
        ankle_info = None
        image_stamp_ns = self._stamp_ns(header.stamp)
        t_stage = time.perf_counter()
        if target_box is not None:
            # The estimator (and its debug output) is optional; an exception in
            # here must not take the whole tracker down mid-follow.
            try:
                # 1) Depth point cloud first: it has the real 3D shape of the
                #    person, so it is authoritative whenever it succeeds.
                cloud_ok = False
                if self.pointcloud_enable:
                    position_info = self._target_position_cloud(
                        target_box, frame.shape[:2], image_stamp_ns)
                    if position_info is self._NEEDS_SYNC:
                        # No cloud close enough in time: remember the frame and
                        # let on_cloud publish the position when it arrives.
                        self._pending_position = {
                            "stamp_ns": image_stamp_ns,
                            "box": tuple(float(v) for v in target_box),
                            "shape": frame.shape[:2],
                            "header": header,
                            "deadline": time.monotonic() + self.pointcloud_sync_wait,
                        }
                        position_info = None
                    elif position_info is not None:
                        cloud_ok = True

                # 2) Legacy depth image (only when the cloud gave nothing).
                if position_info is None and self.depth_enable:
                    position_info = self._target_position_depth(target_box, frame.shape[:2])
                    if position_info is not None:
                        self._publish_depth_debug(position_info)

                # 3) 2D lidar ankle arc: fallback only. Once the depth cloud has
                #    found the person, the lidar points inside the same box are
                #    ignored for this frame - they are the same person's ankles
                #    and averaging them in would drag the centroid down/back.
                use_ankle_for_position = (
                    self.ankle_use_for_position
                    and not (cloud_ok and self.pointcloud_priority))
                need_ankle = self.ankle_enable and (
                    use_ankle_for_position or self.ankle_debug_when_cloud)
                self._ankle_ignored = (self.ankle_enable and cloud_ok
                                       and self.pointcloud_priority)
                if need_ankle:
                    ankle_info = self._ankle_cluster(
                        target_box, image_stamp_ns, frame.shape[:2])
                    if ankle_info is not None and use_ankle_for_position:
                        # The ankle arc is filtered (k-means + mean-shift), so
                        # its centroid is not pulled by walls or the floor.
                        position_info = ankle_info

                if position_info is None:
                    position_info = self._target_position_bearing(
                        target_box, frame.shape[:2], image_stamp_ns)

                if position_info is not None:
                    self._publish_position(position_info, header)
            except Exception as exc:  # noqa: BLE001 - keep tracking alive
                position_info = None
                self._person_uv = None
                self._warn_throttled(f"3D position estimate failed: {exc}")

        if position_info is None:
            held_position = self._position_filter.missing()
            missing_frames = self._position_filter.missing_frames
            if missing_frames in (1, 5) or missing_frames % 30 == 0:
                self.get_logger().warning(
                    f"FOLLOW target position missing: state={result['state']} "
                    f"frames={missing_frames}")
            if held_position is not None:
                self._publish_filtered_position(held_position, header)

        # Neck motor: put the head at its lowest angle while the person is
        # tracked (the camera then covers a person standing close by).
        try:
            self._head_follow(result["state"] == "TRACKING")
        except Exception as exc:  # noqa: BLE001 - never break tracking
            self._warn_throttled(f"neck motor update failed: {exc}")

        if self.debug_timing:
            self._stage_ms["estimate"] = round((time.perf_counter() - t_stage) * 1e3, 2)
            self._stage_ms["tf_ms"] = round(self._tf_ms, 2)
            self._stage_ms["tf_calls"] = self._tf_calls
            self._tf_ms = 0.0
            self._tf_calls = 0

        status = {
            "enabled": bool(self._enabled),
            "enable_dropped": int(self._enable_dropped),
            "state": result["state"],
            "target_track_id": track_id,
            "identity_track_id": result["identity_track_id"],
            "similarity": similarity,
            "lost_seconds": round(float(result["lost_seconds"]), 3),
            "lost_direction": result["lost_direction"],
            "pending_frames": int(result["pending_frames"]),
            "reselect_started": bool(result["reselect_started"]),
            "candidate_count": len(result["candidates"]),
            "position_filter_missing_frames": self._position_filter.missing_frames,
            "select_pending": bool(result.get("select_pending", False)),
            "select_box": result.get("select_box"),
            "preview": bool(self._preview),
            "camera_managed": bool(self.manage_camera and self.camera_launch_file),
            "camera_on": self._camera_on,
            "model_ms": round(float(result["model_ms"]), 2),
            "latency_ms": round(float(latency_ms), 2),
            "pipeline_timing_ms": {
                name: round(float(value), 2)
                for name, value in getattr(self, "_pipeline_timing_ms", {}).items()
            },
            "inference_stage_ms": {
                name: round(float(value), 2)
                for name, value in result.get("timing_ms", {}).items()
            },
            "node_fps": round(float(self._measured_fps), 2),
            "target_box": target_box,
            "position_source": position_info["source"] if position_info else None,
            "cloud_points": position_info.get("points") if position_info else None,
            "depth_m": (round(position_info["depth_m"], 3)
                        if position_info and "depth_m" in position_info else None),
            "depth_valid_ratio": (round(position_info["valid_ratio"], 3)
                                  if position_info and "valid_ratio" in position_info else None),
            "position_frame": self.target_frame,
            "target_position": ([round(float(v), 4) for v in position_info["point"]]
                                if position_info else None),
            "camera_extrinsic_correction_deg": [offset_roll, offset_pitch,
                                                offset_yaw],
            "camera_offset_file": self.camera_offset_file or None,
            "cloud_sync_ms": (round(float(self._cloud_sync_ms), 1)
                              if self._cloud_sync_ms is not None else None),
            "ankle_points": ankle_info["points"] if ankle_info else 0,
            "ankle_range_m": (round(ankle_info["range"], 2) if ankle_info else None),
            "ankle_frame": self._ankle_frame or None,
            "ankle_ignored": bool(self._ankle_ignored),
            "cloud_ring_dropped": int(self._cloud_ring_dropped),
            "ankle_sync_ms": (round(float(self._ankle_sync_ms), 1)
                              if self._ankle_sync_ms is not None else None),
            "cloud_debug_points": int(self._cloud_debug_points),
            "head_tracking": bool(self._head_tracking),
            "head_target": self.head_track_target,
            "head_command": (round(self._head_own_value, 4)
                             if self._head_own_value is not None else None),
            "head_lower_limit": (round(self._head_lower_limit, 4)
                                 if self._head_lower_limit is not None else None),
            "head_upper_limit": (round(self._head_upper_limit, 4)
                                 if self._head_upper_limit is not None else None),
            "head_joint": (round(self._head_joint, 4)
                            if self._head_joint is not None else None),
            "head_joint_error": (None if self._head_own_value is None
                                 else self._head_joint_error(self._head_own_value)),
        }
        if self.debug_timing:
            status["stage_ms"] = dict(self._stage_ms)
        self.status_pub.publish(String(data=json.dumps(status, ensure_ascii=False)))
        self._last_status_time = time.monotonic()

        if self.debug_pub is not None:
            self._publish_debug(frame, result, header)

        if self._frame_count % 200 == 0:
            self.get_logger().info(
                f"processed={self._frame_count} dropped={self._dropped} "
                f"state={result['state']} model={result['model_ms']:.1f}ms "
                f"lat={latency_ms:.1f}ms process_fps={self._measured_fps:.1f} "
                f"camera={self._pipeline_timing_ms['camera_stamp_to_callback']:.1f}ms "
                f"decode={self._pipeline_timing_ms['image_decode']:.1f}ms "
                f"total={self._pipeline_timing_ms['camera_stamp_to_inference_complete']:.1f}ms")

    def _target_position_bearing(self, box, frame_shape, image_stamp_ns):
        x1, _, x2, _ = (float(value) for value in box)
        center_x = (x1 + x2) / 2.0
        _, width = frame_shape
        bearing = pixel_heading_error(center_x, width, self.camera_hfov_deg)
        distance = None
        source = "lidar_bearing"
        entry, _ = self._select_scan(image_stamp_ns)
        if entry is not None:
            stamp_ns, frame, points, ranges = entry
            base_tf = self._lookup_matrix_at("base_footprint", frame, stamp_ns)
            if base_tf is not None:
                points_base = points @ base_tf[0].T + base_tf[1]
                distance = select_scan_distance(points_base, ranges, bearing)
        if distance is None:
            fx, _, _, _ = self._intrinsics_for(frame_shape)
            distance = min(6.0, max(0.6, fx * 0.50 / max(20.0, x2 - x1)))
            source = "monocular"
        target_tf = self._lookup_matrix_at(
            self.target_frame, "base_footprint", image_stamp_ns)
        if target_tf is None:
            return None
        local = np.array([
            distance * math.cos(bearing), distance * math.sin(bearing), 0.0])
        point = target_tf[0] @ local + target_tf[1]
        return {
            "source": source,
            "point": (float(point[0]), float(point[1]), float(point[2])),
        }

    def _publish_position(self, position_info, header):
        """Filter and publish the target centroid for the follower."""
        point = self._position_filter.update(position_info["point"])
        now = time.monotonic()
        if now - self._last_position_log_time >= 1.0:
            self._last_position_log_time = now
            self.get_logger().info(
                f"FOLLOW target source={position_info.get('source')} "
                f"point=({point[0]:.2f},{point[1]:.2f},{point[2]:.2f})")
        self._publish_filtered_position(point, header)

    def _publish_filtered_position(self, point, header):
        pose = PoseStamped()
        pose.header.stamp = header.stamp
        pose.header.frame_id = self.target_frame
        (pose.pose.position.x, pose.pose.position.y,
         pose.pose.position.z) = point
        pose.pose.orientation.w = 1.0
        self.position_pub.publish(pose)

    # -- neck motor (head pitch) -----------------------------------------------
    def on_head_lower_limit(self, msg):
        """Remember the low end of the head command range."""
        self._head_lower_limit = float(msg.data)
        self._log_head_command()

    def on_head_upper_limit(self, msg):
        """Remember the high end of the head command range."""
        self._head_upper_limit = float(msg.data)
        self._log_head_command()

    def _log_head_command(self):
        if self._head_lower_limit is None or self._head_upper_limit is None:
            return
        value = self._head_command_value()
        if value is None:
            return
        self.get_logger().info(
            f"Head {self.head_track_target} command: {value:.3f} "
            f"(limits {self._head_lower_limit:.3f} .. {self._head_upper_limit:.3f})")

    def on_head_position(self, msg):
        """Track the externally commanded head position (for restore)."""
        value = float(msg.data)
        if self._head_own_value is not None and abs(value - self._head_own_value) < 1e-6:
            return                     # our own command came back
        self._head_last_seen = value

    def _head_command_value(self):
        """Head command for the requested pose (``down`` by default), or None.

        The command is inverted w.r.t. the physical direction: the *upper*
        limit value drives the motor to its low stop (camera level), while the
        lower limit value drives it fully up. Staying ``margin`` inside the
        range keeps dm_motor_node from dropping the command.
        """
        if self.head_track_position != 0.0:
            return float(self.head_track_position)
        low, high = self._head_lower_limit, self._head_upper_limit
        if low is None or high is None:
            if not self._head_warned:
                self._head_warned = True
                self._warn_throttled(
                    f"no head limits on {self.head_lower_limit_topic} / "
                    f"{self.head_upper_limit_topic} yet; waiting to move the neck "
                    "while tracking")
            return None
        margin = abs(self.head_track_margin)
        # Cap the margin at half the range so the clamp window never inverts
        # (low + margin must stay below high - margin).
        low_in = low + min(margin, max(0.0, (high - low) / 2.0))
        high_in = high - min(margin, max(0.0, (high - low) / 2.0))
        if self.head_track_target == "up":
            value = low_in              # motor high stop -> camera looks up
        else:
            value = high_in             # motor low stop -> lowest head angle
        return float(min(high_in, max(low_in, value)))

    def _publish_head(self, value):
        """Send one head position command on the dm_motor topic."""
        if self.head_pub is None:
            return
        try:
            msg = Float32()
            msg.data = float(value)
            self.head_pub.publish(msg)
            self._head_own_value = float(value)
            self._head_last_pub = time.monotonic()
        except Exception as exc:  # noqa: BLE001 - never break tracking for this
            self._warn_throttled(f"failed to publish the head command: {exc}")

    def on_head_joint_state(self, msg):
        """Track the measured neck angle (rad) from ``/joint_states``."""
        try:
            index = msg.name.index(self.head_joint_name)
        except ValueError:
            return
        if index < len(msg.position):
            self._head_joint = float(msg.position[index])
            self._head_joint_recv = time.monotonic()

    def _head_joint_target(self, value):
        """Joint angle (rad) that ``value`` commands, or None if unknown.

        dm_motor_node publishes ``joint = -(motor - mid)`` and maps the command
        with ``motor = upper + lower - value = 2*mid - value``, so the commanded
        joint angle is simply ``value - mid``.
        """
        low, high = self._head_lower_limit, self._head_upper_limit
        if low is None or high is None:
            return None
        return float(value) - 0.5 * (low + high)

    def _head_joint_error(self, value):
        """|measured - commanded| neck angle, or None without fresh feedback."""
        if self._head_joint is None:
            return None
        if time.monotonic() - self._head_joint_recv > 2.0:
            return None
        target = self._head_joint_target(value)
        if target is None:
            return None
        return abs(self._head_joint - target)

    def _head_follow(self, tracking):
        """Move the neck while ``tracking``, without making it bounce.

        A blind periodic re-command fights dm_motor_node's torque release: the
        head is lifted to the target, the motor reaches it and drops torque, the
        neck falls back to its gravity angle, and the next command lifts it
        again - a visible ~2 deg / ~1 s nodding cycle. Instead the command is
        only re-issued once the measured joint angle drifted past
        ``head_hold_tolerance``, so at the lowest position the head settles on
        its gravity stop and stays there.
        """
        if self.head_pub is None:
            return
        now = time.monotonic()
        if tracking:
            started = False
            if not self._head_tracking:
                self._head_tracking = True
                self._head_restore_value = self._head_last_seen
                started = True
                self.get_logger().info(
                    f"Tracking started: moving the neck to its "
                    f"{self.head_track_target} position")
            value = self._head_command_value()
            if value is None:
                return
            if started:
                # Take control on the first frame of a tracking episode: the
                # head may already sit near the target with the torque released,
                # and one command is what arms dm_motor_node again.
                self._publish_head(value)
                return
            if now - self._head_last_pub < max(0.05, self.head_command_interval):
                return
            error = self._head_joint_error(value)
            if error is None:
                # No joint feedback: fall back to the periodic refresh, but say
                # so once since that mode can make the head nod.
                if not self._head_warned:
                    self._head_warned = True
                    self.get_logger().warning(
                        f"no neck angle on {self.head_joint_topic} "
                        f"('{self.head_joint_name}'); falling back to periodic "
                        f"head commands every {self.head_command_interval:.2f} s, "
                        "which may make the head oscillate")
                self._publish_head(value)
                return
            if error <= self.head_hold_tolerance:
                return                 # still where we put it - leave it alone
            self._publish_head(value)
            return
        if self._head_tracking:
            self._head_tracking = False
            self.get_logger().info("Tracking finished: neck command released")
            if self.head_restore_on_lost and self._head_restore_value is not None:
                self._publish_head(self._head_restore_value)

    def _resolve_pending_position(self):
        """Retry a deferred estimate now that a new cloud arrived.

        Called from ``on_cloud``: an image whose nearest cloud was too far away
        in time left a pending request; as soon as a cloud close enough lands we
        publish its position, so the follower gets a well-aligned point without
        the tracker having to keep the frame alive.
        """
        pending = self._pending_position
        if pending is None:
            return
        if time.monotonic() > pending["deadline"]:
            self._pending_position = None
            return
        image_stamp_ns = pending["stamp_ns"]
        entry, dt_ms = self._select_cloud(image_stamp_ns)
        if entry is None or dt_ms is None:
            return
        if abs(dt_ms) > self.pointcloud_sync_tolerance * 1e3:
            return                     # still not close enough; keep waiting
        self._pending_position = None
        try:
            info = self._target_position_cloud(pending["box"], pending["shape"],
                                               image_stamp_ns)
            if info is None or info is self._NEEDS_SYNC:
                return
            self._publish_position(info, pending["header"])
        except Exception as exc:  # noqa: BLE001 - deferred work, never fatal
            self._warn_throttled(f"deferred 3D position failed: {exc}")

    def _publish_debug(self, frame, result, header):
        """Publish the annotated frame, throttled to ``debug_fps``."""
        if not self._debug_wanted():
            return
        now = time.monotonic()
        if now - self._last_debug_time < self._debug_period:
            return
        self._last_debug_time = now
        t_stage = time.perf_counter()
        try:
            annotated = self._annotate(frame, result, header)
        except Exception as exc:  # noqa: BLE001 - debug output must never kill tracking
            self._warn_throttled(f"failed to annotate the debug image: {exc}")
            return
        if self.debug_timing:
            self._stage_ms["annotate"] = round((time.perf_counter() - t_stage) * 1e3, 2)
        ok, encoded = cv2.imencode(
            ".jpg", annotated, [int(cv2.IMWRITE_JPEG_QUALITY), self.debug_jpeg_quality])
        if not ok:
            return
        debug_msg = CompressedImage()
        debug_msg.header = header
        debug_msg.format = "jpeg"
        debug_msg.data = encoded.tobytes()
        self.debug_pub.publish(debug_msg)

    def _debug_wanted(self):
        """Whether the annotated JPEG should be produced right now.

        By default only while somebody subscribes: rendering the overlay (cloud
        projection) and JPEG-encoding it for nobody is wasted CPU. Set
        ``debug_always_publish`` to stream continuously instead.
        """
        if self.debug_pub is None:
            return False
        if self.debug_always_publish:
            return True
        return self.debug_pub.get_subscription_count() > 0

    def _publish_idle_debug(self, msg):
        """Publish an annotated frame while tracking is disarmed.

        Frames are dropped at the arming gate above, before decoding, which used
        to leave ``~/debug/compressed`` silent until somebody armed tracking.
        The app's box-drawing page, the extrinsic tuning tool and a plain
        ``ros2 topic hz`` all need frames right after startup, so the frame is
        decoded and annotated here at ``debug_fps`` - the detector, which is the
        expensive part, is not run.
        """
        if self.debug_pub is None or not self.debug_when_disabled:
            return
        if not self._debug_wanted():
            return
        if time.monotonic() - self._last_debug_time < self._debug_period:
            return
        frame = self._to_bgr(msg)
        if frame is None:
            self._warn_throttled(
                f"failed to decode frame from {self.image_topic} "
                f"(type={getattr(msg, 'encoding', type(msg).__name__)})")
            return
        if msg.header.frame_id:
            self._image_frame = str(msg.header.frame_id)
        frame = self._flip_frame(frame)
        self._frame_wh = (int(frame.shape[1]), int(frame.shape[0]))
        self._publish_debug(frame, self._idle_result(), msg.header)

    def _flip_frame(self, frame):
        """Apply the configured camera orientation (R04M is mounted upside down)."""
        # cv2 flip code: 0 = vertical, 1 = horizontal, -1 = both (180 degrees).
        if self.flip_vertical and self.flip_horizontal:
            return cv2.flip(frame, -1)
        if self.flip_vertical:
            return cv2.flip(frame, 0)
        if self.flip_horizontal:
            return cv2.flip(frame, 1)
        return frame

    @staticmethod
    def _idle_result():
        """Tracker-shaped result for a frame that was not run through YOLO."""
        return {
            "state": "DISABLED",
            "candidates": [],
            "scores": {},
            "target_track_id": None,
            "identity_track_id": None,
            "similarity": None,
            "model_ms": 0.0,
            "lost_seconds": 0.0,
            "lost_direction": None,
            "pending_frames": 0,
            "reselect_started": False,
            "reselect_after_lost_seconds": 0.0,
            "selection_frames": 0,
            "selection_required_frames": 0,
            "select_pending": False,
        }

    def _annotate(self, frame, result, header=None):
        vis = frame.copy()
        image_stamp_ns = self._stamp_ns(header.stamp) if header is not None else 0
        # Whole fused cloud projected with the current intrinsics + extrinsic
        # (walls, floor and the 2D lidar ring). Colour encodes distance:
        # red = near, blue = far. Use this to tune camera_rpy_deg / the
        # ~/camera_extrinsic_correction topic until the points sit on the real
        # surfaces in the picture. The cloud is time-matched to this frame.
        cloud_text = "cloud: --"
        try:
            projected = self._projected_cloud(frame.shape[:2], image_stamp_ns)
        except Exception as exc:  # noqa: BLE001 - overlay must not kill tracking
            projected = None
            self._warn_throttled(f"failed to project the cloud for the debug image: {exc}")
        if projected is not None:
            cu, cv_, cdepth = projected
            step = max(1, cu.size // 3000)
            for u, v, d in zip(cu[::step], cv_[::step], cdepth[::step]):
                hue = int(120.0 * (1.0 - min(1.0, d / max(self.debug_cloud_max_range, 1e-6))))
                colour = cv2.cvtColor(np.uint8([[[hue, 255, 255]]]), cv2.COLOR_HSV2BGR)[0, 0]
                cv2.circle(vis, (int(u), int(v)), 2, tuple(int(c) for c in colour), -1)
            cloud_text = f"cloud: {cu.size} pts"
        self._cloud_debug_points = 0 if projected is None else int(projected[0].size)
        # Cloud points that fell inside the target box: if they do not sit on
        # the person, the intrinsics or the camera extrinsic are off.
        if self._person_uv is not None and self._person_uv.size:
            for u, v in self._person_uv:
                cv2.circle(vis, (int(u), int(v)), 2, (0, 165, 255), -1)
        # Ankle laser: every projected scan point dim, the selected arc bright
        # green with its bounding rect, so the filter can be tuned by eye.
        ankle_text = ("ankle: ignored (cloud)" if self._ankle_ignored
                      else "ankle: --")
        if self.debug_project_scan:
            try:
                scan = self._projected_scan_cached(image_stamp_ns, frame.shape[:2])
            except Exception as exc:  # noqa: BLE001 - overlay must not kill tracking
                scan = None
                self._warn_throttled(f"failed to project the scan: {exc}")
            if scan is not None:
                for u, v in zip(scan["u"], scan["v"]):
                    cv2.circle(vis, (int(u), int(v)), 1, (140, 90, 40), -1)
        if self._ankle_uv is not None and self._ankle_uv.size:
            au, av = self._ankle_uv[:, 0], self._ankle_uv[:, 1]
            for u, v in zip(au, av):
                cv2.circle(vis, (int(u), int(v)), 3, (60, 255, 60), -1)
            pad = 8
            bx1, by1 = int(au.min()) - pad, int(av.min()) - pad
            bx2, by2 = int(au.max()) + pad, int(av.max()) + pad
            cv2.rectangle(vis, (bx1, by1), (bx2, by2), (60, 255, 60), 2)
            cv2.putText(vis, f"ANKLE {au.size}pts", (bx1, max(16, by1 - 6)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (60, 255, 60), 2)
            ankle_text = (f"ankle: {au.size}pts "
                          f"r={self._ankle_range if self._ankle_range else 0.0:.2f}m")
        for candidate in result["candidates"]:
            x1, y1, x2, y2 = [int(v) for v in candidate.box]
            is_target = result["target_track_id"] == candidate.track_id
            color = (80, 230, 70) if is_target else (160, 160, 160)
            cv2.rectangle(vis, (x1, y1), (x2, y2), color, 3 if is_target else 1)
            score = result["scores"].get(candidate.track_id)
            score_text = "--" if score is None else f"{score:.3f}"
            label = (f"PERSON 1 | TID {candidate.track_id} | SIM {score_text}"
                     if is_target else f"TID {candidate.track_id} | SIM {score_text}")
            cv2.putText(vis, label, (x1, max(18, y1 - 8)), cv2.FONT_HERSHEY_SIMPLEX,
                        0.55, color, 2)

        similarity = result["similarity"]
        roll, pitch, yaw = (math.degrees(a) for a in self._extrinsic_correction)
        sync_text = ("--" if self._cloud_sync_ms is None
                     else f"{self._cloud_sync_ms:+.0f}ms")
        lines = [
            f"STATE: {result['state']} | FPS: {self._measured_fps:.1f} | "
            f"MODEL: {result['model_ms']:.1f}ms",
            "PERSON 1 TID: "
            f"{'--' if result['identity_track_id'] is None else result['identity_track_id']}"
            f" | ReID SIM: {'--' if similarity is None else format(similarity, '.3f')}",
            f"{cloud_text} (red=near blue=far) | sync {sync_text} | offset "
            f"r{roll:+.1f} p{pitch:+.1f} y{yaw:+.1f} deg",
            ankle_text,
        ]
        if result["state"] in {"LOST", "CONFIRMING"}:
            lines.append(f"LOST: {result['lost_seconds']:.2f}s | "
                         f"DIR: {result['lost_direction'] or '--'}")
        if result["pending_frames"]:
            lines.append(f"REACQUIRE CONFIRM: {result['pending_frames']} frames")
        if result["state"] == "WAITING":
            lines.append(f"SELECTING LARGEST: {result['selection_frames']}/"
                         f"{result['selection_required_frames']} frames")
        if result["reselect_started"]:
            lines.append(f"OLD TARGET LOST > {result['reselect_after_lost_seconds']:.0f}s: RESELECTING")

        height = 10 + 26 * len(lines)
        cv2.rectangle(vis, (6, 6), (min(vis.shape[1] - 6, 760), height), (25, 25, 25), -1)
        for index, line in enumerate(lines):
            cv2.putText(vis, line, (12, 28 + 26 * index), cv2.FONT_HERSHEY_SIMPLEX,
                        0.58, (0, 255, 255), 2)
        return vis

    def shutdown(self):
        if self.tracker is not None:
            try:
                self.tracker.close()
            except Exception:
                pass


def main(args=None):
    rclpy.init(args=args)
    node = PersonTrackerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # A SIGINT can land while entities are being torn down and rclpy will
        # re-raise KeyboardInterrupt from inside these calls; it is harmless,
        # so never let it surface as a traceback.
        try:
            node.shutdown()
        except BaseException:
            pass
        try:
            node.destroy_node()
        except BaseException:
            pass
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
