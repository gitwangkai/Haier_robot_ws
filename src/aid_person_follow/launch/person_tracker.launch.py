#!/usr/bin/env python3
"""Person tracker on the R04M "header" camera, positioned by the fused cloud.

How this file starts everything:

* ``robot_bringup/camera_r04m.launch.py`` - the R04M camera
  (``/header_camera/image_raw/compressed`` + ``/header_camera/camera_info``).
  **Not started here by default** (``start_camera:=false``): the USB camera is a
  shared resource, so ``person_tracker_node`` starts it through launch_manager
  (``/start_launch``) the first time tracking or the app's preview is requested
  and stops it (``/stop_launch``) once neither is active;
* ``aid_pointcloud_filter/cloud_merge.launch.py`` - ``cloud_merge_node``, which
  fuses the upper/lower RGBD clouds with the 2D lidar scan (``/scan``,
  ``LaserScan`` expanded to a z=0 point ring) into ``/merged_points``
  (already expressed in ``base_footprint``);
* ``person_tracker_node`` - YOLOv8 detection + OSNet ReID on the QNN DSP. It
  projects ``/merged_points`` into the camera image using the intrinsics and the
  ``head_camera_link`` extrinsic, averages the points that fall inside the
  tracked person box, and publishes that centroid in ``odom`` on
  ``/person_tracker/target_position`` - exactly what
  ``person_follower.launch.py`` consumes.

Examples::

    # cloud merge + tracker (tracking DISARMED, camera released, services up)
    ros2 launch aid_person_follow person_tracker.launch.py

    # camera and cloud_merge are already running elsewhere
    ros2 launch aid_person_follow person_tracker.launch.py \\
        start_camera:=false start_cloud_merge:=false manage_camera:=false

    # other cloud source / headless
    ros2 launch aid_person_follow person_tracker.launch.py \\
        pointcloud_topic:=/my_cloud publish_debug_image:=false

    # tracker + follower, both idle, then arm everything with one call
    ros2 launch aid_person_follow person_tracker.launch.py start_path_follower:=true
    ros2 service call /person_tracker/enable std_srvs/srv/SetBool "{data: true}"

Arming
------
``enable`` defaults to false: the node runs, its services are up, but every
frame is dropped before decoding, nothing is published and the necklace is left
alone. Arming also forwards the request to
``/person_path_planner/enable`` (``follower_enable_service``), so a single call
starts person tracking *and* following; stopping reverses both and forgets the
enrolled identity, so re-arming enrolls whoever is in front of the camera then.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    start_camera = LaunchConfiguration("start_camera")
    start_cloud_merge = LaunchConfiguration("start_cloud_merge")
    manage_camera = LaunchConfiguration("manage_camera")
    enable = LaunchConfiguration("enable")
    preview = LaunchConfiguration("preview")
    start_path_follower = LaunchConfiguration("start_path_follower")
    path_follower_enable = LaunchConfiguration("path_follower_enable")
    path_follower_standoff = LaunchConfiguration("path_follower_standoff")
    image_topic = LaunchConfiguration("image_topic")
    image_type = LaunchConfiguration("image_type")
    publish_debug_image = LaunchConfiguration("publish_debug_image")
    debug_always_publish = LaunchConfiguration("debug_always_publish")
    debug_when_disabled = LaunchConfiguration("debug_when_disabled")
    flip_vertical = LaunchConfiguration("flip_vertical")
    flip_horizontal = LaunchConfiguration("flip_horizontal")
    projection_rotate_180 = LaunchConfiguration("projection_rotate_180")
    process_fps = LaunchConfiguration("process_fps")
    debug_fps = LaunchConfiguration("debug_fps")
    fps = LaunchConfiguration("fps")
    event_logs = LaunchConfiguration("event_logs")
    initial_select_seconds = LaunchConfiguration("initial_select_seconds")
    reselect_after_lost_seconds = LaunchConfiguration("reselect_after_lost_seconds")
    select_box_hold_seconds = LaunchConfiguration("select_box_hold_seconds")
    select_box_min_iou = LaunchConfiguration("select_box_min_iou")
    depth_enable = LaunchConfiguration("depth_enable")
    depth_topic = LaunchConfiguration("depth_topic")
    camera_frame = LaunchConfiguration("camera_frame")
    target_frame = LaunchConfiguration("target_frame")
    depth_roi_scale = LaunchConfiguration("depth_roi_scale")
    publish_depth_debug = LaunchConfiguration("publish_depth_debug")
    camera_info_topic = LaunchConfiguration("camera_info_topic")
    camera_hfov_deg = LaunchConfiguration("camera_hfov_deg")
    camera_rpy_deg = LaunchConfiguration("camera_rpy_deg")
    camera_offset_deg = LaunchConfiguration("camera_offset_deg")
    camera_offset_file = LaunchConfiguration("camera_offset_file")
    camera_offset_autoload = LaunchConfiguration("camera_offset_autoload")
    pointcloud_topic = LaunchConfiguration("pointcloud_topic")
    pointcloud_enable = LaunchConfiguration("pointcloud_enable")
    pointcloud_max_age = LaunchConfiguration("pointcloud_max_age")
    pointcloud_min_points = LaunchConfiguration("pointcloud_min_points")
    pointcloud_min_range = LaunchConfiguration("pointcloud_min_range")
    pointcloud_max_range = LaunchConfiguration("pointcloud_max_range")
    pointcloud_box_scale = LaunchConfiguration("pointcloud_box_scale")
    pointcloud_depth_window = LaunchConfiguration("pointcloud_depth_window")
    publish_target_points = LaunchConfiguration("publish_target_points")
    pointcloud_sync = LaunchConfiguration("pointcloud_sync")
    pointcloud_sync_tolerance = LaunchConfiguration("pointcloud_sync_tolerance")
    pointcloud_sync_wait = LaunchConfiguration("pointcloud_sync_wait")
    pointcloud_motion_compensate = LaunchConfiguration("pointcloud_motion_compensate")
    sync_frame = LaunchConfiguration("sync_frame")
    ankle_enable = LaunchConfiguration("ankle_enable")
    ankle_scan_topic = LaunchConfiguration("ankle_scan_topic")
    ankle_bottom_fraction = LaunchConfiguration("ankle_bottom_fraction")
    ankle_max_range = LaunchConfiguration("ankle_max_range")
    ankle_min_points = LaunchConfiguration("ankle_min_points")
    ankle_mean_shift_radius = LaunchConfiguration("ankle_mean_shift_radius")
    ankle_max_width = LaunchConfiguration("ankle_max_width")
    ankle_use_for_position = LaunchConfiguration("ankle_use_for_position")
    pointcloud_priority = LaunchConfiguration("pointcloud_priority")
    ankle_debug_when_cloud = LaunchConfiguration("ankle_debug_when_cloud")
    pointcloud_drop_lidar_ring = LaunchConfiguration("pointcloud_drop_lidar_ring")
    pointcloud_lidar_ring_tolerance = LaunchConfiguration(
        "pointcloud_lidar_ring_tolerance")
    lidar_frame = LaunchConfiguration("lidar_frame")
    publish_ankle_points = LaunchConfiguration("publish_ankle_points")
    debug_project_scan = LaunchConfiguration("debug_project_scan")
    debug_timing = LaunchConfiguration("debug_timing")
    tf_timeout = LaunchConfiguration("tf_timeout")
    head_track_enable = LaunchConfiguration("head_track_enable")
    head_position_topic = LaunchConfiguration("head_position_topic")
    head_lower_limit_topic = LaunchConfiguration("head_lower_limit_topic")
    head_upper_limit_topic = LaunchConfiguration("head_upper_limit_topic")
    head_track_target = LaunchConfiguration("head_track_target")
    head_track_margin = LaunchConfiguration("head_track_margin")
    head_track_position = LaunchConfiguration("head_track_position")
    head_restore_on_lost = LaunchConfiguration("head_restore_on_lost")
    head_command_interval = LaunchConfiguration("head_command_interval")
    head_joint_topic = LaunchConfiguration("head_joint_topic")
    head_joint_name = LaunchConfiguration("head_joint_name")
    head_hold_tolerance = LaunchConfiguration("head_hold_tolerance")
    debug_project_cloud = LaunchConfiguration("debug_project_cloud")
    debug_cloud_max_range = LaunchConfiguration("debug_cloud_max_range")
    extrinsic_correction_topic = LaunchConfiguration("extrinsic_correction_topic")
    fx = LaunchConfiguration("fx")
    fy = LaunchConfiguration("fy")
    cx = LaunchConfiguration("cx")
    cy = LaunchConfiguration("cy")

    declare_args = [
        DeclareLaunchArgument(
            "start_camera", default_value="false",
            description="Start the R04M camera at launch time. false (default) = "
                        "the tracker node starts it through launch_manager only "
                        "while tracking/preview is on and stops it afterwards, so "
                        "the USB device is free for other programs when idle. "
                        "With start_camera:=true the node leaves the camera alone"),
        DeclareLaunchArgument(
            "preview", default_value="false",
            description="Start with the head camera on but tracking disarmed "
                        "(the app's box-selection page uses ~/preview)"),
        DeclareLaunchArgument(
            "manage_camera", default_value="auto",
            description="Whether person_tracker_node starts/stops the head "
                        "camera itself: 'auto' (default) = yes unless "
                        "start_camera:=true, 'true' = always, 'false' = never "
                        "(the camera is owned by somebody else)"),
        DeclareLaunchArgument(
            "start_cloud_merge", default_value="true",
            description="Start cloud_merge_node (aid_pointcloud_filter) which fuses the "
                        "upper/lower RGBD clouds + the /scan lidar into /merged_points. "
                        "Set false if it is already running"),
        DeclareLaunchArgument(
            "enable", default_value="false",
            description="Arm tracking immediately. false (default) = the node runs "
                        "with its services up but drops every frame before decoding "
                        "and publishes no target. Arm it with "
                        "'ros2 service call /person_tracker/enable "
                        "std_srvs/srv/SetBool \"{data: true}\"' (or "
                        "~/start), disarm with ~/stop"),
        DeclareLaunchArgument(
            "start_path_follower", default_value="false",
            description="Also start person_path_follower.launch.py (straight-line "
                        "standoff planner + close-range PID rotation). Needs the Nav2 "
                        "controller_server"),
        DeclareLaunchArgument(
            "path_follower_enable", default_value="false",
            description="Let the follower drive as soon as it starts. false (default) "
                        "= it idles; arming the tracker arms it as well"),
        DeclareLaunchArgument(
            "path_follower_standoff", default_value="1.5",
            description="Distance the follower keeps from the person (m)"),
        DeclareLaunchArgument(
            "image_topic", default_value="/header_camera/image_raw/compressed",
            description="Camera topic to consume (sensor_msgs/Image or CompressedImage)"),
        DeclareLaunchArgument(
            "image_type", default_value="compressed",
            description="auto | raw | compressed. 'auto' resolves the message type "
                        "from the topic's declared type"),
        DeclareLaunchArgument(
            "publish_debug_image", default_value="true",
            description="Publish an annotated JPEG on ~/debug/compressed"),
        DeclareLaunchArgument(
            "debug_always_publish", default_value="false",
            description="Publish ~/debug/compressed even when nobody subscribes. "
                        "Off by default: the annotated JPEG (cloud projection + "
                        "encode) is only produced while a subscriber is connected"),
        DeclareLaunchArgument(
            "debug_when_disabled", default_value="true",
            description="Also annotate/publish frames while tracking is disarmed "
                        "(no detection runs), so the app's box-drawing page shows "
                        "the picture as soon as the node starts"),
        DeclareLaunchArgument(
            "process_fps", default_value="15.0",
            description="Pipeline rate cap, realised as an integer stride of the "
                        "camera rate (0 = process every frame). QNN busy-waits on "
                        "the CPU, so this cuts CPU almost linearly"),
        DeclareLaunchArgument(
            "debug_fps", default_value="5.0",
            description="Cap the annotated JPEG rate (produced only while a "
                        "subscriber is connected; frames are skipped, not queued)"),
        DeclareLaunchArgument(
            "fps", default_value="15.0",
            description="Camera frame rate; must match the topic's actual rate. It is "
                        "the identity time base and drives the process_fps stride"),
        DeclareLaunchArgument(
            "flip_vertical", default_value="true",
            description="Flip frames vertically (the R04M is mounted upside down)"),
        DeclareLaunchArgument(
            "flip_horizontal", default_value="true",
            description="Mirror frames left-right (the R04M image is mirrored)"),
        DeclareLaunchArgument(
            "projection_rotate_180", default_value="false",
            description="Rotate projected 3D points by 180 deg when camera driver rotates image"),
        DeclareLaunchArgument(
            "event_logs", default_value="false",
            description="Log lock/loss/reacquire/reselect events"),
        DeclareLaunchArgument(
            "initial_select_seconds", default_value="2.0",
            description="Enroll the largest clean person after this continuous duration"),
        DeclareLaunchArgument(
            "reselect_after_lost_seconds", default_value="30.0",
            description="Keep the identity this long after loss before reselecting"),
        DeclareLaunchArgument(
            "select_box_hold_seconds", default_value="5.0",
            description="How long an operator-drawn box (~/select_box) stays "
                        "pending while nobody matches it; 0 = never expires"),
        DeclareLaunchArgument(
            "select_box_min_iou", default_value="0.10",
            description="Below this IoU the selection box is matched by 'box "
                        "centre inside the candidate' instead"),
        DeclareLaunchArgument(
            "pointcloud_enable", default_value="true",
            description="Locate the target from the fused point cloud (projected into "
                        "the image with the intrinsics + TF, centroid of the points in "
                        "the person box)"),
        DeclareLaunchArgument(
            "pointcloud_topic", default_value="/merged_points",
            description="Merged cloud published by cloud_merge_node (frame "
                        "base_footprint)"),
        DeclareLaunchArgument(
            "pointcloud_max_age", default_value="0.5",
            description="Ignore a cloud older than this (s)"),
        DeclareLaunchArgument(
            "pointcloud_min_points", default_value="8",
            description="Minimum points inside the box for a valid centroid"),
        DeclareLaunchArgument(
            "pointcloud_min_range", default_value="0.3",
            description="Nearest valid distance from the camera (m)"),
        DeclareLaunchArgument(
            "pointcloud_max_range", default_value="10.0",
            description="Farthest valid distance from the camera (m)"),
        DeclareLaunchArgument(
            "pointcloud_box_scale", default_value="0.9",
            description="Shrink the person box before selecting points (1.0 = full box)"),
        DeclareLaunchArgument(
            "pointcloud_depth_window", default_value="1.0",
            description="Keep only the nearest dense depth slice of the box (m), so "
                        "background points do not drag the centroid (<=0 disables)"),
        DeclareLaunchArgument(
            "publish_target_points", default_value="true",
            description="Publish the selected points on ~/target_points for rviz"),
        DeclareLaunchArgument(
            "pointcloud_sync", default_value="true",
            description="Match each image to the cloud whose stamp is closest to the "
                        "image stamp (instead of always using the newest cloud), so a "
                        "fast-moving person does not smear between image and cloud"),
        DeclareLaunchArgument(
            "pointcloud_sync_tolerance", default_value="0.08",
            description="Max |cloud_stamp - image_stamp| in seconds; beyond this the "
                        "position for that frame is deferred until a cloud arrives"),
        DeclareLaunchArgument(
            "pointcloud_sync_wait", default_value="0.15",
            description="Max seconds to wait for a time-aligned cloud before dropping "
                        "the estimate of that frame"),
        DeclareLaunchArgument(
            "pointcloud_motion_compensate", default_value="true",
            description="Compensate the robot's own motion between the cloud and the "
                        "image by cascading cloud->sync_frame(cloud stamp)->camera"
                        "(image stamp)"),
        DeclareLaunchArgument(
            "sync_frame", default_value="odom",
            description="Fixed frame used to compensate robot motion between the cloud "
                        "and the image stamp"),
        DeclareLaunchArgument(
            "ankle_enable", default_value="true",
            description="Filter the ankle-height 2D lidar arc of the tracked person "
                        "(bottom half of the box -> range k-means k=2 -> mean-shift), "
                        "following TeamSOBITS/2d_lidar_person_detection"),
        DeclareLaunchArgument(
            "ankle_scan_topic", default_value="/scan",
            description="2D lidar LaserScan used for the ankle filter"),
        DeclareLaunchArgument(
            "ankle_bottom_fraction", default_value="0.5",
            description="Fraction of the box height (from the top) below which scan "
                        "points may belong to the ankles; 0.5 = lower half"),
        DeclareLaunchArgument(
            "ankle_max_range", default_value="20.0",
            description="Ignore scan returns farther than this (m)"),
        DeclareLaunchArgument(
            "ankle_min_points", default_value="3",
            description="Minimum points in the ankle arc"),
        DeclareLaunchArgument(
            "ankle_mean_shift_radius", default_value="0.5",
            description="Mean-shift radius (m) used to isolate one person's ankles"),
        DeclareLaunchArgument(
            "ankle_max_width", default_value="1.0",
            description="Reject ankle arcs wider than this (m): walls are not people"),
        DeclareLaunchArgument(
            "ankle_use_for_position", default_value="true",
            description="Allow the ankle centroid to be published as "
                        "~/target_position (it is a fallback only, see "
                        "pointcloud_priority)"),
        DeclareLaunchArgument(
            "pointcloud_priority", default_value="true",
            description="Depth point cloud wins: when it finds the person, the 2D "
                        "lidar returns inside the same box are ignored for that "
                        "frame (the ankle filter is not even run). Set false to "
                        "restore the old 'ankle arc always wins' behaviour"),
        DeclareLaunchArgument(
            "ankle_debug_when_cloud", default_value="false",
            description="Still measure/draw the ankle arc while the cloud is the "
                        "position source (tuning only; the position stays cloud)"),
        DeclareLaunchArgument(
            "pointcloud_drop_lidar_ring", default_value="true",
            description="The fused cloud also contains the 2D lidar ring; drop the "
                        "points lying on the scan plane before averaging, otherwise "
                        "those ankle returns drag the centroid down and nearer"),
        DeclareLaunchArgument(
            "pointcloud_lidar_ring_tolerance", default_value="0.03",
            description="Half-thickness (m) of the scan plane that counts as lidar", ),
        DeclareLaunchArgument(
            "lidar_frame", default_value="base_scan",
            description="Frame of the 2D lidar; its z axis and origin define the scan "
                        "plane used by pointcloud_drop_lidar_ring"),
        DeclareLaunchArgument(
            "publish_ankle_points", default_value="true",
            description="Publish the selected ankle arc on ~/ankle_points"),
        DeclareLaunchArgument(
            "debug_project_scan", default_value="true",
            description="Draw every projected scan point on the debug image so the "
                        "ankle filter can be tuned"),
        DeclareLaunchArgument(
            "debug_timing", default_value="false",
            description="Report per-stage timings (estimate/tf_ms/annotate) in "
                        "~/status for frame-rate debugging"),
        DeclareLaunchArgument(
            "tf_timeout", default_value="0.01",
            description="TF lookup timeout (s) for the per-frame projections; keep it "
                        "short or a missed lookup throttles the whole pipeline"),
        DeclareLaunchArgument(
            "head_track_enable", default_value="true",
            description="Move the neck motor (bozi_joint) to an extreme while the "
                        "person is tracked, so the head camera covers a person "
                        "standing close by"),
        DeclareLaunchArgument(
            "head_position_topic", default_value="/target_head_position",
            description="dm_motor_node head position command (std_msgs/Float32)"),
        DeclareLaunchArgument(
            "head_lower_limit_topic", default_value="/head_lower_limit",
            description="Latched limit published by dm_motor_node"),
        DeclareLaunchArgument(
            "head_upper_limit_topic", default_value="/head_upper_limit",
            description="Latched limit published by dm_motor_node. NOTE the command "
                        "is inverted vs the physical direction: this value drives "
                        "the head to its LOWEST position, /head_lower_limit drives "
                        "it fully UP"),
        DeclareLaunchArgument(
            "head_track_target", default_value="down",
            description="Head pose while tracking: 'down' (lowest angle, default) or "
                        "'up' (highest angle)"),
        DeclareLaunchArgument(
            "head_track_margin", default_value="0.02",
            description="Stay this far inside the limit: dm_motor_node rejects commands "
                        "outside [lower, upper] and the Float32 round-trip of a limit "
                        "itself lands marginally outside"),
        DeclareLaunchArgument(
            "head_track_position", default_value="0.0",
            description="Explicit head command while tracking (0 = derive from the "
                        "limits and head_track_target)"),
        DeclareLaunchArgument(
            "head_restore_on_lost", default_value="false",
            description="Restore the previously commanded head pose when tracking ends"),
        DeclareLaunchArgument(
            "head_command_interval", default_value="0.3",
            description="Minimum spacing between head commands (s). Also the refresh "
                        "period when no neck-angle feedback is available"),
        DeclareLaunchArgument(
            "head_joint_topic", default_value="/joint_states",
            description="Joint feedback used to hold the head without oscillating"),
        DeclareLaunchArgument(
            "head_joint_name", default_value="bozi_joint",
            description="Neck joint name inside the joint feedback message"),
        DeclareLaunchArgument(
            "head_hold_tolerance", default_value="0.06",
            description="Re-command the neck only after it drifted this far (rad). "
                        "dm_motor_node releases torque once the command is reached "
                        "and the base is idle, so the head rests ~0.03 rad beyond "
                        "the lowest command; a smaller tolerance makes it bounce"),
        DeclareLaunchArgument(
            "debug_project_cloud", default_value="true",
            description="Draw the whole projected cloud on ~/debug/compressed "
                        "(red=near, blue=far) so a mis-tuned camera pitch is visible"),
        DeclareLaunchArgument(
            "debug_cloud_max_range", default_value="15.0",
            description="Farthest cloud point drawn on the debug image (m)"),
        DeclareLaunchArgument(
            "extrinsic_correction_topic",
            default_value="/person_tracker/camera_extrinsic_correction",
            description="geometry_msgs/Vector3 topic (x=roll, y=pitch, z=yaw in deg) "
                        "that offsets the camera extrinsic at runtime"),
        DeclareLaunchArgument(
            "camera_info_topic", default_value="/header_camera/camera_info",
            description="CameraInfo used for the intrinsics"),
        DeclareLaunchArgument(
            "camera_hfov_deg", default_value="60.0",
            description="Horizontal FOV used to estimate fx/fy when camera_info is "
                        "uncalibrated (the R04M has no calibration file yet)"),
        DeclareLaunchArgument(
            "camera_frame", default_value="head_camer_Link",
            description="TF frame of the head camera. NOTE: the URDF link is spelled "
                        "'head_camer_Link' while usb_cam stamps images "
                        "'head_camera_link'; the node falls back to the image frame "
                        "automatically, so either name works once it exists in TF"),
        DeclareLaunchArgument(
            "camera_rpy_deg", default_value="0 -90 90",
            description="Extra 'roll pitch yaw' (deg) from the camera link to the "
                        "optical frame (x right, y down, z forward). The URDF head "
                        "link is a body frame (x forward, y left, z up), hence the "
                        "default; use '0 0 0' if your TF frame is already optical"),
        DeclareLaunchArgument(
            "camera_offset_deg", default_value="0 -2 0",
            description="Runtime camera mounting offset 'roll pitch yaw' (deg), the "
                        "same value the /person_tracker/camera_extrinsic_correction "
                        "topic sets. Tune it live, then put the numbers here. The "
                        "URDF head_camer_joint is pitched -19 deg, so try '0 -19 0' "
                        "when the projected points sit too low in the image"),
        DeclareLaunchArgument(
            "camera_offset_file",
            default_value="~/.ros/aid_person_follow/camera_offset.yaml",
            description="YAML file where an offset published on "
                        "/person_tracker/camera_extrinsic_correction is stored and "
                        "from which it is reloaded on the next start ('' disables)"),
        DeclareLaunchArgument(
            "camera_offset_autoload", default_value="true",
            description="Load the saved camera offset at startup; it overrides "
                        "camera_offset_deg. Set false (or delete the file) to use "
                        "the launch argument instead"),
        DeclareLaunchArgument(
            "target_frame", default_value="odom",
            description="Frame the ~/target_position PoseStamped is expressed in; "
                        "person_follower consumes odom directly"),
        DeclareLaunchArgument(
            "fx", default_value="0.0", description="Intrinsic override (0 = camera_info)"),
        DeclareLaunchArgument(
            "fy", default_value="0.0", description="Intrinsic override (0 = camera_info)"),
        DeclareLaunchArgument(
            "cx", default_value="0.0", description="Intrinsic override (0 = camera_info)"),
        DeclareLaunchArgument(
            "cy", default_value="0.0", description="Intrinsic override (0 = camera_info)"),
        DeclareLaunchArgument(
            "depth_enable", default_value="false",
            description="Legacy fallback: average the depth image inside the box "
                        "instead of using the point cloud"),
        DeclareLaunchArgument(
            "depth_topic", default_value="/aurora_1/depth/image_raw",
            description="Depth image topic for the legacy fallback"),
        DeclareLaunchArgument(
            "depth_roi_scale", default_value="0.5",
            description="Fraction of the box (centred) averaged for the legacy depth estimate"),
        DeclareLaunchArgument(
            "publish_depth_debug", default_value="true",
            description="Publish the colourised depth image with the target box on "
                        "~/depth_debug/compressed (legacy source only)"),
    ]

    actions = list(declare_args)

    camera_launch_file = os.path.join(
        get_package_share_directory("robot_bringup"), "launch", "camera_r04m.launch.py")
    if os.path.exists(camera_launch_file):
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(camera_launch_file),
            condition=IfCondition(start_camera),
        ))
    else:
        actions.append(LogInfo(msg=(
            "[person_tracker.launch] robot_bringup camera_r04m.launch.py not found; "
            "start the camera yourself and pass start_camera:=false")))

    # Fused point cloud (upper/lower RGBD + lidar) in base_footprint. The tracker
    # projects it into the camera image to locate the person.
    cloud_merge_launch_file = os.path.join(
        get_package_share_directory("aid_pointcloud_filter"), "launch", "cloud_merge.launch.py")
    if os.path.exists(cloud_merge_launch_file):
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(cloud_merge_launch_file),
            condition=IfCondition(start_cloud_merge),
        ))
    else:
        actions.append(LogInfo(msg=(
            "[person_tracker.launch] aid_pointcloud_filter cloud_merge.launch.py not found; "
            "start cloud_merge_node yourself and pass start_cloud_merge:=false")))

    actions.append(Node(
        package="aid_person_follow",
        executable="person_tracker_node",
        name="person_tracker",
        output="screen",
        # numpy's OpenBLAS pool busy-waits on tiny matmuls; one thread avoids a
        # ~7-thread spin storm that otherwise costs several hundred % CPU.
        additional_env={
            "OPENBLAS_NUM_THREADS": "1",
            "OMP_NUM_THREADS": "1",
            "MKL_NUM_THREADS": "1",
            "NUMEXPR_NUM_THREADS": "1",
        },
        parameters=[{
            "enable": ParameterValue(enable, value_type=bool),
            "preview": ParameterValue(preview, value_type=bool),
            # Camera lifecycle. When start_camera:=true somebody else owns the
            # device, so the node must not start/stop it.
            "manage_camera": ParameterValue(
                PythonExpression([
                    "('", manage_camera, "'.strip().lower() == 'true') or "
                    "('", manage_camera, "'.strip().lower() == 'auto' and '",
                    start_camera, "'.strip().lower() not in ('true', '1'))"]),
                value_type=bool),
            "camera_launch_file": camera_launch_file if os.path.exists(
                camera_launch_file) else "",
            "image_topic": image_topic,
            "image_type": image_type,
            "publish_debug_image": ParameterValue(publish_debug_image, value_type=bool),
            "debug_always_publish": ParameterValue(debug_always_publish,
                                                   value_type=bool),
            "debug_when_disabled": ParameterValue(debug_when_disabled,
                                                  value_type=bool),
            "flip_vertical": ParameterValue(flip_vertical, value_type=bool),
            "flip_horizontal": ParameterValue(flip_horizontal, value_type=bool),
            "projection_rotate_180": ParameterValue(projection_rotate_180, value_type=bool),
            "process_fps": ParameterValue(process_fps, value_type=float),
            "debug_fps": ParameterValue(debug_fps, value_type=float),
            "fps": ParameterValue(fps, value_type=float),
            "event_logs": ParameterValue(event_logs, value_type=bool),
            "initial_select_seconds": ParameterValue(initial_select_seconds, value_type=float),
            "reselect_after_lost_seconds": ParameterValue(
                reselect_after_lost_seconds, value_type=float),
            "select_box_hold_seconds": ParameterValue(
                select_box_hold_seconds, value_type=float),
            "select_box_min_iou": ParameterValue(
                select_box_min_iou, value_type=float),
            # 3D position: fused point cloud projected into the image
            "pointcloud_enable": ParameterValue(pointcloud_enable, value_type=bool),
            "pointcloud_topic": pointcloud_topic,
            "pointcloud_max_age": ParameterValue(pointcloud_max_age, value_type=float),
            "pointcloud_min_points": ParameterValue(pointcloud_min_points, value_type=int),
            "pointcloud_min_range": ParameterValue(pointcloud_min_range, value_type=float),
            "pointcloud_max_range": ParameterValue(pointcloud_max_range, value_type=float),
            "pointcloud_box_scale": ParameterValue(pointcloud_box_scale, value_type=float),
            "pointcloud_depth_window": ParameterValue(
                pointcloud_depth_window, value_type=float),
            "publish_target_points": ParameterValue(publish_target_points, value_type=bool),
            "pointcloud_sync": ParameterValue(pointcloud_sync, value_type=bool),
            "pointcloud_sync_tolerance": ParameterValue(
                pointcloud_sync_tolerance, value_type=float),
            "pointcloud_sync_wait": ParameterValue(pointcloud_sync_wait, value_type=float),
            "pointcloud_motion_compensate": ParameterValue(
                pointcloud_motion_compensate, value_type=bool),
            "sync_frame": sync_frame,
            "ankle_enable": ParameterValue(ankle_enable, value_type=bool),
            "ankle_scan_topic": ankle_scan_topic,
            "ankle_bottom_fraction": ParameterValue(
                ankle_bottom_fraction, value_type=float),
            "ankle_max_range": ParameterValue(ankle_max_range, value_type=float),
            "ankle_min_points": ParameterValue(ankle_min_points, value_type=int),
            "ankle_mean_shift_radius": ParameterValue(
                ankle_mean_shift_radius, value_type=float),
            "ankle_max_width": ParameterValue(ankle_max_width, value_type=float),
            "ankle_use_for_position": ParameterValue(
                ankle_use_for_position, value_type=bool),
            "pointcloud_priority": ParameterValue(pointcloud_priority, value_type=bool),
            "ankle_debug_when_cloud": ParameterValue(
                ankle_debug_when_cloud, value_type=bool),
            "pointcloud_drop_lidar_ring": ParameterValue(
                pointcloud_drop_lidar_ring, value_type=bool),
            "pointcloud_lidar_ring_tolerance": ParameterValue(
                pointcloud_lidar_ring_tolerance, value_type=float),
            "lidar_frame": lidar_frame,
            "publish_ankle_points": ParameterValue(publish_ankle_points, value_type=bool),
            "debug_project_scan": ParameterValue(debug_project_scan, value_type=bool),
            "debug_timing": ParameterValue(debug_timing, value_type=bool),
            "tf_timeout": ParameterValue(tf_timeout, value_type=float),
            "head_track_enable": ParameterValue(head_track_enable, value_type=bool),
            "head_position_topic": head_position_topic,
            "head_lower_limit_topic": head_lower_limit_topic,
            "head_upper_limit_topic": head_upper_limit_topic,
            "head_track_target": head_track_target,
            "head_track_margin": ParameterValue(head_track_margin, value_type=float),
            "head_track_position": ParameterValue(head_track_position, value_type=float),
            "head_restore_on_lost": ParameterValue(head_restore_on_lost, value_type=bool),
            "head_command_interval": ParameterValue(head_command_interval, value_type=float),
            "head_joint_topic": head_joint_topic,
            "head_joint_name": head_joint_name,
            "head_hold_tolerance": ParameterValue(head_hold_tolerance, value_type=float),
            "debug_project_cloud": ParameterValue(debug_project_cloud, value_type=bool),
            "debug_cloud_max_range": ParameterValue(debug_cloud_max_range, value_type=float),
            "extrinsic_correction_topic": extrinsic_correction_topic,
            # camera model
            "camera_info_topic": camera_info_topic,
            "camera_hfov_deg": ParameterValue(camera_hfov_deg, value_type=float),
            "camera_rpy_deg": camera_rpy_deg,
            "camera_offset_deg": camera_offset_deg,
            "camera_offset_file": camera_offset_file,
            "camera_offset_autoload": ParameterValue(camera_offset_autoload,
                                                     value_type=bool),
            "camera_frame": camera_frame,
            "target_frame": target_frame,
            "fx": ParameterValue(fx, value_type=float),
            "fy": ParameterValue(fy, value_type=float),
            "cx": ParameterValue(cx, value_type=float),
            "cy": ParameterValue(cy, value_type=float),
            # legacy depth-image fallback
            "depth_enable": ParameterValue(depth_enable, value_type=bool),
            "depth_topic": depth_topic,
            "depth_roi_scale": ParameterValue(depth_roi_scale, value_type=float),
            "publish_depth_debug": ParameterValue(publish_depth_debug, value_type=bool),
        }],
    ))

    # Optional follower. It is started idle unless path_follower_enable:=true;
    # arming the tracker (/person_tracker/enable or ~/start) arms it through its
    # ~/enable service, so one call drives the whole chain.
    follower_launch_file = os.path.join(
        get_package_share_directory("aid_person_follow"), "launch",
        "person_path_follower.launch.py")
    if os.path.exists(follower_launch_file):
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(follower_launch_file),
            condition=IfCondition(start_path_follower),
            launch_arguments={
                "enable": path_follower_enable,
                "standoff_distance": path_follower_standoff,
            }.items(),
        ))
    else:
        actions.append(LogInfo(msg=(
            "[person_tracker.launch] person_path_follower.launch.py not found; "
            "person following is not available in this install")))

    return LaunchDescription(actions)
