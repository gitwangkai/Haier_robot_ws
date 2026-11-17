#!/usr/bin/env python3

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import IncludeLaunchDescription
from launch.actions import LogInfo
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch.substitutions import ThisLaunchFileDir
from launch_ros.actions import Node


def generate_launch_description():


    robot_bringup_pkg_dir = LaunchConfiguration(
        'robot_bringup_pkg_dir',
        default=os.path.join(get_package_share_directory('robot_bringup'), 'launch'))
    pointcloud_filter_pkg_dir = LaunchConfiguration(
        'pointcloud_filter_pkg_dir',
        default=os.path.join(get_package_share_directory('aid_pointcloud_filter'), 'launch'))

    laser_undistortion_pkg_dir = LaunchConfiguration(
        'laser_undistortion_pkg_dir',
        default=os.path.join(get_package_share_directory('laser_undistortion'), 'launch'))
    use_sim_time = LaunchConfiguration('use_sim_time', default='True')
    resolution = LaunchConfiguration('resolution', default='0.05')
    publish_period_sec = LaunchConfiguration('publish_period_sec', default='1.0')
    camera_config = os.path.join(get_package_share_directory('robot_bringup'),
        'param',
        'rear_camera.yaml'
    )
    apriltag_ros_pkg_dir = os.path.join(get_package_share_directory('apriltag_ros'), 'launch')

    # --- person tracking / following ---------------------------------------
    # The tracker (R04M head camera + YOLOv8/OSNet on the QNN DSP) and the
    # straight-line follower are part of the bringup, but tracking is STOPPED by
    # default: nothing runs on the DSP and no target is published until somebody
    # arms it at runtime.
    #
    #   ros2 service call /person_tracker/enable std_srvs/srv/SetBool "{data: true}"
    #   ros2 service call /person_tracker/start std_srvs/srv/Trigger
    #   ros2 service call /person_tracker/stop  std_srvs/srv/Trigger
    #
    # Arming the tracker also arms the follower (it forwards the request to
    # /person_path_planner/enable), so ONE call starts the whole chain and
    # ~/stop stops it again without reloading the QNN models.
    start_person_tracker = LaunchConfiguration('start_person_tracker')
    person_track_enable = LaunchConfiguration('person_track_enable')
    person_tracker_start_camera = LaunchConfiguration('person_tracker_start_camera')
    person_tracker_start_cloud_merge = LaunchConfiguration(
        'person_tracker_start_cloud_merge')
    start_person_follower = LaunchConfiguration('start_person_follower')
    person_follower_enable = LaunchConfiguration('person_follower_enable')
    person_follower_standoff = LaunchConfiguration('person_follower_standoff')

    person_tracker_launch_file = os.path.join(
        get_package_share_directory('aid_person_follow'), 'launch',
        'person_tracker.launch.py')

    if os.path.exists(person_tracker_launch_file):
        person_actions = [IncludeLaunchDescription(
            PythonLaunchDescriptionSource(person_tracker_launch_file),
            condition=IfCondition(start_person_tracker),
            launch_arguments={
                'start_camera': person_tracker_start_camera,
                'start_cloud_merge': person_tracker_start_cloud_merge,
                'enable': person_track_enable,
                'start_path_follower': start_person_follower,
                'path_follower_enable': person_follower_enable,
                'path_follower_standoff': person_follower_standoff,
            }.items(),
        )]
    else:
        person_actions = [LogInfo(msg=(
            '[robot_sim.launch] aid_person_follow person_tracker.launch.py not found; '
            'person tracking is not available in this install'))]

    declare_args = [
        DeclareLaunchArgument(
            'start_person_tracker', default_value='true',
            description='Start the person tracker node (R04M head camera + QNN '
                        'detector) together with its enable/start/stop services. '
                        'Tracking itself stays OFF until person_track_enable or the '
                        '/person_tracker/enable service turns it on'),
        DeclareLaunchArgument(
            'person_track_enable', default_value='false',
            description='Arm tracking immediately. false (default) = armed but '
                        'idle: frames are dropped before decoding and no target is '
                        'published'),
        DeclareLaunchArgument(
            'person_tracker_start_camera', default_value='false',
            description='Start the R04M camera at launch time. false (default) = '
                        'the tracker starts it through launch_manager only while '
                        'tracking or the app preview needs frames, so '
                        '/dev/video_header stays free for other programs'),
        DeclareLaunchArgument(
            'person_tracker_start_cloud_merge', default_value='true',
            description='Let person_tracker.launch.py start cloud_merge_node '),
        DeclareLaunchArgument(
            'start_person_follower', default_value='true',
            description='Also start person_path_follower.launch.py (straight-line '
                        'standoff planner + close-range PID rotation). It idles '
                        'until the tracker is armed, needs the Nav2 '
                        'controller_server to actually drive'),
        DeclareLaunchArgument(
            'person_follower_enable', default_value='false',
            description='Start the follower driving immediately. false (default) = '
                        'launched idle, armed by /person_tracker/enable or '
                        '/person_path_planner/enable'),
        DeclareLaunchArgument(
            'person_follower_standoff', default_value='1.0',
            description='Distance to keep from the person (m)'),
    ]

    return LaunchDescription(declare_args + [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                [ThisLaunchFileDir(), '/robot_state_publisher.launch.py']),
            launch_arguments={'use_sim_time': use_sim_time}.items(),
        ),
        # IncludeLaunchDescription(
        #     PythonLaunchDescriptionSource([ThisLaunchFileDir(), "/camera_rear.launch.py"]),
        #     launch_arguments={'use_sim_time': use_sim_time}.items(),
        # ),
        # IncludeLaunchDescription(
        #     PythonLaunchDescriptionSource([ThisLaunchFileDir(), "/aurora930_multi_launch.py"]),
        #     launch_arguments={'use_sim_time': use_sim_time}.items(),
        # ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([ThisLaunchFileDir(), "/rosbridge_websocket_launch.py"]),
            launch_arguments={'use_sim_time': use_sim_time}.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([ThisLaunchFileDir(), '/collision_monitor.launch.py']),
            launch_arguments={'use_sim_time': use_sim_time}.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                [ThisLaunchFileDir(), '/robot_docking_with_apriltag_real.launch.py']),
            launch_arguments={'use_sim_time': use_sim_time}.items(),
            ),

        Node(
            prefix=["taskset -c 3-7"],
            package='rgbd_calibration',
            executable='rgbd_pose_calibration_node',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time,
                         'extrnal_x': 0.066,
                         'extrnal_y': 0.046,}]),
        Node(
            prefix=["taskset -c 3-7"],
            package='rgbd_calibration',
            executable='dual_depth_calibrator_node',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time}]),
        Node(
            prefix=["taskset -c 3-7"],
            package='robot_bringup',
            executable='robot_pose_pub_node',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time}]),
        Node(
            prefix=["taskset -c 3-7"],
            package='robot_bringup',
            executable='editor_map_node',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time}]),
        Node(
            prefix=["taskset -c 3-7"],
            package='aid_robot_py',
            executable='map_manager_node',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time}]),
        Node(
            prefix=["taskset -c 3-7"],
            package='robot_bringup',
            executable='robot_status_manager_node',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time}]),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([laser_undistortion_pkg_dir, "/laser_undistortion.launch.py"]),
            launch_arguments={'use_sim_time': use_sim_time}.items(),
        ),
        # IncludeLaunchDescription(
        #     PythonLaunchDescriptionSource([pointcloud_filter_pkg_dir, "/pointcloud_filter.launch.py"]),
        #     launch_arguments={'use_sim_time': use_sim_time}.items(),
        # ),
        Node(
            prefix=["taskset -c 3-7"],
            package='aid_robot_py',
            executable='map_transform_node',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time}]),
        Node(
            prefix=["taskset -c 3-7"],
            package='aid_robot_py',
            executable='launch_manager_node',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time}]),
        Node(
            prefix=["taskset -c 3-7"],
            package='robot_bringup',
            executable='forbidden_map_create_node',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time}]),
        Node(
            prefix=["taskset -c 3-7"],
            package='aid_robot_py',
            executable='waypoint_manage_node',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time}]),
        # 外围阻挡监测: 仅在导航中(有新鲜全局路径/导航 action 在执行)时,
        # 1m 内持续有人/障碍 3s -> /block_status = BLOCKED
        Node(
            prefix=["taskset -c 3-7"],
            package='aid_robot_py',
            executable='block_monitor_node',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time}]),
        # Node(
        #     package='aid_cartographer',
        #     executable='map_to_cartomap_publisher.py',
        #     name='map_to_cartomap_publisher',
        #     output='screen',
        #     parameters=[{'use_sim_time': use_sim_time}],
        # ),
        # Node(
        #     package='aid_robot_py',
        #     executable='ai_manager_node',
        #     output='screen',
        #     parameters=[{'use_sim_time': use_sim_time}]),

        # --- person tracking (DISARMED by default) -------------------------
        # person_track_enable:=false keeps the tracker idle (frames dropped
        # before decoding, no target published); arm it at runtime with
        #   ros2 service call /person_tracker/enable std_srvs/srv/SetBool "{data: true}"
        #   ros2 service call /person_tracker/start  std_srvs/srv/Trigger
        #   ros2 service call /person_tracker/stop   std_srvs/srv/Trigger
        # The follower is started idle too and is armed together with the
        # tracker, so one service call drives the whole chain.
    ] + person_actions)
