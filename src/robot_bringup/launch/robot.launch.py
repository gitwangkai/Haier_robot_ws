#!/usr/bin/env python3

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import IncludeLaunchDescription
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
    use_sim_time = LaunchConfiguration('use_sim_time', default='False')
    resolution = LaunchConfiguration('resolution', default='0.05')
    publish_period_sec = LaunchConfiguration('publish_period_sec', default='1.0')
    camera_config = os.path.join(get_package_share_directory('robot_bringup'),
        'param',
        'rear_camera.yaml'
    )
    apriltag_ros_pkg_dir = os.path.join(get_package_share_directory('apriltag_ros'), 'launch')

    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                [ThisLaunchFileDir(), '/robot_state_publisher.launch.py']),
            launch_arguments={}.items(),
        ),
        # IncludeLaunchDescription(
        #     PythonLaunchDescriptionSource([ThisLaunchFileDir(), "/camera_rear.launch.py"]),
        #     launch_arguments={}.items(),
        # ),
        # IncludeLaunchDescription(
        #     PythonLaunchDescriptionSource([ThisLaunchFileDir(), "/aurora930_multi_launch.py"]),
        #     launch_arguments={}.items(),
        # ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([ThisLaunchFileDir(), "/rosbridge_websocket_launch.py"]),
            launch_arguments={}.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([ThisLaunchFileDir(), '/collision_monitor.launch.py']),
            launch_arguments={'use_sim_time': use_sim_time}.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                [ThisLaunchFileDir(), '/robot_docking_with_apriltag_real.launch.py']),
            launch_arguments={}.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                [robot_bringup_pkg_dir, '/sensor_driver.launch.py']),
            launch_arguments={}.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([
                os.path.join(get_package_share_directory('odom_laser_calibra_tool'), 'launch'),
                "/odom_laser_calibra_tool.launch.py"
            ])
        ),
        Node(
            prefix=["taskset -c 3-7"],
            package='rgbd_calibration',
            executable='rgbd_pose_calibration_node',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time}]),
        Node(
            prefix=["taskset -c 3-7"],
            package='rgbd_calibration',
            executable='dual_depth_calibrator_node',
            output='screen',
            parameters=[os.path.join(get_package_share_directory('rgbd_calibration'), 'config', 'dual_depth_calibrator.yaml'),
                        {'use_sim_time': use_sim_time}]),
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
            launch_arguments={}.items(),
        ),
        # IncludeLaunchDescription(
        #     PythonLaunchDescriptionSource([pointcloud_filter_pkg_dir, "/pointcloud_filter.launch.py"]),
        #     launch_arguments={}.items(),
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
        # 相对运动原语: 精确旋转/前进/后退, 服务 /relative_move
        Node(
            prefix=["taskset -c 3-7"],
            package='aid_robot_py',
            executable='relative_motion_node',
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
        Node(
            prefix=["taskset -c 3-7"],
            package='servo_body_arm_control',
            executable='handle_fixing_operation',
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
    ])
