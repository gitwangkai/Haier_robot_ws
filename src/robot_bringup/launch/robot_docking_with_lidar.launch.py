# Copyright (c) 2026 Haier Robotics. All rights reserved.
# Author: Gemini & Antigravity Pair Programming
# Description: Pure 2D LiDAR Autonomous Docking Launch File

import os
import launch
from ament_index_python.packages import get_package_share_directory
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    robot_bringup_dir = get_package_share_directory('robot_bringup')
    robot_dock_params_dir = os.path.join(robot_bringup_dir, 'param')
    dock_staging_bt_xml = os.path.join(
        get_package_share_directory('aid_navigation2'),
        'behavior_trees',
        'dock_staging_bt.xml')
    
    use_sim_time = LaunchConfiguration('use_sim_time', default='False')
    params_file = LaunchConfiguration(
        'docking_params_file',
        default=os.path.join(robot_dock_params_dir, 'robot_docking_lidar.yaml'))

    # 1. Pure 2D LiDAR Dual-Reflector Detector Node
    lidar_dock_detector = Node(
        package='robot_bringup',
        executable='dock_pose_detector',
        name='dock_pose_detector',
        output='screen',
        parameters=[params_file],
    )

    # 2. OpenNav Docking Server (with camera detector decoupled & rotate_to_dock enabled)
    docking_server = Node(
        package='opennav_docking',
        executable='opennav_docking',
        name='docking_server',
        output='screen',
        parameters=[params_file, {'navigator_bt_xml': dock_staging_bt_xml}],
    )

    # 3. High-level Auto Docking Service Bridge (BMS & Action Client)
    auto_docking_server = Node(
        package='robot_bringup',
        executable='auto_docking',
        name='auto_docking_server',
        output='screen',
        parameters=[params_file],
    )

    # 4. Nav2 Lifecycle Manager for Docking Server
    lifecycle_manager = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_docking',
        output='screen',
        parameters=[
            {'autostart': True},
            {'node_names': ['docking_server']}
        ],
    )

    return launch.LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value=use_sim_time,
            description='Use simulation (Gazebo) clock if true'),
        DeclareLaunchArgument(
            'docking_params_file',
            default_value=params_file,
            description='Full path to the ROS2 parameters file for docking'),
        lidar_dock_detector,
        docking_server,
        auto_docking_server,
        lifecycle_manager,
    ])
