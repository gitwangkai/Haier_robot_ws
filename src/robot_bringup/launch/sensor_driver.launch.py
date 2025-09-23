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


    chassis_comm_pkg_dir = LaunchConfiguration(
        'chassis_comm_pkg_dir',
        default=os.path.join(get_package_share_directory('zlac8015d_ros2'), 'launch'))
    dm_imu_pkg_dir = LaunchConfiguration(
        'dm_imu_can_pkg_dir',
        default=os.path.join(get_package_share_directory('dm_imu_can'), 'launch'))

    use_sim_time = LaunchConfiguration('use_sim_time', default='false')

    LDS_LAUNCH_FILE = '/uart_lidar.launch'
    lidar_pkg_dir = LaunchConfiguration(
        'lidar_pkg_dir',
        default=os.path.join(get_package_share_directory('bluesea2'), 'launch'))

    return LaunchDescription([

        # IncludeLaunchDescription(
        #     PythonLaunchDescriptionSource(
        #         [ThisLaunchFileDir(), '/robot_state_publisher.launch.py']),
        #     launch_arguments={}.items(),
        # ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                [ThisLaunchFileDir(), '/mcu_control.launch.py']),
            launch_arguments={}.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([lidar_pkg_dir, LDS_LAUNCH_FILE]),
            launch_arguments={}.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([chassis_comm_pkg_dir, "/chassis_control.launch.py"]),
            launch_arguments={}.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([dm_imu_pkg_dir, "/dm_imu_can.launch.py"]),
            launch_arguments={}.items(),
        ),
        Node(
            prefix=["taskset -c 3-7"],
            package='dm_motor',
            executable='motor_control_node',
            parameters=[{'homing_force': 2000},
                        {'run_force': 2000}],
            output='screen'),
        # Node(
        #     package='dm_imu',
        #     executable='dm_imu_node',
        #     name='dm_imu_node',
        #     output='screen',
        #     parameters=[
        #         {'port': '/dev/ttyACM0'},
        #         {'baud': 921600}
        #     ]
        # )
    ])
