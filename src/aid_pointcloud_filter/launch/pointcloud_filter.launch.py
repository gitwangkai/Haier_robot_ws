#!/usr/bin/python3

from ament_index_python.packages import get_package_share_directory
from launch.actions import DeclareLaunchArgument
from launch import LaunchDescription
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

import os

def generate_launch_description():
    config = os.path.join(
        get_package_share_directory('aid_pointcloud_filter'),
        'cfg',
        'pointcloud_filter.yaml'
    )
    
    lifecycle_nodes = ["cloud_filter_up_rgbd_node","cloud_filter_down_rgbd_node"]
    use_sim_time = LaunchConfiguration('use_sim_time',default='true')
    autostart = LaunchConfiguration('autostart',default='true')
    log_level = LaunchConfiguration('log_level',default='INFO')
    aid_pointcloud_filter_dir = LaunchConfiguration(
        'aid_pointcloud_filter_dir', default=config)

    run_aid_pointcloud_filter_node = Node(
        prefix=["taskset -c 3-7"],
        package='aid_pointcloud_filter',
        executable='aid_pointcloud_filter_node',
        name='cloud_filter_up_rgbd_node',
        parameters=[config],
        output='screen',
    )
    run_aid_pointcloud_filter2_node = Node(
        prefix=["taskset -c 3-7"],
        package='aid_pointcloud_filter',
        executable='aid_pointcloud_filter_node',
        name='cloud_filter_down_rgbd_node',
        parameters=[config],
        output='screen',
    )

    lifecycle_node = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_cloud_filter',
        output='screen',
        arguments=['--ros-args', '--log-level', log_level],
        parameters=[{'use_sim_time': use_sim_time},
                    {'autostart': autostart},
                    {'node_names': lifecycle_nodes}],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'aid_pointcloud_filter_dir',
            default_value=aid_pointcloud_filter_dir,
            description='Full path to turtlebot3 parameter file to load'
        ),
        run_aid_pointcloud_filter_node,
        run_aid_pointcloud_filter2_node,
        lifecycle_node,
    ])

