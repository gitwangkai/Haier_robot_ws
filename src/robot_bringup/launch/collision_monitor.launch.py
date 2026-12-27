#!/usr/bin/env python3

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    # Get the launch directory
    bringup_dir = get_package_share_directory('robot_bringup')
    
    use_sim_time = LaunchConfiguration('use_sim_time')
    params_file = LaunchConfiguration('params_file')
    log_level = LaunchConfiguration('log_level')
    autostart = LaunchConfiguration('autostart')
    enable_depth_cameras = LaunchConfiguration('enable_depth_cameras')

    declare_use_sim_time_cmd = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Use simulation (Gazebo) clock if true')

    declare_params_file_cmd = DeclareLaunchArgument(
        'params_file',
        default_value=os.path.join(bringup_dir, 'param', 'collision_monitor_params.yaml'),
        description='Full path to the ROS2 parameters file to use')

    declare_log_level_cmd = DeclareLaunchArgument(
        'log_level', 
        default_value='info',
        description='log level')

    declare_autostart_cmd = DeclareLaunchArgument(
        'autostart',
        default_value='true',
        description='Automatically configure & activate lifecycle nodes')

    declare_enable_depth_cameras_cmd = DeclareLaunchArgument(
        'enable_depth_cameras',
        default_value='false',
        description='Enable RGBD pointcloud filter lifecycle node when depth cameras are active')

    cmd_vel_arbiter_node = Node(
        prefix=["taskset -c 3-7"],
        package='aid_robot_py',
        executable='cmd_vel_arbiter_node',
        name='cmd_vel_arbiter',
        respawn=True,
        respawn_delay=2.0,
        output='screen',
        parameters=[
            {'use_sim_time': ParameterValue(use_sim_time, value_type=bool)},
        ],
    )

    # Collision Monitor is a lifecycle node; it must be configured & activated
    collision_monitor_node = LifecycleNode(
        prefix=["taskset -c 3-7"],
        package='nav2_collision_monitor',
        executable='collision_monitor',
        name='collision_monitor',
        respawn=True,
        respawn_delay=2.0,
        namespace='',
        output='screen',
        parameters=[
            params_file,
            {'use_sim_time': ParameterValue(use_sim_time, value_type=bool)},
        ],
        arguments=['--ros-args', '--log-level', log_level])
    cloud_filter_up_rgbd_node = LifecycleNode(
                    condition=IfCondition(enable_depth_cameras),
                    prefix=["taskset -c 3-7"],
                    package='aid_pointcloud_filter',
                    executable='aid_pointcloud_filter_node',
                    name='cloud_filter_up_rgbd_node',
                    output='screen',
                    respawn=True,
                    respawn_delay=3.0,
                    namespace='',
                    parameters=[params_file,
                    {'use_sim_time': ParameterValue(use_sim_time, value_type=bool),
                    }],
                    arguments=['--ros-args', '--log-level', log_level]
                )
    # Automatically bring collision_monitor through lifecycle transitions
    lifecycle_manager_node = Node(
        condition=UnlessCondition(enable_depth_cameras),
        prefix=["taskset -c 3-7"],
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_collision_monitor',
        output='screen',
        arguments=['--ros-args', '--log-level', log_level],
        parameters=[
            {'use_sim_time': ParameterValue(use_sim_time, value_type=bool)},
            {'autostart': ParameterValue(autostart, value_type=bool)},
            {'node_names': ['collision_monitor']},
        ],
    )
    lifecycle_manager_with_depth_node = Node(
        condition=IfCondition(enable_depth_cameras),
        prefix=["taskset -c 3-7"],
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_collision_monitor',
        output='screen',
        arguments=['--ros-args', '--log-level', log_level],
        parameters=[
            {'use_sim_time': ParameterValue(use_sim_time, value_type=bool)},
            {'autostart': ParameterValue(autostart, value_type=bool)},
            {'node_names': ['collision_monitor', 'cloud_filter_up_rgbd_node']},
        ],
    )

    ld = LaunchDescription()
    
    # Declare the launch options
    ld.add_action(declare_use_sim_time_cmd)
    ld.add_action(declare_params_file_cmd)
    ld.add_action(declare_log_level_cmd)
    ld.add_action(declare_autostart_cmd)
    ld.add_action(declare_enable_depth_cameras_cmd)
    
    # Add cmd_vel arbiter and collision monitor nodes
    ld.add_action(cmd_vel_arbiter_node)
    ld.add_action(collision_monitor_node)
    ld.add_action(lifecycle_manager_node)
    ld.add_action(lifecycle_manager_with_depth_node)
    ld.add_action(cloud_filter_up_rgbd_node)
    
    return ld
