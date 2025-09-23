#!/usr/bin/env python3

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():

    use_sim_time = LaunchConfiguration('use_sim_time', default='false')
    urdf_file_name = 'robot.urdf'

    print("urdf_file_name : {}".format(urdf_file_name))

    urdf = os.path.join(
        get_package_share_directory('robot_bringup'),
        'urdf',
        urdf_file_name)

    with open(urdf, 'r') as infp:
        robot_desc = infp.read()

    rsp_params = {'robot_description': robot_desc}

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use simulation (Gazebo) clock if true'),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            output='screen',
            parameters=[rsp_params, {'use_sim_time': use_sim_time}]),
        Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='static_tf_pub_depth_camera2',
        arguments=[
            "0", "0", "0",           # x y z
            "-1.570", "0", "-1.570", # yaw pitch roll (注意顺序)
            "rgbd_camera_link_2",    # parent frame
            "depth_camera_link_2"    # child frame
        ]),
        Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='static_tf_pub_depth_camera1',
        arguments=[
            "0", "0", "0",           # x y z
            "-1.570", "0", "-1.570", # yaw pitch roll (注意顺序)
            "rgbd_camera_link",    # parent frame
            "depth_camera_link"    # child frame
        ]),

    ])