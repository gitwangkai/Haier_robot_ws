# SPDX-FileCopyrightText: NVIDIA CORPORATION & AFFILIATES
# Copyright (c) 2024 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
# http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
#
# SPDX-License-Identifier: Apache-2.0

import launch
import os
from ament_index_python.packages import get_package_share_directory
from launch_ros.actions import Node
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():


    robot_dock_params_dir = os.path.join(
        get_package_share_directory('robot_bringup'), 'param')
    use_sim_time = LaunchConfiguration('use_sim_time', default='False')
    params_file = os.path.join(
        robot_dock_params_dir, 'robot_docking.yaml')

    apriltag_ros_pkg_dir = LaunchConfiguration(
        'apriltag_ros_pkg_dir',
        default=os.path.join(get_package_share_directory('apriltag_ros'), 'launch'))


    docking_server = Node(
        package='opennav_docking',
        executable='opennav_docking',
        name='docking_server',
        output='screen',
        parameters=[params_file],
        remappings=[
            ('cmd_vel', '/cmd_vel_dock'),
            ('cmd_vel_remote_ctrl_safe', '/cmd_vel_remote_ctrl'),
            ('/e_stop', '/chassis_stop'),
        ],
    )
    auto_docking_server = Node(
        package='robot_bringup',
        executable='auto_docking',
        output='screen',
        parameters=[params_file],
    )        
    detector_server = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                [apriltag_ros_pkg_dir, '/launch_continuous.launch.py']),
            launch_arguments={}.items(),
    )

    lifecycle_manager = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_docking',
        output='screen',
        parameters=[{'autostart': True}, {'node_names': ['docking_server']}],
    )

    return launch.LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value=use_sim_time,
            description='Use simulation (Gazebo) clock if true'),
        detector_server,
        docking_server,
        auto_docking_server,
        lifecycle_manager,
        
    ])
