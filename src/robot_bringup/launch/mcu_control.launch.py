from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument ,TimerAction
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration
from launch_ros.substitutions import FindPackageShare
import os

def generate_launch_description():
    # Declare launch arguments
    frame_id_arg = DeclareLaunchArgument('frame_id', default_value='body')
    rate_arg = DeclareLaunchArgument('rate', default_value='200.0')

    # Create and return the launch description
    return LaunchDescription([
        frame_id_arg,
        rate_arg,
        Node(
            package='robot_bringup',
            executable='can_sensor_node',
            output='screen'),
        
    ])
