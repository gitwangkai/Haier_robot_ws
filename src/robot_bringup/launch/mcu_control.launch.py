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
    enable_on_start_arg = DeclareLaunchArgument('enable_on_start', default_value='true')
    disable_on_end_arg = DeclareLaunchArgument('disable_on_end', default_value='true')


        # Define the ros2can_bridge node
    ros2can_bridge_node = Node(
        prefix=["taskset -c 3-7"],
        package='ros2socketcan_bridge',
        executable='ros2can_bridge',
        name='can0_bridge_node',
        output='screen',
        parameters=[
            {'can_socket_interface': "can0"},
            {'can_bitrate': 1000000},
            {'init_can': False}
        ]
    )
    
    # Define the chassis control node with a 1-second delay
    can_control_node = TimerAction(
        period=2.0,
        actions=[
            ros2can_bridge_node
        ]
    )

    # Create and return the launch description
    return LaunchDescription([
        frame_id_arg,
        rate_arg,
        enable_on_start_arg,
        disable_on_end_arg,
        can_control_node,
        Node(
            package='robot_bringup',
            executable='can_sensor_node',
            output='screen'),
        
    ])
