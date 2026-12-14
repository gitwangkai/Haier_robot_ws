from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument ,TimerAction
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration
from launch_ros.substitutions import FindPackageShare
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    # Declare launch arguments
    frame_id_arg = DeclareLaunchArgument('frame_id', default_value='body')
    rate_arg = DeclareLaunchArgument('rate', default_value='200.0')
    dm_motor_params_dir = os.path.join(
        get_package_share_directory('dm_motor'), 'config')
    config_filepath = os.path.join(
        dm_motor_params_dir, 'params.yaml')

        # Define the ros2can_bridge node
    ros2can_bridge_node = Node(
        prefix=["taskset -c 3-7"],
        package='ros2socketcan_bridge',
        executable='ros2can_bridge',
        name='can2_bridge_node',
        output='screen',
        parameters=[
            config_filepath,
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
        can_control_node,
        Node(
            prefix=["taskset -c 3-7"],
            package='dm_motor',
            executable='motor_control_node',
            name='dm_motor_node',
            parameters=[config_filepath],
            output='screen'),
        
    ])
