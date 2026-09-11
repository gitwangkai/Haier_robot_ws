from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument ,TimerAction
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
import os

def generate_launch_description():
    can_sensor_config = PathJoinSubstitution([
        FindPackageShare('robot_bringup'), 'config', 'can_sensor.yaml'])
    # Declare launch arguments
    is_pub_battery_state_arg = DeclareLaunchArgument('is_pub_battery_state', default_value='false')
    is_pub_ultrasonic_arg = DeclareLaunchArgument('is_pub_ultrasonic', default_value='false')
    can_socket_interface_arg = DeclareLaunchArgument('can_socket_interface', default_value='can3')
    poweroff_timeout_arg = DeclareLaunchArgument('poweroff_timeout', default_value='5')
    poweroff_delaytime_arg = DeclareLaunchArgument('poweroff_delaytime', default_value='2')
    poweroff_checktime_arg = DeclareLaunchArgument('poweroff_checktime', default_value='5')
    target_battery_arg = DeclareLaunchArgument('target_battery', default_value='18.0')
    # Create and return the launch description
    return LaunchDescription([
        is_pub_battery_state_arg,
        is_pub_ultrasonic_arg,
        can_socket_interface_arg,
        poweroff_timeout_arg,
        poweroff_delaytime_arg,
        poweroff_checktime_arg,
        target_battery_arg,
        Node(
            package='robot_bringup',
            executable='can_sensor_node',
            name='can_sensor_node',
            parameters=[{
                'is_pub_battery_state': LaunchConfiguration('is_pub_battery_state'),
                'is_pub_ultrasonic': LaunchConfiguration('is_pub_ultrasonic'),
                'can_socket_interface': LaunchConfiguration('can_socket_interface'),
                'poweroff_timeout': LaunchConfiguration('poweroff_timeout'),
                'poweroff_delaytime': LaunchConfiguration('poweroff_delaytime'),
                'poweroff_checktime': LaunchConfiguration('poweroff_checktime'),
                'target_battery': LaunchConfiguration('target_battery'),
            },
            can_sensor_config],
            output='screen'),
        
    ])
