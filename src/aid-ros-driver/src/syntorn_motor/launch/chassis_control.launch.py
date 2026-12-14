from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, TimerAction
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
    can_socket_interface_arg = DeclareLaunchArgument('can_socket_interface', default_value='can2')
    can_bitrate_arg = DeclareLaunchArgument('can_bitrate', default_value='1000000')

    # ros2socketcan_bridge node (Syntron DS/RS 默认波特率 1000Kbps)
    ros2can_bridge_node = Node(
        package='ros2socketcan_bridge',
        executable='ros2can_bridge',
        name='can_bridge_node',
        output='screen',
        prefix=['taskset -c 7'],
        parameters=[
            {'can_socket_interface': LaunchConfiguration('can_socket_interface')},
            {'can_bitrate': LaunchConfiguration('can_bitrate')},
            {'init_can': False},
        ]
    )

    # chassis control node (delay 1s for CAN bridge to be ready)
    chassis_control_node = TimerAction(
        period=1.0,
        actions=[
            Node(
                package='syntorn_motor',
                executable='differential_drive_node',
                output='screen',
                parameters=[
                    {'can_interface': LaunchConfiguration('can_socket_interface')},
                    {'frame_id': LaunchConfiguration('frame_id')},
                    {'rate': LaunchConfiguration('rate')},
                    os.path.join(
                        FindPackageShare('syntorn_motor').find('syntorn_motor'),
                        'config', 'chassis_driver_config.yaml'),
                ]
            )
        ]
    )

    return LaunchDescription([
        frame_id_arg,
        rate_arg,
        can_socket_interface_arg,
        can_bitrate_arg,
        ros2can_bridge_node,
        chassis_control_node,
    ])
