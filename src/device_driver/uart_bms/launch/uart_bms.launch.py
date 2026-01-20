from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    pkg_share = get_package_share_directory('uart_bms')
    config_file = os.path.join(pkg_share, 'config', 'uart_bms.yaml')
    log_level = LaunchConfiguration('log_level')

    declare_log_level_cmd = DeclareLaunchArgument(
        'log_level', default_value='debug',
        description='log level')

    serial_port_arg = DeclareLaunchArgument(
        'serial_port',
        default_value='/dev/ttyCH343USB2',
        description='Serial port device path'
    )

    frame_id_arg = DeclareLaunchArgument(
        'frame_id',
        default_value='battery_link',
        description='Frame ID for the battery'
    )

    uart_bms_node = Node(
        package='uart_bms',
        executable='uart_bms_node',
        name='uart_bms_node',
        output='screen',
        parameters=[
            config_file,
            {
                'serial_port': LaunchConfiguration('serial_port'),
                'frame_id': LaunchConfiguration('frame_id'),
            }
        ],
        arguments=['--ros-args', '--log-level', log_level],
        emulate_tty=True,
    )

    return LaunchDescription([
        declare_log_level_cmd,
        serial_port_arg,
        frame_id_arg,
        uart_bms_node,
    ])
