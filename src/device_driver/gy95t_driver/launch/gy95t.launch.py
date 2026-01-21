from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    pkg_share = get_package_share_directory('gy95t_driver')
    config_file = os.path.join(pkg_share, 'config', 'params.yaml')

    serial_port_arg = DeclareLaunchArgument('serial_port', default_value='/dev/ttyCH343USB0')
    baud_rate_arg = DeclareLaunchArgument('baud_rate', default_value='115200')
    frame_id_arg = DeclareLaunchArgument('frame_id', default_value='imu_link')
    output_mode_arg = DeclareLaunchArgument('output_mode', default_value='query')

    node = Node(
        package='gy95t_driver',
        executable='gy95t_node',
        name='gy95t_node',
        output='screen',
        parameters=[
            config_file,
            {
                'serial_port': LaunchConfiguration('serial_port'),
                'baud_rate': LaunchConfiguration('baud_rate'),
                'frame_id': LaunchConfiguration('frame_id'),
                'output_mode': LaunchConfiguration('output_mode'),
            },
        ],
        emulate_tty=True,
    )

    return LaunchDescription([
        serial_port_arg,
        baud_rate_arg,
        frame_id_arg,
        output_mode_arg,
        node,
    ])
