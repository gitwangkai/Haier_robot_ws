from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    # 获取包的共享目录
    pkg_share = get_package_share_directory('uart_ultrasonics')
    
    # 配置文件路径
    config_file = os.path.join(pkg_share, 'config', 'standard.yaml')
    log_level = LaunchConfiguration('log_level')

    declare_log_level_cmd = DeclareLaunchArgument(
        'log_level', default_value='info',
        description='log level')
    # 声明启动参数
    serial_port_arg = DeclareLaunchArgument(
        'serial_port',
        default_value='/dev/tty_ultrasonic',
        description='Serial port device path'
    )
    
    sensor_model_arg = DeclareLaunchArgument(
        'sensor_model',
        default_value='standard',
        description='Sensor model: standard, uetch101_hex, uetch101_str, sr04t_a1, dyp_me007ys_tx'
    )
    
    sensor_address_arg = DeclareLaunchArgument(
        'sensor_address',
        default_value='1',
        description='Ultrasonic sensor address (1-4, only for standard model)'
    )
    
    trigger_mode_arg = DeclareLaunchArgument(
        'trigger_mode',
        default_value='auto',
        description='Trigger mode: auto or single (only for standard model)'
    )
    
    frame_id_arg = DeclareLaunchArgument(
        'frame_id',
        default_value='ultrasonic_link',
        description='Frame ID for the ultrasonic sensor'
    )
    
    # 创建节点
    uart_ultrasonics_node = Node(
        package='uart_ultrasonics',
        executable='uart_ultrasonics_node',
        name='uart_ultrasonics_node',
        output='screen',
        parameters=[
            config_file,
            {
                'serial_port': LaunchConfiguration('serial_port'),
                'sensor_model': LaunchConfiguration('sensor_model'),
                'sensor_address': LaunchConfiguration('sensor_address'),
                'trigger_mode': LaunchConfiguration('trigger_mode'),
                'frame_id': LaunchConfiguration('frame_id'),
            }
        ],
        arguments=['--ros-args', '--log-level', log_level],
        emulate_tty=True,
    )
    
    return LaunchDescription([
        declare_log_level_cmd,
        serial_port_arg,
        sensor_model_arg,
        sensor_address_arg,
        trigger_mode_arg,
        frame_id_arg,
        uart_ultrasonics_node,
    ])
