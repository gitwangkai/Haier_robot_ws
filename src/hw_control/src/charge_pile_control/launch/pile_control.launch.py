from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    can_interface_arg = DeclareLaunchArgument(
        'can_interface',
        default_value='can0',
        description='CAN 总线接口名称，影响订阅/发布的 topic 前缀 CAN/<interface>/...'
    )

    log_level_arg = DeclareLaunchArgument(
        'log_level',
        default_value='info',
        description='日志级别: debug / info / warn / error'
    )

    pile_control_node = Node(
        package='charge_pile_control',
        executable='pile_control_node',
        name='pile_control_node',
        output='screen',
        arguments=['--ros-args', '--log-level', LaunchConfiguration('log_level')],
        remappings=[
            ('CAN/can0/transmit', ['CAN/', LaunchConfiguration('can_interface'), '/transmit']),
            ('CAN/can0/receive',  ['CAN/', LaunchConfiguration('can_interface'), '/receive']),
        ],
    )

    return LaunchDescription([
        can_interface_arg,
        log_level_arg,
        pile_control_node,
    ])
