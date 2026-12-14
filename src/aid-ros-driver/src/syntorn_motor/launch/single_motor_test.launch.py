from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, TimerAction
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    # CAN 桥接参数
    can_socket_interface_arg = DeclareLaunchArgument(
        'can_socket_interface', default_value='can2')
    can_bitrate_arg = DeclareLaunchArgument(
        'can_bitrate', default_value='1000000')
    init_can_arg = DeclareLaunchArgument(
        'init_can', default_value='false')

    # 测试参数
    node_id_arg = DeclareLaunchArgument('node_id', default_value='1')
    test_rpm_arg = DeclareLaunchArgument('test_rpm', default_value='20')
    run_duration_arg = DeclareLaunchArgument('run_duration', default_value='3.0')
    accel_ms_arg = DeclareLaunchArgument('accel_ms', default_value='1000')
    test_position_pulses_arg = DeclareLaunchArgument(
        'test_position_pulses', default_value='30000')
    position_profile_rpm_arg = DeclareLaunchArgument(
        'position_profile_rpm', default_value='100')
    position_timeout_arg = DeclareLaunchArgument(
        'position_timeout', default_value='10.0')

    # ros2socketcan_bridge 节点 (Syntron DS/RS 默认 1000Kbps)
    ros2can_bridge_node = Node(
        package='ros2socketcan_bridge',
        executable='ros2can_bridge',
        name='can2_bridge_node',
        output='screen',
        parameters=[
            {'can_socket_interface': LaunchConfiguration('can_socket_interface')},
            {'can_bitrate': LaunchConfiguration('can_bitrate')},
            {'init_can': LaunchConfiguration('init_can')},
        ]
    )

    # 单电机测试节点 (延迟 1s 等 CAN 桥就绪)
    # 测试序列: 速度正转 -> 速度反转 -> 位置正转 -> 位置反转
    single_motor_test_node = TimerAction(
        period=1.0,
        actions=[
            Node(
                package='syntorn_motor',
                executable='single_motor_test',
                output='screen',
                parameters=[
                    {'can_interface': LaunchConfiguration('can_socket_interface')},
                    {'node_id': LaunchConfiguration('node_id')},
                    {'test_rpm': LaunchConfiguration('test_rpm')},
                    {'run_duration': LaunchConfiguration('run_duration')},
                    {'accel_ms': LaunchConfiguration('accel_ms')},
                    {'test_position_pulses': LaunchConfiguration('test_position_pulses')},
                    {'position_profile_rpm': LaunchConfiguration('position_profile_rpm')},
                    {'position_timeout': LaunchConfiguration('position_timeout')},
                ]
            )
        ]
    )

    return LaunchDescription([
        can_socket_interface_arg,
        can_bitrate_arg,
        init_can_arg,
        node_id_arg,
        test_rpm_arg,
        run_duration_arg,
        accel_ms_arg,
        test_position_pulses_arg,
        position_profile_rpm_arg,
        position_timeout_arg,
        ros2can_bridge_node,
        single_motor_test_node,
    ])
