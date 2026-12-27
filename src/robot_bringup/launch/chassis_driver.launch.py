#!/usr/bin/env python3

import os
import time

from ament_index_python.packages import (
    PackageNotFoundError,
    get_package_share_directory,
)
from can_msgs.msg import Frame
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction, TimerAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor


SDO_READ_RESPONSES = (0x43, 0x4B, 0x4F)
SDO_ABORT_RESPONSE = 0x80


def _normalize_motor_type(motor_type):
    aliases = {
        'syntorn': 'syntorn',
        'syntorn_motor': 'syntorn',
        'zlac': 'zlac',
        'zlac8015d_ros2': 'zlac',
        'zlac_diff_drive_controller': 'zlac',
    }
    return aliases.get(motor_type.strip().lower())


def _make_sdo_read_request(node_id, index, sub_index=0):
    message = Frame()
    message.id = 0x600 + node_id
    message.dlc = 8
    message.data = [
        0x40,
        index & 0xFF,
        (index >> 8) & 0xFF,
        sub_index,
        0,
        0,
        0,
        0,
    ]
    return message


def _read_sdo(executor, publisher, responses, node_id, index, timeout,
              retries):
    response_id = 0x580 + node_id
    for _ in range(max(1, retries)):
        responses.clear()
        publisher.publish(_make_sdo_read_request(node_id, index))
        deadline = time.monotonic() + timeout

        while time.monotonic() < deadline:
            executor.spin_once(
                timeout_sec=min(0.05, max(0.0, deadline - time.monotonic())))
            while responses:
                message = responses.pop(0)
                can_id = message.id & 0x1FFFFFFF
                if can_id != response_id or message.dlc < 4:
                    continue
                if (message.data[1] != (index & 0xFF) or
                        message.data[2] != ((index >> 8) & 0xFF) or
                        message.data[3] != 0):
                    continue
                return message.data[0]
    return None


def _identify_motor(executor, publisher, responses, timeout, retries):
    vendor_response = _read_sdo(
        executor, publisher, responses, 1, 0x4506, timeout, retries)
    if vendor_response in SDO_READ_RESPONSES:
        return 'syntorn'

    node_two_response = _read_sdo(
        executor, publisher, responses, 2, 0x1000, timeout, retries)
    if node_two_response is not None:
        return 'syntorn'

    node_one_response = _read_sdo(
        executor, publisher, responses, 1, 0x1000, timeout, retries)
    if (node_one_response in SDO_READ_RESPONSES or
            node_one_response == SDO_ABORT_RESPONSE or
            vendor_response == SDO_ABORT_RESPONSE):
        return 'zlac'
    return None


def _detect_motor_via_topics(interface, timeout, retries,
                             bridge_wait_timeout):
    probe_context = Context()
    rclpy.init(context=probe_context)
    node = rclpy.create_node('chassis_driver_probe', context=probe_context)
    executor = SingleThreadedExecutor(context=probe_context)
    executor.add_node(node)
    responses = []

    receive_topic = f'/CAN/{interface}/receive'
    transmit_topic = f'/CAN/{interface}/transmit'
    subscription = node.create_subscription(
        Frame, receive_topic, responses.append, 20)
    publisher = node.create_publisher(Frame, transmit_topic, 20)

    try:
        deadline = time.monotonic() + bridge_wait_timeout
        while time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.1)
            if (publisher.get_subscription_count() > 0 and
                    node.count_publishers(receive_topic) > 0):
                break
        else:
            raise RuntimeError('ros2socketcan_bridge topics are not ready')

        return _identify_motor(
            executor, publisher, responses, timeout, retries)
    finally:
        node.destroy_subscription(subscription)
        node.destroy_publisher(publisher)
        executor.remove_node(node)
        executor.shutdown()
        node.destroy_node()
        probe_context.shutdown()


def _driver_config_path(motor_type):
    """Share path of the parameter file for the selected driver.

    Resolution is lazy on purpose. It used to run unconditionally inside
    generate_launch_description(), which made BOTH driver packages hard launch
    requirements: with syntorn_motor carrying no build recipe (COLCON_IGNORE, no
    CMakeLists.txt, no sources) a clean merged build has no
    install/syntorn_motor, and the whole bringup died in this file even when the
    chassis only ever needs zlac8015d_ros2. See docs/syntorn_motor_analysis.md.
    """
    package = 'syntorn_motor' if motor_type == 'syntorn' else 'zlac8015d_ros2'
    return os.path.join(
        get_package_share_directory(package),
        'config', 'chassis_driver_config.yaml')


def _launch_selected_driver(context):
    requested_type = LaunchConfiguration('chassis_motor_type').perform(context)
    interface = LaunchConfiguration('chassis_can_interface').perform(context)
    timeout = float(LaunchConfiguration('chassis_probe_timeout').perform(context))
    retries = int(LaunchConfiguration('chassis_probe_retries').perform(context))
    bridge_wait_timeout = float(
        LaunchConfiguration('chassis_bridge_wait_timeout').perform(context))

    motor_type = _normalize_motor_type(requested_type)
    actions = []

    if requested_type.strip().lower() == 'auto':
        try:
            motor_type = _detect_motor_via_topics(
                interface,
                timeout,
                retries,
                bridge_wait_timeout,
            )
        except (OSError, RuntimeError, ValueError) as error:
            actions.append(LogInfo(msg=f'Chassis motor probe failed: {error}'))

        if motor_type is None:
            fallback = LaunchConfiguration(
                'chassis_probe_fallback').perform(context)
            motor_type = _normalize_motor_type(fallback)
            if motor_type is None:
                return actions + [LogInfo(
                    msg='Chassis motor detection failed; no driver started')]
            actions.append(LogInfo(msg=(
                f'Chassis motor detection failed; falling back to {motor_type}')))
    elif motor_type is None:
        return [LogInfo(msg=(
            f'Unsupported chassis_motor_type: {requested_type}; '
            'use auto, syntorn, or zlac'))]

    # A driver is only started when its own package is actually installed. This
    # never silently substitutes the other vendor's driver: a wire mismatch on
    # the chassis CAN bus is not something to guess about.
    try:
        config_path = _driver_config_path(motor_type)
    except (PackageNotFoundError, LookupError) as error:
        return actions + [LogInfo(msg=(
            f'Chassis driver package for {motor_type} is not installed '
            f'({error}); no driver started'))]

    actions.extend([
        LogInfo(msg=(
            f'Chassis motor type: {motor_type}; starting driver on '
            f'{interface}')),
        Node(
            package=('syntorn_motor' if motor_type == 'syntorn'
                     else 'zlac8015d_ros2'),
            executable='differential_drive_node',
            name='diff_drive_controller',
            output='screen',
            parameters=[
                {'can_interface': interface},
                {'frame_id': LaunchConfiguration('frame_id')},
                {'rate': LaunchConfiguration('rate')},
                config_path,
            ],
            # The chassis must react to the aggregated safety state, not to the
            # raw MCU report: /chassis_stop is produced by can_sensor_node and
            # also covers the wired-charging interlock. Encoding is
            # -1 unknown / 0 released / 1 pressed, and this driver treats every
            # non-zero value as a press. See
            # robot_bringup/include/robot_bringup/estop_state.hpp and
            # docs/estop_chain.md.
            remappings=[
                ('/e_stop', '/chassis_stop'),
                ('cmd_vel', '/cmd_vel_safe'),
                ('cmd_vel_remote_ctrl_safe', '/cmd_vel_remote_ctrl_safe_unused'),
            ],
        ),
    ])
    return actions


def generate_launch_description():
    bridge_node = Node(
        package='ros2socketcan_bridge',
        executable='ros2can_bridge',
        name='chassis_can_bridge_node',
        output='screen',
        prefix=['taskset -c 7'],
        parameters=[{
            'can_socket_interface': LaunchConfiguration(
                'chassis_can_interface'),
            'can_bitrate': 250000,
            'init_can': False,
        }],
    )

    return LaunchDescription([
        DeclareLaunchArgument('frame_id', default_value='body'),
        DeclareLaunchArgument('rate', default_value='200.0'),
        DeclareLaunchArgument(
            'chassis_motor_type', default_value='auto',
            description='auto, syntorn, or zlac'),
        DeclareLaunchArgument('chassis_can_interface', default_value='can3'),
        DeclareLaunchArgument('chassis_probe_timeout', default_value='0.3'),
        DeclareLaunchArgument('chassis_probe_retries', default_value='2'),
        DeclareLaunchArgument(
            'chassis_bridge_wait_timeout', default_value='3.0'),
        DeclareLaunchArgument(
            'chassis_probe_fallback', default_value='zlac',
            description='Driver used if detection fails; use none to disable'),
        bridge_node,
        TimerAction(
            period=1.0,
            actions=[OpaqueFunction(function=_launch_selected_driver)],
        ),
    ])
