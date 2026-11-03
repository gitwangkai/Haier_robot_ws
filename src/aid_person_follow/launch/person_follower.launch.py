#!/usr/bin/env python3
"""Launch the PD person follower.

Consumes the tracker's ``/person_tracker/target_position`` (PoseStamped), turns
it into a fixed odom-frame goal, and drives the base so the heading is
PD-controlled and the range settles at ``follow_distance`` (default 1 m).

Start the tracker first (``ros2 launch aid_person_follow person_tracker.launch.py``).

Examples::

    ros2 launch aid_person_follow person_follower.launch.py
    ros2 launch aid_person_follow person_follower.launch.py follow_distance:=1.5
    ros2 launch aid_person_follow person_follower.launch.py enable:=false

WARNING: stop any other publisher on ``/cmd_vel_remote_ctrl`` (the legacy
``body_tracker``) first, otherwise two controllers fight over the base.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    target_topic = LaunchConfiguration("target_topic")
    cmd_vel_topic = LaunchConfiguration("cmd_vel_topic")
    odom_frame = LaunchConfiguration("odom_frame")
    base_frame = LaunchConfiguration("base_frame")
    follow_distance = LaunchConfiguration("follow_distance")
    control_rate = LaunchConfiguration("control_rate")
    kp_linear = LaunchConfiguration("kp_linear")
    kd_linear = LaunchConfiguration("kd_linear")
    max_linear = LaunchConfiguration("max_linear")
    linear_tolerance = LaunchConfiguration("linear_tolerance")
    kp_angular = LaunchConfiguration("kp_angular")
    kd_angular = LaunchConfiguration("kd_angular")
    max_angular = LaunchConfiguration("max_angular")
    angular_tolerance = LaunchConfiguration("angular_tolerance")
    min_alignment = LaunchConfiguration("min_alignment")
    allow_reverse = LaunchConfiguration("allow_reverse")
    target_timeout = LaunchConfiguration("target_timeout")
    derivative_filter = LaunchConfiguration("derivative_filter")
    enable = LaunchConfiguration("enable")

    declare_args = [
        DeclareLaunchArgument(
            "target_topic", default_value="/person_tracker/target_position",
            description="PoseStamped published by the tracker"),
        DeclareLaunchArgument(
            "cmd_vel_topic", default_value="/cmd_vel_remote_ctrl",
            description="Twist output; collision_monitor gates it into "
                        "/cmd_vel_remote_ctrl_safe for the chassis"),
        DeclareLaunchArgument(
            "odom_frame", default_value="odom", description="World frame for the goal"),
        DeclareLaunchArgument(
            "base_frame", default_value="base_link", description="Robot frame"),
        DeclareLaunchArgument(
            "follow_distance", default_value="1.0",
            description="Distance to keep from the target (m)"),
        DeclareLaunchArgument(
            "control_rate", default_value="20.0", description="Control loop rate (Hz)"),
        DeclareLaunchArgument(
            "kp_linear", default_value="1.5", description="Range PD proportional gain"),
        DeclareLaunchArgument(
            "kd_linear", default_value="0.3", description="Range PD derivative gain"),
        DeclareLaunchArgument(
            "max_linear", default_value="0.6", description="Max forward speed (m/s)"),
        DeclareLaunchArgument(
            "linear_tolerance", default_value="0.15",
            description="Range deadband (m) to stop creeping"),
        DeclareLaunchArgument(
            "kp_angular", default_value="3.0", description="Heading PD proportional gain"),
        DeclareLaunchArgument(
            "kd_angular", default_value="0.5", description="Heading PD derivative gain"),
        DeclareLaunchArgument(
            "max_angular", default_value="1.5", description="Max yaw rate (rad/s)"),
        DeclareLaunchArgument(
            "angular_tolerance", default_value="0.05",
            description="Heading deadband (rad) to stop chatter"),
        DeclareLaunchArgument(
            "min_alignment", default_value="0.5",
            description="cos(yaw_error) needed before driving forward; below this the "
                        "base only rotates"),
        DeclareLaunchArgument(
            "allow_reverse", default_value="false",
            description="Allow backing up when the target is closer than follow_distance"),
        DeclareLaunchArgument(
            "target_timeout", default_value="0.7",
            description="Stop if no target_position for this long (s)"),
        DeclareLaunchArgument(
            "derivative_filter", default_value="0.7",
            description="EMA weight for the D term (higher = smoother)"),
        DeclareLaunchArgument(
            "enable", default_value="true",
            description="Start following immediately; also toggled by ~/enable service"),
    ]

    node = Node(
        package="aid_person_follow",
        executable="person_follower_node",
        name="person_follower",
        output="screen",
        parameters=[{
            "target_topic": target_topic,
            "cmd_vel_topic": cmd_vel_topic,
            "odom_frame": odom_frame,
            "base_frame": base_frame,
            "follow_distance": ParameterValue(follow_distance, value_type=float),
            "control_rate": ParameterValue(control_rate, value_type=float),
            "kp_linear": ParameterValue(kp_linear, value_type=float),
            "kd_linear": ParameterValue(kd_linear, value_type=float),
            "max_linear": ParameterValue(max_linear, value_type=float),
            "linear_tolerance": ParameterValue(linear_tolerance, value_type=float),
            "kp_angular": ParameterValue(kp_angular, value_type=float),
            "kd_angular": ParameterValue(kd_angular, value_type=float),
            "max_angular": ParameterValue(max_angular, value_type=float),
            "angular_tolerance": ParameterValue(angular_tolerance, value_type=float),
            "min_alignment": ParameterValue(min_alignment, value_type=float),
            "allow_reverse": ParameterValue(allow_reverse, value_type=bool),
            "target_timeout": ParameterValue(target_timeout, value_type=float),
            "derivative_filter": ParameterValue(derivative_filter, value_type=float),
            "enable": ParameterValue(enable, value_type=bool),
        }],
    )

    return LaunchDescription(declare_args + [node])
