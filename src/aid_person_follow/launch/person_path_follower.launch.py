#!/usr/bin/env python3
"""Straight-line path planner for person following (Nav2 controller follows it).

The tracker (``person_tracker.launch.py``) already reports the locked person as
``geometry_msgs/PoseStamped`` in ``odom``. This planner turns that into a
straight line whose end point sits ``standoff_distance`` (default 1 m) away from
the person, on the robot's side, facing them, and sends it to the Nav2
``/follow_path`` action. The running ``controller_server`` (MPPI / pure-pursuit
shim) then drives the base through the normal chain:

    person_path_planner -> /follow_path -> controller_server -> cmd_vel_nav
        -> velocity_smoother -> cmd_vel -> collision_monitor -> chassis

Requires the Nav2 stack to be up (local costmap + controller_server active), but
NOT the behavior-tree navigator: there is no global planning step, the straight
line *is* the plan.

Do not run ``person_follower.launch.py`` at the same time - both drive the base.

Examples::

    # tracker already running, nav2 already running
    ros2 launch aid_person_follow person_path_follower.launch.py

    # keep 1.5 m and replan more eagerly
    ros2 launch aid_person_follow person_path_follower.launch.py \\
        standoff_distance:=1.5 replan_distance:=0.15 replan_period:=1.0

    # start disabled; toggle with the ~/enable service
    ros2 launch aid_person_follow person_path_follower.launch.py enable:=false
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    target_topic = LaunchConfiguration("target_topic")
    odom_frame = LaunchConfiguration("odom_frame")
    base_frame = LaunchConfiguration("base_frame")
    standoff_distance = LaunchConfiguration("standoff_distance")
    goal_tolerance = LaunchConfiguration("goal_tolerance")
    path_step = LaunchConfiguration("path_step")
    min_path_length = LaunchConfiguration("min_path_length")
    align_threshold = LaunchConfiguration("align_threshold")
    max_linear_speed = LaunchConfiguration("max_linear_speed")
    allow_backup = LaunchConfiguration("allow_backup")
    control_rate = LaunchConfiguration("control_rate")
    replan_distance = LaunchConfiguration("replan_distance")
    replan_period = LaunchConfiguration("replan_period")
    target_timeout = LaunchConfiguration("target_timeout")
    action_name = LaunchConfiguration("action_name")
    controller_id = LaunchConfiguration("controller_id")
    goal_checker_id = LaunchConfiguration("goal_checker_id")
    action_watchdog_seconds = LaunchConfiguration("action_watchdog_seconds")
    publish_path = LaunchConfiguration("publish_path")
    enable = LaunchConfiguration("enable")
    close_rotate_enable = LaunchConfiguration("close_rotate_enable")
    close_distance = LaunchConfiguration("close_distance")
    close_hysteresis = LaunchConfiguration("close_hysteresis")
    cmd_vel_topic = LaunchConfiguration("cmd_vel_topic")
    rot_rate = LaunchConfiguration("rot_rate")
    rot_kp = LaunchConfiguration("rot_kp")
    rot_ki = LaunchConfiguration("rot_ki")
    rot_kd = LaunchConfiguration("rot_kd")
    rot_i_clamp = LaunchConfiguration("rot_i_clamp")
    rot_d_filter = LaunchConfiguration("rot_d_filter")
    rot_max_angular = LaunchConfiguration("rot_max_angular")
    rot_tolerance = LaunchConfiguration("rot_tolerance")
    keep_last_goal_on_lost = LaunchConfiguration("keep_last_goal_on_lost")
    lost_give_up_seconds = LaunchConfiguration("lost_give_up_seconds")
    lost_retry_limit = LaunchConfiguration("lost_retry_limit")

    declare_args = [
        DeclareLaunchArgument(
            "target_topic", default_value="/person_tracker/target_position",
            description="Locked person published by person_tracker (PoseStamped)"),
        DeclareLaunchArgument(
            "odom_frame", default_value="odom",
            description="Frame for the planned path; must match the local "
                        "costmap's global_frame"),
        DeclareLaunchArgument(
            "base_frame", default_value="base_link",
            description="Robot frame used to read the current pose from TF"),
        DeclareLaunchArgument(
            "standoff_distance", default_value="1.0",
            description="Distance to keep from the person (m)"),
        DeclareLaunchArgument(
            "goal_tolerance", default_value="0.10",
            description="Ignore standoff errors smaller than this (m), and the "
                        "distance below which the robot holds instead of backing up"),
        DeclareLaunchArgument(
            "path_step", default_value="0.10",
            description="Spacing of the poses along the straight line (m)"),
        DeclareLaunchArgument(
            "min_path_length", default_value="0.12",
            description="A shorter path is not sent; the robot only corrects heading"),
        DeclareLaunchArgument(
            "align_threshold", default_value="0.08",
            description="Heading error (rad) worth planning an in-place turn for"),
        DeclareLaunchArgument(
            "max_linear_speed", default_value="0.5",
            description="Conservative max linear speed for direct person following (m/s)"),
        DeclareLaunchArgument(
            "allow_backup", default_value="false",
            description="Plan backwards when the person comes closer than "
                        "standoff_distance (MPPI is configured forward-only, so "
                        "false means 'hold position')"),
        DeclareLaunchArgument(
            "control_rate", default_value="5.0", description="Planner loop rate (Hz)"),
        DeclareLaunchArgument(
            "replan_distance", default_value="0.20",
            description="Replan once the standoff goal moved this far (m)"),
        DeclareLaunchArgument(
            "replan_period", default_value="0.8",
            description="Refresh a still-moving path at least this often (s)"),
        DeclareLaunchArgument(
            "target_timeout", default_value="0.7",
            description="Consider the target lost after this long without a "
                        "new position (s)"),
        DeclareLaunchArgument(
            "keep_last_goal_on_lost", default_value="false",
            description="When the person is lost, keep driving to the standoff "
                        "goal frozen at the moment of the loss instead of "
                        "stopping; hold there once reached"),
        DeclareLaunchArgument(
            "lost_give_up_seconds", default_value="0.0",
            description="Give up driving to the frozen last goal after this "
                        "long (s); 0 = keep trying until it is reached"),
        DeclareLaunchArgument(
            "lost_retry_limit", default_value="3",
            description="FollowPath aborts/rejections tolerated while driving "
                        "to the last goal before giving up (0 = retry forever)"),
        DeclareLaunchArgument(
            "action_name", default_value="/follow_path",
            description="Nav2 controller action (nav2_msgs/action/FollowPath)"),
        DeclareLaunchArgument(
            "controller_id", default_value="FollowPath",
            description="controller_server plugin id (controller_plugins entry)"),
        DeclareLaunchArgument(
            "goal_checker_id", default_value="",
            description="goal checker id; empty = controller_server default"),
        DeclareLaunchArgument(
            "action_watchdog_seconds", default_value="5.0",
            description="Drop a FollowPath goal that stays SENDING/CANCELLING "
                        "this long and plan again (0 = never). Without it an "
                        "unanswered goal freezes the planner and the robot just "
                        "stands still, typically after a loss/re-acquire cycle"),
        DeclareLaunchArgument(
            "publish_path", default_value="true",
            description="Publish the planned path on ~/path for rviz"),
        DeclareLaunchArgument(
            "enable", default_value="true",
            description="Start following immediately; also toggled by ~/enable"),
        DeclareLaunchArgument(
            "close_rotate_enable", default_value="true",
            description="Closer than close_distance, release Nav2 and turn the "
                        "base towards the person with a PID on cmd_vel"),
        DeclareLaunchArgument(
            "close_distance", default_value="0.0",
            description="Range (m) at which the PID rotation takes over; "
                        "0 = auto (standoff_distance + 2 * goal_tolerance)"),
        DeclareLaunchArgument(
            "close_hysteresis", default_value="0.15",
            description="Extra range before handing control back to the path "
                        "planner, so the two modes do not flip-flop (m)"),
        DeclareLaunchArgument(
            "cmd_vel_topic", default_value="/cmd_vel_remote_ctrl",
            description="Twist topic for direct person following "
                        "(routed through collision_monitor -> /cmd_vel_remote_ctrl_safe)"),
        DeclareLaunchArgument(
            "rot_rate", default_value="20.0",
            description="PID rotation loop rate (Hz), independent of control_rate"),
        DeclareLaunchArgument(
            "rot_kp", default_value="1.8", description="Yaw PID proportional gain"),
        DeclareLaunchArgument(
            "rot_ki", default_value="0.4", description="Yaw PID integral gain"),
        DeclareLaunchArgument(
            "rot_kd", default_value="0.08", description="Yaw PID derivative gain"),
        DeclareLaunchArgument(
            "rot_i_clamp", default_value="0.6",
            description="Max integral contribution (rad/s), anti-windup"),
        DeclareLaunchArgument(
            "rot_d_filter", default_value="0.7",
            description="Derivative low-pass coefficient (0 = off, 0.99 = heavy)"),
        DeclareLaunchArgument(
            "rot_max_angular", default_value="1.2",
            description="Yaw rate clamp for the PID (rad/s)"),
        DeclareLaunchArgument(
            "rot_tolerance", default_value="0.04",
            description="Heading error (rad) considered 'facing the person'"),
    ]

    node = Node(
        package="aid_person_follow",
        executable="person_path_planner_node",
        name="person_path_planner",
        output="screen",
        parameters=[{
            "target_topic": target_topic,
            "odom_frame": odom_frame,
            "base_frame": base_frame,
            "standoff_distance": ParameterValue(standoff_distance, value_type=float),
            "goal_tolerance": ParameterValue(goal_tolerance, value_type=float),
            "path_step": ParameterValue(path_step, value_type=float),
            "min_path_length": ParameterValue(min_path_length, value_type=float),
            "align_threshold": ParameterValue(align_threshold, value_type=float),
            "max_linear_speed": ParameterValue(max_linear_speed, value_type=float),
            "allow_backup": ParameterValue(allow_backup, value_type=bool),
            "control_rate": ParameterValue(control_rate, value_type=float),
            "replan_distance": ParameterValue(replan_distance, value_type=float),
            "replan_period": ParameterValue(replan_period, value_type=float),
            "target_timeout": ParameterValue(target_timeout, value_type=float),
            "keep_last_goal_on_lost": ParameterValue(keep_last_goal_on_lost,
                                                     value_type=bool),
            "lost_give_up_seconds": ParameterValue(lost_give_up_seconds,
                                                   value_type=float),
            "lost_retry_limit": ParameterValue(lost_retry_limit,
                                               value_type=int),
            "action_name": action_name,
            "controller_id": controller_id,
            "goal_checker_id": goal_checker_id,
            "action_watchdog_seconds": ParameterValue(action_watchdog_seconds,
                                                     value_type=float),
            "publish_path": ParameterValue(publish_path, value_type=bool),
            "enable": ParameterValue(enable, value_type=bool),
            "close_rotate_enable": ParameterValue(close_rotate_enable,
                                                  value_type=bool),
            "close_distance": ParameterValue(close_distance, value_type=float),
            "close_hysteresis": ParameterValue(close_hysteresis, value_type=float),
            "cmd_vel_topic": cmd_vel_topic,
            "rot_rate": ParameterValue(rot_rate, value_type=float),
            "rot_kp": ParameterValue(rot_kp, value_type=float),
            "rot_ki": ParameterValue(rot_ki, value_type=float),
            "rot_kd": ParameterValue(rot_kd, value_type=float),
            "rot_i_clamp": ParameterValue(rot_i_clamp, value_type=float),
            "rot_d_filter": ParameterValue(rot_d_filter, value_type=float),
            "rot_max_angular": ParameterValue(rot_max_angular, value_type=float),
            "rot_tolerance": ParameterValue(rot_tolerance, value_type=float),
        }],
    )

    return LaunchDescription(declare_args + [node])
