#!/usr/bin/env python3
"""Launch the robot's HEAD USB camera as a usb_cam node.

The parameter file is selected automatically from the *detected camera model*,
so this single launch works for every head-camera variant used on the robot:

    eba4:1303  Image+ Fic760xUsbCamera -> param/fic760x_camera.yaml
    0bda:5875  Realtek R04M-R-Camera   -> param/r04m_camera.yaml

Detection reads the USB vendor/product ids of the device behind `video_device`
from sysfs (following the /dev/video_header udev symlink), so nothing has to be
hard-coded per unit. The chosen file is logged at startup; `param_file:=...`
forces a specific file and wins over detection.

The file name is historical (it started out as the R04M launch) and is kept so
existing references (aid_person_follow, launch_manager configs) keep working.

Topics ('header_camera' namespace):

    /header_camera/image_raw             sensor_msgs/Image  (MJPG passthrough)
    /header_camera/image_raw/compressed  sensor_msgs/CompressedImage
    /header_camera/camera_info           sensor_msgs/CameraInfo

Resolution, framerate and pixel format come from the selected parameter file;
pass image_width:=/image_height:=/framerate:=/pixel_format:= to override them.

Note: the usb_cam node creates its publishers and starts streaming lazily, so
the camera only starts capturing once a subscriber appears on image_raw.

Usage:
    ros2 launch robot_bringup camera_r04m.launch.py
    ros2 launch robot_bringup camera_r04m.launch.py video_device:=/dev/video4
    ros2 launch robot_bringup camera_r04m.launch.py param_file:=r04m_camera.yaml
    ros2 launch robot_bringup camera_r04m.launch.py image_width:=640 image_height:=480 framerate:=30.0
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

# USB vendor:product of the head cameras this robot ships with ->
# (parameter file, human readable model name).
CAMERA_MODELS = {
    ('eba4', '1303'): ('fic760x_camera.yaml', 'Image+ Fic760xUsbCamera'),
    ('0bda', '5875'): ('r04m_camera.yaml', 'Realtek R04M-R-Camera'),
}

# Used when the camera is missing or unknown, so the launch still comes up: the
# node keeps retrying and starts streaming as soon as the device appears.
FALLBACK_PARAM_FILE = 'r04m_camera.yaml'


def _sysfs_read(path):
    """Read a small sysfs attribute, returning '' when it is not available."""
    try:
        with open(path, 'r', encoding='utf-8') as handle:
            return handle.read().strip()
    except OSError:
        return ''


def detect_camera_model(device):
    """Return (vendor_id, product_id, card_name) for a /dev/videoN device.

    `device` may be the udev symlink (/dev/video_header); it is resolved first.
    The ids live on the USB device node, which is the parent (or grandparent) of
    the V4L2 device directory in sysfs.
    """
    node = os.path.basename(os.path.realpath(device))
    if not node:
        return '', '', ''
    card_name = _sysfs_read('/sys/class/video4linux/{}/name'.format(node))

    current = os.path.realpath('/sys/class/video4linux/{}/device'.format(node))
    for _ in range(4):
        vendor = _sysfs_read(os.path.join(current, 'idVendor'))
        product = _sysfs_read(os.path.join(current, 'idProduct'))
        if vendor and product:
            return vendor.lower(), product.lower(), card_name
        parent = os.path.dirname(current)
        if parent == current:  # reached the sysfs root
            break
        current = parent
    return '', '', card_name


def resolve_param_file(device, requested):
    """Return (parameter file path, reason) for `device`."""
    param_dir = os.path.join(get_package_share_directory('robot_bringup'), 'param')
    if requested:
        path = requested if os.path.isabs(requested) else os.path.join(param_dir, requested)
        return path, 'requested explicitly'

    vendor, product, card_name = detect_camera_model(device)
    model = CAMERA_MODELS.get((vendor, product))
    if model is not None:
        return (
            os.path.join(param_dir, model[0]),
            'detected {} ({:04x}:{:04x})'.format(model[1], int(vendor, 16), int(product, 16)),
        )

    return (
        os.path.join(param_dir, FALLBACK_PARAM_FILE),
        'fallback: unknown camera {} "{}"'.format(
            '{}:{}'.format(vendor or '????', product or '????'), card_name or 'n/a'),
    )


def _launch_setup(context, *args, **kwargs):
    """Resolve model -> parameter file at launch time, then start the node."""
    device = LaunchConfiguration('video_device').perform(context)
    param_file, reason = resolve_param_file(
        device, LaunchConfiguration('param_file').perform(context).strip())

    actions = [
        LogInfo(msg='[camera_header.launch] device {}: {} ({})'.format(
            device, os.path.basename(param_file), reason)),
    ]
    if not os.path.exists(param_file):
        actions.append(LogInfo(msg=(
            '[camera_header.launch] WARNING: parameter file {} does not exist, '
            'starting with the node defaults'.format(param_file))))

    # Only forward the values the user actually set; everything else comes from
    # the parameter file of the detected model.
    overrides = {}
    for name, value_type in (
            ('framerate', float), ('image_width', int),
            ('image_height', int), ('pixel_format', str)):
        value = LaunchConfiguration(name).perform(context).strip()
        if value:
            overrides[name] = ParameterValue(value, value_type=value_type)

    parameters = [param_file]
    if overrides:
        parameters.append(overrides)

    actions.append(Node(
        package='usb_cam',
        executable='usb_cam_node_exe',
        name='usb_cam_node',
        namespace='header_camera',
        output='screen',
        parameters=parameters,
    ))
    return actions


def generate_launch_description():
    declare_args = [
        DeclareLaunchArgument(
            'video_device', default_value='/dev/video_header',
            description='/dev/video_header is the udev symlink for the head '
                        'camera; override with /dev/videoN if the symlink is absent'),
        DeclareLaunchArgument(
            'param_file', default_value='',
            description='Force a parameter file (absolute, or a name inside '
                        'robot_bringup/param). Empty = pick it from the detected '
                        'camera model'),
        DeclareLaunchArgument(
            'framerate', default_value='',
            description='Capture framerate in Hz; empty = value from the parameter file'),
        DeclareLaunchArgument(
            'image_width', default_value='',
            description='Capture width in pixels; empty = value from the parameter file'),
        DeclareLaunchArgument(
            'image_height', default_value='',
            description='Capture height in pixels; empty = value from the parameter file'),
        DeclareLaunchArgument(
            'pixel_format', default_value='',
            description='usb_cam pixel format (raw_mjpeg publishes MJPG directly with '
                        'minimal CPU load, mjpeg2rgb decodes); empty = value from the file'),
    ]
    return LaunchDescription(declare_args + [OpaqueFunction(function=_launch_setup)])
