#!/usr/bin/env python3

import os
import xml.etree.ElementTree as ET
import subprocess

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

def detect_dvt2_hardware():
    """Detect if Image+ Fic760xUsbCamera (eba4:1303)  is connected."""
    try:
        result = subprocess.run(['lsusb'], capture_output=True, text=True, timeout=5)
        return 'eba4:1303' in result.stdout
    except Exception:
        return False


def get_default_config_path(filename):
    colcon_prefix_path = os.environ.get('COLCON_PREFIX_PATH')
    if colcon_prefix_path:
        first_path = colcon_prefix_path.split(':')[0]
        install_path = first_path
        while install_path and os.path.basename(install_path) != 'install':
            parent = os.path.dirname(install_path)
            if parent == install_path:
                break
            install_path = parent
        if install_path and os.path.basename(install_path) == 'install':
            return os.path.join(os.path.dirname(install_path), 'config', filename)
        return os.path.join(os.path.dirname(first_path), 'config', filename)
    return os.path.join('/home/dongfang/code/haier-robot-ws/config', filename)


def load_laser_calibration(path):
    if not os.path.exists(path):
        print(f"laser calibration yaml not found: {path}; use URDF default scan_joint")
        return None

    values = {}
    in_laser_to_odom = False
    try:
        with open(path, 'r') as calib_file:
            for raw_line in calib_file:
                stripped = raw_line.strip()
                if not stripped or stripped.startswith('#'):
                    continue
                if stripped == 'laser_to_odom:':
                    in_laser_to_odom = True
                    continue
                if in_laser_to_odom and raw_line[:1] not in (' ', '\t'):
                    break
                if in_laser_to_odom:
                    key, separator, value = stripped.partition(':')
                    if separator and key in ('x', 'y', 'yaw'):
                        values[key] = float(value.split('#', 1)[0].strip())
    except (OSError, ValueError) as exc:
        print(f"failed to load laser calibration yaml {path}: {exc}; use URDF default scan_joint")
        return None

    if all(key in values for key in ('x', 'y', 'yaw')):
        return values

    print(f"laser calibration yaml missing laser_to_odom.x/y/yaw: {path}; use URDF default scan_joint")
    return None


def replace_scan_joint(robot_desc, calibration):
    if calibration is None:
        return robot_desc

    root = ET.fromstring(robot_desc)
    for joint in root.findall('joint'):
        if joint.attrib.get('name') != 'scan_joint':
            continue

        origin = joint.find('origin')
        if origin is None:
            origin = ET.SubElement(joint, 'origin')

        xyz = [float(value) for value in origin.attrib.get('xyz', '0 0 0').split()]
        rpy = [float(value) for value in origin.attrib.get('rpy', '0 0 0').split()]
        while len(xyz) < 3:
            xyz.append(0.0)
        while len(rpy) < 3:
            rpy.append(0.0)

        xyz[0] = calibration['x']
        xyz[1] = calibration['y']
        rpy[2] = calibration['yaw']
        origin.set('xyz', ' '.join(f'{value:.9g}' for value in xyz))
        origin.set('rpy', ' '.join(f'{value:.9g}' for value in rpy))
        print(
            "loaded laser calibration into scan_joint: "
            f"xyz='{origin.attrib['xyz']}' rpy='{origin.attrib['rpy']}'")
        return ET.tostring(root, encoding='unicode')

    print("scan_joint not found in URDF; laser calibration was not applied")
    return robot_desc


def generate_launch_description():

    use_sim_time = LaunchConfiguration('use_sim_time', default='false')
    urdf_file_name = 'robot.urdf'

    print("urdf_file_name : {}".format(urdf_file_name))

    urdf = os.path.join(
        get_package_share_directory('robot_bringup'),
        'urdf',
        urdf_file_name)

    with open(urdf, 'r') as infp:
        robot_desc = infp.read()

    calibration_path = get_default_config_path('odom_laser_calibration.yaml')
    robot_desc = replace_scan_joint(robot_desc, load_laser_calibration(calibration_path))

    rsp_params = {'robot_description': robot_desc}


    rgbd_tf_pub_node =  Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='static_tf_pub_depth_camera1',
            arguments=[
                "--x", "0",
                "--y", "0",
                "--z", "0",
                "--roll", "-1.570",
                "--pitch", "0",
                "--yaw", "-1.570",
                "--frame-id", "rgbd_camera_link",
                "--child-frame-id", "depth_camera_link"
            ])
    if detect_dvt2_hardware():
        print("Detected DVT2 hardware")
        rgbd_tf_pub_node =  Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='static_tf_pub_depth_camera1',
            arguments=[
                "--x", "0",
                "--y", "0",
                "--z", "0",
                "--roll", "1.570",
                "--pitch", "0",
                "--yaw", "1.570",
                "--frame-id", "rgbd_camera_link",
                "--child-frame-id", "depth_camera_link"
            ])
        

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use simulation (Gazebo) clock if true'),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            output='screen',
            parameters=[rsp_params, {'use_sim_time': use_sim_time}]),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='static_tf_pub_depth_camera2',
            arguments=[
                "--x", "0",
                "--y", "0",
                "--z", "0",
                "--roll", "-1.570",
                "--pitch", "0",
                "--yaw", "-1.570",
                "--frame-id", "rgbd_camera_link_2",
                "--child-frame-id", "depth_camera_link_2"
            ]),
        rgbd_tf_pub_node
    ])