#!/usr/bin/env python3

import os
import xml.etree.ElementTree as ET
import subprocess
import yaml
from scipy.spatial.transform import Rotation

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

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


def load_down_rgbd_calibration(path):
    if not os.path.exists(path):
        print(f"down RGBD calibration yaml not found: {path}; use URDF default")
        return None

    try:
        with open(path, 'r') as calib_file:
            node = yaml.safe_load(calib_file) or {}

        if 'translation' not in node or 'rotation_xyzw' not in node:
            print(
                f"down RGBD calibration yaml missing translation/rotation_xyzw: "
                f"{path}; use URDF default")
            return None

        translation = [float(value) for value in node['translation']]
        rotation_xyzw = [float(value) for value in node['rotation_xyzw']]
        if len(translation) != 3 or len(rotation_xyzw) != 4:
            print(
                f"down RGBD calibration yaml has invalid translation/rotation_xyzw size: "
                f"{path}; use URDF default")
            return None

        calibration = {
            'base_frame': str(node.get('base_frame', 'base_footprint')),
            'child_frame': str(
                node.get('child_frame_calibrated', 'depth_camera_link_calibrated')),
            'translation': translation,
            'rpy': quaternion_to_rpy(*rotation_xyzw),
        }
        print(
            "loaded down RGBD calibration: "
            f"translation={calibration['translation']} rpy={calibration['rpy']}")
        return calibration
    except (OSError, TypeError, ValueError, yaml.YAMLError) as exc:
        print(f"failed to load down RGBD calibration yaml {path}: {exc}; use URDF default")
        return None


def quaternion_to_rpy(x, y, z, w):
    return Rotation.from_quat([x, y, z, w]).as_euler('xyz').tolist()


def inverse_rpy(roll, pitch, yaw):
    return Rotation.from_euler('xyz', [roll, pitch, yaw]).inv().as_euler('xyz').tolist()


def load_up_rgbd_calibration(path):
    if not os.path.exists(path):
        print(f"up RGBD calibration yaml not found: {path}; use URDF default")
        return None

    try:
        with open(path, 'r') as calib_file:
            node = yaml.safe_load(calib_file) or {}

        calib_node = node.get('camera_calibration')
        if not isinstance(calib_node, dict):
            print(f"up RGBD calibration yaml missing camera_calibration: {path}; use URDF default")
            return None

        required_keys = ('roll', 'pitch', 'yaw', 'height')
        if not all(key in calib_node for key in required_keys):
            print(
                f"up RGBD calibration yaml missing roll/pitch/yaw/height: "
                f"{path}; use URDF default")
            return None

        roll = float(calib_node['roll'])
        pitch = float(calib_node['pitch'])
        yaw = float(calib_node['yaw'])
        height = float(calib_node['height'])
        extrnal_x = float(calib_node.get('extrnal_x', 0.0568))
        extrnal_y = float(calib_node.get('extrnal_y', 0.046))
        return {
            'base_frame': 'base_footprint',
            'child_frame': 'rgbd_camera_link_2',
            'translation': [extrnal_x, extrnal_y, height],
            'rpy': inverse_rpy(roll, pitch, yaw),
        }
    except (OSError, TypeError, ValueError, yaml.YAMLError) as exc:
        print(f"failed to load up RGBD calibration yaml {path}: {exc}; use URDF default")
        return None


def replace_rgbd_joint(robot_desc, joint_name, calibration):
    if calibration is None:
        return robot_desc

    root = ET.fromstring(robot_desc)
    parent_frame = calibration['base_frame']
    child_frame = calibration.get('child_frame', calibration.get('child_frame_calibrated'))

    if not any(link.attrib.get('name') == child_frame for link in root.findall('link')):
        ET.SubElement(root, 'link', {'name': child_frame})

    joint = next(
        (item for item in root.findall('joint') if item.attrib.get('name') == joint_name),
        None)
    if joint is None:
        joint = ET.SubElement(root, 'joint', {'name': joint_name, 'type': 'fixed'})
        ET.SubElement(joint, 'parent', {'link': parent_frame})
        ET.SubElement(joint, 'child', {'link': child_frame})
    else:
        joint.set('type', 'fixed')
        joint.find('parent').set('link', parent_frame)
        joint.find('child').set('link', child_frame)

    origin = joint.find('origin')
    if origin is None:
        origin = ET.SubElement(joint, 'origin')
    origin.set('xyz', ' '.join(f'{value:.9g}' for value in calibration['translation']))
    origin.set('rpy', ' '.join(f'{value:.9g}' for value in calibration['rpy']))
    print(
        f"loaded RGBD calibration into {joint_name}: "
        f"xyz='{origin.attrib['xyz']}' rpy='{origin.attrib['rpy']}'")
    return ET.tostring(root, encoding='unicode')


# ============================================================================
# URDF 选择：由外部传入的 wrist_model 参数决定
#   decoupled    → urdf/old/haier_robot_urdf_moveit.urdf（解耦腕 + 灵巧手）
#   differential → urdf/new/haier_robot_urdf_moveit.urdf（差速腕 + 电缸）
#   本项目内由 robot_timer.launch.py 负责透传（其值来自启动脚本探测 / launch 参数）
# ============================================================================
URDF_SUBDIR = 'urdf'
URDF_FILE = 'haier_robot_urdf_moveit.urdf'


def _resolve_urdf_path(wrist_model: str) -> str:
    """differential → urdf/new，其余 → urdf/old；目标文件缺失时回退到另一侧。"""
    share = get_package_share_directory('haier_robot_urdf')
    variant = 'new' if wrist_model == 'differential' else 'old'
    for candidate in (variant, 'old' if variant == 'new' else 'new'):
        path = os.path.join(share, URDF_SUBDIR, candidate, URDF_FILE)
        if os.path.exists(path):
            if candidate != variant:
                print(f'[robot_state_publisher.launch] [WARN] '
                      f'{URDF_SUBDIR}/{variant}/{URDF_FILE} 不存在，回退 {URDF_SUBDIR}/{candidate}/')
            return path
    raise RuntimeError(
        f'找不到 {URDF_SUBDIR}/<old|new>/{URDF_FILE}（package share: {share}）')


def _build(context, *args, **kwargs):
    # —— 臂型：完全由外部传入，不在本文件读任何配置文件 ——
    wrist_model = LaunchConfiguration('wrist_model').perform(context).strip()
    if not wrist_model:
        wrist_model = 'decoupled'
        print('[robot_state_publisher.launch] [WARN] 未收到 wrist_model 参数，'
              '按 decoupled 加载 urdf/old；差速臂请传 wrist_model:=differential')
    print(f'[robot_state_publisher.launch] wrist_model={wrist_model} (外部传入)')

    urdf = _resolve_urdf_path(wrist_model)
    urdf_share = get_package_share_directory('haier_robot_urdf')
    print("urdf_file_name : {}".format(os.path.relpath(urdf, urdf_share)))

    use_sim_time = LaunchConfiguration('use_sim_time')

    with open(urdf, 'r') as infp:
        robot_desc = infp.read()

    calibration_path = get_default_config_path('odom_laser_calibration.yaml')
    robot_desc = replace_scan_joint(robot_desc, load_laser_calibration(calibration_path))
    down_rgbd_path = get_default_config_path('down_rgbd2_extrinsic.yaml')
    robot_desc = replace_rgbd_joint(
        robot_desc,
        'depth_down_camera_chassis_joint',
        load_down_rgbd_calibration(down_rgbd_path))
    up_rgbd_path = get_default_config_path('up_rgbd2_extrinsic.yaml')
    robot_desc = replace_rgbd_joint(
        robot_desc,
        'depth_up_camera_body_calib_joint',
        load_up_rgbd_calibration(up_rgbd_path))

    down_camera_rpy = [1.570, 0.0, 1.570] if detect_dvt2_hardware() else [-1.570, 0.0, -1.570]
    if down_camera_rpy[0] > 0:
        print("Detected DVT2 hardware")
    robot_desc = replace_rgbd_joint(
        robot_desc,
        'depth_down_camera_calib_joint',
        {
            'base_frame': 'rgbd_camera_link',
            'child_frame': 'depth_camera_link',
            'translation': [0.0, 0.0, 0.0],
            'rpy': down_camera_rpy,
        })

    rsp_params = {'robot_description': robot_desc}

    return [
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            output='screen',
            parameters=[rsp_params, {'use_sim_time': use_sim_time}],
            remappings=[('joint_states', '/moveit_joint_states')]),
        Node(
            package='robot_bringup',
            executable='joint_state_aggregator',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time}])
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use simulation (Gazebo) clock if true'),
        DeclareLaunchArgument(
            'wrist_model',
            default_value='differential',
            description='臂型: decoupled(urdf/old) | differential(urdf/new)，由上层 launch 透传'),
        OpaqueFunction(function=_build),
    ])