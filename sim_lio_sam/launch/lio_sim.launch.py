from pathlib import Path
import subprocess
import json
import math
import xml.etree.ElementTree as ET
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, RegisterEventHandler, DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def _launch_setup(context):
    share = Path(get_package_share_directory('h01_description'))
    variant = LaunchConfiguration('base_top_finish').perform(context)
    filename = {'standard': 'h01.urdf', 'black_matte': 'h01_base_black_matte.urdf'}[variant]
    text = (share / 'urdf' / filename).read_text().replace('package://h01_description/', share.as_uri() + '/').replace('__CONTROLLERS_PATH__', str(share / 'config/controllers.yaml'))
    runtime_urdf = share / 'urdf/h01.runtime.urdf'
    runtime_urdf.write_text(text)
    # Fixed-joint reduction can drop URDF friction extensions on multi-collision
    # parent links. Set and verify contact values in the actual spawned SDF.
    sdf = ET.fromstring(subprocess.check_output(['gz', 'sdf', '-p', str(runtime_urdf)], text=True))
    model = sdf.find('model')
    hw = json.loads((share / 'config/hardware.json').read_text())
    finish = json.loads((share / 'config/appearance.json').read_text())['materials']
    for link in model.findall('link'):
        for collision in link.findall('collision'):
            caster = 'caster_proxy_' in collision.get('name', '')
            mu = .003 if caster else 1.0 if 'wheel' in link.get('name', '') else .5
            surface = collision.find('surface')
            if surface is None:
                surface = ET.SubElement(collision, 'surface')
            friction = surface.find('friction')
            if friction is None:
                friction = ET.SubElement(surface, 'friction')
            ode = friction.find('ode')
            if ode is None:
                ode = ET.SubElement(friction, 'ode')
            for tag in ['mu', 'mu2']:
                value = ode.find(tag)
                if value is None:
                    value = ET.SubElement(ode, tag)
                value.text = str(mu)
        for visual in link.findall('visual'):
            name = visual.get('name', '')
            flag = 8 if 'aurora930_lower' in name else 4 if 'aurora930_upper' in name else 2 if 'e200e' in name else 1
            ET.SubElement(visual, 'visibility_flags').text = str(flag)
            style = next((key for key in finish if ('finish_' + key + '_') in name), None)
            if style:
                material = visual.find('material')
                if material is None:
                    material = ET.SubElement(visual, 'material')
                # Keep the configured finish color after URDF-to-SDF conversion.
                for color_tag in ['diffuse', 'ambient']:
                    color = material.find(color_tag)
                    if color is None:
                        color = ET.SubElement(material, color_tag)
                    color.text = ' '.join(map(str, finish[style]['rgba']))
                old = material.find('pbr')
                if old is not None:
                    material.remove(old)
                pbr = ET.SubElement(material, 'pbr'); metal = ET.SubElement(pbr, 'metal'); ET.SubElement(metal, 'metalness').text = str(finish[style]['metalness']); ET.SubElement(metal, 'roughness').text = str(finish[style]['roughness'])
                if 'specular_intensity' in finish[style]:
                    specular = material.find('specular')
                    if specular is None:
                        specular = ET.SubElement(material, 'specular')
                    value = .04 * finish[style]['specular_intensity']
                    specular.text = f'{value} {value} {value} 1'
                for map_name in ['albedo_map', 'normal_map']:
                    if map_name in finish[style]:
                        ET.SubElement(metal, map_name).text = (share / finish[style][map_name]).as_uri()
            if 'pcabs_paint' in name or 'screen_glass' in name:
                material = visual.find('material')
                if material is None:
                    material = ET.SubElement(visual, 'material')
                pbr = ET.SubElement(material, 'pbr'); metal = ET.SubElement(pbr, 'metal'); ET.SubElement(metal, 'metalness').text = '0'
                ET.SubElement(metal, 'roughness').text = '.08' if 'screen_glass' in name else '.55'

    base = model.find("link[@name='base_link']")

    def element(parent, tag, text=None, **attrs):
        e = ET.SubElement(parent, tag, attrs)
        if text is not None:
            e.text = str(text)
        return e

    # IMU
    imu_cfg = hw['imu']['sim']; imu_sensor = element(base, 'sensor', name='hi04_imu', type='imu')
    element(imu_sensor, 'pose', ' '.join(map(str, imu_cfg['pose_xyz_m'] + imu_cfg['pose_rpy_rad'])))
    element(imu_sensor, 'always_on', 'true'); element(imu_sensor, 'update_rate', imu_cfg['rate_hz']); element(imu_sensor, 'topic', imu_cfg['topic']); element(imu_sensor, 'gz_frame_id', imu_cfg['frame_id']); element(imu_sensor, 'imu')

    # Cameras
    for cam in hw['cameras']:
        sensor = element(base, 'sensor', name='aurora930_' + cam['name'] + '_rgbd', type='rgbd_camera')
        element(sensor, 'pose', ' '.join(map(str, cam['sensor_pose_m'] + [0, cam['pitch_rad'], 0])))
        element(sensor, 'always_on', 'true'); element(sensor, 'update_rate', cam['fps']); element(sensor, 'topic', cam['topic']); element(sensor, 'gz_frame_id', cam['optical_frame'])
        camera = element(sensor, 'camera'); element(camera, 'horizontal_fov', math.radians(cam['horizontal_fov_deg'])); element(camera, 'visibility_mask', 4294967295 ^ cam['housing_visibility_flag'])
        lens = element(camera, 'lens'); intrinsics = element(lens, 'intrinsics')
        for key in ['fx', 'fy', 'cx', 'cy']:
            element(intrinsics, key, cam['projection'][key])
        element(intrinsics, 's', 0)
        image = element(camera, 'image'); element(image, 'width', cam['width']); element(image, 'height', cam['height']); element(image, 'format', 'R8G8B8')
        clip = element(camera, 'clip'); element(clip, 'near', cam['near_m']); element(clip, 'far', cam['far_m']); element(camera, 'camera_info_topic', cam['topic'] + '/camera_info')

    # Docking camera
    dock = hw['docking_camera']['sim']; dock_sensor = element(base, 'sensor', name='hw01_docking_camera', type='camera')
    element(dock_sensor, 'pose', ' '.join(map(str, dock['sensor_pose_m'] + dock['sensor_rpy_rad'])))
    element(dock_sensor, 'always_on', 'true'); element(dock_sensor, 'update_rate', dock['fps']); element(dock_sensor, 'topic', dock['topic'] + '/image'); element(dock_sensor, 'gz_frame_id', dock['optical_frame'])
    camera = element(dock_sensor, 'camera'); element(camera, 'horizontal_fov', math.radians(dock['horizontal_fov_deg']))
    image = element(camera, 'image'); element(image, 'width', dock['width']); element(image, 'height', dock['height']); element(image, 'format', 'R8G8B8')
    clip = element(camera, 'clip'); element(clip, 'near', dock['render_clip_m'][0]); element(clip, 'far', dock['render_clip_m'][1]); element(camera, 'camera_info_topic', dock['topic'] + '/camera_info')

    # E200-E 2D lidar
    lidar = hw['lidar']; sensor = element(base, 'sensor', name='e200e_lidar', type='gpu_lidar')
    element(sensor, 'pose', ' '.join(map(str, lidar['optical_origin_m'] + [0, 0, 0]))); element(sensor, 'always_on', 'true'); element(sensor, 'update_rate', lidar['scan_hz']); element(sensor, 'topic', '/e200e/scan'); element(sensor, 'gz_frame_id', 'e200e_laser_frame')
    laser = element(sensor, 'lidar'); element(laser, 'visibility_mask', 4294967293); scan = element(laser, 'scan'); h = element(scan, 'horizontal'); element(h, 'samples', lidar['samples']); element(h, 'resolution', 1); element(h, 'min_angle', -math.pi); element(h, 'max_angle', math.pi - 2 * math.pi / lidar['samples'])
    rr = element(laser, 'range'); element(rr, 'min', lidar['range_min_m']); element(rr, 'max', lidar['range_max_m']); element(rr, 'resolution', lidar['distance_resolution_m'])

    # SR18 3D lidar (Benewake SR18), mounted at the E200-E location.
    # 18 rings x 600 lines, 5 Hz, 0.15-30 m, 360x48 deg FOV.
    # Topic /sr18/points (PointCloud2), frame lidar_link.
    sr18_pose = [0.142637576, 0.0, 0.16640501861572266, 0.0, 0.0, 0.0]
    sr18_sensor = element(base, 'sensor', name='sr18_lidar', type='gpu_lidar')
    element(sr18_sensor, 'pose', ' '.join(map(str, sr18_pose)))
    element(sr18_sensor, 'always_on', 'true')
    element(sr18_sensor, 'update_rate', 5.0)
    element(sr18_sensor, 'topic', '/sr18/points')
    element(sr18_sensor, 'gz_frame_id', 'lidar_link')
    sr18_laser = element(sr18_sensor, 'lidar')
    element(sr18_laser, 'visibility_mask', 4294967273)
    sr18_scan = element(sr18_laser, 'scan')
    h = element(sr18_scan, 'horizontal')
    element(h, 'samples', 600)
    element(h, 'resolution', 1)
    element(h, 'min_angle', -math.pi)
    element(h, 'max_angle', math.pi - 2 * math.pi / 600)
    v = element(sr18_scan, 'vertical')
    element(v, 'samples', 18)
    element(v, 'resolution', 1)
    element(v, 'min_angle', math.radians(-8.0))
    element(v, 'max_angle', math.radians(40.0))
    rr = element(sr18_laser, 'range')
    element(rr, 'min', 0.15)
    element(rr, 'max', 30.0)
    element(rr, 'resolution', 0.03)

    sdf_path = share / 'urdf/h01.runtime.sdf'
    ET.indent(sdf); ET.ElementTree(sdf).write(sdf_path, encoding='utf-8', xml_declaration=True)

    # gz sim (via ros_gz_sim official launch wrapper) + RSP
    gz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(Path(get_package_share_directory('ros_gz_sim')) / 'launch/gz_sim.launch.py')),
        launch_arguments={'gz_args': f'-s -r --headless-rendering -v 3 {share / "worlds/h01_lab.sdf"}'}.items(),
    )
    rsp = Node(package='robot_state_publisher', executable='robot_state_publisher', parameters=[{'robot_description': text, 'use_sim_time': True}], output='screen')

    # Bridges
    bridges = ['/hw01_docking/image@sensor_msgs/msg/Image[gz.msgs.Image', '/hw01_docking/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo', '/hi04/imu@sensor_msgs/msg/Imu[gz.msgs.IMU', '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock', '/e200e/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan', '/sr18/points@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan']
    for cam in hw['cameras']:
        for topic, ros, gztype in [('image', 'Image', 'Image'), ('depth_image', 'Image', 'Image'), ('camera_info', 'CameraInfo', 'CameraInfo')]:
            bridges.append(cam['topic'] + '/' + topic + '@sensor_msgs/msg/' + ros + '[gz.msgs.' + gztype)
    clock = Node(package='ros_gz_bridge', executable='parameter_bridge', arguments=bridges, remappings=[('/e200e/scan', '/e200e/scan_raw')], output='screen')

    # SR18 direct gz subscriber: bypass ros_gz_bridge (which truncates the
    # 600x18 ring-major ranges to 600 horizontal samples) and reconstruct the
    # full Ouster PointCloud2 (x,y,z,ring,t) for LIO-SAM.
    sr18_adapt = Node(
        package='h01_description',
        executable='sr18_gz_direct',
        parameters=[{'scan_rate_hz': 5.0}],
        output='screen',
    )

    # LIO-SAM nodes
    # Remap node-internal default topics to the actual SR18/sim topics.
    lio_params = str(Path(get_package_share_directory('lio_sam')) / 'config/params_sr18.yaml')
    lio_remap = [('/imu/data', '/hi04/imu'), ('/points', '/sr18/points_adapted')]
    lio_imu = Node(package='lio_sam', executable='lio_sam_imuPreintegration', name='lio_sam_imuPreintegration', parameters=[lio_params, {'use_sim_time': True}], remappings=lio_remap, output='screen')
    lio_ip = Node(package='lio_sam', executable='lio_sam_imageProjection', name='lio_sam_imageProjection', parameters=[lio_params, {'use_sim_time': True}], remappings=lio_remap, output='screen')
    lio_fe = Node(package='lio_sam', executable='lio_sam_featureExtraction', name='lio_sam_featureExtraction', parameters=[lio_params, {'use_sim_time': True}], remappings=lio_remap, output='screen')
    lio_mo = Node(package='lio_sam', executable='lio_sam_mapOptimization', name='lio_sam_mapOptimization', parameters=[lio_params, {'use_sim_time': True}], remappings=lio_remap, output='screen')

    # map -> odom static identity transform (Jazzy tf2_ros uses positional args:
    # x y z yaw roll pitch parent_frame child_frame [period_ms])
    map_odom_tf = Node(package='tf2_ros', executable='static_transform_publisher',
                       arguments=['0.0', '0.0', '0.0', '0.0', '0.0', '0.0', 'map', 'odom'], output='screen')

    # spawn + controllers
    spawn = Node(package='ros_gz_sim', executable='create', arguments=['-world', 'h01_lab', '-name', 'h01', '-file', str(sdf_path), '-z', '0.015'], output='screen')

    def controllers(event, context):
        if event.returncode:
            raise RuntimeError('H01 spawn failed')
        return [Node(package='controller_manager', executable='spawner', arguments=['joint_state_broadcaster', 'upper_body_effort_controller', 'base_controller', '--controller-manager-timeout', '120', '--activate-as-group'], output='screen')]

    quantization = Node(package='h01_description', executable='sensor_quantization.py', parameters=[{'resolution_m': lidar['distance_resolution_m']}], output='screen')

    return [gz, rsp, clock, quantization, sr18_adapt, lio_imu, lio_ip, lio_fe, lio_mo, map_odom_tf, RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=controllers)), spawn]


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('base_top_finish', default_value='standard', choices=['standard', 'black_matte']), OpaqueFunction(function=_launch_setup)])
