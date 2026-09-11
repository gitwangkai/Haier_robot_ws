"""Isolated Humble mock / Fortress entrypoint; hardware bringup is never included."""
from pathlib import Path
import os
import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, ComposableNodeContainer
from launch_ros.descriptions import ComposableNode


def setup(context):
    share = Path(get_package_share_directory('s01_sim'))
    backend = LaunchConfiguration('backend').perform(context)
    if backend not in ('mock', 'fortress'):
        raise ValueError('backend must be mock or fortress')
    high = LaunchConfiguration('full_resolution').perform(context).lower() == 'true'
    enable_smoke = LaunchConfiguration('enable_rgbd_smoke').perform(context).lower() == 'true'
    sim_profile = LaunchConfiguration('sim_profile').perform(context).lower()
    sim_wrist_mount = LaunchConfiguration('sim_wrist_camera_mount').perform(context).lower()
    camera_fps = '10' if sim_profile == 'balanced' else '30'
    lidar_fps = '10' if sim_profile == 'balanced' else '15'
    hand_col_profile = 'simplified' if sim_profile == 'balanced' else 'raw'
    params = str(share / 'config/controllers.yaml')
    description = xacro.process_file(str(share / 'urdf/s01.urdf.xacro'), mappings={
        'backend': backend, 'controllers': params,
        'camera_width': '1920' if high else '640', 'camera_height': '1080' if high else '360',
        'camera_fps': camera_fps, 'lidar_fps': lidar_fps,
        'sim_wrist_camera_mount': sim_wrist_mount,
        'hand_collision_profile': hand_col_profile,
    }).toxml()
    sim_time = backend == 'fortress'
    nodes = [Node(package='robot_state_publisher', executable='robot_state_publisher',
                  parameters=[{'robot_description': description, 'use_sim_time': sim_time}])]
    if backend == 'mock':
        mock_overrides = {
            'use_sim_time': False,
            'controller_manager': {'ros__parameters': {'use_sim_time': False}},
            'joint_state_broadcaster': {'ros__parameters': {'use_sim_time': False}},
            'base_controller': {'ros__parameters': {'use_sim_time': False}},
            'head_controller': {'ros__parameters': {'use_sim_time': False}},
            'left_arm_controller': {'ros__parameters': {'use_sim_time': False}},
            'right_arm_controller': {'ros__parameters': {'use_sim_time': False}},
        }
        nodes.append(Node(package='controller_manager', executable='ros2_control_node',
                          parameters=[params, {'robot_description': description, 'use_sim_time': False}, mock_overrides],
                          remappings=[('/base_controller/cmd_vel_unstamped', '/cmd_vel'),
                                      ('/base_controller/odom', '/odom')]))
    else:
        # Package URI resolution for Gazebo meshes: each resource root contains package folders.
        roots = [str(Path(get_package_share_directory(p)).parent)
                 for p in ('s01_sim', 'haier_robot_urdf', 'rohand_lites_urdf_ros2')]
        roots.append(os.environ.get('IGN_GAZEBO_RESOURCE_PATH', ''))
        nodes.append(SetEnvironmentVariable('IGN_GAZEBO_RESOURCE_PATH', ':'.join(roots)))
        # Minimal Fortress plugin search path for ign_ros2_control-system (/opt/ros/humble/lib)
        plugin_paths = ['/opt/ros/humble/lib']
        existing_plugin_path = os.environ.get('IGN_GAZEBO_SYSTEM_PLUGIN_PATH', '')
        if existing_plugin_path:
            for p in existing_plugin_path.split(':'):
                if p and p not in plugin_paths:
                    plugin_paths.append(p)
        nodes.append(SetEnvironmentVariable('IGN_GAZEBO_SYSTEM_PLUGIN_PATH', ':'.join(plugin_paths)))

        world_filename = 'worlds/showroom_smoke.sdf' if enable_smoke else 'worlds/showroom.sdf'
        if not enable_smoke and sim_profile == 'balanced':
            world_filename = 'worlds/showroom_balanced.sdf'
        world_file = share / world_filename
        if enable_smoke and not world_file.is_file():
            import xml.etree.ElementTree as ET
            base_sdf = share / 'worlds/showroom.sdf'
            tree = ET.parse(base_sdf)
            root = tree.getroot()
            world = root.find('world')
            if world is not None and world.find("model[@name='diagnostic_rgbd']") is None:
                world.append(ET.fromstring(DIAGNOSTIC_RGBD_MODEL_SDF))
                out_path = Path('/tmp/s01_showroom_smoke.sdf')
                tree.write(out_path, encoding='utf-8', xml_declaration=True)
                world_file = out_path

        args = ['ign', 'gazebo', '-r', '-s', str(world_file)]
        if LaunchConfiguration('headless_rendering').perform(context).lower() == 'true':
            args.append('--headless-rendering')
        nodes.append(ExecuteProcess(cmd=args, output='screen'))
        nodes.append(Node(package='ros_gz_sim', executable='create', arguments=[
            '-world', 'showroom', '-name', 's01', '-topic', '/robot_description', '-z', '0.03'], output='screen'))
        nodes.append(Node(package='ros_gz_bridge', executable='parameter_bridge', name='clock_bridge',
                          arguments=['/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock']))
        nodes.append(Node(package='s01_sim', executable='range_adapter.py', parameters=[{'use_sim_time': True}]))
        clouds = []
        for camera in ('depth_down', 'depth_up'):
            prefix = '/camera/' + camera
            clouds.append(ComposableNode(package='depth_image_proc',
                plugin='depth_image_proc::PointCloudXyzNode', name=camera + '_cloud',
                remappings=[('image_rect', prefix + '/depth/image_raw'),
                            ('camera_info', prefix + '/camera_info'),
                            ('points', prefix + '/points')],
                parameters=[{'use_sim_time': True}]))
        nodes.append(ComposableNodeContainer(name='depth_clouds', namespace='',
            package='rclcpp_components', executable='component_container_mt',
            composable_node_descriptions=clouds, output='screen'))
        # Separate bridge instances permit independent frame_id overrides.
        import yaml
        sensors = yaml.safe_load((share / 'config/sensors.yaml').read_text())
        for sensor in sensors:
            nodes.append(Node(package='ros_gz_bridge', executable='parameter_bridge', name=sensor['name'] + '_bridge',
                arguments=[f"{t['gz']}@{t['ros_type']}[{t['gz_type']}" for t in sensor['topics']],
                remappings=[(t['gz'], t['ros']) for t in sensor['topics']],
                parameters=[{'use_sim_time': True, 'override_frame_id': sensor['frame']}]))

        if enable_smoke:
            # Independent diagnostic bridge for world-fixed RGB-D sensor; not attached to dashboard
            nodes.append(Node(
                package='ros_gz_bridge', executable='parameter_bridge', name='diagnostic_rgbd_bridge',
                arguments=[
                    '/s01/diagnostic_rgbd/image@sensor_msgs/msg/Image[ignition.msgs.Image',
                    '/s01/diagnostic_rgbd/depth_image@sensor_msgs/msg/Image[ignition.msgs.Image',
                    '/s01/diagnostic_rgbd/camera_info@sensor_msgs/msg/CameraInfo[ignition.msgs.CameraInfo',
                ],
                remappings=[
                    ('/s01/diagnostic_rgbd/image', '/s01/diagnostic_rgbd/image'),
                    ('/s01/diagnostic_rgbd/depth_image', '/s01/diagnostic_rgbd/depth_image'),
                    ('/s01/diagnostic_rgbd/camera_info', '/s01/diagnostic_rgbd/camera_info'),
                ],
                parameters=[{'use_sim_time': True, 'override_frame_id': 'world'}],
                output='screen',
            ))
    # Spawners wait for the manager; no arbitrary sleep needed.
    for name in ['joint_state_broadcaster', 'base_controller', 'head_controller', 'left_arm_controller', 'right_arm_controller']:
        nodes.append(Node(package='controller_manager', executable='spawner',
                          arguments=[name, '--controller-manager-timeout', '180'],
                          parameters=[{'use_sim_time': sim_time}],
                          output='screen'))
    return nodes


DIAGNOSTIC_RGBD_MODEL_SDF = """<model name="diagnostic_rgbd">
  <static>true</static>
  <pose>0.5 0 1.0 0 0.268 0</pose>
  <link name="diagnostic_rgbd_link">
    <sensor name="diagnostic_rgbd_camera" type="rgbd_camera">
      <topic>/s01/diagnostic_rgbd</topic>
      <always_on>true</always_on>
      <update_rate>30</update_rate>
      <camera>
        <horizontal_fov>1.22173</horizontal_fov>
        <image>
          <width>640</width>
          <height>360</height>
          <format>R8G8B8</format>
        </image>
        <camera_info_topic>/s01/diagnostic_rgbd/camera_info</camera_info_topic>
        <clip>
          <near>0.05</near>
          <far>8</far>
        </clip>
        <depth_camera>
          <output>depths</output>
          <clip>
            <near>0.10</near>
            <far>5</far>
          </clip>
        </depth_camera>
      </camera>
    </sensor>
  </link>
</model>"""


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('backend', default_value='mock', choices=['mock', 'fortress']),
        DeclareLaunchArgument('full_resolution', default_value='false'),
        DeclareLaunchArgument('headless_rendering', default_value='true'),
        DeclareLaunchArgument('sim_profile', default_value='balanced', choices=['balanced', 'quality'],
                              description='Performance profile: balanced (10Hz sensors, optimized lighting) or quality (30Hz sensors, full shadow rendering)'),
        DeclareLaunchArgument('sim_wrist_camera_mount', default_value='false',
                              description='Original hardware wrist-camera calibration (set true only for the simulation-only unoccluded mount)'),
        DeclareLaunchArgument('enable_rgbd_smoke', default_value='false',
                              description='Enable world-fixed RGB-D camera for diagnostic rendering verification'),
        OpaqueFunction(function=setup),
    ])
