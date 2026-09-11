"""Behavioral checks for the model contract, sensor proxies, and action/observation boundaries."""
import importlib.util
import json
import math
from pathlib import Path
import sys
import time
import unittest
import xml.etree.ElementTree as ET
import numpy as np
import xacro
import yaml

PKG = Path(__file__).resolve().parents[1]

# Load vla_contract module
vla_spec = importlib.util.spec_from_file_location('vla_contract', PKG / 'scripts/vla_contract.py')
vla = importlib.util.module_from_spec(vla_spec)
vla_spec.loader.exec_module(vla)

# Load range_adapter module
range_spec = importlib.util.spec_from_file_location('range_adapter', PKG / 'scripts/range_adapter.py')
range_adapter = importlib.util.module_from_spec(range_spec)
range_spec.loader.exec_module(range_adapter)

# Load dashboard module without requiring ROS 2
dashboard_spec = importlib.util.spec_from_file_location('dashboard', PKG / 'scripts/dashboard.py')
dashboard = importlib.util.module_from_spec(dashboard_spec)
dashboard_spec.loader.exec_module(dashboard)

# Load cmd_vel_arbitrator module
arbitrator_spec = importlib.util.spec_from_file_location('cmd_vel_arbitrator', PKG / 'scripts/cmd_vel_arbitrator.py')
cmd_vel_arbitrator = importlib.util.module_from_spec(arbitrator_spec)
arbitrator_spec.loader.exec_module(cmd_vel_arbitrator)

# Load teleop_keyboard module
teleop_spec = importlib.util.spec_from_file_location('teleop_keyboard', PKG / 'scripts/teleop_keyboard.py')
teleop_keyboard = importlib.util.module_from_spec(teleop_spec)
teleop_spec.loader.exec_module(teleop_keyboard)

# Load audit_srdf_collisions module
audit_spec = importlib.util.spec_from_file_location('audit_srdf_collisions', PKG / 'scripts/audit_srdf_collisions.py')
audit_srdf_collisions = importlib.util.module_from_spec(audit_spec)
audit_spec.loader.exec_module(audit_srdf_collisions)


# ROS 2 runtime is optional for this suite. When running inside the Humble image,
# rclpy and the message types are importable, so the production Node subclasses
# (range_adapter.RangeAdapter, dashboard.BrowserDashboardNode) are built on the real
# rclpy.node.Node and require a global rclpy context. Initialize it once for the whole
# module and shut it down afterwards. On non-ROS hosts rclpy is absent and the dummy
# Node fallbacks in dashboard.py / range_adapter.py preserve the original offline
# semantics unchanged.
try:
    import rclpy as _rclpy
    _HAS_RCLPY = True
except Exception:  # pragma: no cover - rclpy absent or broken on non-ROS hosts
    _rclpy = None
    _HAS_RCLPY = False


def setUpModule():
    if _HAS_RCLPY and not _rclpy.ok():
        _rclpy.init(args=[])


def tearDownModule():
    if _HAS_RCLPY and _rclpy.ok():
        _rclpy.shutdown()


def _destroy_node_safely(node):
    """Destroy a node idempotently so cleanup never raises on a double destroy."""
    try:
        node.destroy_node()
    except Exception:
        pass


class RangeAdapterBehaviorTests(unittest.TestCase):
    """Behavioral tests for cliff evaluation, stale sensor tracking, and simulation clock reset."""

    def test_cliff_threshold_and_boundary_evaluation(self):
        th = 0.15
        # Normal ground within threshold: NOT_TRIGGERED (0)
        self.assertEqual(range_adapter.evaluate_cliff(0.00, th), range_adapter.CLIFF_NOT_TRIGGERED)
        self.assertEqual(range_adapter.evaluate_cliff(0.05, th), range_adapter.CLIFF_NOT_TRIGGERED)
        self.assertEqual(range_adapter.evaluate_cliff(0.149, th), range_adapter.CLIFF_NOT_TRIGGERED)
        self.assertEqual(range_adapter.evaluate_cliff(0.150, th), range_adapter.CLIFF_NOT_TRIGGERED)

        # Cliff / drop beyond threshold: TRIGGERED (1)
        self.assertEqual(range_adapter.evaluate_cliff(0.151, th), range_adapter.CLIFF_TRIGGERED)
        self.assertEqual(range_adapter.evaluate_cliff(0.500, th), range_adapter.CLIFF_TRIGGERED)
        # Open air drop (infinite ray return): TRIGGERED (1)
        self.assertEqual(range_adapter.evaluate_cliff(float('inf'), th), range_adapter.CLIFF_TRIGGERED)

        # Invalid distances / negative readings (finite or -inf) / NaN: UNKNOWN (-1)
        self.assertEqual(range_adapter.evaluate_cliff(-0.1, th), range_adapter.CLIFF_UNKNOWN)
        self.assertEqual(range_adapter.evaluate_cliff(-0.001, th), range_adapter.CLIFF_UNKNOWN)
        self.assertEqual(range_adapter.evaluate_cliff(-10.0, th), range_adapter.CLIFF_UNKNOWN)
        self.assertEqual(range_adapter.evaluate_cliff(float('nan'), th), range_adapter.CLIFF_UNKNOWN)
        self.assertEqual(range_adapter.evaluate_cliff(-float('inf'), th), range_adapter.CLIFF_UNKNOWN)

    def test_cliff_invalid_thresholds_rejected(self):
        # Non-finite and non-positive thresholds must raise ValueError
        for bad_th in (float('nan'), float('inf'), -float('inf'), 0.0, -0.05, -1.0):
            with self.assertRaises(ValueError):
                range_adapter.evaluate_cliff(0.10, bad_th)
        # Edge cases explicitly flagged in supervisor review
        with self.assertRaises(ValueError):
            range_adapter.evaluate_cliff(float('inf'), float('nan'))
        with self.assertRaises(ValueError):
            range_adapter.evaluate_cliff(0.5, float('inf'))

    def test_cliff_constants_and_wire_protocol(self):
        # Ensure constants strictly match aid_robot_msgs/msg/BoolSensor wire values
        self.assertEqual(range_adapter.CLIFF_UNKNOWN, -1)
        self.assertEqual(range_adapter.CLIFF_NOT_TRIGGERED, 0)
        self.assertEqual(range_adapter.CLIFF_TRIGGERED, 1)
        self.assertEqual(range_adapter.CLIFF_TO_BOOL_SENSOR[range_adapter.CLIFF_UNKNOWN], -1)
        self.assertEqual(range_adapter.CLIFF_TO_BOOL_SENSOR[range_adapter.CLIFF_NOT_TRIGGERED], 0)
        self.assertEqual(range_adapter.CLIFF_TO_BOOL_SENSOR[range_adapter.CLIFF_TRIGGERED], 1)

    def test_ultrasonic_filtering_and_edge_cases(self):
        # Normal readings: returns minimum range
        self.assertAlmostEqual(range_adapter.evaluate_ultrasonic([0.5, 0.2, 0.9]), 0.2)
        self.assertAlmostEqual(range_adapter.evaluate_ultrasonic([1.5]), 1.5)

        # Filters out NaNs and finds min of valid numbers
        self.assertAlmostEqual(range_adapter.evaluate_ultrasonic([float('nan'), 0.35, float('nan'), 0.8]), 0.35)

        # All NaN or empty list returns NaN
        self.assertTrue(math.isnan(range_adapter.evaluate_ultrasonic([float('nan'), float('nan')])))
        self.assertTrue(math.isnan(range_adapter.evaluate_ultrasonic([])))

    def test_cliff_stale_detection(self):
        corners = ('front_left', 'front_right', 'rear_left', 'rear_right')
        # All fresh within timeout: no stale corners
        last_seen = {c: 1_000_000_000 for c in corners}
        now_ns = 1_200_000_000  # 0.2s elapsed, timeout is 0.5s
        new_clock, stale = range_adapter.update_stale_tracker(now_ns, 1_000_000_000, last_seen, corners, timeout_s=0.5)
        self.assertEqual(new_clock, now_ns)
        self.assertEqual(stale, [])

        # One corner ceases publishing: front_left is 0.7s old (> 0.5s)
        last_seen['front_left'] = 500_000_000
        new_clock, stale = range_adapter.update_stale_tracker(now_ns, 1_000_000_000, last_seen, corners, timeout_s=0.5)
        self.assertEqual(stale, ['front_left'])

        # Never-seen sensors: all reported as stale
        new_clock, stale = range_adapter.update_stale_tracker(now_ns, 1_000_000_000, {}, corners, timeout_s=0.5)
        self.assertEqual(set(stale), set(corners))

    def test_cliff_clock_reset_handling(self):
        """Simulation clock jump backwards (world reset) clears history and marks corners stale."""
        corners = ('front_left', 'front_right', 'rear_left', 'rear_right')
        last_seen = {c: 5_000_000_000 for c in corners}
        last_clock_ns = 5_500_000_000
        now_ns = 1_000_000_000  # Jumped back to 1.0s from 5.5s

        new_clock, stale = range_adapter.update_stale_tracker(now_ns, last_clock_ns, last_seen, corners, timeout_s=0.5)
        self.assertEqual(new_clock, now_ns)
        # History must be cleared
        self.assertEqual(len(last_seen), 0)
        # All corners must be considered stale upon reset until fresh data arrives
        self.assertEqual(set(stale), set(corners))

    def test_range_adapter_cliff_threshold_parameter_declaration_and_fallback(self):
        """RangeAdapter must declare 'cliff_threshold_m' (default 0.10) and handle on_cliff without ParameterNotDeclaredException."""
        src = (PKG / 'scripts/range_adapter.py').read_text()
        self.assertIn("self.declare_parameter('cliff_threshold_m', 0.10)", src)

        node = range_adapter.RangeAdapter()
        self.addCleanup(_destroy_node_safely, node)

        # Replace ROS publishers with recording mocks so the assertions below do not
        # depend on a live rclpy publisher (which exposes no `.published` history).
        class _RecordingPublisher:
            def __init__(self):
                self.published = []

            def publish(self, msg):
                self.published.append(msg)

        node.cliffs['front_left'] = _RecordingPublisher()
        node.ultrasonic_canonical = _RecordingPublisher()
        node.ultrasonic_front_compat_alias = _RecordingPublisher()

        param = node.get_parameter('cliff_threshold_m')
        self.assertEqual(float(param.value), 0.10)

        # 1. Normal ground reading (0.05m <= 0.10m): NOT_TRIGGERED
        scan_normal = range_adapter.LaserScan(ranges=[0.05])
        node.on_cliff('front_left', scan_normal)
        pub_fl = node.cliffs['front_left']
        self.assertEqual(pub_fl.published[-1].triggered, range_adapter.CLIFF_NOT_TRIGGERED)

        # 2. Cliff drop reading (0.35m > 0.10m): TRIGGERED
        scan_cliff = range_adapter.LaserScan(ranges=[0.35])
        node.on_cliff('front_left', scan_cliff)
        self.assertEqual(pub_fl.published[-1].triggered, range_adapter.CLIFF_TRIGGERED)

        # 3. Parameter missing or get_parameter exception fallback. With a real rclpy
        # Node the declared parameter always exists, so force get_parameter to raise
        # in order to exercise the except-fallback branch.
        original_get_parameter = node.get_parameter

        def _raise_on_get(_name):
            raise Exception("simulated undeclared parameter")

        node.get_parameter = _raise_on_get
        try:
            node.on_cliff('front_left', scan_cliff)
        finally:
            node.get_parameter = original_get_parameter
        self.assertEqual(pub_fl.published[-1].triggered, range_adapter.CLIFF_TRIGGERED,
                         "on_cliff must fallback gracefully to 0.10 without raising ParameterNotDeclaredException")

        # 4. Canonical ultrasonic and compat alias publishing
        scan_us = range_adapter.LaserScan(ranges=[0.45, 0.22, 0.88])
        node.on_ultrasonic(scan_us)
        self.assertEqual(len(node.ultrasonic_canonical.published), 1)
        self.assertEqual(len(node.ultrasonic_front_compat_alias.published), 1)
        self.assertAlmostEqual(node.ultrasonic_canonical.published[-1].range, 0.22)
        self.assertAlmostEqual(node.ultrasonic_front_compat_alias.published[-1].range, 0.22)


class NavSimulationContractTests(unittest.TestCase):
    """Static Nav2 contract only; runtime Nav2 validation requires a Humble environment."""

    def test_nav2_sim_uses_sim_topics_and_layers(self):
        params = yaml.safe_load((PKG / 'config/nav2_sim.yaml').read_text())
        self.assertEqual(params['amcl']['ros__parameters']['scan_topic'], '/scan')
        local = params['local_costmap']['local_costmap']['ros__parameters']
        self.assertEqual(local['robot_base_frame'], 'base_footprint')
        sources = local['voxel_layer']
        self.assertIn('scan', sources['observation_sources'])
        self.assertIn('depth_down', sources['observation_sources'])
        self.assertIn('depth_up', sources['observation_sources'])
        self.assertEqual(sources['scan']['topic'], '/scan')
        self.assertTrue(sources['depth_down']['marking'])
        self.assertTrue(sources['depth_down']['clearing'])
        self.assertEqual(sources['depth_down']['topic'], '/camera/depth_down/points')
        self.assertTrue(sources['depth_up']['marking'])
        self.assertTrue(sources['depth_up']['clearing'])
        self.assertEqual(sources['depth_up']['topic'], '/camera/depth_up/points')
        self.assertEqual(local['range_layer']['topics'], ['/ultrasonic/range'])

        # Global costmap voxel_layer verification
        glob = params['global_costmap']['global_costmap']['ros__parameters']
        self.assertEqual(glob['robot_base_frame'], 'base_footprint')
        glob_sources = glob['voxel_layer']
        self.assertIn('scan', glob_sources['observation_sources'])
        self.assertIn('depth_down', glob_sources['observation_sources'])
        self.assertIn('depth_up', glob_sources['observation_sources'])
        self.assertTrue(glob_sources['depth_down']['marking'])
        self.assertTrue(glob_sources['depth_up']['marking'])

        # DWB local planner BaseObstacle critic and scale verification
        dwb = params['controller_server']['ros__parameters']['FollowPath']
        self.assertIn('BaseObstacle', dwb['critics'])
        self.assertEqual(dwb['BaseObstacle.scale'], 0.02)

    def test_nav_launch_and_guide_are_simulation_scoped(self):
        launch = (PKG / 'launch/nav_sim.launch.py').read_text()
        guide = (PKG / 'scripts/guide_waypoints.py').read_text()
        self.assertIn('showroom.yaml', launch)
        self.assertIn('nav2_bringup', launch)
        self.assertNotIn('robot_bringup', launch)
        for name in ('FrontDesk', 'ExhibitA', 'ExhibitB', 'Dock'):
            self.assertIn(name, guide)
        self.assertIn('NavigateThroughPoses', guide)

    def test_nav_sim_launch_passes_capitalized_booleans_to_nav2(self):
        launch = (PKG / 'launch/nav_sim.launch.py').read_text()
        # nav2_bringup evaluates 'slam' via PythonExpression(['not ', slam]), requiring
        # capitalized Python booleans ('True', 'False'). Lowercase 'false' causes:
        # NameError: name 'false' is not defined
        self.assertIn("'slam': 'False'", launch)
        self.assertIn("'use_sim_time': 'True'", launch)
        self.assertIn("'autostart': 'True'", launch)
        self.assertNotIn("'slam': 'false'", launch)
        self.assertNotIn("'use_sim_time': 'true'", launch)
        self.assertNotIn("'autostart': 'true'", launch)


class ObservationTests(unittest.TestCase):
    """Observation packaging tests covering image dimensions, timing, non-finite values, and joint order."""

    def setUp(self):
        self.image = np.zeros((32, 48, 3), dtype=np.uint8)

    def test_observation_axes(self):
        data = vla.pack_observation(self.image, self.image, ['j1', 'j2'], [0, 1], [1, 1.01, 1.02], 1.03)
        self.assertEqual(data['observation']['image_primary'].shape, (1, 1, 32, 48, 3))
        self.assertEqual(data['joint_names'], ('j1', 'j2'))

    def test_bad_time_or_image_rejected(self):
        # Unsynchronized, future, or stale timestamps
        for stamps in ([1, 1, 1], [1.95, 1.99, 2.01], [1.8, 1.99, 2]):
            with self.assertRaises(ValueError):
                vla.pack_observation(self.image, self.image, ['j'], [0], stamps, 2)
        # Non-uint8 image
        with self.assertRaises(ValueError):
            vla.pack_observation(self.image.astype(float), self.image, ['j'], [0], [2, 2, 2], 2)
        # Invalid image shapes (not HxWx3)
        with self.assertRaises(ValueError):
            vla.pack_observation(np.zeros((32, 48), dtype=np.uint8), self.image, ['j'], [0], [2, 2, 2], 2)
        with self.assertRaises(ValueError):
            vla.pack_observation(np.zeros((32, 48, 4), dtype=np.uint8), self.image, ['j'], [0], [2, 2, 2], 2)

    def test_nan_timing_limits_rejected(self):
        for kwargs in ({'max_age_s': float('nan')}, {'slop_s': float('nan')},
                       {'max_age_s': 0.0}, {'max_age_s': -0.1}, {'slop_s': -0.01}):
            with self.assertRaises(ValueError):
                vla.pack_observation(self.image, self.image, ['j'], [0], [2, 2, 2], 2, **kwargs)

    def test_nonfinite_positions_and_stamps(self):
        stamps = [1.98, 1.99, 2.0]
        # Non-finite positions (NaN, inf, -inf)
        for bad_pos in ([float('nan')], [float('inf')], [-float('inf')]):
            with self.assertRaises(ValueError):
                vla.pack_observation(self.image, self.image, ['j'], bad_pos, stamps, 2.0)
        # Non-finite timestamps
        for bad_stamps in ([float('nan'), 1.99, 2.0], [1.98, float('inf'), 2.0]):
            with self.assertRaises(ValueError):
                vla.pack_observation(self.image, self.image, ['j'], [0.0], bad_stamps, 2.0)
        # Non-finite now_s
        for bad_now in (float('nan'), float('inf'), -float('inf')):
            with self.assertRaises(ValueError):
                vla.pack_observation(self.image, self.image, ['j'], [0.0], stamps, bad_now)

    def test_joint_ordering_and_uniqueness(self):
        stamps = [1.98, 1.99, 2.0]
        now = 2.0
        # Duplicate joint names rejected
        with self.assertRaises(ValueError):
            vla.pack_observation(self.image, self.image, ['j1', 'j1'], [0.0, 1.0], stamps, now)
        # Length mismatch between names and positions
        with self.assertRaises(ValueError):
            vla.pack_observation(self.image, self.image, ['j1', 'j2'], [0.0], stamps, now)
        # Empty joints rejected
        with self.assertRaises(ValueError):
            vla.pack_observation(self.image, self.image, [], [], stamps, now)
        # Order preservation verified
        ordered_names = ('right_arm_J1_joint', 'bozi_joint', 'left_arm_J3_joint', 'wheel_left_joint')
        ordered_positions = [0.45, -0.12, 0.67, 1.23]
        data = vla.pack_observation(self.image, self.image, ordered_names, ordered_positions, stamps, now)
        self.assertEqual(data['joint_names'], ordered_names)
        np.testing.assert_allclose(data['observation']['proprio'].squeeze(), ordered_positions)

    def test_delta_limits(self):
        np.testing.assert_allclose(vla.joint_delta_target([0], [.02], [-1], [1]), [.02])
        for q, d in [([0], [.1]), ([.99], [.02]), ([-.99], [-.02]), ([2], [0])]:
            with self.assertRaises(ValueError):
                vla.joint_delta_target(q, d, [-1], [1])

    def test_delta_nonfinite_and_invalid_arguments(self):
        # Non-finite values in any argument rejected
        for bad_arg in ([float('nan')], [float('inf')], [-float('inf')]):
            with self.assertRaises(ValueError):
                vla.joint_delta_target(bad_arg, [0.01], [-1], [1])
            with self.assertRaises(ValueError):
                vla.joint_delta_target([0], bad_arg, [-1], [1])
            with self.assertRaises(ValueError):
                vla.joint_delta_target([0], [0.01], bad_arg, [1])
            with self.assertRaises(ValueError):
                vla.joint_delta_target([0], [0.01], [-1], bad_arg)
        # Invalid max_delta_rad
        for bad_bound in (float('nan'), float('inf'), 0.0, -0.05):
            with self.assertRaises(ValueError):
                vla.joint_delta_target([0], [0.01], [-1], [1], max_delta_rad=bad_bound)
        # Inverted limits: lower >= upper
        with self.assertRaises(ValueError):
            vla.joint_delta_target([0], [0.01], [1], [-1])
        with self.assertRaises(ValueError):
            vla.joint_delta_target([0], [0.01], [0], [0])
        # Dimension mismatch
        with self.assertRaises(ValueError):
            vla.joint_delta_target([0, 0], [0.01], [-1, -1], [1, 1])


class ModelTests(unittest.TestCase):
    def test_both_backends_and_graph(self):
        for backend in ('mock', 'fortress'):
            xml = xacro.process_file(str(PKG / 'urdf/s01.urdf.xacro'), mappings={'backend': backend}).toxml()
            root = ET.fromstring(xml)
            links = [x.get('name') for x in root.findall('link')]
            self.assertEqual(len(links), len(set(links)))
            children = [x.find('child').get('link') for x in root.findall('joint')]
            self.assertEqual(len(children), len(set(children)))
            self.assertEqual(set(links) - set(children), {'base_footprint'})
            parents = {x.find('child').get('link'): x.find('parent').get('link') for x in root.findall('joint')}
            for name in links:
                seen = set()
                while name in parents:
                    self.assertNotIn(name, seen)
                    seen.add(name)
                    name = parents[name]
                self.assertEqual(name, 'base_footprint')
            for mesh in root.findall('.//mesh'):
                self.assertTrue((PKG.parent / mesh.get('filename').removeprefix('package://')).is_file())
            joint_map = {j.get('name'): j for j in root.findall('joint')}
            controlled = root.findall('ros2_control/joint')
            self.assertEqual(len(controlled), 17)
            for j in controlled:
                physical = joint_map[j.get('name')]
                initial = float(j.find("state_interface[@name='position']/param").text)
                limit = physical.find('limit')
                if limit is not None:
                    self.assertLessEqual(float(limit.get('lower')), initial)
                    self.assertGreaterEqual(float(limit.get('upper')), initial)
            cfg = yaml.safe_load((PKG / 'config/controllers.yaml').read_text())
            wheels = cfg['base_controller']['ros__parameters']
            left = joint_map['wheel_left_joint'].find('origin').get('xyz').split()
            right = joint_map['wheel_right_joint'].find('origin').get('xyz').split()
            self.assertAlmostEqual(float(left[1]) - float(right[1]), wheels['wheel_separation'])

            # CAD is the authority for the two drive-wheel and lidar mounting
            # transforms.  The reduced hardware TF model must not overwrite
            # these mechanical positions in the simulation description.
            cad_root = ET.parse(PKG.parent / 'haier_robot_urdf/urdf/haier_robot_urdf.urdf').getroot()
            cad_joints = {joint.get('name'): joint for joint in cad_root.findall('joint')}
            for cad_name, sim_name in (
                ('left_wheel_joint', 'wheel_left_joint'),
                ('right_wheel_joint', 'wheel_right_joint'),
                ('scan_joint', 'scan_joint'),
            ):
                cad_joint = cad_joints[cad_name]
                sim_joint = joint_map[sim_name]
                self.assertEqual(sim_joint.find('origin').get('xyz'), cad_joint.find('origin').get('xyz'))
                self.assertEqual(sim_joint.find('origin').get('rpy'), cad_joint.find('origin').get('rpy'))
                self.assertEqual(sim_joint.find('axis').get('xyz'), cad_joint.find('axis').get('xyz'))

            # Generic support casters remain collision-only and must never
            # appear as spurious wheels in the visual model.
            for caster in ('front_caster_link', 'rear_caster_link'):
                self.assertIsNone(root.find("link[@name='%s']/visual" % caster))
            self.assertEqual(len(root.findall('gazebo/sensor')), 14 if backend == 'fortress' else 0)

    def test_world_and_audit(self):
        world = ET.parse(PKG / 'worlds/showroom.sdf').getroot()
        names = {m.get('name') for m in world.findall('world/model')}
        self.assertTrue({'target_0', 'target_1', 'target_2', 'movable_obstacle', 'floor'} <= names)
        audit = __import__('json').loads((PKG / 'docs/model_audit.json').read_text())
        self.assertEqual(audit['inertia_errors'], [])
        self.assertEqual(len(audit['inertia_proxies']), 1)

    def test_rgbd_camera_depth_output_configuration(self):
        """Fortress rgbd_camera sensors must configure depth_camera output depths and valid clip range."""
        xml = xacro.process_file(str(PKG / 'urdf/s01.urdf.xacro'), mappings={'backend': 'fortress'}).toxml()
        root = ET.fromstring(xml)
        rgbd_sensors = root.findall(".//sensor[@type='rgbd_camera']")
        self.assertEqual(len(rgbd_sensors), 2)
        sensor_names = {s.get('name') for s in rgbd_sensors}
        self.assertEqual(sensor_names, {'rgbd_camera_link_camera', 'rgbd_camera_link_2_camera'})
        for sensor in rgbd_sensors:
            camera_el = sensor.find('camera')
            self.assertIsNotNone(camera_el)
            clip_el = camera_el.find('clip')
            self.assertIsNotNone(clip_el)
            self.assertAlmostEqual(float(clip_el.find('near').text), 0.05)
            self.assertAlmostEqual(float(clip_el.find('far').text), 8.0)
            depth_cam_el = camera_el.find('depth_camera')
            self.assertIsNotNone(depth_cam_el)
            output_el = depth_cam_el.find('output')
            self.assertIsNotNone(output_el)
            self.assertEqual(output_el.text.strip(), 'depths')
            depth_clip_el = depth_cam_el.find('clip')
            self.assertIsNotNone(depth_clip_el)
            self.assertAlmostEqual(float(depth_clip_el.find('near').text), 0.10)
            self.assertAlmostEqual(float(depth_clip_el.find('far').text), 5.0)

    def test_rear_camera_sensor_and_bridge_configuration(self):
        """Rear camera must be configured in sensors.xacro and mapped in sensors.yaml."""
        xml = xacro.process_file(str(PKG / 'urdf/s01.urdf.xacro'), mappings={'backend': 'fortress'}).toxml()
        root = ET.fromstring(xml)
        rear_sensor = root.find(".//sensor[@name='rear_camera_camera']")
        self.assertIsNotNone(rear_sensor)
        self.assertEqual(rear_sensor.get('type'), 'camera')
        topic_el = rear_sensor.find('topic')
        self.assertIsNotNone(topic_el)
        self.assertEqual(topic_el.text, '/s01/rear/image')
        pose_el = rear_sensor.find('pose')
        self.assertIsNotNone(pose_el)
        self.assertIn('-1.57079632679 1.57079632679', pose_el.text)

        # Verify sensors.yaml bridge mapping
        sensors_yaml = yaml.safe_load((PKG / 'config/sensors.yaml').read_text())
        rear_entry = next((s for s in sensors_yaml if s.get('name') == 'rear'), None)
        self.assertIsNotNone(rear_entry)
        self.assertEqual(rear_entry['frame'], 'rear_camera')
        topics = {t['ros']: t['gz'] for t in rear_entry['topics']}
        self.assertEqual(topics.get('/rear_camera/image_raw'), '/s01/rear/image')
        self.assertEqual(topics.get('/rear_camera/camera_info'), '/s01/rear/camera_info')

    def test_dual_arm_cameras_sensors_and_bridge_configuration(self):
        """Both left and right arm cameras must have links, optical frames, sensors, and bridges."""
        xml = xacro.process_file(str(PKG / 'urdf/s01.urdf.xacro'), mappings={'backend': 'fortress'}).toxml()
        root = ET.fromstring(xml)

        # 1. URDF links and optical frame joints
        link_names = {x.get('name') for x in root.findall('link')}
        self.assertIn('left_arm_camer_Link', link_names)
        self.assertIn('left_arm_camer_Link_optical', link_names)
        self.assertIn('right_arm_camer_Link', link_names)
        self.assertIn('right_arm_camer_Link_optical', link_names)

        joints = {j.get('name'): j for j in root.findall('joint')}
        self.assertIn('left_arm_camer_Link_optical_joint', joints)
        self.assertIn('right_arm_camer_Link_optical_joint', joints)
        self.assertEqual(joints['left_arm_camer_Link_optical_joint'].find('parent').get('link'), 'left_arm_camer_Link')
        self.assertEqual(joints['left_arm_camer_Link_optical_joint'].find('child').get('link'), 'left_arm_camer_Link_optical')
        self.assertEqual(joints['right_arm_camer_Link_optical_joint'].find('parent').get('link'), 'right_arm_camer_Link')
        self.assertEqual(joints['right_arm_camer_Link_optical_joint'].find('child').get('link'), 'right_arm_camer_Link_optical')

        # 2. Gazebo sensors in Fortress
        sensors = {s.get('name'): s for s in root.findall('.//sensor')}
        self.assertIn('left_arm_camer_Link_camera', sensors)
        self.assertIn('right_arm_camer_Link_camera', sensors)
        self.assertEqual(sensors['left_arm_camer_Link_camera'].find('topic').text, '/s01/left_wrist/image')
        self.assertEqual(sensors['right_arm_camer_Link_camera'].find('topic').text, '/s01/wrist/image')

        # 3. sensors.yaml bridge mappings
        cfg = yaml.safe_load((PKG / 'config/sensors.yaml').read_text())
        sensor_map = {s['name']: s for s in cfg}
        self.assertIn('left_wrist', sensor_map)
        self.assertIn('wrist', sensor_map)

        lw = sensor_map['left_wrist']
        self.assertEqual(lw['frame'], 'left_arm_camer_Link_optical')
        lw_topics = {t['ros']: t['gz'] for t in lw['topics']}
        self.assertEqual(lw_topics.get('/camera/left_wrist/image_raw'), '/s01/left_wrist/image')
        self.assertEqual(lw_topics.get('/camera/left_wrist/camera_info'), '/s01/left_wrist/camera_info')

        rw = sensor_map['wrist']
        self.assertEqual(rw['frame'], 'right_arm_camer_Link_optical')
        rw_topics = {t['ros']: t['gz'] for t in rw['topics']}
        self.assertEqual(rw_topics.get('/camera/wrist/image_raw'), '/s01/wrist/image')
        self.assertEqual(rw_topics.get('/camera/wrist/camera_info'), '/s01/wrist/camera_info')

        # 4. dashboard.py subscriptions, cards, and labels
        dash_code = (PKG / 'scripts/dashboard.py').read_text()
        self.assertIn('/camera/left_wrist/image_raw', dash_code)
        self.assertIn('/camera/wrist/image_raw', dash_code)
        self.assertIn('Left Arm Camera', dash_code)
        self.assertIn('Right Arm Camera', dash_code)
        self.assertIn('id="badge-left_wrist"', dash_code)
        self.assertIn('id="badge-wrist"', dash_code)
        self.assertIn('id="img-left_wrist"', dash_code)
        self.assertIn('id="img-wrist"', dash_code)

    def test_urdf_and_tf_tree_live_joint_states_connectivity_audit(self):
        """Topological tree audit: 0 disconnected links, 0 duplicate names, exact root connectivity to base_footprint/base_link,
        100% controller joint coverage, and complete forward kinematics reachability on live joint states."""
        for backend in ('mock', 'fortress'):
            xml = xacro.process_file(str(PKG / 'urdf/s01.urdf.xacro'), mappings={'backend': backend}).toxml()
            root = ET.fromstring(xml)

            link_elements = root.findall('link')
            joint_elements = root.findall('joint')
            links = [l.get('name') for l in link_elements]
            joints = [j.get('name') for j in joint_elements]

            # Audit 1: No duplicate link or joint names
            self.assertEqual(len(links), len(set(links)), "URDF has duplicate link names")
            self.assertEqual(len(joints), len(set(joints)), "URDF has duplicate joint names")
            self.assertFalse(set(links) & set(joints),
                             f"Gazebo link/joint frame collisions: {sorted(set(links) & set(joints))}")

            # Audit 2: Exactly one root link (base_footprint)
            children = [j.find('child').get('link') for j in joint_elements]
            self.assertEqual(len(children), len(set(children)), "Link attached to multiple parents")
            roots = set(links) - set(children)
            self.assertEqual(roots, {'base_footprint'}, f"Expected root {{'base_footprint'}}, got {roots}")

            # Audit 3: Every link resolves to base_footprint (0 disconnected links, 0 cycles)
            parent_map = {j.find('child').get('link'): j.find('parent').get('link') for j in joint_elements}
            for link in links:
                curr = link
                visited = set()
                while curr in parent_map:
                    self.assertNotIn(curr, visited, f"Cycle detected at link {curr}")
                    visited.add(curr)
                    curr = parent_map[curr]
                self.assertEqual(curr, 'base_footprint', f"Disconnected link {link} does not reach base_footprint")

            # Audit 4: Verify root connects to base_link
            self.assertEqual(parent_map.get('base_link'), 'base_footprint')

            # Audit 5: Non-fixed joints and controller joint lists consistency
            non_fixed_joints = [j for j in joint_elements if j.get('type') != 'fixed']
            non_fixed_names = {j.get('name') for j in non_fixed_joints}
            # Expected 17 non-fixed joints: 2 wheels, 1 neck, 7 left arm, 7 right arm
            self.assertEqual(len(non_fixed_joints), 17)
            for j in non_fixed_joints:
                self.assertIn(j.get('type'), ('revolute', 'continuous'), f"Unexpected joint type {j.get('type')} for {j.get('name')}")

            # Controller parameters in controllers.yaml
            ctrl_cfg = yaml.safe_load((PKG / 'config/controllers.yaml').read_text())
            ctrl_joints = set()
            ctrl_joints.update(ctrl_cfg['base_controller']['ros__parameters']['left_wheel_names'])
            ctrl_joints.update(ctrl_cfg['base_controller']['ros__parameters']['right_wheel_names'])
            ctrl_joints.update(ctrl_cfg['head_controller']['ros__parameters']['joints'])
            ctrl_joints.update(ctrl_cfg['left_arm_controller']['ros__parameters']['joints'])
            ctrl_joints.update(ctrl_cfg['right_arm_controller']['ros__parameters']['joints'])

            self.assertEqual(non_fixed_names, ctrl_joints, "Discrepancy between URDF non-fixed joints and controllers.yaml")

            # ros2_control hardware interface joints
            r2c_joints = {j.get('name') for j in root.findall('ros2_control/joint')}
            self.assertEqual(non_fixed_names, r2c_joints, "Discrepancy between URDF non-fixed joints and ros2_control")

            # Audit 6: Live JointState forward kinematics reachability test
            joint_positions = {name: 0.05 for name in non_fixed_names}
            child_to_joint = {j.find('child').get('link'): j for j in joint_elements}

            for target_link in links:
                curr = target_link
                chain = []
                while curr in child_to_joint:
                    j_elem = child_to_joint[curr]
                    chain.append(j_elem)
                    curr = j_elem.find('parent').get('link')
                self.assertEqual(curr, 'base_footprint')
                chain.reverse()

                # Accumulate 4x4 homogenous transforms along the chain
                T_curr = np.eye(4)
                for j_elem in chain:
                    origin = j_elem.find('origin')
                    xyz = [float(v) for v in origin.get('xyz', '0 0 0').split()] if origin is not None else [0.0, 0.0, 0.0]
                    rpy = [float(v) for v in origin.get('rpy', '0 0 0').split()] if origin is not None else [0.0, 0.0, 0.0]
                    T_joint = np.eye(4)
                    T_joint[:3, :3] = rpy_to_rot_matrix(*rpy)
                    T_joint[:3, 3] = xyz

                    j_type = j_elem.get('type')
                    if j_type in ('revolute', 'continuous'):
                        axis_el = j_elem.find('axis')
                        axis = [float(v) for v in axis_el.get('xyz', '1 0 0').split()] if axis_el is not None else [1.0, 0.0, 0.0]
                        axis_norm = np.linalg.norm(axis)
                        if axis_norm > 1e-6:
                            u = np.array(axis) / axis_norm
                            theta = joint_positions[j_elem.get('name')]
                            K = np.array([[0, -u[2], u[1]], [u[2], 0, -u[0]], [-u[1], u[0], 0]])
                            R_axis = np.eye(3) + np.sin(theta) * K + (1.0 - np.cos(theta)) * (K @ K)
                            T_rot = np.eye(4)
                            T_rot[:3, :3] = R_axis
                            T_joint = T_joint @ T_rot

                    T_curr = T_curr @ T_joint

                self.assertTrue(np.all(np.isfinite(T_curr)), f"Non-finite transform for link {target_link}")
                self.assertAlmostEqual(np.linalg.det(T_curr[:3, :3]), 1.0, places=5)

    def test_controllers_use_sim_time_configuration(self):
        """Controllers and controller_manager must configure use_sim_time: true to prevent Foxglove TF clock desynchronization."""
        cfg = yaml.safe_load((PKG / 'config/controllers.yaml').read_text())
        self.assertTrue(cfg.get('controller_manager', {}).get('ros__parameters', {}).get('use_sim_time'),
                        "controller_manager must configure use_sim_time: true")
        self.assertTrue(cfg.get('joint_state_broadcaster', {}).get('ros__parameters', {}).get('use_sim_time'),
                        "joint_state_broadcaster must configure use_sim_time: true")
        self.assertTrue(cfg.get('base_controller', {}).get('ros__parameters', {}).get('use_sim_time'),
                        "base_controller must configure use_sim_time: true")
        self.assertTrue(cfg.get('left_arm_controller', {}).get('ros__parameters', {}).get('use_sim_time'),
                        "left_arm_controller must configure use_sim_time: true")
        self.assertTrue(cfg.get('right_arm_controller', {}).get('ros__parameters', {}).get('use_sim_time'),
                        "right_arm_controller must configure use_sim_time: true")
        self.assertTrue(cfg.get('head_controller', {}).get('ros__parameters', {}).get('use_sim_time'),
                        "head_controller must configure use_sim_time: true")

        # sim.launch.py must override use_sim_time to False in mock backend so it does not stall waiting for /clock
        launch_code = (PKG / 'launch/sim.launch.py').read_text()
        self.assertIn("use_sim_time': False", launch_code)


class ROHandFiveFingerModelTests(unittest.TestCase):
    """Offline structural regression tests for S01 ROHand 5-finger dexterous hands:
    - Both left and right hands contain index (IF), middle (MF), ring (RF), little (LF), thumb (TH).
    - Old 3-finger CAD branches completely removed.
    - Expanded URDF has 0 duplicate names, 0 isolated links, single root (base_footprint).
    - All package:// mesh URIs resolve to real files on disk.
    - Fingers are static zero-pose display only (fixed joints) to prevent Gazebo physical solver explosion.
    """

    def test_rohand_static_xml_structure_and_fingers(self):
        """Pure-Python structural assertion on hands.xacro and arms.xacro without requiring xacro tool."""
        hands_xml = ET.parse(PKG / 'urdf/hands.xacro').getroot()
        macro = hands_xml.find('{http://www.ros.org/wiki/xacro}macro')
        self.assertIsNotNone(macro, "hands.xacro must define xacro:macro s01_hands")
        self.assertEqual(macro.get('name'), 's01_hands')

        links = [l.get('name') for l in macro.findall('link')]
        joints = [j.get('name') for j in macro.findall('joint')]

        # 1. Total count: 52 links, 52 joints
        self.assertEqual(len(links), 52, f"Expected 52 rohand links, got {len(links)}")
        self.assertEqual(len(joints), 52, f"Expected 52 rohand joints, got {len(joints)}")

        # 2. Both hands contain all 5 fingers: IF, MF, RF, LF, TH
        for side, side_name in (('l', 'left'), ('r', 'right')):
            self.assertIn(f'rohand_{side}_base_link', links, f"Missing base link for {side_name} hand")
            for finger in ('if', 'mf', 'rf', 'lf', 'th'):
                finger_links = [l for l in links if f'rohand_{side}_{finger}_' in l]
                self.assertEqual(len(finger_links), 5,
                                 f"{side_name} hand finger {finger.upper()} must contain exactly 5 links, got {finger_links}")

        # 3. Base mounting joints and origins
        j_left = macro.find("joint[@name='rohand_left_base_joint']")
        self.assertIsNotNone(j_left)
        self.assertEqual(j_left.find('parent').get('link'), 'left_arm_J6_wrist_1_Link')
        self.assertEqual(j_left.find('child').get('link'), 'rohand_l_base_link')
        self.assertEqual(j_left.get('type'), 'fixed')
        l_orig = j_left.find('origin')
        self.assertEqual(l_orig.get('xyz'), '-0.00047 -0.01796 0.004')

        j_right = macro.find("joint[@name='rohand_right_base_joint']")
        self.assertIsNotNone(j_right)
        self.assertEqual(j_right.find('parent').get('link'), 'right_arm_J6_wrist_1_Link')
        self.assertEqual(j_right.find('child').get('link'), 'rohand_r_base_link')
        self.assertEqual(j_right.get('type'), 'fixed')
        r_orig = j_right.find('origin')
        self.assertEqual(r_orig.get('xyz'), '-0.00018 0.01556 0.004')

        # 4. All 50 finger joints are fixed to prevent Gazebo explosion
        for j in macro.findall('joint'):
            self.assertEqual(j.get('type'), 'fixed', f"Joint {j.get('name')} must be fixed for zero-pose display")

        # 5. Old 3-finger CAD branch completely removed from arms.xacro
        arms_xml = ET.parse(PKG / 'urdf/arms.xacro').getroot()
        arms_links = [l.get('name') for l in arms_xml.findall('.//link')]
        arms_joints = [j.get('name') for j in arms_xml.findall('.//joint')]
        old_finger_elements = [n for n in arms_links + arms_joints if 'finger' in n.lower()]
        self.assertEqual(old_finger_elements, [], "arms.xacro still contains old 3-finger elements")

        # Old finger collision meshes not referenced
        arms_text = (PKG / 'urdf/arms.xacro').read_text()
        self.assertNotIn('finger', arms_text.lower().replace('<!-- left rohand 5-finger', '').replace('<!-- right rohand 5-finger', '').replace('<!-- rohand 5-finger', ''))

        # Dual wrist cameras and optical frames preserved
        self.assertIn('left_arm_camer_Link', arms_links)
        self.assertIn('right_arm_camer_Link', arms_links)
        self.assertIn('left_arm_camer_Link_optical', arms_links)
        self.assertIn('right_arm_camer_Link_optical', arms_links)

        # 6. Visual mesh files exist on disk for all rohand meshes
        for mesh_el in macro.findall('.//visual/geometry/mesh'):
            uri = mesh_el.get('filename')
            self.assertTrue(uri.startswith('package://rohand_lites_urdf_ros2/'))
            rel_path = uri.removeprefix('package://')
            local_file = PKG.parent / rel_path
            self.assertTrue(local_file.is_file(), f"ROHand visual mesh file {local_file} not found on disk")

        # 7. This is an unexpanded Xacro macro, so collision URIs contain the
        # mesh-prefix expressions.  Check its 52 templates and profile paths
        # here; the following expanded-URDF test resolves every concrete URI.
        hand_collision_templates = []
        for mesh_el in macro.findall('.//collision/geometry/mesh'):
            uri = mesh_el.get('filename')
            self.assertTrue(uri.startswith('${mesh_prefix_'))
            self.assertTrue(uri.endswith('${mesh_ext}'))
            hand_collision_templates.append(uri)
        self.assertEqual(len(hand_collision_templates), 52)
        hands_text = (PKG / 'urdf/hands.xacro').read_text()
        self.assertIn("package://s01_sim/meshes/collision/hands/left/", hands_text)
        self.assertIn("package://s01_sim/meshes/collision/hands/right/", hands_text)

    def test_rohand_expanded_urdf_topology_and_mesh_audit(self):
        """Assert full expanded URDF topology, root single-tree reachability, and package:// mesh resolution."""
        for backend in ('mock', 'fortress'):
            xml = xacro.process_file(str(PKG / 'urdf/s01.urdf.xacro'), mappings={'backend': backend}).toxml()
            root = ET.fromstring(xml)

            link_elements = root.findall('link')
            joint_elements = root.findall('joint')
            links = [l.get('name') for l in link_elements]
            joints = [j.get('name') for j in joint_elements]

            # 1. No duplicate link or joint names
            self.assertEqual(len(links), len(set(links)), "URDF has duplicate link names")
            self.assertEqual(len(joints), len(set(joints)), "URDF has duplicate joint names")

            # 2. Both hands have full 5-finger tree
            for side in ('l', 'r'):
                self.assertIn(f'rohand_{side}_base_link', links)
                for finger in ('if', 'mf', 'rf', 'lf', 'th'):
                    fl = [l for l in links if f'rohand_{side}_{finger}_' in l]
                    self.assertEqual(len(fl), 5)

            # 3. Old 3-finger CAD branches completely absent
            for l in links:
                self.assertNotIn('finger', l.lower())
            for j in joints:
                self.assertNotIn('finger', j.lower())

            # 4. Exactly one root link (base_footprint)
            children = [j.find('child').get('link') for j in joint_elements]
            self.assertEqual(len(children), len(set(children)), "Link attached to multiple parents")
            roots = set(links) - set(children)
            self.assertEqual(roots, {'base_footprint'}, f"Expected root {{'base_footprint'}}, got {roots}")

            # 5. Every link resolves to base_footprint (0 disconnected links, 0 cycles)
            parent_map = {j.find('child').get('link'): j.find('parent').get('link') for j in joint_elements}
            for link in links:
                curr = link
                visited = set()
                while curr in parent_map:
                    self.assertNotIn(curr, visited, f"Cycle detected at link {curr}")
                    visited.add(curr)
                    curr = parent_map[curr]
                self.assertEqual(curr, 'base_footprint', f"Disconnected link {link} does not reach base_footprint")

            # 6. All package:// mesh URIs resolve to real files
            for mesh in root.findall('.//mesh'):
                fn = mesh.get('filename')
                if fn.startswith('package://'):
                    target_file = PKG.parent / fn.removeprefix('package://')
                    self.assertTrue(target_file.is_file(), f"Mesh URI {fn} could not be resolved to {target_file}")

            # 7. Non-fixed joints strictly remain 17 (no uncontrolled finger joints)
            non_fixed = [j for j in joint_elements if j.get('type') != 'fixed']
            self.assertEqual(len(non_fixed), 17, f"Expected 17 non-fixed joints, got {len(non_fixed)}")

    def test_rohand_visual_assembly_matches_original_five_finger_urdf(self):
        """Keep every displayed ROHand mesh and zero-pose transform traceable to the source model.

        Collision proxies are intentionally allowed to differ.  Gazebo's visible
        hand, however, must be exactly the original five-finger visual assembly,
        so an accidental legacy or duplicate visual mesh cannot be introduced.
        """
        original = ET.parse(
            PKG.parent / 'haier_robot_urdf/urdf/haier_robot_5dof_hand.urdf'
        ).getroot()
        current = ET.parse(PKG / 'urdf/hands.xacro').getroot()
        macro = current.find('{http://www.ros.org/wiki/xacro}macro')

        def visual_meshes(root):
            result = {}
            for link in root.findall('.//link'):
                name = link.get('name', '')
                mesh = link.find('./visual/geometry/mesh')
                if name.startswith('rohand_') and mesh is not None:
                    result[name] = Path(mesh.get('filename')).name
            return result

        self.assertEqual(visual_meshes(macro), visual_meshes(original))

        def joint_transforms(root):
            result = {}
            for joint in root.findall('.//joint'):
                child = joint.find('child')
                origin = joint.find('origin')
                if child is not None and child.get('link', '').startswith('rohand_'):
                    result[child.get('link')] = (
                        joint.find('parent').get('link'),
                        origin.get('xyz'), origin.get('rpy'),
                    )
            return result

        self.assertEqual(joint_transforms(macro), joint_transforms(original))


def rpy_to_rot_matrix(r: float, p: float, y: float) -> np.ndarray:
    cr, sr = np.cos(r), np.sin(r)
    cp, sp = np.cos(p), np.sin(p)
    cy, sy = np.cos(y), np.sin(y)
    Rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    Ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    Rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    return Rz @ Ry @ Rx


class GeometricLineOfSightTests(unittest.TestCase):
    """Geometric verification of camera optical axes, ground intersection, and TF synchronization."""

    def test_down_rgbd_sim_mount_line_of_sight(self):
        """Simulation mounting configuration must direct optical axis downwards to intersect floor ahead."""
        xml = xacro.process_file(str(PKG / 'urdf/s01.urdf.xacro'),
                                 mappings={'backend': 'fortress', 'sim_down_rgbd_mount': 'true'}).toxml()
        root = ET.fromstring(xml)
        joint = root.find(".//joint[@name='depth_down_camera_chassis_joint']")
        self.assertIsNotNone(joint)
        origin = joint.find('origin')
        xyz = [float(v) for v in origin.attrib['xyz'].split()]
        rpy = [float(v) for v in origin.attrib['rpy'].split()]

        # Camera mounting location on chassis front (x adjusted to 0.35 to clear base_link mesh self-occlusion)
        np.testing.assert_allclose(xyz, [0.35, 0.0281072, 0.103748], atol=1e-5)
        np.testing.assert_allclose(rpy, [0.0189924, 0.5235988, 0.0331741], atol=1e-5)

        # Clearance check against base_link forward extent (0.225052): must exceed near clip (0.10m)
        base_link_front_edge_x = 0.225052
        clearance_x = xyz[0] - base_link_front_edge_x
        self.assertGreaterEqual(clearance_x, 0.10,
                                f"Clearance {clearance_x:.4f}m must exceed depth camera near clip (0.10m)")

        # Verify downward pitch is positive (approx 30 deg / 0.5236 rad)
        self.assertGreater(rpy[1], 0.4)
        self.assertLess(rpy[1], 0.7)

        # Compute Gazebo optical axis (+X in sensor/link frame) in base_footprint
        R = rpy_to_rot_matrix(*rpy)
        cam_optical_dir = R @ np.array([1.0, 0.0, 0.0])

        # Assert optical vector points downwards (negative Z, elevation angle ≈ -30 deg)
        self.assertLess(cam_optical_dir[2], -0.4)
        elevation_deg = np.degrees(np.arcsin(cam_optical_dir[2]))
        self.assertAlmostEqual(elevation_deg, -30.0, delta=1.5)

        # Ray equation: p(t) = cam_pos + t * cam_optical_dir
        # Solve intersection with ground plane z = 0: cam_pos[2] + t * cam_optical_dir[2] = 0
        cam_pos = np.array(xyz)
        t_hit = -cam_pos[2] / cam_optical_dir[2]

        # Assert hit occurs in front of camera (positive distance) within valid depth sensor range (0.10m - 5.0m)
        self.assertGreater(t_hit, 0.10)
        self.assertLess(t_hit, 0.50)

        # Ground intersection point
        hit_point = cam_pos + t_hit * cam_optical_dir
        self.assertAlmostEqual(hit_point[2], 0.0, places=6)
        # Ground hit occurs ahead of robot front chassis (chassis radius ≈ 0.225m, cam_x=0.35m)
        self.assertGreater(hit_point[0], 0.45)
        self.assertLess(hit_point[0], 0.65)

    def test_down_rgbd_raw_calibration_rejection(self):
        """Raw hardware calibration has pitch=-0.931384 rad (+53.4 deg elevation), pointing to ceiling."""
        xml = xacro.process_file(str(PKG / 'urdf/s01.urdf.xacro'),
                                 mappings={'backend': 'fortress', 'sim_down_rgbd_mount': 'false'}).toxml()
        root = ET.fromstring(xml)
        joint = root.find(".//joint[@name='depth_down_camera_chassis_joint']")
        origin = joint.find('origin')
        xyz = [float(v) for v in origin.attrib['xyz'].split()]
        rpy = [float(v) for v in origin.attrib['rpy'].split()]

        # Verify raw hardware calibration values are preserved verbatim
        np.testing.assert_allclose(rpy, [0.0189924, -0.931384, 0.0331741], atol=1e-5)

        R = rpy_to_rot_matrix(*rpy)
        raw_optical_dir = R @ np.array([1.0, 0.0, 0.0])

        # Confirms supervisor review finding: optical axis points UPWARDS into the air
        self.assertGreater(raw_optical_dir[2], 0.75)
        raw_elevation_deg = np.degrees(np.arcsin(raw_optical_dir[2]))
        self.assertAlmostEqual(raw_elevation_deg, 53.36, delta=0.5)

        # Forward ray never hits ground (t < 0)
        t_hit = -xyz[2] / raw_optical_dir[2]
        self.assertLess(t_hit, 0.0)

    def test_down_rgbd_optical_tf_synchronization(self):
        """Gazebo +X camera axis and ROS +Z depth optical axis must be mathematically identical in base."""
        xml = xacro.process_file(str(PKG / 'urdf/s01.urdf.xacro'), mappings={'backend': 'fortress'}).toxml()
        root = ET.fromstring(xml)

        chassis_joint = root.find(".//joint[@name='depth_down_camera_chassis_joint']")
        calib_joint = root.find(".//joint[@name='depth_down_camera_calib_joint']")
        self.assertIsNotNone(chassis_joint)
        self.assertIsNotNone(calib_joint)

        rpy_chassis = [float(v) for v in chassis_joint.find('origin').attrib['rpy'].split()]
        rpy_calib = [float(v) for v in calib_joint.find('origin').attrib['rpy'].split()]

        R_base_to_rgbd = rpy_to_rot_matrix(*rpy_chassis)
        R_rgbd_to_depth = rpy_to_rot_matrix(*rpy_calib)
        R_base_to_depth = R_base_to_rgbd @ R_rgbd_to_depth

        # Gazebo sensor points along +X of rgbd_camera_link
        gazebo_optical_axis = R_base_to_rgbd @ np.array([1.0, 0.0, 0.0])
        # ROS optical sensor points along +Z of depth_camera_link
        ros_optical_axis = R_base_to_depth @ np.array([0.0, 0.0, 1.0])

        # Verify exact alignment
        diff = np.linalg.norm(gazebo_optical_axis - ros_optical_axis)
        self.assertLess(diff, 1e-6)

    def test_up_rgbd_sim_mount_line_of_sight(self):
        """Upper RGB-D camera mount must clear base_link front edge and direct optical axis forward-downwards."""
        xml = xacro.process_file(str(PKG / 'urdf/s01.urdf.xacro'), mappings={'backend': 'fortress'}).toxml()
        root = ET.fromstring(xml)
        joint = root.find(".//joint[@name='depth_up_camera_body_calib_joint']")
        self.assertIsNotNone(joint)
        origin = joint.find('origin')
        xyz = [float(v) for v in origin.attrib['xyz'].split()]
        rpy = [float(v) for v in origin.attrib['rpy'].split()]

        # Camera mounting location on chassis/body
        np.testing.assert_allclose(xyz, [0.35, 0.046, 1.00665545], atol=1e-5)
        np.testing.assert_allclose(rpy, [-0.0496854968, 0.641006887, -0.0164963845], atol=1e-5)

        # Clearance check against base_link forward extent (0.225052): must exceed near clip (0.10m)
        base_link_front_edge_x = 0.225052
        clearance_x = xyz[0] - base_link_front_edge_x
        self.assertGreaterEqual(clearance_x, 0.10,
                                f"Upper camera clearance {clearance_x:.4f}m must exceed depth near clip (0.10m)")

        # Verify optical axis (+X in sensor frame) points forward and downwards in base_footprint
        R = rpy_to_rot_matrix(*rpy)
        cam_optical_dir = R @ np.array([1.0, 0.0, 0.0])

        # Assert forward component is strong positive (> 0.7) and downward component is negative (< -0.5)
        self.assertGreater(cam_optical_dir[0], 0.70)
        self.assertLess(cam_optical_dir[2], -0.50)
        elevation_deg = np.degrees(np.arcsin(cam_optical_dir[2]))
        self.assertAlmostEqual(elevation_deg, -36.73, delta=1.0)

        # Ray equation ground intersection z=0
        cam_pos = np.array(xyz)
        t_hit = -cam_pos[2] / cam_optical_dir[2]
        self.assertGreater(t_hit, 0.10)
        self.assertLess(t_hit, 5.0)  # within clip range

        hit_point = cam_pos + t_hit * cam_optical_dir
        self.assertAlmostEqual(hit_point[2], 0.0, places=6)
        self.assertGreater(hit_point[0], 1.0)
        self.assertLess(hit_point[0], 2.5)

    def test_up_rgbd_raw_calibration_rejection(self):
        """Raw hardware calibration origin is inside pingmu_Link mesh, causing near-clip self-occlusion."""
        xml = xacro.process_file(str(PKG / 'urdf/s01.urdf.xacro'),
                                 mappings={'backend': 'fortress', 'sim_up_rgbd_mount': 'false'}).toxml()
        root = ET.fromstring(xml)
        joint = root.find(".//joint[@name='depth_up_camera_body_calib_joint']")
        self.assertIsNotNone(joint)
        origin = joint.find('origin')
        xyz = [float(v) for v in origin.attrib['xyz'].split()]
        rpy = [float(v) for v in origin.attrib['rpy'].split()]

        # Verbatim raw hardware calibration values
        np.testing.assert_allclose(xyz, [0.0568, 0.046, 1.00665545], atol=1e-5)
        np.testing.assert_allclose(rpy, [-0.0496854968, 0.641006887, -0.0164963845], atol=1e-5)

        # In raw hardware calibration, x=0.0568 is behind base_link front edge (0.225052)
        base_link_front_edge_x = 0.225052
        self.assertLess(xyz[0], base_link_front_edge_x)

    def test_wrist_camera_sim_mount_line_of_sight(self):
        """Simulation mounting configuration must attach wrist cameras to distal wrist link with forward-down optical axis clearing mesh."""
        xml = xacro.process_file(str(PKG / 'urdf/s01.urdf.xacro'),
                                 mappings={'backend': 'fortress', 'sim_wrist_camera_mount': 'true'}).toxml()
        root = ET.fromstring(xml)

        # Left wrist camera
        l_joint = root.find(".//joint[@name='left_arm_camer_joint']")
        self.assertIsNotNone(l_joint, "left_arm_camer_joint must exist in URDF")
        self.assertEqual(l_joint.find('parent').get('link'), 'left_arm_J6_wrist_1_Link',
                         "In simulation mount, left wrist camera parent must be distal wrist link left_arm_J6_wrist_1_Link")
        l_xyz = [float(v) for v in l_joint.find('origin').attrib['xyz'].split()]
        l_rpy = [float(v) for v in l_joint.find('origin').attrib['rpy'].split()]

        # Wrist mesh max X extent is 0.0399m; mounting at x=0.045m provides >5mm clearance
        self.assertGreaterEqual(l_xyz[0], 0.040, "Camera x position must clear wrist mesh front extent (0.0399m)")
        # Downward pitch (+15 deg ≈ 0.2618 rad) toward grasp workspace
        self.assertAlmostEqual(l_rpy[1], 0.261799, places=3)

        # Right wrist camera
        r_joint = root.find(".//joint[@name='right_arm_camer_joint']")
        self.assertIsNotNone(r_joint, "right_arm_camer_joint must exist in URDF")
        self.assertEqual(r_joint.find('parent').get('link'), 'right_arm_J6_wrist_1_Link',
                         "In simulation mount, right wrist camera parent must be distal wrist link right_arm_J6_wrist_1_Link")
        r_xyz = [float(v) for v in r_joint.find('origin').attrib['xyz'].split()]
        r_rpy = [float(v) for v in r_joint.find('origin').attrib['rpy'].split()]
        self.assertGreaterEqual(r_xyz[0], 0.040)
        self.assertAlmostEqual(r_rpy[1], 0.261799, places=3)

    def test_wrist_camera_raw_calibration_rejection(self):
        """Raw hardware calibration attaches to forearm J5 with pitch=+pi/2, looking along forearm -Z into wrist/hand."""
        xml = xacro.process_file(str(PKG / 'urdf/s01.urdf.xacro'),
                                 mappings={'backend': 'fortress', 'sim_wrist_camera_mount': 'false'}).toxml()
        root = ET.fromstring(xml)

        l_joint = root.find(".//joint[@name='left_arm_camer_joint']")
        self.assertIsNotNone(l_joint)
        self.assertEqual(l_joint.find('parent').get('link'), 'left_arm_J5_Link',
                         "Raw calibration parent link must be left_arm_J5_Link")
        l_xyz = [float(v) for v in l_joint.find('origin').attrib['xyz'].split()]
        l_rpy = [float(v) for v in l_joint.find('origin').attrib['rpy'].split()]

        # Verbatim raw values
        np.testing.assert_allclose(l_xyz, [-0.00102475374266615, -0.0389180625024062, -0.117665080554566], atol=1e-5)
        np.testing.assert_allclose(l_rpy, [0.0, 1.5707963267949, 0.0], atol=1e-5)

        # In raw hardware calibration, +X Gazebo optical axis points in -Z of J5 link
        R = rpy_to_rot_matrix(*l_rpy)
        optical_axis_in_j5 = R @ np.array([1.0, 0.0, 0.0])
        np.testing.assert_allclose(optical_axis_in_j5, [0.0, 0.0, -1.0], atol=1e-5)
        # Wrist link origin is at z=-0.1448m, distance is only 0.027m (< 0.05m near clip), occluded by wrist
        dist_to_wrist = -0.144789 - l_xyz[2]
        self.assertLess(abs(dist_to_wrist), 0.05, "Camera distance to wrist link is within near clip range")

    def test_default_wrist_camera_mount_uses_original_hardware_calibration(self):
        """The default robot description must match the original Haier wrist-camera extrinsics.

        An alternate, unoccluded simulation mount remains available for rendering
        experiments, but must be explicitly requested: dashboard camera streams
        are intended to represent the physical robot by default.
        """
        xml = xacro.process_file(
            str(PKG / 'urdf/s01.urdf.xacro'), mappings={'backend': 'fortress'}
        ).toxml()
        root = ET.fromstring(xml)
        expected = {
            'left_arm_camer_joint': (
                'left_arm_J5_Link',
                '-0.00102475374266615 -0.0389180625024062 -0.117665080554566',
                '0 1.5707963267949 0',
            ),
            'right_arm_camer_joint': (
                'right_arm_J5_link',
                '0.00244145253897621 0.0368885606896082 -0.113383437494276',
                '0 1.5707963267949 0',
            ),
        }
        for joint_name, (parent, xyz, rpy) in expected.items():
            joint = root.find(f".//joint[@name='{joint_name}']")
            self.assertIsNotNone(joint)
            self.assertEqual(joint.find('parent').get('link'), parent)
            origin = joint.find('origin')
            self.assertEqual(origin.get('xyz'), xyz)
            self.assertEqual(origin.get('rpy'), rpy)

    def test_default_wrist_camera_links_do_not_render_unvalidated_housings(self):
        """Sensor frames stay real, but invalid wrist-camera CAD must not pollute Gazebo visuals.

        The original camera shell is visibly oversized/misaligned in the S01
        simulation.  It must be opt-in so the default model contains only the
        validated arm and five-finger geometry while camera topics retain their
        physical TF calibration.
        """
        xml = xacro.process_file(
            str(PKG / 'urdf/s01.urdf.xacro'), mappings={'backend': 'fortress'}
        ).toxml()
        root = ET.fromstring(xml)
        for link_name in ('left_arm_camer_Link', 'right_arm_camer_Link'):
            link = root.find(f".//link[@name='{link_name}']")
            self.assertIsNotNone(link)
            self.assertIsNone(link.find('visual'))
            self.assertIsNone(link.find('collision'))

    def test_wrist_camera_optical_tf_synchronization(self):
        """Gazebo camera link frame (+X forward) and ROS optical link frame (+Z forward) must be identical."""
        xml = xacro.process_file(str(PKG / 'urdf/s01.urdf.xacro'),
                                 mappings={'backend': 'fortress', 'sim_wrist_camera_mount': 'true'}).toxml()
        root = ET.fromstring(xml)

        for side in ('left', 'right'):
            cam_link = f"{side}_arm_camer_Link"
            opt_joint = root.find(f".//joint[@name='{cam_link}_optical_joint']")
            self.assertIsNotNone(opt_joint)
            rpy = [float(v) for v in opt_joint.find('origin').attrib['rpy'].split()]
            R_cam_to_opt = rpy_to_rot_matrix(*rpy)

            # Gazebo optical axis is +X of cam_link
            gazebo_dir = np.array([1.0, 0.0, 0.0])
            # ROS optical axis is +Z of optical link rotated into cam_link
            ros_dir = R_cam_to_opt @ np.array([0.0, 0.0, 1.0])
            diff = np.linalg.norm(gazebo_dir - ros_dir)
            self.assertLess(diff, 1e-6, f"{side} wrist camera optical TF desynchronized")



class BuildContextPurityTests(unittest.TestCase):
    """Verify Docker build context scripts and assets portability."""

    def test_rohand_symlink_resolves_and_source_intact(self):
        rohand_src = PKG.parent / 'rohand_lites_urdf_ros2'
        self.assertTrue(rohand_src.is_dir())
        self.assertTrue((rohand_src / 'package.xml').is_file())
        self.assertTrue((rohand_src / 'urdf').is_dir())

    def test_build_context_script_exists_and_executable(self):
        script = PKG / 'docker/build_context.sh'
        self.assertTrue(script.is_file())
        self.assertTrue(script.stat().st_mode & 0o111 != 0)

    def test_run_sh_uses_materialized_context_not_workspace(self):
        """run.sh must invoke build_context.sh and never build directly from workspace root."""
        run_sh = (PKG / 'scripts/run.sh').read_text()
        self.assertIn('build_context.sh', run_sh)
        # Dedicated docker_context path
        self.assertIn('${workspace}/build/docker_context', run_sh)
        # Direct docker build with workspace root context must be eliminated
        self.assertNotIn('docker build -f "$workspace/src/s01_sim/docker/Dockerfile"', run_sh)
        self.assertNotIn('"$workspace"', [line for line in run_sh.splitlines() if 'docker build' in line])
        # Unified image tag
        self.assertIn('s01-sim:humble', run_sh)

    def test_build_context_safety_guardrails(self):
        """build_context.sh must reject empty, root, workspace root, ws/build root, and arbitrary temp/build subdirs with exit code 1."""
        import subprocess
        import tempfile
        script = PKG / 'docker/build_context.sh'
        ws = PKG.parent.parent
        system_temp = tempfile.gettempdir()
        forbidden_targets = (
            '',
            '/',
            '/Users',
            '/tmp',
            '/private/tmp',
            '/tmp/foo',
            '/private/tmp/foo',
            '/tmp/s01_docker_context_test',
            '/tmp/s01_ctx_123',
            '/private/tmp/s01_docker_context_test',
            '--temp',
            'temp',
            'mktemp',
            str(Path(system_temp) / 'foo'),
            str(Path(system_temp) / 'arbitrary_temp_dir'),
            str(Path(system_temp) / 's01_docker_context_probe'),
            str(Path(system_temp) / 's01_sim_ctx'),
            str(ws),
            str(ws) + '/',
            str(ws / 'src'),
            str(ws / 'config'),
            str(ws / 'install'),
            str(ws / 'log'),
            str(ws / 'build'),
            str(ws / 'build') + '/',
            str(ws / 'build/arbitrary_subdir'),
            str(ws / 'build/test_dummy'),
        )
        for bad_target in forbidden_targets:
            res = subprocess.run([str(script), bad_target], capture_output=True, text=True)
            self.assertEqual(res.returncode, 1, f"Expected rejection (exit 1) for target '{bad_target}', got {res.returncode}. stderr: {res.stderr}")
            self.assertIn('ERROR', res.stderr)

    def test_build_context_sentinel_preservation_on_forbidden_paths(self):
        """Regression test: passing forbidden paths in ws/build or /tmp must exit 1 before any rm, preserving sentinel files."""
        import subprocess
        import tempfile
        script = PKG / 'docker/build_context.sh'
        ws = PKG.parent.parent
        build_dir = ws / 'build'
        build_dir.mkdir(parents=True, exist_ok=True)
        ws_sentinel = build_dir / 'sentinel_canary_round5_ws.txt'
        canary_content_ws = "CANARY_TOKEN_SAFEGUARD_WS_DO_NOT_DELETE_20260905\n"
        ws_sentinel.write_text(canary_content_ws)

        # Create an arbitrary temporary directory with a sentinel file
        # to prove build_context.sh never touches/deletes arbitrary temp dirs
        temp_probe_dir = Path(tempfile.gettempdir()) / 's01_forbidden_temp_probe'
        temp_probe_dir.mkdir(parents=True, exist_ok=True)
        temp_sentinel = temp_probe_dir / 'sentinel_canary_round5_temp.txt'
        canary_content_temp = "CANARY_TOKEN_SAFEGUARD_TEMP_DO_NOT_DELETE_20260905\n"
        temp_sentinel.write_text(canary_content_temp)

        # Pre-create a temporary directory with s01_ prefix and sentinel file
        # to prove that even with s01 prefix, caller-supplied temp dirs are rejected and sentinels preserved
        s01_temp_dir = Path(tempfile.gettempdir()) / 's01_docker_context_sentinel_probe'
        s01_temp_dir.mkdir(parents=True, exist_ok=True)
        s01_sentinel = s01_temp_dir / 'sentinel_canary_round5_s01.txt'
        canary_content_s01 = "CANARY_TOKEN_SAFEGUARD_S01_TEMP_DO_NOT_DELETE_20260905\n"
        s01_sentinel.write_text(canary_content_s01)

        try:
            forbidden_probes = (
                str(ws / 'build'),
                str(ws / 'build') + '/',
                str(ws),
                str(ws / 'build/arbitrary_subdir'),
                '/',
                '/tmp/foo',
                '/private/tmp/foo',
                '/tmp/s01_docker_context_canary',
                str(Path(tempfile.gettempdir()) / 'foo'),
                str(temp_probe_dir),
                str(s01_temp_dir),
                '--temp',
            )
            for probe in forbidden_probes:
                res = subprocess.run([str(script), probe], capture_output=True, text=True)
                self.assertEqual(res.returncode, 1, f"Probe '{probe}' did not exit 1 before rm")
                self.assertIn('ERROR', res.stderr)
                # Ensure sentinel file inside ws/build was NOT deleted or truncated
                self.assertTrue(ws_sentinel.exists(), f"Workspace sentinel file was deleted when testing probe '{probe}'!")
                self.assertEqual(ws_sentinel.read_text(), canary_content_ws, f"Workspace sentinel content altered on probe '{probe}'!")
                # Ensure sentinel file inside temp probe was NOT deleted or truncated
                self.assertTrue(temp_sentinel.exists(), f"Temp sentinel file was deleted when testing probe '{probe}'!")
                self.assertEqual(temp_sentinel.read_text(), canary_content_temp, f"Temp sentinel content altered on probe '{probe}'!")
                # Ensure sentinel file inside s01_ temp dir was NOT deleted or truncated
                self.assertTrue(s01_sentinel.exists(), f"s01 Temp sentinel file was deleted when testing probe '{probe}'!")
                self.assertEqual(s01_sentinel.read_text(), canary_content_s01, f"s01 Temp sentinel content altered on probe '{probe}'!")
        finally:
            if ws_sentinel.exists():
                ws_sentinel.unlink()
            if temp_sentinel.exists():
                temp_sentinel.unlink()
            if temp_probe_dir.exists():
                temp_probe_dir.rmdir()
            if s01_sentinel.exists():
                s01_sentinel.unlink()
            if s01_temp_dir.exists():
                s01_temp_dir.rmdir()

    def test_build_context_rejects_precreated_temp_targets_and_preserves_sentinels(self):
        """A caller can pre-create /tmp/s01_docker_context_X; build_context.sh must reject it with exit 1 before rm and preserve sentinels."""
        import subprocess
        import tempfile
        import shutil
        script = PKG / 'docker/build_context.sh'
        system_temp = tempfile.gettempdir()
        precreated_temp = Path(tempfile.mkdtemp(prefix='s01_docker_context_', dir=system_temp))
        canary = precreated_temp / 'precreated_victim_payload.txt'
        canary_content = "VICTIM_PAYLOAD_CANARY_DO_NOT_DELETE_20260905\n"
        canary.write_text(canary_content)

        try:
            res = subprocess.run([str(script), str(precreated_temp)], capture_output=True, text=True)
            self.assertEqual(res.returncode, 1, f"Precreated temp '{precreated_temp}' must be rejected with exit 1, got {res.returncode}. stderr: {res.stderr}")
            self.assertIn('ERROR', res.stderr)
            # Sentinel file must still exist and be identical
            self.assertTrue(canary.exists(), "Victim payload in precreated temp dir was deleted!")
            self.assertEqual(canary.read_text(), canary_content)
            # Precreated directory itself must still exist
            self.assertTrue(precreated_temp.is_dir())
            # Must NOT stage Dockerfile inside precreated directory
            self.assertFalse((precreated_temp / 'Dockerfile').exists())
        finally:
            if precreated_temp.exists():
                shutil.rmtree(precreated_temp)

    def test_build_context_rejects_temp_flags(self):
        """build_context.sh must reject --temp, temp, and mktemp with exit 1 before any rm."""
        import subprocess
        script = PKG / 'docker/build_context.sh'
        for flag in ('--temp', 'temp', 'mktemp'):
            res = subprocess.run([str(script), flag], capture_output=True, text=True)
            self.assertEqual(res.returncode, 1, f"Flag '{flag}' must be rejected with exit 1, got {res.returncode}. stderr: {res.stderr}")
            self.assertIn('ERROR', res.stderr)

    def test_build_context_refuses_busy_context_without_cleanup(self):
        """The fixed context must be locked before cleanup so a second invocation cannot race it."""
        import subprocess
        script = PKG / 'docker/build_context.sh'
        ws = PKG.parent.parent
        lock_dir = ws / 'build/.s01_docker_context.lock'
        context_sentinel = ws / 'build/docker_context/race_canary.txt'
        lock_dir.parent.mkdir(parents=True, exist_ok=True)
        context_sentinel.parent.mkdir(parents=True, exist_ok=True)
        context_sentinel.write_text('CONTEXT_MUST_NOT_BE_CLEANED_WHILE_BUSY\n')
        try:
            lock_dir.mkdir()
            res = subprocess.run([str(script)], capture_output=True, text=True)
            self.assertEqual(res.returncode, 3, res.stderr)
            self.assertIn('already running', res.stderr)
            self.assertTrue(context_sentinel.exists())
            self.assertEqual(context_sentinel.read_text(), 'CONTEXT_MUST_NOT_BE_CLEANED_WHILE_BUSY\n')
        finally:
            if lock_dir.exists():
                lock_dir.rmdir()
            if context_sentinel.exists():
                context_sentinel.unlink()

    def test_build_context_rejects_symlink_alias_and_uses_portable_fail_closed_audit(self):
        """Only the lexical dedicated path is accepted; link aliases and GNU-only repair commands are forbidden."""
        import os
        import subprocess
        script = PKG / 'docker/build_context.sh'
        ws = PKG.parent.parent
        alias = ws / 'build/docker_context_alias'
        target = ws / 'build/docker_context'
        alias.parent.mkdir(parents=True, exist_ok=True)
        if alias.exists() or alias.is_symlink():
            alias.unlink()
        os.symlink(target, alias)
        try:
            res = subprocess.run([str(script), str(alias)], capture_output=True, text=True)
            self.assertEqual(res.returncode, 1, res.stderr)
            self.assertIn('ONLY the exact path', res.stderr)
        finally:
            alias.unlink(missing_ok=True)
        source = script.read_text()
        self.assertNotIn('readlink -f', source)
        self.assertNotIn('--remove-destination', source)
        self.assertIn('still contains a symbolic link', source)

    def test_build_context_dedicated_workspace_target_and_purity(self):
        """build_context.sh accepts only the exact WS_DIR/build/docker_context or no argument, materializing rohand without symlinks."""
        import subprocess
        script = PKG / 'docker/build_context.sh'
        ws = PKG.parent.parent
        dedicated_target = ws / 'build/docker_context'

        # Test both no arguments (default) and explicit dedicated path
        for invocation in ([], [str(dedicated_target)]):
            res = subprocess.run([str(script)] + invocation, capture_output=True, text=True)
            # Exit code should be 0 (if docker daemon running) or 2 (if daemon unavailable/blocked), NEVER 1
            self.assertIn(res.returncode, (0, 2), f"Staging dedicated context failed with exit code {res.returncode}: {res.stderr}")
            self.assertTrue(dedicated_target.is_dir())
            self.assertTrue((dedicated_target / 'Dockerfile').is_file())
            rohand_pkg = dedicated_target / 'src/rohand_lites_urdf_ros2'
            self.assertTrue(rohand_pkg.is_dir())
            self.assertFalse(rohand_pkg.is_symlink(), "rohand in build context must be materialized, not a symlink")
            self.assertTrue((rohand_pkg / 'package.xml').is_file())
            self.assertTrue((dedicated_target / 'src/haier_robot_urdf/package.xml').is_file())
            self.assertTrue((dedicated_target / 'src/aid_robot_msgs/package.xml').is_file())
            self.assertTrue((dedicated_target / 'src/s01_sim/package.xml').is_file())

class DashboardTelemetryAndServerTests(unittest.TestCase):
    """Tests for dashboard telemetry store, HTTP server, placeholder generator, and launch parameters.
    
    Strictly avoids ROS 2 imports so tests run reliably in offline environments without Humble.
    """

    def test_initial_telemetry_state_unavailable_and_no_invented_data(self):
        """All topics must start in 'unavailable' status with zero invented sensor data."""
        store = dashboard.TelemetryStore(stale_timeout_s=3.0)
        data = store.get_telemetry_dict()

        self.assertIn("system", data)
        self.assertIn("cameras", data)
        self.assertIn("sensors", data)
        self.assertIn("nav2", data)

        # All 6 confirmed simulation cameras must be unavailable initially
        expected_cameras = (
            "head", "wrist",
            "depth_down_rgb", "depth_down_depth",
            "depth_up_rgb", "depth_up_depth",
            "rear"
        )
        for cam_key in expected_cameras:
            self.assertIn(cam_key, data["cameras"])
            cam = data["cameras"][cam_key]
            self.assertEqual(cam["status"], "unavailable", f"Camera {cam_key} must be unavailable initially")
            self.assertFalse(cam["received"])
            self.assertIsNone(cam["age_seconds"])
            self.assertIsNone(cam["width"])
            self.assertIsNone(cam["height"])
            self.assertNotIn("image_bytes", cam, "Raw image bytes must not leak into telemetry JSON")

        # Explicitly verify no non-configured or fake camera is claimed or fabricated
        self.assertNotIn("docking", data["cameras"])
        self.assertNotIn("fake_camera", data["cameras"])

        # Sensors must be unavailable initially with None readings
        for sensor_key in ("scan", "depth_down_points", "depth_up_points", "ultrasonic", "odom"):
            s = data["sensors"][sensor_key]
            self.assertEqual(s["status"], "unavailable", f"Sensor {sensor_key} must be unavailable initially")
            self.assertFalse(s["received"])
            self.assertIsNone(s["age_seconds"])

        # Check Nav2 initial status
        self.assertEqual(data["nav2"]["status"], "unavailable")
        self.assertFalse(data["nav2"]["active"])
        self.assertEqual(data["nav2"]["navigation_state"], "INACTIVE")

    def test_telemetry_scan_update(self):
        """Updates from LaserScan correctly calculate valid beam counts and closest/farthest range."""
        store = dashboard.TelemetryStore(stale_timeout_s=3.0)
        # Ranges: 0.05 (too close), 0.5 (valid), 2.3 (valid), nan (invalid), inf (invalid), 1.2 (valid), 15.0 (too far)
        ranges = [0.05, 0.5, 2.3, float('nan'), float('inf'), 1.2, 15.0]
        store.update_scan(
            angle_min=-1.57, angle_max=1.57, angle_inc=0.01,
            range_min=0.1, range_max=10.0, ranges=ranges,
            frame_id="laser_link"
        )
        scan = store.get_telemetry_dict()["sensors"]["scan"]
        self.assertTrue(scan["received"])
        self.assertEqual(scan["status"], "ok")
        self.assertEqual(scan["ranges_count"], 7)
        self.assertEqual(scan["valid_count"], 3)  # 0.5, 2.3, 1.2
        self.assertAlmostEqual(scan["closest_range"], 0.5)
        self.assertAlmostEqual(scan["farthest_range"], 2.3)
        self.assertEqual(scan["frame_id"], "laser_link")

    def test_telemetry_depth_points_update(self):
        """PointCloud2 metadata updates down and up depth point summaries using both update_points and update_depth_points."""
        store = dashboard.TelemetryStore(stale_timeout_s=3.0)
        # 1. Test update_points with 'down' and 'up'
        store.update_points("down", width=640, height=360, point_step=32, row_step=20480,
                            is_dense=False, data_bytes=7372800, frame_id="depth_camera_optical")
        store.update_points("up", width=320, height=180, point_step=16, row_step=5120,
                            is_dense=True, data_bytes=921600, frame_id="depth_camera_2_optical")

        data = store.get_telemetry_dict()
        dd = data["sensors"]["depth_down_points"]
        du = data["sensors"]["depth_up_points"]

        self.assertEqual(dd["points_count"], 640 * 360)
        self.assertEqual(dd["status"], "ok")
        self.assertEqual(dd["frame_id"], "depth_camera_optical")
        self.assertEqual(du["points_count"], 320 * 180)
        self.assertEqual(du["status"], "ok")
        self.assertEqual(du["frame_id"], "depth_camera_2_optical")

        # 2. Test canonical update_depth_points with 'depth_down' and 'depth_up'
        store.update_depth_points("depth_down", width=1280, height=720, point_step=32, row_step=40960,
                                  is_dense=False, data_bytes=29491200, frame_id="depth_camera_optical")
        store.update_depth_points("depth_up", width=640, height=360, point_step=16, row_step=10240,
                                  is_dense=True, data_bytes=3686400, frame_id="depth_camera_2_optical")

        data2 = store.get_telemetry_dict()
        dd2 = data2["sensors"]["depth_down_points"]
        du2 = data2["sensors"]["depth_up_points"]
        self.assertEqual(dd2["points_count"], 1280 * 720)
        self.assertEqual(dd2["data_bytes"], 29491200)
        self.assertEqual(dd2["status"], "ok")
        self.assertEqual(du2["points_count"], 640 * 360)
        self.assertEqual(du2["data_bytes"], 3686400)
        self.assertEqual(du2["status"], "ok")

    def test_dashboard_depth_points_callbacks_and_telemetry_store_interface(self):
        """Regression test: BrowserDashboardNode _on_depth_down and _on_depth_up callbacks must invoke update_depth_points without AttributeError."""
        node = dashboard.BrowserDashboardNode(start_server=False)
        self.addCleanup(_destroy_node_safely, node)
        self.assertTrue(hasattr(node.telemetry_store, "update_depth_points"),
                        "TelemetryStore must expose update_depth_points method")
        self.assertTrue(hasattr(node.telemetry_store, "update_points"),
                        "TelemetryStore must expose update_points method")

        class MockHeader:
            def __init__(self, frame_id: str):
                self.frame_id = frame_id

        class MockPointCloud2:
            def __init__(self, width: int, height: int, point_step: int, row_step: int,
                         is_dense: bool, data_len: int, frame_id: str):
                self.width = width
                self.height = height
                self.point_step = point_step
                self.row_step = row_step
                self.is_dense = is_dense
                self.data = b"\x00" * data_len
                self.header = MockHeader(frame_id)

        msg_down = MockPointCloud2(
            width=640, height=360, point_step=32, row_step=20480,
            is_dense=False, data_len=640 * 360 * 32, frame_id="depth_camera_optical"
        )
        msg_up = MockPointCloud2(
            width=320, height=180, point_step=16, row_step=5120,
            is_dense=True, data_len=320 * 180 * 16, frame_id="depth_camera_2_optical"
        )

        # Neither callback should throw AttributeError: 'TelemetryStore' object has no attribute 'update_depth_points'
        node._on_depth_down(msg_down)
        node._on_depth_up(msg_up)

        telemetry = node.telemetry_store.get_telemetry_dict()
        dd = telemetry["sensors"]["depth_down_points"]
        du = telemetry["sensors"]["depth_up_points"]

        self.assertTrue(dd["received"])
        self.assertEqual(dd["points_count"], 640 * 360)
        self.assertEqual(dd["status"], "ok")
        self.assertEqual(dd["frame_id"], "depth_camera_optical")

        self.assertTrue(du["received"])
        self.assertEqual(du["points_count"], 320 * 180)
        self.assertEqual(du["status"], "ok")
        self.assertEqual(du["frame_id"], "depth_camera_2_optical")

    def test_telemetry_ultrasonic_and_odom_update(self):
        """Ultrasonic ranges filter invalid distances and odometry computes 2D planar yaw."""
        store = dashboard.TelemetryStore(stale_timeout_s=3.0)
        # Valid ultrasonic
        store.update_ultrasonic(current_range=0.42, min_range=0.04, max_range=2.0, field_of_view=0.52)
        us = store.get_telemetry_dict()["sensors"]["ultrasonic"]
        self.assertTrue(us["valid"])
        self.assertAlmostEqual(us["range"], 0.42)
        self.assertEqual(us["status"], "ok")

        # Invalid ultrasonic (out of bounds)
        store.update_ultrasonic(current_range=float('inf'), min_range=0.04, max_range=2.0, field_of_view=0.52)
        us_inf = store.get_telemetry_dict()["sensors"]["ultrasonic"]
        self.assertFalse(us_inf["valid"])
        self.assertIsNone(us_inf["range"])

        # Odometry: facing 90 deg (yaw = pi/2 rad)
        # qz = sin(pi/4) = ~0.7071068, qw = cos(pi/4) = ~0.7071068
        store.update_odom(
            x=1.5, y=-3.2, z=0.0,
            qx=0.0, qy=0.0, qz=0.7071068, qw=0.7071068,
            vx=0.25, vy=0.0, wz=0.05,
            frame_id="odom", child_frame_id="base_footprint"
        )
        od = store.get_telemetry_dict()["sensors"]["odom"]
        self.assertEqual(od["status"], "ok")
        self.assertAlmostEqual(od["pose"]["x"], 1.5)
        self.assertAlmostEqual(od["pose"]["y"], -3.2)
        self.assertAlmostEqual(od["pose"]["yaw_deg"], 90.0, places=1)
        self.assertAlmostEqual(od["twist"]["linear_x"], 0.25)
        self.assertAlmostEqual(od["twist"]["angular_z"], 0.05)

    def test_telemetry_nav2_status_update(self):
        """Action status codes correctly map to NAVIGATING or IDLE navigation states."""
        store = dashboard.TelemetryStore(stale_timeout_s=3.0)
        # Status code 2 = STATUS_EXECUTING
        store.update_nav2_status([2])
        nav = store.get_telemetry_dict()["nav2"]
        self.assertTrue(nav["active"])
        self.assertEqual(nav["navigation_state"], "NAVIGATING")
        self.assertEqual(nav["goal_status"], "EXECUTING")

        # Status code 4 = STATUS_SUCCEEDED
        store.update_nav2_status([4])
        nav_done = store.get_telemetry_dict()["nav2"]
        self.assertFalse(nav_done["active"])
        self.assertEqual(nav_done["navigation_state"], "IDLE")
        self.assertEqual(nav_done["goal_status"], "SUCCEEDED")

    def test_nav2_lifecycle_aggregation_unavailable_stale_and_truthfulness(self):
        """Nav2 lifecycle health is truthfully tracked separately from goal execution."""
        store = dashboard.TelemetryStore(stale_timeout_s=2.0)

        # 1. Initial state: unavailable, INACTIVE, UNKNOWN goal execution
        nav = store.get_telemetry_dict()["nav2"]
        self.assertEqual(nav["status"], "unavailable")
        self.assertEqual(nav["lifecycle_status"], "unavailable")
        self.assertFalse(nav["lifecycle_active"])
        self.assertEqual(nav["navigation_state"], "INACTIVE")
        self.assertEqual(nav["goal_execution_state"], "UNKNOWN")

        # 2. Partial core node activation: stack configuring, not yet active
        store.update_nav2_lifecycle({
            "amcl": {"id": 3, "label": "active"},
            "planner_server": {"id": 3, "label": "active"},
            "controller_server": {"id": 2, "label": "inactive"},
            "bt_navigator": {"id": 1, "label": "unconfigured"},
        })
        nav_partial = store.get_telemetry_dict()["nav2"]
        self.assertFalse(nav_partial["lifecycle_active"])
        self.assertEqual(nav_partial["navigation_state"], "CONFIGURING")
        self.assertIn("2/4 Active", nav_partial["lifecycle_summary"])
        self.assertEqual(nav_partial["status"], "stale")

        # 3. Full core node activation (4/4 active): stack is IDLE and healthy without any action goal
        store.update_nav2_lifecycle({
            "amcl": {"id": 3, "label": "active"},
            "planner_server": {"id": 3, "label": "active"},
            "controller_server": {"id": 3, "label": "active"},
            "bt_navigator": {"id": 3, "label": "active"},
        })
        nav_active = store.get_telemetry_dict()["nav2"]
        self.assertEqual(nav_active["status"], "ok")
        self.assertEqual(nav_active["lifecycle_status"], "ok")
        self.assertTrue(nav_active["lifecycle_active"])
        self.assertEqual(nav_active["navigation_state"], "IDLE")
        self.assertEqual(nav_active["goal_execution_state"], "IDLE")
        self.assertIn("4/4 Active", nav_active["lifecycle_summary"])
        self.assertEqual(nav_active["lifecycle_nodes"]["amcl"]["id"], 3)
        self.assertEqual(nav_active["lifecycle_nodes"]["bt_navigator"]["label"], "active")

        # 4. Lifecycle staleness check when heartbeats stop (> 10s)
        old_stamp = time.time() - 15.0
        store.update_nav2_lifecycle({
            "amcl": {"id": 3, "label": "active"},
            "planner_server": {"id": 3, "label": "active"},
            "controller_server": {"id": 3, "label": "active"},
            "bt_navigator": {"id": 3, "label": "active"},
        }, stamp=old_stamp)
        nav_stale = store.get_telemetry_dict()["nav2"]
        self.assertEqual(nav_stale["lifecycle_status"], "stale")
        self.assertEqual(nav_stale["status"], "stale")

        # 5. Goal execution separation: never infer lifecycle health from action status
        store.update_nav2_lifecycle({
            "amcl": {"id": 3, "label": "active"},
            "planner_server": {"id": 3, "label": "active"},
            "controller_server": {"id": 3, "label": "active"},
            "bt_navigator": {"id": 3, "label": "active"},
        })
        store.update_nav2_status([2])  # STATUS_EXECUTING
        nav_navigating = store.get_telemetry_dict()["nav2"]
        self.assertEqual(nav_navigating["lifecycle_status"], "ok")
        self.assertEqual(nav_navigating["navigation_state"], "NAVIGATING")
        self.assertEqual(nav_navigating["goal_execution_state"], "EXECUTING")
        self.assertTrue(nav_navigating["goal_active"])

        store.update_nav2_status([4])  # STATUS_SUCCEEDED
        nav_done = store.get_telemetry_dict()["nav2"]
        self.assertEqual(nav_done["lifecycle_status"], "ok")
        self.assertEqual(nav_done["navigation_state"], "IDLE")
        self.assertEqual(nav_done["goal_execution_state"], "SUCCEEDED")
        self.assertFalse(nav_done["goal_active"])

    def test_one_stale_node_plus_three_fresh_cannot_produce_ok(self):
        """Proves that 1 stale node + 3 fresh active nodes cannot produce OK, exposes stale node name, and cannot be masked by fresh callbacks."""
        store = dashboard.TelemetryStore(stale_timeout_s=2.0)
        now = time.time()
        stale_time = now - 20.0  # > l_threshold (10.0s)

        # 1. Provide 4 nodes, but 'amcl' is stale (last_seen 20s ago) while others are fresh (last_seen now)
        store.update_nav2_lifecycle({
            "amcl": {"id": 3, "label": "active", "last_seen": stale_time},
            "planner_server": {"id": 3, "label": "active", "last_seen": now},
            "controller_server": {"id": 3, "label": "active", "last_seen": now},
            "bt_navigator": {"id": 3, "label": "active", "last_seen": now},
        })

        telemetry = store.get_telemetry_dict()["nav2"]
        # Aggregate lifecycle_active MUST be False
        self.assertFalse(telemetry["lifecycle_active"], "Aggregate lifecycle_active must be False when one node is stale")
        # Status MUST be stale, NEVER ok
        self.assertEqual(telemetry["lifecycle_status"], "stale")
        self.assertEqual(telemetry["status"], "stale")
        # Stale nodes list must explicitly expose 'amcl'
        self.assertIn("amcl", telemetry["stale_nodes"])
        self.assertNotIn("planner_server", telemetry["stale_nodes"])
        # Summary must reflect 3/4 Active and expose stale node name
        self.assertIn("3/4 Active", telemetry["lifecycle_summary"])
        self.assertIn("amcl", telemetry["lifecycle_summary"])
        # Per-node dictionary must contain last_seen and age_seconds
        self.assertGreaterEqual(telemetry["lifecycle_nodes"]["amcl"]["age_seconds"], 19.0)
        self.assertLessEqual(telemetry["lifecycle_nodes"]["planner_server"]["age_seconds"], 2.0)

        # 2. Continuous heartbeats from the 3 fresh nodes must NOT mask the stale node
        for _ in range(5):
            refreshed_now = time.time()
            store.update_nav2_lifecycle({
                "planner_server": {"id": 3, "label": "active", "last_seen": refreshed_now},
                "controller_server": {"id": 3, "label": "active", "last_seen": refreshed_now},
                "bt_navigator": {"id": 3, "label": "active", "last_seen": refreshed_now},
            }, stamp=refreshed_now)

            loop_telemetry = store.get_telemetry_dict()["nav2"]
            self.assertFalse(loop_telemetry["lifecycle_active"], "Fresh node updates must not falsely report healthy lifecycle")
            self.assertEqual(loop_telemetry["lifecycle_status"], "stale")
            self.assertEqual(loop_telemetry["status"], "stale")
            self.assertIn("amcl", loop_telemetry["stale_nodes"])

        # 3. Once 'amcl' recovers with a fresh response, aggregate transitions to OK
        recovered_now = time.time()
        store.update_nav2_lifecycle({
            "amcl": {"id": 3, "label": "active", "last_seen": recovered_now},
        }, stamp=recovered_now)

        ok_telemetry = store.get_telemetry_dict()["nav2"]
        self.assertTrue(ok_telemetry["lifecycle_active"])
        self.assertEqual(ok_telemetry["lifecycle_status"], "ok")
        self.assertEqual(ok_telemetry["status"], "ok")
        self.assertEqual(ok_telemetry["stale_nodes"], [])
        self.assertIn("4/4 Active", ok_telemetry["lifecycle_summary"])

    def test_pending_get_state_futures_not_duplicated_and_cleared_on_done(self):
        """Proves that pending GetState calls are not duplicated while unfinished, and cleared in done callback including on exceptions."""
        class MockClient:
            def __init__(self):
                self.call_count = 0
                self.futures = []

            def service_is_ready(self):
                return True

            def call_async(self, req):
                self.call_count += 1
                fut = MockFuture()
                self.futures.append(fut)
                return fut

        class MockFuture:
            def __init__(self):
                self._done = False
                self._callbacks = []
                self._result = None
                self._exception = None
                self.cancelled = False
                self.cancel_call_count = 0

            def done(self):
                return self._done

            def cancel(self):
                self.cancel_call_count += 1
                self.cancelled = True
                self._done = True
                return True

            def result(self):
                if self._exception is not None:
                    raise self._exception
                return self._result

            def add_done_callback(self, cb):
                self._callbacks.append(cb)

            def resolve(self, result):
                self._result = result
                self._done = True
                for cb in list(self._callbacks):
                    cb(self)

            def reject(self, exc):
                self._exception = exc
                self._done = True
                for cb in list(self._callbacks):
                    cb(self)

        class MockState:
            def __init__(self, cid, label):
                self.id = cid
                self.label = label

        class MockResponse:
            def __init__(self, cid, label):
                self.current_state = MockState(cid, label)

        node = dashboard.BrowserDashboardNode(start_server=False)
        mock_client = MockClient()
        node.lifecycle_clients = {"amcl": mock_client}

        orig_has_msgs = dashboard.HAS_LIFECYCLE_MSGS
        orig_get_state = dashboard.GetState
        try:
            dashboard.HAS_LIFECYCLE_MSGS = True
            class DummyGetState:
                class Request:
                    pass
            dashboard.GetState = DummyGetState

            # 1. First poll issues a request
            node._poll_nav2_lifecycle()
            self.assertEqual(mock_client.call_count, 1)
            self.assertIn("amcl", node.pending_futures)
            fut1 = node.pending_futures["amcl"]
            self.assertFalse(fut1.done())

            # 2. Second poll while fut1 is unfinished must NOT issue a duplicate call
            node._poll_nav2_lifecycle()
            self.assertEqual(mock_client.call_count, 1, "Pending call must not be duplicated")
            self.assertIs(node.pending_futures["amcl"], fut1)

            # 3. Resolve fut1 -> done callback must clear pending_futures['amcl']
            fut1.resolve(MockResponse(3, "active"))
            self.assertNotIn("amcl", node.pending_futures, "Pending future must be cleared on completion")
            self.assertEqual(node.lifecycle_states["amcl"]["id"], 3)
            self.assertIsNotNone(node.lifecycle_states["amcl"]["last_seen"])

            # 4. Third poll can now issue a new request since prior future is cleared
            node._poll_nav2_lifecycle()
            self.assertEqual(mock_client.call_count, 2)
            self.assertIn("amcl", node.pending_futures)
            fut2 = node.pending_futures["amcl"]
            self.assertFalse(fut2.done())

            # 5. Rejecting fut2 with an exception must STILL clear pending_futures['amcl']
            fut2.reject(RuntimeError("Service timeout or ROS transport exception"))
            self.assertNotIn("amcl", node.pending_futures, "Pending future must be cleared even on exceptions")
        finally:
            dashboard.HAS_LIFECYCLE_MSGS = orig_has_msgs
            dashboard.GetState = orig_get_state
            node.destroy_node()

    def test_transition_subscription_references_retained(self):
        """Proves that lifecycle transition subscription objects are retained in a list so rclpy does not GC them."""
        node = dashboard.BrowserDashboardNode(start_server=False)
        try:
            self.assertTrue(hasattr(node, "transition_subscriptions"), "Node must define transition_subscriptions list")
            self.assertIsInstance(node.transition_subscriptions, list)

            # In a real ROS 2 runtime the constructor already registers several lifecycle
            # transition subscriptions; in the offline/no-ROS fallback the list starts empty.
            initial_count = len(node.transition_subscriptions)

            # Add dummy subscriptions to simulate create_subscription return values
            sub1 = object()
            sub2 = object()
            node.transition_subscriptions.append(sub1)
            node.transition_subscriptions.append(sub2)

            # References are retained
            self.assertEqual(len(node.transition_subscriptions), initial_count + 2)
            self.assertIn(sub1, node.transition_subscriptions)
            self.assertIn(sub2, node.transition_subscriptions)

            # destroy_node clears them
            node.destroy_node()
            self.assertEqual(len(node.transition_subscriptions), 0)
        finally:
            if hasattr(node, "server") and node.server:
                node.server.stop()

    def test_unfinished_futures_cancelled_on_destroy_node(self):
        """Proves that unfinished pending GetState futures are cancelled during destroy_node before destroying clients, and completed futures are not cancelled."""
        order_of_events = []

        class MockFutureWithTracking:
            def __init__(self, name, is_done=False, raise_on_cancel=False):
                self.name = name
                self._done = is_done
                self.cancelled = False
                self.cancel_call_count = 0
                self.raise_on_cancel = raise_on_cancel

            def done(self):
                return self._done

            def cancel(self):
                self.cancel_call_count += 1
                if self.raise_on_cancel:
                    raise RuntimeError(f"Simulated cancellation failure for {self.name}")
                self.cancelled = True
                self._done = True
                order_of_events.append(f"cancel_{self.name}")
                return True

        class MockClientWithTracking:
            def __init__(self, name):
                self.name = name
                self.destroyed = False

        node = dashboard.BrowserDashboardNode(start_server=False)
        try:
            # Track client destruction order. Our mock clients carry `.name`; the real
            # rclpy clients created during __init__ do not, so they must be delegated back
            # to the original destroy_client for super().destroy_node() to tear them down.
            original_destroy_client = node.destroy_client

            def mock_destroy_client(client):
                if getattr(client, "name", None) is not None:
                    client.destroyed = True
                    order_of_events.append(f"destroy_{client.name}")
                else:
                    original_destroy_client(client)

            node.destroy_client = mock_destroy_client

            client_amcl = MockClientWithTracking("amcl")
            client_planner = MockClientWithTracking("planner_server")
            client_controller = MockClientWithTracking("controller_server")
            node.lifecycle_clients = {
                "amcl": client_amcl,
                "planner_server": client_planner,
                "controller_server": client_controller,
            }

            fut_unfinished = MockFutureWithTracking("amcl", is_done=False)
            fut_finished = MockFutureWithTracking("planner_server", is_done=True)
            fut_raising = MockFutureWithTracking("controller_server", is_done=False, raise_on_cancel=True)

            node.pending_futures = {
                "amcl": fut_unfinished,
                "planner_server": fut_finished,
                "controller_server": fut_raising,
            }

            # Call destroy_node
            node.destroy_node()

            # 1. Unfinished future MUST be cancelled
            self.assertTrue(fut_unfinished.cancelled, "Unfinished future must be cancelled during destroy_node")
            self.assertEqual(fut_unfinished.cancel_call_count, 1)

            # 2. Already finished future MUST NOT have cancel called
            self.assertFalse(fut_finished.cancelled, "Finished future must not be cancelled")
            self.assertEqual(fut_finished.cancel_call_count, 0)

            # 3. Future raising on cancel has cancel called once, and exception is caught cleanly
            self.assertEqual(fut_raising.cancel_call_count, 1)

            # 4. pending_futures dictionary must be cleared
            self.assertEqual(len(node.pending_futures), 0, "pending_futures must be cleared after destroy_node")

            # 5. Cancellation must occur BEFORE destroying clients
            self.assertIn("cancel_amcl", order_of_events)
            self.assertIn("destroy_amcl", order_of_events)
            cancel_idx = order_of_events.index("cancel_amcl")
            destroy_idx = order_of_events.index("destroy_amcl")
            self.assertLess(cancel_idx, destroy_idx, "Unfinished futures must be cancelled before destroying lifecycle clients")
            self.assertTrue(client_amcl.destroyed)
            self.assertTrue(client_planner.destroyed)
            self.assertTrue(client_controller.destroyed)
        finally:
            if hasattr(node, "server") and node.server:
                node.server.stop()

    def test_camera_placeholder_and_staleness_handling(self):
        """Stale cameras transition to 'stale' status and serve SVG placeholder with age."""
        store = dashboard.TelemetryStore(stale_timeout_s=1.0)

        # Initially unavailable: returns placeholder SVG
        img_bytes, mime = store.get_camera_image_and_type("head")
        self.assertEqual(mime, "image/svg+xml")
        self.assertIn(b"HEAD CAMERA", img_bytes)
        self.assertIn(b"STATUS: UNAVAILABLE", img_bytes)

        # Fresh frame: returns image bytes
        mock_jpeg = b"\xff\xd8\xff\xe0\x00\x10JFIF\x00\x01\x01\x00\x00\x01\x00\x01\x00\x00\xff\xdb"
        now = time.time()
        store.update_camera("head", 640, 360, "rgb8", mock_jpeg, "image/jpeg", stamp=now)
        img_bytes, mime = store.get_camera_image_and_type("head")
        self.assertEqual(mime, "image/jpeg")
        self.assertEqual(img_bytes, mock_jpeg)
        self.assertEqual(store.get_telemetry_dict()["cameras"]["head"]["status"], "ok")

        # Stale frame: timestamp is 5 seconds old (threshold is 1.0s)
        old_time = now - 5.0
        store.update_camera("head", 640, 360, "rgb8", mock_jpeg, "image/jpeg", stamp=old_time)
        data = store.get_telemetry_dict()
        self.assertEqual(data["cameras"]["head"]["status"], "stale")
        self.assertGreaterEqual(data["cameras"]["head"]["age_seconds"], 5.0)

        # Image request during staleness returns SVG warning
        stale_img, stale_mime = store.get_camera_image_and_type("head")
        self.assertEqual(stale_mime, "image/svg+xml")
        self.assertIn(b"STATUS: STALE", stale_img)

        # RGB-D camera placeholders also return truthful status
        dd_bytes, dd_mime = store.get_camera_image_and_type("depth_down_depth")
        self.assertEqual(dd_mime, "image/svg+xml")
        self.assertIn(b"STATUS: UNAVAILABLE", dd_bytes)
        self.assertIn(b"CHASSIS DOWN DEPTH CAMERA", dd_bytes)

    def test_depth_image_grayscale_conversion_32fc1_and_16uc1(self):
        """Depth images in 32FC1 (meters) and 16UC1 (mm) convert to grayscale JPEG with black invalid pixels."""
        class MockImage:
            def __init__(self, width, height, encoding, data):
                self.width = width
                self.height = height
                self.encoding = encoding
                self.data = data

        w, h = 640, 360
        # 1. Test 32FC1 (meters) with valid, NaN, Inf, and negative values
        depth_m = np.linspace(0.2, 4.0, w * h, dtype=np.float32).reshape((h, w))
        depth_m[0:20, 0:20] = np.nan
        depth_m[20:40, 0:20] = np.inf
        depth_m[40:60, 0:20] = -1.0
        msg_32f = MockImage(w, h, "32FC1", depth_m.tobytes())

        jpeg_32f = dashboard.convert_depth_msg_to_grayscale_jpeg(msg_32f)
        self.assertIsNotNone(jpeg_32f)
        self.assertTrue(jpeg_32f.startswith(b"\xff\xd8"), "Output must be valid JPEG bytes")

        # 2. Test 16UC1 (millimeters)
        depth_mm = np.linspace(200, 3500, w * h, dtype=np.uint16).reshape((h, w))
        depth_mm[0:20, 0:20] = 0  # invalid distance
        msg_16u = MockImage(w, h, "16UC1", depth_mm.tobytes())

        jpeg_16u = dashboard.convert_depth_msg_to_grayscale_jpeg(msg_16u)
        self.assertIsNotNone(jpeg_16u)
        self.assertTrue(jpeg_16u.startswith(b"\xff\xd8"), "Output must be valid JPEG bytes")

        # 3. Invalid or truncated inputs return None
        bad_msg = MockImage(w, h, "32FC1", b"\x00" * 10)
        self.assertIsNone(dashboard.convert_depth_msg_to_grayscale_jpeg(bad_msg))
        self.assertIsNone(dashboard.convert_depth_msg_to_grayscale_jpeg(None))

    def test_robust_depth_colorized_and_invalid_pixel_separation(self):
        """Robust depth visualization uses per-frame dynamic percentiles and visibly separates invalid pixels."""
        import io
        from PIL import Image as PILImage

        class MockImage:
            def __init__(self, width, height, encoding, data):
                self.width = width
                self.height = height
                self.encoding = encoding
                self.data = data

        # 1. Percentile robustness check with outliers and extreme bounds
        depth_samples = np.array([0.117, 0.12, 0.35, 0.597, 100.0, -5.0])
        valid_mask = np.array([True, True, True, True, False, False])
        vmin, vmax = dashboard.compute_robust_depth_range(depth_samples, valid_mask)
        self.assertGreaterEqual(vmin, 0.11)
        self.assertLessEqual(vmin, 0.13)
        self.assertGreaterEqual(vmax, 0.58)
        self.assertLessEqual(vmax, 0.60)

        # 2. Colorized JPEG check with near depth (red), far depth (blue), and invalid block (black)
        w, h = 64, 36
        raw = np.linspace(0.12, 0.60, w * h, dtype=np.float32).reshape((h, w))
        raw[0:12, 0:12] = np.nan  # Contiguous 12x12 invalid block (exceeds 8x8 DCT block size)

        msg = MockImage(w, h, "32FC1", raw.tobytes())
        color_jpg = dashboard.convert_depth_msg_to_colorized_jpeg(msg)
        self.assertIsNotNone(color_jpg)
        self.assertTrue(color_jpg.startswith(b"\xff\xd8"), "Colorized depth must be valid JPEG")

        img_rgb = PILImage.open(io.BytesIO(color_jpg))
        arr_rgb = np.array(img_rgb)

        # Invalid block center [5, 5] must decode to black ([0, 0, 0] or near 0)
        np.testing.assert_array_less(arr_rgb[5, 5], 15, "Invalid depth returns must decode as black")

        # Valid near pixel [0, 20] must have strong Red channel and low Blue channel
        self.assertGreater(int(arr_rgb[0, 20][0]), 180, "Valid near depth must decode as vibrant red")
        self.assertLess(int(arr_rgb[0, 20][2]), 80, "Valid near depth must have low blue")

        # Valid far pixel [h-1, w-1] must have strong Blue channel and low Red channel
        self.assertGreater(int(arr_rgb[h - 1, w - 1][2]), 180, "Valid far depth must decode as vibrant blue")
        self.assertLess(int(arr_rgb[h - 1, w - 1][0]), 80, "Valid far depth must have low red")

        # 3. Inverted grayscale check: valid near depth is white (255), valid far is gray (>= 35), invalid is black (0)
        gray_jpg = dashboard.convert_depth_msg_to_grayscale_jpeg(msg, invert_near_bright=True)
        self.assertIsNotNone(gray_jpg)
        self.assertTrue(gray_jpg.startswith(b"\xff\xd8"), "Grayscale depth must be valid JPEG")

        img_gray = PILImage.open(io.BytesIO(gray_jpg))
        arr_gray = np.array(img_gray)

        self.assertLess(int(arr_gray[5, 5]), 15, "Invalid depth in grayscale must decode as black")
        self.assertGreater(int(arr_gray[0, 20]), 200, "Valid near depth must decode as bright white (>= 200), not black")
        self.assertGreaterEqual(int(arr_gray[h - 1, w - 1]), 35, "Valid far depth must decode as visible gray (>= 35)")

    def test_ultrasonic_and_nav2_dashboard_truthfulness(self):
        """Dashboard truthfulness: canonical ultrasonic interface, compat alias, lifecycle_msgs, and async GetState queries."""
        # 1. Ultrasonic canonical publisher & compatibility alias in range_adapter.py
        ra_text = (PKG / "scripts/range_adapter.py").read_text()
        self.assertIn("self.ultrasonic_canonical = self.create_publisher(Range, '/ultrasonic/range', 10)", ra_text)
        self.assertIn("self.ultrasonic_front_compat_alias = self.create_publisher(Range, '/ultrasonic_front', 10)", ra_text)
        self.assertIn("self.ultrasonic_canonical.publish(output)", ra_text)
        self.assertIn("self.ultrasonic_front_compat_alias.publish(output)", ra_text)

        # 2. Canonical ultrasonic subscription in dashboard.py
        dash_text = (PKG / "scripts/dashboard.py").read_text()
        self.assertIn("self.sub_ultrasonic_canonical = self.create_subscription", dash_text)
        self.assertIn('Range, "/ultrasonic/range"', dash_text)
        self.assertIn("self.sub_ultrasonic_front_compat_alias = self.create_subscription", dash_text)
        self.assertIn('Range, "/ultrasonic_front"', dash_text)

        # 3. Nav2 GetState async queries on timer for core lifecycle nodes
        self.assertIn('"amcl"', dash_text)
        self.assertIn('"planner_server"', dash_text)
        self.assertIn('"controller_server"', dash_text)
        self.assertIn('"bt_navigator"', dash_text)
        self.assertIn('f"/{node_name}/get_state"', dash_text)
        self.assertIn("client.call_async(req)", dash_text)
        self.assertIn("self.lifecycle_timer = self.create_timer(2.0, self._poll_nav2_lifecycle)", dash_text)
        self.assertIn("update_nav2_lifecycle", dash_text)
        self.assertIn("self.transition_subscriptions.append(sub)", dash_text)
        self.assertIn("self.pending_futures", dash_text)

        # 4. package.xml declares lifecycle_msgs dependency
        pkg_xml = (PKG / "package.xml").read_text()
        self.assertIn("<exec_depend>lifecycle_msgs</exec_depend>", pkg_xml)

    def test_dashboard_http_server_endpoints(self):
        """DashboardServer responds to HTML, telemetry JSON, camera images, and 404s."""
        import urllib.request
        import urllib.error
        import json

        store = dashboard.TelemetryStore(stale_timeout_s=3.0)
        # Start server on ephemeral port (port 0) on local loopback
        try:
            server = dashboard.DashboardServer(store, host="127.0.0.1", port=0)
            server.start()
        except (PermissionError, OSError) as e:
            self.skipTest(f"sandbox blocks loopback listeners: {e}")
        port = server.port
        self.assertGreater(port, 0)

        try:
            base_url = f"http://127.0.0.1:{port}"

            # 1. Test HTML Dashboard root endpoint
            try:
                req = urllib.request.urlopen(f"{base_url}/", timeout=5.0)
            except (urllib.error.URLError, OSError) as e:
                self.skipTest(f"sandbox blocks local HTTP client connection: {e}")
            self.assertEqual(req.status, 200)
            self.assertIn("text/html", req.headers.get("Content-Type", ""))
            html_body = req.read().decode("utf-8")
            self.assertIn("S01 Simulation Local Dashboard", html_body)
            self.assertIn("/camera/depth_down/points", html_body)
            self.assertIn("Left Arm Camera (/camera/left_wrist/image_raw)", html_body)
            self.assertIn("Right Arm Camera (/camera/wrist/image_raw)", html_body)

            # 2. Test Telemetry JSON API
            req_json = urllib.request.urlopen(f"{base_url}/api/telemetry", timeout=5.0)
            self.assertEqual(req_json.status, 200)
            self.assertIn("application/json", req_json.headers.get("Content-Type", ""))
            payload = json.loads(req_json.read().decode("utf-8"))
            self.assertIn("system", payload)
            self.assertIn("sensors", payload)
            self.assertIn("cameras", payload)
            self.assertEqual(payload["sensors"]["scan"]["status"], "unavailable")

            # 3. Test All 8 Camera Image Endpoints (Head, Dual Wrist, Down RGB-D, Up RGB-D, Rear)
            expected_cams = (
                ("head", b"HEAD CAMERA"),
                ("left_wrist", b"LEFT ARM CAMERA"),
                ("wrist", b"RIGHT ARM CAMERA"),
                ("depth_down_rgb", b"CHASSIS DOWN RGB CAMERA"),
                ("depth_down_depth", b"CHASSIS DOWN DEPTH CAMERA"),
                ("depth_up_rgb", b"CHASSIS UP RGB CAMERA"),
                ("depth_up_depth", b"CHASSIS UP DEPTH CAMERA"),
                ("rear", b"REAR DOCKING RGB CAMERA"),
            )
            for cam_key, expected_label in expected_cams:
                req_cam = urllib.request.urlopen(f"{base_url}/image/{cam_key}", timeout=5.0)
                self.assertEqual(req_cam.status, 200)
                cam_bytes = req_cam.read()
                self.assertIn(expected_label, cam_bytes)

            # Test camera aliases and streaming endpoints
            alias_tests = (
                ("/image/left_arm", b"LEFT ARM CAMERA"),
                ("/image/right_wrist", b"RIGHT ARM CAMERA"),
                ("/stream/left_wrist", b"LEFT ARM CAMERA"),
                ("/stream/wrist", b"RIGHT ARM CAMERA"),
            )
            for path, expected_label in alias_tests:
                req_alias = urllib.request.urlopen(f"{base_url}{path}", timeout=5.0)
                self.assertEqual(req_alias.status, 200)
                self.assertIn(expected_label, req_alias.read())

            # 4. Test 404 Not Found for nonexistent routes and nonexistent cameras
            for bad_path in ("/nonexistent_route", "/image/unknown_camera", "/image/docking_camera"):
                with self.assertRaises(urllib.error.HTTPError) as ctx:
                    urllib.request.urlopen(f"{base_url}{bad_path}", timeout=5.0)
                self.assertEqual(ctx.exception.code, 404)

        finally:
            server.stop()

    def test_dashboard_launch_file_parameters(self):
        """dashboard.launch.py declares its required parameters including stale_timeout_s (default 10.0) and passes to dashboard node."""
        import ast
        launch_file = PKG / "launch/dashboard.launch.py"
        self.assertTrue(launch_file.is_file())
        source = launch_file.read_text()

        # Parse AST to ensure valid Python syntax
        tree = ast.parse(source)
        self.assertIsNotNone(tree)

        # 1. AST extraction of DeclareLaunchArgument calls and their defaults
        declared_args = {}
        for node in ast.walk(tree):
            if isinstance(node, ast.Call):
                func_name = getattr(node.func, "id", "")
                if func_name == "DeclareLaunchArgument" and node.args:
                    arg_name = None
                    if isinstance(node.args[0], ast.Constant):
                        arg_name = node.args[0].value
                    for kw in node.keywords:
                        if kw.arg == "default_value":
                            if isinstance(kw.value, ast.Constant):
                                declared_args[arg_name] = kw.value.value

        self.assertIn("host", declared_args)
        self.assertEqual(declared_args["host"], "0.0.0.0")
        self.assertIn("port", declared_args)
        self.assertEqual(declared_args["port"], "8080")
        self.assertIn("stale_timeout_s", declared_args)
        self.assertEqual(str(declared_args["stale_timeout_s"]), "10.0")
        self.assertIn("backend", declared_args)
        self.assertEqual(declared_args["backend"], "mock")
        self.assertIn("enable_nav2", declared_args)
        self.assertEqual(declared_args["enable_nav2"], "false")
        self.assertIn("headless_rendering", declared_args)
        self.assertEqual(declared_args["headless_rendering"], "true")
        self.assertIn("full_resolution", declared_args)
        self.assertEqual(declared_args["full_resolution"], "false")
        self.assertIn("enable_rgbd_smoke", declared_args)
        self.assertEqual(declared_args["enable_rgbd_smoke"], "false")

        # 2. Verify arguments forwarded to simulation launch files
        self.assertIn("'headless_rendering': headless_rendering", source)
        self.assertIn("'full_resolution': full_resolution", source)
        self.assertIn("'enable_rgbd_smoke': enable_rgbd_smoke", source)

        # 3. AST inspection of Node parameters for browser_dashboard
        node_found = False
        param_keys = set()
        for node in ast.walk(tree):
            if isinstance(node, ast.Call):
                func_name = getattr(node.func, "id", "")
                if func_name == "Node":
                    for kw in node.keywords:
                        if kw.arg == "parameters" and isinstance(kw.value, ast.List):
                            for elt in kw.value.elts:
                                if isinstance(elt, ast.Dict):
                                    for key in elt.keys:
                                        if isinstance(key, ast.Constant):
                                            param_keys.add(key.value)
                        if kw.arg == "name" and isinstance(kw.value, ast.Constant) and kw.value.value == "browser_dashboard":
                            node_found = True

        self.assertTrue(node_found, "browser_dashboard Node must be instantiated")
        self.assertIn("host", param_keys)
        self.assertIn("port", param_keys)
        self.assertIn("stale_timeout_s", param_keys, "browser_dashboard Node must receive stale_timeout_s parameter")

        # 4. Verify dashboard.py and TelemetryStore maintain 3.0s default for offline code semantics
        self.assertEqual(dashboard.TelemetryStore().stale_timeout_s, 3.0,
                         "TelemetryStore must maintain 3.0s code-level default")
        node_default = dashboard.BrowserDashboardNode(start_server=False)
        self.addCleanup(_destroy_node_safely, node_default)
        self.assertEqual(node_default.telemetry_store.stale_timeout_s, 3.0,
                         "BrowserDashboardNode must default stale_timeout_s to 3.0s when parameter not passed")
        node_custom = dashboard.BrowserDashboardNode(stale_timeout_s=10.0, start_server=False)
        self.addCleanup(_destroy_node_safely, node_custom)
        self.assertEqual(node_custom.telemetry_store.stale_timeout_s, 10.0,
                         "BrowserDashboardNode must forward custom stale_timeout_s to TelemetryStore")

    def test_dashboard_server_default_bind_host(self):
        """DashboardServer signature defaults host to 0.0.0.0 for containerized DNAT without opening sockets."""
        import inspect
        sig = inspect.signature(dashboard.DashboardServer.__init__)
        self.assertIn("host", sig.parameters)
        self.assertEqual(sig.parameters["host"].default, "0.0.0.0")
        self.assertIn("port", sig.parameters)
        self.assertEqual(sig.parameters["port"].default, 8080)

    def test_gpu_fortress_and_dashboard_synergy(self):
        """run.sh, Dockerfile, sim.launch.py and dashboard.launch.py must synergize to run both simulation and dashboard on port 8080."""
        # 1. run.sh verification
        run_sh = (PKG / "scripts/run.sh").read_text()
        self.assertIn("ros2 launch s01_sim dashboard.launch.py \\", run_sh,
                      "run.sh gpu must launch dashboard.launch.py with backend:=fortress")
        self.assertIn("ros2 launch s01_sim dashboard.launch.py backend:=mock", run_sh,
                      "run.sh mock must launch dashboard.launch.py with backend:=mock")
        self.assertIn('-p "${bind_addr}:${dashboard_port}:8080"', run_sh,
                      "run.sh must forward port 8080 for the dashboard")
        self.assertIn("--gpus all", run_sh,
                      "run.sh gpu must pass --gpus all to enable NVIDIA Container Toolkit runtime")
        self.assertIn("-e NVIDIA_DRIVER_CAPABILITIES=all", run_sh,
                      "run.sh gpu must pass NVIDIA_DRIVER_CAPABILITIES=all for EGL rendering")
        self.assertIn("enable_nav2:=true", run_sh,
                      "run.sh gpu must start the complete simulation with Nav2 enabled")
        self.assertIn("host:=0.0.0.0", run_sh,
                      "run.sh gpu must bind the dashboard inside the container")
        self.assertIn("port:=8080", run_sh,
                      "run.sh gpu must explicitly forward the dashboard port")
        self.assertIn('headless_rendering="${HEADLESS_RENDERING:-true}"', run_sh,
                      "run.sh gpu must expose headless rendering as an environment override")
        self.assertIn('full_resolution="${FULL_RESOLUTION:-false}"', run_sh,
                      "run.sh gpu must expose camera resolution as an environment override")

        # 2. Dockerfile verification
        dockerfile = (PKG / "docker/Dockerfile").read_text()
        self.assertIn('CMD ["ros2", "launch", "s01_sim", "dashboard.launch.py", "backend:=mock"]', dockerfile,
                      "Dockerfile default CMD must launch dashboard.launch.py")
        self.assertIn("NVIDIA_VISIBLE_DEVICES=all", dockerfile,
                      "Dockerfile must declare NVIDIA_VISIBLE_DEVICES=all for GPU runtime")
        self.assertIn("NVIDIA_DRIVER_CAPABILITIES=all", dockerfile,
                      "Dockerfile must declare NVIDIA_DRIVER_CAPABILITIES=all for EGL/OpenGL rendering")
        self.assertIn("libegl1", dockerfile,
                      "Dockerfile must install libegl1 for headless rendering")
        self.assertIn("libglvnd0", dockerfile,
                      "Dockerfile must install libglvnd0")

        # 3. sim.launch.py verification
        sim_launch = (PKG / "launch/sim.launch.py").read_text()
        self.assertIn("headless_rendering", sim_launch)
        self.assertIn("--headless-rendering", sim_launch)
        self.assertIn("IGN_GAZEBO_RESOURCE_PATH", sim_launch)
        self.assertIn("sensors.yaml", sim_launch)

        # 4. nav_sim.launch.py verification
        nav_sim = (PKG / "launch/nav_sim.launch.py").read_text()
        self.assertIn("headless_rendering", nav_sim)
        self.assertIn("full_resolution", nav_sim)

    def test_dashboard_ros2_message_types_not_clobbered(self):
        """dashboard.py must not overwrite sensor_msgs.msg.Image or other ROS 2 message types with object at module level."""
        src = (PKG / 'scripts/dashboard.py').read_text()
        for line in src.splitlines():
            if 'Image = LaserScan' in line:
                self.assertTrue(line.startswith('    Image = LaserScan'),
                                "Dummy ROS 2 message aliases must be indented inside except ImportError block")

        # Test simulating ROS 2 runtime: when message types have __TYPE_SUPPORT__, create_subscription works
        class MockImageWithSupport:
            __TYPE_SUPPORT__ = object()

        class MockNodeWithSupport:
            def __init__(self):
                self.subscriptions = []
            def create_subscription(self, msg_type, topic, callback, qos):
                if not hasattr(msg_type, '__TYPE_SUPPORT__'):
                    raise AttributeError(f"type object '{msg_type.__name__}' has no attribute '__TYPE_SUPPORT__'")
                self.subscriptions.append((msg_type, topic))
                return object()

        mock_node = MockNodeWithSupport()
        # Passing type without __TYPE_SUPPORT__ (e.g. plain object) must raise AttributeError
        with self.assertRaises(AttributeError):
            mock_node.create_subscription(object, "/camera/head/image_raw", lambda m: None, 10)

        # Passing genuine ROS message type with __TYPE_SUPPORT__ succeeds
        sub = mock_node.create_subscription(MockImageWithSupport, "/camera/head/image_raw", lambda m: None, 10)
        self.assertIsNotNone(sub)
        self.assertEqual(len(mock_node.subscriptions), 1)

    def test_cyclonedds_config_and_runtime_preservation(self):
        """CycloneDDS XML config must configure MaxAutoParticipantIndex=64 and Docker runtime must set CYCLONEDDS_URI while preserving domain 15 and localhost-only."""
        # 1. Verify cyclonedds.xml file and XML schema content
        cdds_file = PKG / "config/cyclonedds.xml"
        self.assertTrue(cdds_file.is_file(), "cyclonedds.xml must exist in config/")
        
        xml_root = ET.fromstring(cdds_file.read_text())
        self.assertIn("CycloneDDS", xml_root.tag)
        
        ns = {"cdds": "https://cdds.io/config"}
        
        # Domain configuration
        domain = xml_root.find(".//cdds:Domain", ns)
        if domain is None:
            domain = xml_root.find(".//Domain")
        self.assertIsNotNone(domain, "Domain tag must exist in cyclonedds.xml")
        self.assertEqual(domain.attrib.get("Id") or domain.attrib.get("id"), "any")
        
        # MaxAutoParticipantIndex = 64
        max_idx = xml_root.find(".//cdds:Discovery/cdds:MaxAutoParticipantIndex", ns)
        if max_idx is None:
            max_idx = xml_root.find(".//Discovery/MaxAutoParticipantIndex")
        self.assertIsNotNone(max_idx, "Discovery/MaxAutoParticipantIndex must be defined")
        self.assertEqual(max_idx.text.strip(), "64", "MaxAutoParticipantIndex must be 64 to prevent exhaustion with >20 ROS processes")
        
        # ParticipantIndex = auto
        part_idx = xml_root.find(".//cdds:Discovery/cdds:ParticipantIndex", ns)
        if part_idx is None:
            part_idx = xml_root.find(".//Discovery/ParticipantIndex")
        self.assertIsNotNone(part_idx)
        self.assertEqual(part_idx.text.strip(), "auto")
        
        # AllowMulticast = false
        multicast = xml_root.find(".//cdds:General/cdds:AllowMulticast", ns)
        if multicast is None:
            multicast = xml_root.find(".//General/AllowMulticast")
        self.assertIsNotNone(multicast)
        self.assertEqual(multicast.text.strip().lower(), "false")

        # Interfaces block must be omitted so ROS_LOCALHOST_ONLY=1 does not conflict with duplicate interface selection
        interfaces = xml_root.find(".//cdds:General/cdds:Interfaces", ns)
        if interfaces is None:
            interfaces = xml_root.find(".//General/Interfaces")
        self.assertIsNone(interfaces, "Interfaces block must be absent to avoid 'the same interface may not be selected twice' error")

        # Localhost isolation preserved
        peer = xml_root.find(".//cdds:Discovery/cdds:Peers/cdds:Peer", ns)
        if peer is None:
            peer = xml_root.find(".//Discovery/Peers/Peer")
        self.assertIsNotNone(peer)
        self.assertEqual(peer.attrib.get("address"), "localhost")


        
        # 2. Verify Dockerfile environment variables
        dockerfile = (PKG / "docker/Dockerfile").read_text()
        self.assertIn("ROS_DOMAIN_ID=15", dockerfile, "Dockerfile must preserve ROS_DOMAIN_ID=15")
        self.assertIn("ROS_LOCALHOST_ONLY=1", dockerfile, "Dockerfile must preserve ROS_LOCALHOST_ONLY=1")
        self.assertIn("RMW_IMPLEMENTATION=rmw_cyclonedds_cpp", dockerfile)
        self.assertIn("CYCLONEDDS_URI=file:///ws/src/s01_sim/config/cyclonedds.xml", dockerfile,
                      "Dockerfile must export CYCLONEDDS_URI pointing to cyclonedds.xml")

        # 3. Verify entrypoint.sh exports
        entrypoint = (PKG / "scripts/entrypoint.sh").read_text()
        self.assertIn("ROS_DOMAIN_ID", entrypoint)
        self.assertIn("ROS_LOCALHOST_ONLY", entrypoint)
        self.assertIn("CYCLONEDDS_URI", entrypoint)
        self.assertIn("cyclonedds.xml", entrypoint)

        # 4. Verify run.sh passes CYCLONEDDS_URI, ROS_DOMAIN_ID=15 and ROS_LOCALHOST_ONLY=1
        run_sh = (PKG / "scripts/run.sh").read_text()
        self.assertIn("-e ROS_DOMAIN_ID=15", run_sh)
        self.assertIn("-e ROS_LOCALHOST_ONLY=1", run_sh)
        self.assertIn("-e CYCLONEDDS_URI=", run_sh)

    def test_fortress_plugin_search_path_and_urdf_plugin_name_preserved(self):
        """IGN_GAZEBO_SYSTEM_PLUGIN_PATH must include /opt/ros/humble/lib while URDF plugin filename remains ign_ros2_control-system."""
        # 1. URDF plugin filename must remain strictly unchanged
        control_xacro = (PKG / "urdf/control.xacro").read_text()
        self.assertIn('filename="ign_ros2_control-system"', control_xacro,
                      "URDF plugin filename must remain ign_ros2_control-system without change")
        self.assertIn('name="ign_ros2_control::IgnitionROS2ControlPlugin"', control_xacro)

        # 2. sim.launch.py sets minimal Fortress plugin search path
        sim_launch = (PKG / "launch/sim.launch.py").read_text()
        self.assertIn("IGN_GAZEBO_SYSTEM_PLUGIN_PATH", sim_launch,
                      "sim.launch.py must configure IGN_GAZEBO_SYSTEM_PLUGIN_PATH")
        self.assertIn("/opt/ros/humble/lib", sim_launch,
                      "sim.launch.py must include /opt/ros/humble/lib in plugin search path")

        # 3. Dockerfile and entrypoint.sh define IGN_GAZEBO_SYSTEM_PLUGIN_PATH
        dockerfile = (PKG / "docker/Dockerfile").read_text()
        self.assertIn("IGN_GAZEBO_SYSTEM_PLUGIN_PATH=/opt/ros/humble/lib", dockerfile)

        entrypoint = (PKG / "scripts/entrypoint.sh").read_text()
        self.assertIn("IGN_GAZEBO_SYSTEM_PLUGIN_PATH", entrypoint)
        self.assertIn("/opt/ros/humble/lib", entrypoint)

        # 4. run.sh passes IGN_GAZEBO_SYSTEM_PLUGIN_PATH in GPU mode
        run_sh = (PKG / "scripts/run.sh").read_text()
        self.assertIn("-e IGN_GAZEBO_SYSTEM_PLUGIN_PATH=/opt/ros/humble/lib", run_sh)


class DiagnosticRgbdSmokeTests(unittest.TestCase):
    """Offline regression tests for world-fixed diagnostic RGB-D camera and smoke launch parameter."""

    def test_diagnostic_rgbd_launch_argument_and_default_off(self):
        """sim.launch.py must declare enable_rgbd_smoke defaulting to false, and select showroom.sdf by default."""
        sim_launch = (PKG / 'launch/sim.launch.py').read_text()
        self.assertIn("DeclareLaunchArgument('enable_rgbd_smoke'", sim_launch)
        self.assertIn("default_value='false'", sim_launch)
        self.assertIn("enable_smoke = LaunchConfiguration('enable_rgbd_smoke')", sim_launch)
        self.assertIn("worlds/showroom_smoke.sdf' if enable_smoke else 'worlds/showroom.sdf'", sim_launch)

        # Base showroom.sdf must NOT contain diagnostic_rgbd (ensuring default off / uninserted)
        base_world = ET.parse(PKG / 'worlds/showroom.sdf').getroot()
        diag_model = base_world.find(".//model[@name='diagnostic_rgbd']")
        self.assertIsNone(diag_model, "Base showroom.sdf must not contain diagnostic_rgbd by default")

    def test_diagnostic_rgbd_topics_and_bridge_configuration(self):
        """Independent bridge must map diagnostic image, depth, and camera_info topics without affecting dashboard."""
        sim_launch = (PKG / 'launch/sim.launch.py').read_text()
        self.assertIn("name='diagnostic_rgbd_bridge'", sim_launch)
        self.assertIn("'/s01/diagnostic_rgbd/image@sensor_msgs/msg/Image[ignition.msgs.Image'", sim_launch)
        self.assertIn("'/s01/diagnostic_rgbd/depth_image@sensor_msgs/msg/Image[ignition.msgs.Image'", sim_launch)
        self.assertIn("'/s01/diagnostic_rgbd/camera_info@sensor_msgs/msg/CameraInfo[ignition.msgs.CameraInfo'", sim_launch)
        self.assertIn("'override_frame_id': 'world'", sim_launch)

        # Dashboard and sensors.yaml must NOT reference diagnostic topics
        sensors_yaml = (PKG / 'config/sensors.yaml').read_text()
        self.assertNotIn('diagnostic_rgbd', sensors_yaml)
        dashboard_py = (PKG / 'scripts/dashboard.py').read_text()
        self.assertNotIn('diagnostic_rgbd', dashboard_py)

    def test_diagnostic_rgbd_world_sensor_and_depth_output(self):
        """showroom_smoke.sdf must define static diagnostic_rgbd model with rgbd_camera and explicit depths output."""
        smoke_file = PKG / 'worlds/showroom_smoke.sdf'
        self.assertTrue(smoke_file.is_file(), "worlds/showroom_smoke.sdf must exist")
        root = ET.parse(smoke_file).getroot()

        model = root.find(".//model[@name='diagnostic_rgbd']")
        self.assertIsNotNone(model, "showroom_smoke.sdf must contain model diagnostic_rgbd")
        static_el = model.find('static')
        self.assertIsNotNone(static_el)
        self.assertEqual(static_el.text.strip(), 'true', "diagnostic_rgbd model must be static in world coordinates")

        # Pose check: facing table geometry
        pose_el = model.find('pose')
        self.assertIsNotNone(pose_el)
        pose_vals = [float(v) for v in pose_el.text.strip().split()]
        self.assertEqual(len(pose_vals), 6)
        # Verify downward pitch looking at table (x=1.5, z=0.725) from x=0.5, z=1.0
        pitch = pose_vals[4]
        self.assertGreater(pitch, 0.15)
        self.assertLess(pitch, 0.45)

        # Ray-plane intersection test with table top (z=0.75m)
        rpy = [pose_vals[3], pose_vals[4], pose_vals[5]]
        R = rpy_to_rot_matrix(*rpy)
        optical_dir = R @ np.array([1.0, 0.0, 0.0])
        self.assertLess(optical_dir[2], -0.2)
        pos = np.array(pose_vals[:3])
        # Table top is at z = 0.75m
        t_hit_table = (0.75 - pos[2]) / optical_dir[2]
        hit_pt = pos + t_hit_table * optical_dir
        self.assertGreater(t_hit_table, 0.5)
        self.assertLess(t_hit_table, 2.0)
        self.assertGreater(hit_pt[0], 0.9)  # within table x bounds [0.9, 2.1]
        self.assertLess(hit_pt[0], 2.1)
        self.assertAlmostEqual(hit_pt[1], 0.0, places=3)  # centered on table y [-0.4, 0.4]

        # Sensor check
        sensor = model.find(".//sensor[@type='rgbd_camera']")
        self.assertIsNotNone(sensor, "Sensor must have type='rgbd_camera'")
        self.assertEqual(sensor.get('name'), 'diagnostic_rgbd_camera')
        topic_el = sensor.find('topic')
        self.assertIsNotNone(topic_el)
        self.assertEqual(topic_el.text.strip(), '/s01/diagnostic_rgbd')

        cam_info_el = sensor.find('camera/camera_info_topic')
        self.assertIsNotNone(cam_info_el)
        self.assertEqual(cam_info_el.text.strip(), '/s01/diagnostic_rgbd/camera_info')

        depth_cam = sensor.find('camera/depth_camera')
        self.assertIsNotNone(depth_cam, "Sensor must configure depth_camera")
        output_el = depth_cam.find('output')
        self.assertIsNotNone(output_el, "depth_camera must specify output")
        self.assertEqual(output_el.text.strip(), 'depths', "depth_camera output must be 'depths'")

        clip_el = depth_cam.find('clip')
        self.assertIsNotNone(clip_el)
        near = float(clip_el.find('near').text.strip())
        far = float(clip_el.find('far').text.strip())
        self.assertEqual(near, 0.10)
        self.assertEqual(far, 5.0)

    def test_run_sh_and_dashboard_launch_smoke_forwarding(self):
        """run.sh gpu mode must support ENABLE_RGBD_SMOKE defaulting to false, and dashboard.launch.py must declare and forward it."""
        # 1. run.sh verification
        run_sh = (PKG / 'scripts/run.sh').read_text()
        self.assertIn('enable_rgbd_smoke:="$enable_rgbd_smoke"', run_sh,
                      "run.sh gpu mode must forward the normalized RGB-D smoke setting")
        self.assertIn("ros2 launch s01_sim dashboard.launch.py \\", run_sh)

        # 2. dashboard.launch.py verification
        dashboard_launch = (PKG / 'launch/dashboard.launch.py').read_text()
        self.assertIn("DeclareLaunchArgument('enable_rgbd_smoke'", dashboard_launch)
        self.assertIn("default_value='false'", dashboard_launch)
        self.assertIn("enable_rgbd_smoke = LaunchConfiguration('enable_rgbd_smoke')", dashboard_launch)
        self.assertIn("'enable_rgbd_smoke': enable_rgbd_smoke", dashboard_launch)

        # 3. nav_sim.launch.py verification
        nav_sim = (PKG / 'launch/nav_sim.launch.py').read_text()
        self.assertIn("DeclareLaunchArgument('enable_rgbd_smoke'", nav_sim)
        self.assertIn("'enable_rgbd_smoke': enable_rgbd_smoke", nav_sim)


class SimulationPerformanceProfileTests(unittest.TestCase):
    """Regression tests for performance profile configurations (balanced vs quality)."""

    def test_sim_profile_launch_arguments_and_defaults(self):
        """sim.launch.py, dashboard.launch.py, nav_sim.launch.py, and run.sh must declare and default sim_profile to balanced."""
        for launch_name in ('launch/sim.launch.py', 'launch/dashboard.launch.py', 'launch/nav_sim.launch.py'):
            content = (PKG / launch_name).read_text()
            self.assertIn("DeclareLaunchArgument('sim_profile'", content, f"{launch_name} must declare sim_profile")
            self.assertIn("default_value='balanced'", content, f"{launch_name} sim_profile must default to balanced")
            self.assertIn("choices=['balanced', 'quality']", content)
            self.assertIn("DeclareLaunchArgument('sim_wrist_camera_mount'", content)

        run_sh = (PKG / 'scripts/run.sh').read_text()
        self.assertIn('sim_profile="${SIM_PROFILE:-balanced}"', run_sh)
        self.assertIn('sim_wrist_camera_mount="${SIM_WRIST_CAMERA_MOUNT:-false}"', run_sh)
        self.assertIn('sim_profile:="$sim_profile"', run_sh)

    def test_sim_profile_balanced_world_and_fps(self):
        """Balanced profile uses showroom_balanced.sdf (no dynamic shadows) and 10Hz sensor update rates while keeping all collisions and physics intact."""
        balanced_world_path = PKG / 'worlds/showroom_balanced.sdf'
        self.assertTrue(balanced_world_path.is_file(), "showroom_balanced.sdf must exist")
        root = ET.parse(balanced_world_path).getroot()

        # Physics step size must NOT be altered (preserves 0.001s / 1000Hz accurate physics)
        max_step = root.find(".//physics/max_step_size")
        self.assertIsNotNone(max_step)
        self.assertEqual(max_step.text.strip(), '0.001')

        # Directional light must disable cast_shadows for RTF acceleration
        sun_light = root.find(".//light[@name='sun']")
        self.assertIsNotNone(sun_light)
        cast_shadows = sun_light.find('cast_shadows')
        self.assertIsNotNone(cast_shadows)
        self.assertEqual(cast_shadows.text.strip().lower(), 'false')

        # Floor and wall collision geometries MUST NOT be removed or modified
        for model_name in ('floor', 'north', 'south', 'east', 'west'):
            collision = root.find(f".//model[@name='{model_name}']//collision")
            self.assertIsNotNone(collision, f"Collision geometry for {model_name} must be preserved in balanced world")

        # Xacro expansion in balanced mode must generate 10Hz cameras and 10Hz lidar
        xml = xacro.process_file(str(PKG / 'urdf/s01.urdf.xacro'),
                                 mappings={'backend': 'fortress', 'camera_fps': '10', 'lidar_fps': '10'}).toxml()
        sensor_root = ET.fromstring(xml)
        for cam in ('head_camer_Link_camera', 'left_arm_camer_Link_camera', 'right_arm_camer_Link_camera'):
            el = sensor_root.find(f".//sensor[@name='{cam}']/update_rate")
            self.assertIsNotNone(el)
            self.assertEqual(el.text.strip(), '10', f"{cam} update_rate must be 10Hz in balanced profile")

        lidar_el = sensor_root.find(".//sensor[@name='base_scan_ray']/update_rate")
        self.assertIsNotNone(lidar_el)
        self.assertEqual(lidar_el.text.strip(), '10', "base_scan_ray update_rate must be 10Hz in balanced profile")

    def test_sim_profile_quality_world_and_fps(self):
        """Quality profile preserves showroom.sdf (full shadows) and 30Hz camera update rates."""
        quality_world_path = PKG / 'worlds/showroom.sdf'
        self.assertTrue(quality_world_path.is_file())
        root = ET.parse(quality_world_path).getroot()
        sun_light = root.find(".//light[@name='sun']")
        self.assertEqual(sun_light.find('cast_shadows').text.strip().lower(), 'true')

        xml = xacro.process_file(str(PKG / 'urdf/s01.urdf.xacro'),
                                 mappings={'backend': 'fortress', 'camera_fps': '30', 'lidar_fps': '15'}).toxml()
        sensor_root = ET.fromstring(xml)
        for cam in ('head_camer_Link_camera', 'left_arm_camer_Link_camera', 'right_arm_camer_Link_camera'):
            el = sensor_root.find(f".//sensor[@name='{cam}']/update_rate")
            self.assertEqual(el.text.strip(), '30', f"{cam} update_rate must be 30Hz in quality profile")

    def test_all_eight_cameras_and_pointclouds_preserved(self):
        """All eight camera streams and depth point clouds must be preserved across profiles."""
        xml = xacro.process_file(str(PKG / 'urdf/s01.urdf.xacro'), mappings={'backend': 'fortress'}).toxml()
        root = ET.fromstring(xml)
        sensors = {s.get('name'): s for s in root.findall('.//sensor')}

        expected_cameras = [
            'rgbd_camera_link_camera',      # depth_down
            'rgbd_camera_link_2_camera',    # depth_up
            'head_camer_Link_camera',       # head
            'left_arm_camer_Link_camera',   # left_wrist
            'right_arm_camer_Link_camera',  # wrist
            'rear_camera_camera',           # rear
        ]
        for name in expected_cameras:
            self.assertIn(name, sensors, f"Sensor {name} must be declared")

        # Point clouds in sim.launch.py
        sim_launch = (PKG / 'launch/sim.launch.py').read_text()
        self.assertIn("'depth_down', 'depth_up'", sim_launch)
        self.assertIn("depth_image_proc::PointCloudXyzNode", sim_launch)

    def test_hand_collision_meshes_triangle_reduction_and_audit(self):
        """Hand collision proxy meshes must reduce 521,762 raw triangles by >90% while keeping all 52 links active and strictly enclosing raw meshes within 1e-5m tolerance."""
        audit_file = PKG / 'docs/hand_collision_audit.json'
        self.assertTrue(audit_file.is_file(), "docs/hand_collision_audit.json must exist")
        audit_data = json.loads(audit_file.read_text())
        self.assertEqual(audit_data.get('total_raw_triangles'), 521762)
        self.assertLess(audit_data.get('total_proxy_triangles'), 10000)
        self.assertGreater(audit_data.get('reduction_percentage'), 90.0)

        # Enclosure and tolerance verification (proxy bbox encloses raw mesh within 1e-5m)
        containment = audit_data.get('containment_audit', {})
        self.assertTrue(containment.get('all_strictly_enclosed'), "All 52 hand proxies must strictly enclose raw meshes")
        self.assertLessEqual(containment.get('max_overall_penetration_m', 1.0), 1e-5)
        self.assertEqual(len(audit_data.get('meshes', [])), 52)
        for mesh_entry in audit_data.get('meshes', []):
            self.assertTrue(mesh_entry.get('strictly_encloses_1e5'), f"Mesh {mesh_entry.get('name')} must strictly enclose raw mesh within 1e-5m")
            self.assertLessEqual(mesh_entry.get('max_penetration_m', 1.0), 1e-5)

        # Verify URDF expansion with simplified and raw profiles
        for col_profile in ('simplified', 'raw'):
            xml = xacro.process_file(str(PKG / 'urdf/s01.urdf.xacro'),
                                     mappings={'hand_collision_profile': col_profile}).toxml()
            root = ET.fromstring(xml)
            col_meshes = [m.get('filename') for m in root.findall('.//collision/geometry/mesh')
                          if 'rohand' in m.get('filename') or 'hands' in m.get('filename')]
            self.assertEqual(len(col_meshes), 52, f"Expected 52 hand collision meshes for profile {col_profile}")
            if col_profile == 'simplified':
                self.assertTrue(all(m.startswith('package://s01_sim/meshes/collision/hands/') for m in col_meshes))
            else:
                self.assertTrue(all(m.startswith('package://rohand_lites_urdf_ros2/meshes_') for m in col_meshes))



class RvizAndMoveItInteractionTests(unittest.TestCase):
    """Regression tests for RViz tools, MoveIt move_group, and FollowJointTrajectory controllers."""

    def test_rviz_interactive_tools_and_motion_planning_display(self):
        """s01.rviz must declare interactive tools (Interact, MoveCamera, Select, SetInitialPose, SetGoal) and MoveIt MotionPlanning."""
        rviz_content = yaml.safe_load((PKG / 'config/s01.rviz').read_text())
        vis_mgr = rviz_content.get('Visualization Manager', {})

        # Tools verification
        tools = vis_mgr.get('Tools', [])
        tool_classes = [t.get('Class') for t in tools if isinstance(t, dict)]
        self.assertIn('rviz_default_plugins/Interact', tool_classes)
        self.assertIn('rviz_default_plugins/MoveCamera', tool_classes)
        self.assertIn('rviz_default_plugins/Select', tool_classes)
        self.assertIn('rviz_default_plugins/SetInitialPose', tool_classes)
        self.assertIn('rviz_default_plugins/SetGoal', tool_classes)
        self.assertIn('nav2_rviz_plugins/GoalTool', tool_classes)

        # Panels verification
        panels = rviz_content.get('Panels', [])
        panel_classes = [p.get('Class') for p in panels if isinstance(p, dict)]
        self.assertIn('nav2_rviz_plugins/Navigation 2', panel_classes)

        # Verify topic mappings
        for tool in tools:
            if tool.get('Class') == 'rviz_default_plugins/SetInitialPose':
                self.assertEqual(tool.get('Topic', {}).get('Value'), '/initialpose')
            elif tool.get('Class') in ('rviz_default_plugins/SetGoal', 'nav2_rviz_plugins/GoalTool'):
                self.assertEqual(tool.get('Topic', {}).get('Value'), '/goal_pose')

        # Displays verification
        displays = vis_mgr.get('Displays', [])
        disp_classes = [d.get('Class') for d in displays if isinstance(d, dict)]
        self.assertIn('moveit_rviz_plugin/MotionPlanning', disp_classes)

        mp_disp = next(d for d in displays if d.get('Class') == 'moveit_rviz_plugin/MotionPlanning')
        self.assertTrue(mp_disp.get('Enabled', False))
        self.assertEqual(mp_disp.get('Planning Scene Topic'), '/monitored_planning_scene')
        self.assertEqual(mp_disp.get('Robot Description'), 'robot_description')

    def test_moveit_launch_and_controller_integration(self):
        """moveit.launch.py must connect to simulation FollowJointTrajectory controllers, configure planning_scene_monitor, and not launch duplicate nodes."""
        moveit_launch = (PKG / 'launch/moveit.launch.py').read_text()
        self.assertIn("DeclareLaunchArgument('backend'", moveit_launch)
        self.assertIn("DeclareLaunchArgument('use_sim_time'", moveit_launch)
        self.assertIn("DeclareLaunchArgument('rviz'", moveit_launch)
        self.assertIn("DeclareLaunchArgument('move_group'", moveit_launch)
        self.assertIn("package='moveit_ros_move_group', executable='move_group'", moveit_launch)
        self.assertIn(".planning_scene_monitor(", moveit_launch)
        # The simulation robot_state_publisher is the sole authority for the
        # public URDF topic. MoveIt keeps robot_description as a parameter but
        # must not publish a second, independently-expanded model to Foxglove.
        self.assertIn("publish_robot_description=False", moveit_launch)
        self.assertIn("publish_robot_description_semantic=False", moveit_launch)
        self.assertIn("'publish_robot_description': False", moveit_launch)
        self.assertIn("'publish_robot_description_semantic': False", moveit_launch)

        # Verify RViz parameters pass config.to_dict(), robot_description_kinematics, and use_sim_time
        self.assertIn("config.robot_description_kinematics", moveit_launch)
        self.assertIn("config.to_dict()", moveit_launch)
        self.assertIn("'use_sim_time': sim_time", moveit_launch)
        self.assertIn("arguments=['-d', str(share / 'config' / 's01.rviz')]", moveit_launch)

        # Verify dashboard.launch.py declares enable_moveit
        dashboard_launch = (PKG / 'launch/dashboard.launch.py').read_text()
        self.assertIn("DeclareLaunchArgument('enable_moveit'", dashboard_launch)
        self.assertIn("moveit.launch.py", dashboard_launch)

        # Prohibit starting duplicate publishers or managers
        self.assertNotIn("executable='robot_state_publisher'", moveit_launch)
        self.assertNotIn("joint_state_broadcaster", moveit_launch)
        self.assertNotIn("ros2_control_node", moveit_launch)

        # Verify moveit_controllers.yaml action bindings
        mv_ctrls = yaml.safe_load((PKG / 'config/moveit_controllers.yaml').read_text())
        sim_mgr = mv_ctrls.get('moveit_simple_controller_manager', {})
        self.assertIn('left_arm_controller', sim_mgr.get('controller_names', []))
        self.assertIn('right_arm_controller', sim_mgr.get('controller_names', []))
        self.assertEqual(sim_mgr.get('left_arm_controller', {}).get('type'), 'FollowJointTrajectory')
        self.assertEqual(sim_mgr.get('right_arm_controller', {}).get('type'), 'FollowJointTrajectory')
        # Verify MoveIt joint_limits.yaml binding
        self.assertIn(".joint_limits(file_path='config/joint_limits.yaml')", moveit_launch)

    def test_s01_srdf_kinematics_and_poses(self):
        """s01.srdf must define left_arm and right_arm kinematic chains, ready/home states, and virtual joint."""
        srdf_path = PKG / 'config/s01.srdf'
        self.assertTrue(srdf_path.is_file())
        root = ET.parse(srdf_path).getroot()

        # Groups
        groups = {g.get('name'): g for g in root.findall('group')}
        self.assertIn('left_arm', groups)
        self.assertIn('right_arm', groups)
        self.assertEqual(groups['left_arm'].find('chain').get('tip_link'), 'left_joint8_Link')
        self.assertEqual(groups['right_arm'].find('chain').get('tip_link'), 'right_joint8_Link')

        # Named states
        states = root.findall('group_state')
        state_names = [(s.get('group'), s.get('name')) for s in states]
        self.assertIn(('left_arm', 'ready'), state_names)
        self.assertIn(('left_arm', 'home'), state_names)
        self.assertIn(('right_arm', 'ready'), state_names)
        self.assertIn(('right_arm', 'home'), state_names)

        # Virtual joint
        vj = root.find('virtual_joint')
        self.assertIsNotNone(vj)
        self.assertEqual(vj.get('parent_frame'), 'odom')
        self.assertEqual(vj.get('child_link'), 'base_footprint')

        # -------------------------------------------------------------------------
        # Deep Kinematic Chain Topology Audit: 7-DoF revolute joints & distal wrist
        # -------------------------------------------------------------------------
        doc = xacro.process_file(str(PKG / 'urdf/s01.urdf.xacro'), mappings={'backend': 'fortress', 'sim_wrist_camera_mount': 'true'})
        urdf_root = ET.fromstring(doc.toxml())

        child_map = {}
        for j in urdf_root.findall('joint'):
            parent = j.find('parent').attrib['link']
            child = j.find('child').attrib['link']
            jname = j.attrib['name']
            jtype = j.attrib.get('type', 'fixed')
            child_map[child] = (parent, jname, jtype)

        # Left arm kinematic chain verification from tip to base
        # Hierarchy: left_arm_base_Link -> J1 -> J2 -> J3 -> J4 -> J5 -> J6_wrist_2_Link -> J6_wrist_1_Link -> left_joint8_Link
        self.assertIn('left_joint8_Link', child_map)
        l_j8_parent, l_j8_joint, l_j8_type = child_map['left_joint8_Link']
        self.assertEqual(l_j8_parent, 'left_arm_J6_wrist_1_Link')
        self.assertEqual(l_j8_type, 'fixed')

        # Critical Distal Topology Check: J6_wrist_1_Link is NOT child of J5_Link!
        # Parent of left_arm_J6_wrist_1_Link is left_arm_J6_wrist_2_Link via left_arm_J6_wrist_2_joint
        l_w1_parent, l_w1_joint, l_w1_type = child_map['left_arm_J6_wrist_1_Link']
        self.assertNotEqual(l_w1_parent, 'left_arm_J5_Link', 'left_arm_J6_wrist_1_Link must NOT be direct child of J5_Link')
        self.assertEqual(l_w1_parent, 'left_arm_J6_wrist_2_Link')
        self.assertEqual(l_w1_joint, 'left_arm_J6_wrist_2_joint')
        self.assertEqual(l_w1_type, 'revolute')

        # Parent of left_arm_J6_wrist_2_Link is left_arm_J5_Link via left_arm_J6_wrist_1_joint
        l_w2_parent, l_w2_joint, l_w2_type = child_map['left_arm_J6_wrist_2_Link']
        self.assertEqual(l_w2_parent, 'left_arm_J5_Link')
        self.assertEqual(l_w2_joint, 'left_arm_J6_wrist_1_joint')
        self.assertEqual(l_w2_type, 'revolute')

        # Hand mounting check: rohand_l_base_link mounts on left_arm_J6_wrist_1_Link, NOT J5_Link
        self.assertIn('rohand_l_base_link', child_map)
        rohand_l_parent, rohand_l_joint, rohand_l_type = child_map['rohand_l_base_link']
        self.assertNotEqual(rohand_l_parent, 'left_arm_J5_Link', 'rohand_l_base_link must NOT mount directly on J5_Link')
        self.assertEqual(rohand_l_parent, 'left_arm_J6_wrist_1_Link')
        self.assertEqual(rohand_l_joint, 'rohand_left_base_joint')
        self.assertEqual(rohand_l_type, 'fixed')

        # Trace all joints in left arm chain to left_arm_base_Link
        curr = 'left_joint8_Link'
        left_chain_joints = []
        while curr in child_map and curr != 'left_arm_base_Link':
            p, jname, jtype = child_map[curr]
            left_chain_joints.append((jname, jtype))
            curr = p
        self.assertEqual(curr, 'left_arm_base_Link')

        left_revolute = [j for j, t in left_chain_joints if t == 'revolute']
        self.assertEqual(len(left_revolute), 7, f'Left arm must have exactly 7 active revolute joints, got: {left_revolute}')
        expected_left_revolute = [
            'left_arm_J6_wrist_2_joint',
            'left_arm_J6_wrist_1_joint',
            'left_arm_J5_joint',
            'left_arm_J4_joint',
            'left_arm_J3_joint',
            'left_arm_J2_joint',
            'left_arm_J1_joint',
        ]
        self.assertEqual(left_revolute, expected_left_revolute)

        # Right arm kinematic chain verification from tip to base
        # Hierarchy: right_arm_base_Link -> J1 -> J2 -> J3 -> J4 -> J5 -> J6_wrist_2_Link -> J6_wrist_1_Link -> right_joint8_Link
        self.assertIn('right_joint8_Link', child_map)
        r_j8_parent, r_j8_joint, r_j8_type = child_map['right_joint8_Link']
        self.assertEqual(r_j8_parent, 'right_arm_J6_wrist_1_Link')
        self.assertEqual(r_j8_type, 'fixed')

        # Critical Distal Topology Check: right_arm_J6_wrist_1_Link is NOT child of right_arm_J5_link!
        r_w1_parent, r_w1_joint, r_w1_type = child_map['right_arm_J6_wrist_1_Link']
        self.assertNotEqual(r_w1_parent, 'right_arm_J5_link', 'right_arm_J6_wrist_1_Link must NOT be direct child of J5_link')
        self.assertEqual(r_w1_parent, 'right_arm_J6_wrist_2_Link')
        self.assertEqual(r_w1_joint, 'right_arm_J6_wrist_2_joint')
        self.assertEqual(r_w1_type, 'revolute')

        # Parent of right_arm_J6_wrist_2_Link is right_arm_J5_link via right_arm_J6_wrist_1_joint
        r_w2_parent, r_w2_joint, r_w2_type = child_map['right_arm_J6_wrist_2_Link']
        self.assertEqual(r_w2_parent, 'right_arm_J5_link')
        self.assertEqual(r_w2_joint, 'right_arm_J6_wrist_1_joint')
        self.assertEqual(r_w2_type, 'revolute')

        # Hand mounting check: rohand_r_base_link mounts on right_arm_J6_wrist_1_Link, NOT J5_link
        self.assertIn('rohand_r_base_link', child_map)
        rohand_r_parent, rohand_r_joint, rohand_r_type = child_map['rohand_r_base_link']
        self.assertNotEqual(rohand_r_parent, 'right_arm_J5_link', 'rohand_r_base_link must NOT mount directly on J5_link')
        self.assertEqual(rohand_r_parent, 'right_arm_J6_wrist_1_Link')
        self.assertEqual(rohand_r_joint, 'rohand_right_base_joint')
        self.assertEqual(rohand_r_type, 'fixed')

        # Trace all joints in right arm chain to right_arm_base_Link
        curr = 'right_joint8_Link'
        right_chain_joints = []
        while curr in child_map and curr != 'right_arm_base_Link':
            p, jname, jtype = child_map[curr]
            right_chain_joints.append((jname, jtype))
            curr = p
        self.assertEqual(curr, 'right_arm_base_Link')

        right_revolute = [j for j, t in right_chain_joints if t == 'revolute']
        self.assertEqual(len(right_revolute), 7, f'Right arm must have exactly 7 active revolute joints, got: {right_revolute}')
        expected_right_revolute = [
            'right_arm_J6_wrist_2_joint',
            'right_arm_J6_wrist_1_joint',
            'right_arm_J5_joint',
            'right_arm_J4_joint',
            'right_arm_J3_joint',
            'right_arm_J2_joint',
            'right_arm_J1_joint',
        ]
        self.assertEqual(right_revolute, expected_right_revolute)

    def test_joint_limits_configuration_and_mechanical_limit_preservation(self):
        """joint_limits.yaml must specify velocity and acceleration limits without restricting valid URDF positions."""
        limits_file = PKG / 'config/joint_limits.yaml'
        self.assertTrue(limits_file.is_file(), 'config/joint_limits.yaml must exist')
        limits_data = yaml.safe_load(limits_file.read_text())
        self.assertIn('joint_limits', limits_data)
        j_limits = limits_data['joint_limits']

        expected_joints = [
            'left_arm_J1_joint', 'left_arm_J2_joint', 'left_arm_J3_joint',
            'left_arm_J4_joint', 'left_arm_J5_joint', 'left_arm_J6_wrist_1_joint',
            'left_arm_J6_wrist_2_joint',
            'right_arm_J1_joint', 'right_arm_J2_joint', 'right_arm_J3_joint',
            'right_arm_J4_joint', 'right_arm_J5_joint', 'right_arm_J6_wrist_1_joint',
            'right_arm_J6_wrist_2_joint',
            'bozi_joint',
        ]
        for jname in expected_joints:
            self.assertIn(jname, j_limits, f'Missing joint limits for {jname}')
            conf = j_limits[jname]
            self.assertTrue(conf.get('has_velocity_limits', False))
            self.assertGreater(conf.get('max_velocity', 0.0), 0.0)
            self.assertTrue(conf.get('has_acceleration_limits', False))
            self.assertGreater(conf.get('max_acceleration', 0.0), 0.0)

        # Server measured J2 and J4 at 0.1 rad: assert joint_limits does not impose narrower position limits
        for jname in ['left_arm_J2_joint', 'right_arm_J2_joint', 'left_arm_J4_joint', 'right_arm_J4_joint']:
            conf = j_limits[jname]
            if conf.get('has_position_limits', False):
                self.assertLessEqual(conf.get('min_position', 0.0), 0.1, f'{jname} min_position violates 0.1 rad')
                self.assertGreaterEqual(conf.get('max_position', 2.0), 0.1, f'{jname} max_position violates 0.1 rad')

        # Pilz cartesian limits file must also exist
        pilz_file = PKG / 'config/pilz_cartesian_limits.yaml'
        self.assertTrue(pilz_file.is_file(), 'config/pilz_cartesian_limits.yaml must exist')
        pilz_data = yaml.safe_load(pilz_file.read_text())
        self.assertIn('cartesian_limits', pilz_data)

    def test_srdf_collision_exclusions_adjacent_and_subassemblies(self):
        """s01.srdf must exclude only truly adjacent links and same rigid subassembly links, preserving real self-collision."""
        srdf_path = PKG / 'config/s01.srdf'
        root = ET.parse(srdf_path).getroot()
        disables = root.findall('disable_collisions')
        self.assertGreater(len(disables), 0, 'SRDF must define disable_collisions tags')

        disabled_pairs = set()
        for d in disables:
            l1, l2 = d.get('link1'), d.get('link2')
            disabled_pairs.add(tuple(sorted([l1, l2])))
        self.assertEqual(len(disables), len(disabled_pairs),
                         'SRDF must not contain duplicate disable_collisions pairs')

        # 1. Truly adjacent kinematic links must be disabled
        kinematic_adjacents = [
            ('base_link', 'left_arm_base_Link'),
            ('left_arm_base_Link', 'left_arm_J1_link'),
            ('left_arm_J1_link', 'left_arm_J2_link'),
            ('left_arm_J2_link', 'left_arm_J3_link'),
            ('left_arm_J3_link', 'left_arm_J4_Link'),
            ('left_arm_J4_Link', 'left_arm_J5_Link'),
            ('left_arm_J5_Link', 'left_arm_J6_wrist_2_Link'),
            ('left_arm_J6_wrist_2_Link', 'left_arm_J6_wrist_1_Link'),
            ('left_arm_J6_wrist_1_Link', 'rohand_l_base_link'),
            ('base_link', 'right_arm_base_Link'),
            ('right_arm_base_Link', 'right_arm_J1_link'),
            ('right_arm_J1_link', 'right_arm_J2_link'),
            ('right_arm_J2_link', 'right_arm_J3_link'),
            ('right_arm_J3_link', 'right_arm_J4_link'),
            ('right_arm_J4_link', 'right_arm_J5_link'),
            ('right_arm_J5_link', 'right_arm_J6_wrist_2_Link'),
            ('right_arm_J6_wrist_2_Link', 'right_arm_J6_wrist_1_Link'),
            ('right_arm_J6_wrist_1_Link', 'rohand_r_base_link'),
            ('base_link', 'bozi_Link'),
            ('bozi_Link', 'pingmu_Link'),
            ('base_link', 'wheel_left_link'),
            ('base_link', 'wheel_right_link'),
        ]
        for l1, l2 in kinematic_adjacents:
            pair = tuple(sorted([l1, l2]))
            self.assertIn(pair, disabled_pairs, f'Kinematically adjacent pair {pair} must be disabled')

        # 2. Strict safety assertion: Cross-arm collisions (left arm vs right arm) must NOT be disabled
        left_arm_moving = {'left_arm_J1_link', 'left_arm_J2_link', 'left_arm_J3_link', 'left_arm_J4_Link',
                           'left_arm_J5_Link', 'left_arm_J6_wrist_2_Link', 'left_arm_J6_wrist_1_Link', 'rohand_l_base_link'}
        right_arm_moving = {'right_arm_J1_link', 'right_arm_J2_link', 'right_arm_J3_link', 'right_arm_J4_link',
                            'right_arm_J5_link', 'right_arm_J6_wrist_2_Link', 'right_arm_J6_wrist_1_Link', 'rohand_r_base_link'}
        for la in left_arm_moving:
            for ra in right_arm_moving:
                pair = tuple(sorted([la, ra]))
                self.assertNotIn(pair, disabled_pairs, f'Cross-arm collision {pair} must NOT be disabled')

        # 3. Strict safety assertion: Moving arm links vs body / wheels must NOT be disabled
        body_links = {'base_link', 'wheel_left_link', 'wheel_right_link', 'pingmu_Link'}
        for a in left_arm_moving | right_arm_moving:
            for b in body_links:
                pair = tuple(sorted([a, b]))
                self.assertNotIn(pair, disabled_pairs, f'Moving arm vs body collision {pair} must NOT be disabled')

        # 4. Exact contract: topology pairs plus two audited home-pose housing exceptions.
        doc = xacro.process_file(str(PKG / 'urdf/s01.urdf.xacro'), mappings={'backend': 'fortress', 'sim_wrist_camera_mount': 'true'})
        urdf_root = ET.fromstring(doc.toxml())
        allowed_set, pc_pairs, fixed_pairs, col_links = audit_srdf_collisions.compute_allowed_collision_pairs(urdf_root)

        expected_pairs = allowed_set | audit_srdf_collisions.EXPLICIT_ADJACENT_EXCEPTIONS
        self.assertEqual(disabled_pairs, expected_pairs,
                         f'SRDF disabled pairs must match the approved set (diff+: {disabled_pairs - expected_pairs}, diff-: {expected_pairs - disabled_pairs})')

        # Run mathematical collision topology audit script
        audit_res = audit_srdf_collisions.audit_srdf(PKG)
        self.assertTrue(audit_res['is_exact_match'])
        self.assertEqual(audit_res['unjustified_pairs'], 0)
        self.assertEqual(audit_res['missing_pairs'], 0)
        self.assertEqual(audit_res['duplicate_pairs'], 0)
        self.assertEqual(audit_res['total_srdf_pairs'], len(expected_pairs))
        self.assertEqual(audit_res['allowed_pairs_count'], len(allowed_set))
        self.assertEqual(audit_res['explicit_adjacent_exceptions'], 2)


class CmdVelArbitrationAndTeleopTests(unittest.TestCase):
    """Regression tests for cmd_vel arbitration priority, watchdog timeouts, and keyboard teleop safety."""

    def test_cmd_vel_arbitrator_priority_rules(self):
        """Teleop must preempt Nav2; timeout must smoothly fall back to Nav2 or zero stop."""
        arb = cmd_vel_arbitrator.VelocityArbitrator(teleop_timeout_s=0.5, nav_timeout_s=0.5)

        # Initial state: STOP (0.0, 0.0)
        state, vx, wz = arb.evaluate(now=100.0)
        self.assertEqual(state, cmd_vel_arbitrator.VelocityArbitrator.STATE_STOP)
        self.assertEqual((vx, wz), (0.0, 0.0))

        # Nav2 publishing: active state NAV
        arb.update_nav(0.3, 0.1, now=100.0)
        state, vx, wz = arb.evaluate(now=100.1)
        self.assertEqual(state, cmd_vel_arbitrator.VelocityArbitrator.STATE_NAV)
        self.assertAlmostEqual(vx, 0.3)
        self.assertAlmostEqual(wz, 0.1)

        # Teleop publishing: Priority 1 PREEMPTS Nav2
        arb.update_teleop(0.15, -0.2, now=100.2)
        state, vx, wz = arb.evaluate(now=100.3)
        self.assertEqual(state, cmd_vel_arbitrator.VelocityArbitrator.STATE_TELEOP)
        self.assertAlmostEqual(vx, 0.15)
        self.assertAlmostEqual(wz, -0.2)

        # Teleop still within 0.5s timeout: maintains TELEOP
        state, vx, wz = arb.evaluate(now=100.6)
        self.assertEqual(state, cmd_vel_arbitrator.VelocityArbitrator.STATE_TELEOP)

        # Teleop times out (>0.5s since 100.2): falls back to Nav2 if Nav2 received recently
        arb.update_nav(0.25, 0.0, now=100.7)
        state, vx, wz = arb.evaluate(now=100.8)
        self.assertEqual(state, cmd_vel_arbitrator.VelocityArbitrator.STATE_NAV)
        self.assertAlmostEqual(vx, 0.25)

        # Nav2 also times out (>0.5s since 100.7): falls back to STOP
        state, vx, wz = arb.evaluate(now=101.5)
        self.assertEqual(state, cmd_vel_arbitrator.VelocityArbitrator.STATE_STOP)
        self.assertEqual((vx, wz), (0.0, 0.0))

    def test_teleop_keyboard_speed_clamping_and_watchdog(self):
        """Keyboard teleop must enforce hard speed clamps and zero velocity on inactivity watchdog."""
        teleop = teleop_keyboard.KeyboardTeleopState(linear_speed=0.20, angular_speed=0.40, timeout_s=0.25)

        # Hard speed limit enforcement
        self.assertLessEqual(teleop.linear_speed, 0.30)
        self.assertLessEqual(teleop.angular_speed, 0.60)

        # Test forward motion (w)
        vx, wz = teleop.process_key('w', now=10.0)
        self.assertAlmostEqual(vx, 0.20)
        self.assertAlmostEqual(wz, 0.0)

        # Watchdog before timeout: maintains motion
        vx, wz = teleop.evaluate_watchdog(now=10.15)
        self.assertAlmostEqual(vx, 0.20)

        # Watchdog after timeout (>0.25s): zero velocity
        vx, wz = teleop.evaluate_watchdog(now=10.30)
        self.assertEqual((vx, wz), (0.0, 0.0))

        # Test turn motion (a)
        vx, wz = teleop.process_key('a', now=11.0)
        self.assertAlmostEqual(vx, 0.0)
        self.assertAlmostEqual(wz, 0.40)

        # Test stop key (space)
        vx, wz = teleop.process_key(' ', now=11.1)
        self.assertEqual((vx, wz), (0.0, 0.0))

        # Test exit key (q) returns None
        res = teleop.process_key('q', now=11.2)
        self.assertIsNone(res)
        self.assertEqual((teleop.current_linear_x, teleop.current_angular_z), (0.0, 0.0))

        # Speed adjustment clamp
        teleop.adjust_speeds(10.0, 10.0)
        self.assertEqual(teleop.linear_speed, teleop.MAX_LINEAR_SPEED)
        self.assertEqual(teleop.angular_speed, teleop.MAX_ANGULAR_SPEED)

    def test_nav_sim_arbitrator_and_no_cmd_vel_contention(self):
        """nav_sim.launch.py must remap Nav2 cmd_vel to /cmd_vel_nav and launch arbitrator to eliminate multi-publisher conflict."""
        nav_sim = (PKG / 'launch/nav_sim.launch.py').read_text()
        self.assertIn("cmd_vel_arbitrator.py", nav_sim)
        self.assertIn("SetRemap(src='/cmd_vel', dst='/cmd_vel_nav')", nav_sim)
        self.assertIn("'teleop_topic': '/cmd_vel_teleop'", nav_sim)
        self.assertIn("'nav_topic': '/cmd_vel_nav'", nav_sim)
        self.assertIn("'cmd_vel_out_topic': '/cmd_vel'", nav_sim)


if __name__ == '__main__':
    unittest.main()
