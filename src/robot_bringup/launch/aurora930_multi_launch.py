import os
import re
import logging

from launch import LaunchDescription
from launch.actions import OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

logger = logging.getLogger(__name__)


def _ws_root():
    """Workspace root of this launch file, without assuming an absolute site path."""
    here = os.path.dirname(os.path.realpath(__file__))
    # src/robot_bringup/launch -> workspace root; install/.../launch -> workspace root
    for _ in range(4):
        if os.path.isdir(os.path.join(here, 'src')) or os.path.isdir(os.path.join(here, 'install')):
            return here
        parent = os.path.dirname(here)
        if parent == here:
            break
        here = parent
    return os.environ.get('HAIER_WS', os.path.dirname(os.path.dirname(os.path.realpath(__file__))))


def resolve_site_file(relpath, share_pkg=None):
    """Resolve a site file inside THIS workspace.

    The legacy launch files hard-coded /home/aidlux/Haier_robot_ws/..., which stops
    existing once the factory tree is isolated. Resolution order preserves the exact
    bytes the robot used:

      1. explicit override
      2. <workspace>/<relpath>       (site value captured in config/site_paths.yaml)
      3. <share of share_pkg>/...    (installed copy)
    """
    override = os.environ.get('HAIER_EXTRINSIC_UP' if 'up_' in relpath else 'HAIER_EXTRINSIC_DOWN')
    if override and os.path.isfile(override):
        return override
    candidate = os.path.join(_ws_root(), relpath)
    if os.path.isfile(candidate):
        return candidate
    if share_pkg:
        try:
            from ament_index_python.packages import get_package_share_directory
            installed = os.path.join(get_package_share_directory(share_pkg), 'config',
                                     os.path.basename(relpath))
            if os.path.isfile(installed):
                return installed
        except Exception:  # pragma: no cover - share lookup is best effort
            pass
    logger.warning('extrinsic file not found: %s (workspace %s)', relpath, _ws_root())
    return candidate



def find_usb_port_by_suffix(suffix):
    """
    Find the full USB port path (e.g. '3-3.1.3') by the fixed final port number suffix
    and the device's vendor:product ID (3251:1930).
    The suffix is the last segment after the final dot, which doesn't change
    because the camera is plugged into a fixed port on the last hub.

    Returns the full path string, or the hardcoded fallback if not found.
    """
    fallback = {
        '3': '3-3.1.3',
        '4': '3-3.1.4',
    }
    target_vid = '3251'
    target_pid = '1930'

    def _match_device_id(dev_path):
        """Check if the USB device at dev_path matches the target vendor:product ID."""
        try:
            with open(os.path.join(dev_path, 'idVendor')) as f:
                vid = f.read().strip()
            with open(os.path.join(dev_path, 'idProduct')) as f:
                pid = f.read().strip()
            return vid == target_vid and pid == target_pid
        except (IOError, OSError):
            return False

    # Method 1: /sys/bus/usb/devices/ — filter by device ID + port suffix
    sys_usb = '/sys/bus/usb/devices/'
    if os.path.isdir(sys_usb):
        for entry in os.listdir(sys_usb):
            match = re.match(r'^(\d+-\d+(?:\.\d+)+)$', entry)
            if match:
                port_path = match.group(1)
                if port_path.endswith('.' + suffix):
                    dev_path = os.path.join(sys_usb, entry)
                    if _match_device_id(dev_path):
                        logger.info(f"Found USB port for suffix .{suffix}: {port_path} (vid:pid={target_vid}:{target_pid})")
                        return port_path

    # Method 2: /dev/v4l/by-path/ symlinks
    v4l_by_path = '/dev/v4l/by-path/'
    if os.path.isdir(v4l_by_path):
        for entry in os.listdir(v4l_by_path):
            match = re.search(r'platform-(\d+-\d+(?:\.\d+)*)-', entry)
            if match:
                port_path = match.group(1)
                if port_path.endswith('.' + suffix):
                    logger.info(f"Found USB port for suffix .{suffix}: {port_path} (via v4l by-path)")
                    return port_path

    logger.warning(
        f"Could not auto-detect USB port for suffix .{suffix}, "
        f"falling back to {fallback.get(suffix, 'unknown')}"
    )
    return fallback.get(suffix, '')


def _make_node_params(boot_order, usb_port_suffix):
    """Build the parameter dict for a single aurora930 node."""
    usb_port = find_usb_port_by_suffix(usb_port_suffix)
    return {
        "rgb_enable": True,
        "ir_enable": True,
        "depth_enable": True,
        "point_cloud_enable": True,
        "pointcloud_backend": "opencl",
        "pointcloud_source": "depth_opencl",
        "pointcloud_downsample": 2,
        "neighbor_filter_enable": True,
        "neighbor_depth_diff": 0.08,
        "neighbor_min_count": 3,
        "temporal_filter_enable": True,
        "temporal_depth_diff": 0.10,
        "pointcloud_roi_enable": False,
        "pointcloud_roi_x_min": -2.0,
        "pointcloud_roi_x_max": 2.0,
        "pointcloud_roi_y_min": 0.05,
        "pointcloud_roi_y_max": 0.8,
        "pointcloud_roi_z_min": 0.05,
        "pointcloud_roi_z_max": 10.0,
        "rgbd_enable": False,
        "boot_order": boot_order,
        "ir_fps": 15,
        "rgb_fps": 15,
        "exposure_enable": False,
        "exposure_time": 1,
        "gain_enable": False,
        "gain_value": 20,
        "usb_port_number": usb_port,
        "serial_number": "",
        "threshold_size": 110,
        "depth_correction": True,
        "align_mode": True,
        "laser_power": 1.0,
        "minimum_filter_depth_value": 250,
        "maximum_filter_depth_value": 3000,
        "resolution_mode_index": 2,
        "log_dir": "/tmp/",
        "stream_sdk_log_enable": False,
        "heart_enable": False,
        "update_file_path": "",
    }


def launch_setup(context, *args, **kwargs):
    return [
        Node(
            package="deptrum-ros-driver-aurora930",
            executable="aurora930_node",
            namespace="aurora_1",
            respawn_delay=1.0,
            prefix=["taskset -c 3-7"],
            parameters=[_make_node_params(boot_order=1, usb_port_suffix='3')],
            arguments=None,
            output="screen",
        ),
        Node(
            package="deptrum-ros-driver-aurora930",
            executable="aurora930_node",
            namespace="aurora_2",
            respawn_delay=5.0,
            prefix=["taskset -c 3-7"],
            parameters=[_make_node_params(boot_order=2, usb_port_suffix='4'),
                    {"enable_scale_correction": True,
                     "scale_calib_yaml": resolve_site_file(
                         os.path.join('config', 'up_rgbd2_extrinsic.yaml'),
                         share_pkg='rgbd_calibration')}],
            arguments=None,
            output="screen",
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        OpaqueFunction(function=launch_setup),
    ])
