# Copyright 2018 Lucas Walter
# All rights reserved.
#
# Software License Agreement (BSD License 2.0)
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions
# are met:
#
#  * Redistributions of source code must retain the above copyright
#    notice, this list of conditions and the following disclaimer.
#  * Redistributions in binary form must reproduce the above
#    copyright notice, this list of conditions and the following
#    disclaimer in the documentation and/or other materials provided
#    with the distribution.
#  * Neither the name of Lucas Walter nor the names of its
#    contributors may be used to endorse or promote products derived
#    from this software without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
# "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
# LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
# FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
# COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
# INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
# BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
# LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
# CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
# LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
# ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.

import argparse
import os
import re
import subprocess
from pathlib import Path  # noqa: E402
import sys
from ament_index_python.packages import get_package_share_directory
# Hack to get relative import of .camera_config file working
dir_path = os.path.dirname(os.path.realpath(__file__))
sys.path.append(dir_path)

from launch import LaunchDescription  # noqa: E402
from launch.actions import GroupAction  # noqa: E402
from launch_ros.actions import Node  # noqa: E402


# USB VID:PID -> parameter file for the rear camera. The parameter files are NOT
# interchangeable: every camera has different control ranges and writing an
# out-of-range value can lock the device up until it is physically replugged.
CAMERA_CONFIGS = (
    ('1bca:207a', 'rear_camera_unison.yaml'),     # Unison Technology RGB Cam
    ('32e6:9005', 'rear_camera_icspring.yaml'),   # icSpring
)

# Used when no known rear camera is on the bus (e.g. 0c45:6366).
DEFAULT_CAMERA_CONFIG = 'rear_camera.yaml'


def detect_camera_config():
    """Return the parameter file matching the rear camera that is plugged in."""
    try:
        result = subprocess.run(['lsusb'], capture_output=True, text=True, timeout=5)
        present = {usb_id.lower() for usb_id in
                   re.findall(r'\b[0-9a-fA-F]{4}:[0-9a-fA-F]{4}\b', result.stdout)}
    except Exception:
        present = set()

    filename = next((f for usb_id, f in CAMERA_CONFIGS if usb_id in present),
                    DEFAULT_CAMERA_CONFIG)
    return os.path.join(get_package_share_directory('robot_bringup'), 'param', filename)


camera_config = detect_camera_config()
print('[camera_rear.launch] using rear camera parameters: {}'.format(camera_config))


def generate_launch_description():
    ld = LaunchDescription()

    parser = argparse.ArgumentParser(description='usb_cam demo')
    parser.add_argument('-n', '--node-name', dest='node_name', type=str,
                        help='name for device', default='usb_cam')

    camera_nodes = [
        Node(
            prefix=["taskset -c 3-7"],
            package='usb_cam', executable='usb_cam_node_exe', output='screen',
            name='usb_cam_node',
            namespace="rear_camera",
            parameters=[camera_config],
        )
    ]

    camera_group = GroupAction(camera_nodes)

    ld.add_action(camera_group)
    return ld
    