#!/usr/bin/env python3
"""Drive a collidable test obstacle with Fortress pose commands on a bounded periodic path."""
import math
import subprocess
import time


def main():
    start = time.monotonic()
    while True:
        y = 2.0 + math.sin((time.monotonic() - start) * 0.3)
        # This is a scripted kinematic disturbance, not a locomotion / pedestrian model.
        request = f'name: "movable_obstacle", position: {{x: 2.0, y: {y:.4f}, z: 0.4}}'
        result = subprocess.run(['ign', 'service', '-s', '/world/showroom/set_pose',
            '--reqtype', 'ignition.msgs.Pose', '--reptype', 'ignition.msgs.Boolean',
            '--timeout', '1000', '--req', request], capture_output=True, text=True, timeout=3, check=True)
        if 'true' not in result.stdout:
            raise RuntimeError(f'Obstacle pose update failed: {result.stdout} {result.stderr}')
        time.sleep(0.1)


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        pass
