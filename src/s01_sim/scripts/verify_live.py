#!/usr/bin/env python3
"""Read-only acceptance of eight real image feeds and five live sensor streams."""
import argparse
import json
import time
from urllib.request import urlopen

CAMERAS = ('head', 'left_wrist', 'wrist', 'depth_down_rgb', 'depth_down_depth',
           'depth_up_rgb', 'depth_up_depth', 'rear')
SENSORS = ('scan', 'depth_down_points', 'depth_up_points', 'ultrasonic', 'odom')


def check(base_url):
    def snapshot():
        with urlopen(base_url + '/api/telemetry', timeout=10) as response:
            return json.load(response)

    before = snapshot()
    time.sleep(3)
    after = snapshot()
    failures = []
    for group, keys in (('cameras', CAMERAS), ('sensors', SENSORS)):
        for key in keys:
            old = before.get(group, {}).get(key, {})
            new = after.get(group, {}).get(key, {})
            fresh = (new.get('status') == 'ok' and new.get('received') and
                     new.get('stamp', 0) is not None and
                     new['stamp'] > (old.get('stamp') or 0))
            if not fresh:
                failures.append(f'{group}/{key}: missing, stale, or not advancing')
    for key in CAMERAS:
        with urlopen(base_url + '/image/' + key, timeout=10) as response:
            data = response.read()
            if response.headers.get_content_type() != 'image/jpeg' or not data.startswith(b'\xff\xd8'):
                failures.append(f'{key}: not a JPEG camera frame')
    if not after.get('nav2', {}).get('lifecycle_active'):
        failures.append('Nav2 required lifecycle nodes are not all active')
    print(json.dumps({'passed': not failures, 'failures': failures,
                      'telemetry': after}, indent=2))
    return 1 if failures else 0


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--url', default='http://127.0.0.1:8080')
    args = parser.parse_args()
    raise SystemExit(check(args.url.rstrip('/')))
