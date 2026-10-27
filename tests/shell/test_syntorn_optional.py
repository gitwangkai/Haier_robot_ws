#!/usr/bin/env python3
"""Isolated test: syntorn_motor must be optional, and must never be faked.

Background
----------
robot_timer.launch.py -> sensor_driver.launch.py -> chassis_driver.launch.py, and
chassis_driver.launch.py used to call

    get_package_share_directory('syntorn_motor')

inside generate_launch_description(), i.e. unconditionally. syntorn_motor carries
no build recipe in this workspace (COLCON_IGNORE, no CMakeLists.txt, no sources),
so a clean merged build has no install/syntorn_motor and the whole bringup would
die in that file - even on hardware that only ever needs zlac8015d_ros2.

This test imports the REAL launch file with stubbed ROS modules and asserts:
  S1  generate works when only zlac8015d_ros2 is installed
  S2  generate does not even look up syntorn_motor in that case
  S3  asking for syntorn without the package yields an explicit error, no Node
  S4  asking for zlac yields the Node with the zlac config path
  S5  the auto path with a failed probe falls back per parameter, not silently

Run: tests/shell/test_syntorn_optional.py
"""
import importlib.util
import os
import sys
import tempfile

WS = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
LAUNCH_FILE = os.path.join(WS, 'src/robot_bringup/launch/chassis_driver.launch.py')

fails = 0


def check(ok, label, detail=''):
    global fails
    if ok:
        print('  PASS  %s%s' % (label, (' :: ' + detail) if detail else ''))
    else:
        print('  FAIL  %s%s' % (label, (' :: ' + detail) if detail else ''))
        fails += 1


STUB_SOURCES = {
    'ament_index_python/__init__.py': '',
    'ament_index_python/packages.py': '''
import os

LOOKUPS = []


class PackageNotFoundError(LookupError):
    pass


def get_package_share_directory(name):
    LOOKUPS.append(name)
    installed = os.environ.get('STUB_INSTALLED_PACKAGES', '').split(',')
    if name not in [p for p in installed if p]:
        raise PackageNotFoundError(
            "package '%s' not found, searching: %s" % (name, installed))
    return '/stub/install/share/%s' % name
''',
    'can_msgs/__init__.py': '',
    'can_msgs/msg.py': '''
class Frame(object):
    def __init__(self):
        self.id = 0
        self.dlc = 0
        self.data = []
''',
    'launch/__init__.py': '''
class LaunchDescription(object):
    def __init__(self, entities=None):
        self.entities = entities or []
''',
    'launch/actions.py': '''
class DeclareLaunchArgument(object):
    def __init__(self, name, default_value=None, description=None, **kwargs):
        self.name = name
        self.default_value = default_value


class LogInfo(object):
    def __init__(self, msg='', **kwargs):
        self.msg = msg

    def __repr__(self):
        return 'LogInfo(%r)' % self.msg


class OpaqueFunction(object):
    def __init__(self, function=None, kwargs=None):
        self.function = function
        self.kwargs = kwargs or {}

    def call(self, context):
        if self.kwargs:
            return self.function(context, **self.kwargs)
        return self.function(context)


class TimerAction(object):
    def __init__(self, period=None, actions=None, **kwargs):
        self.period = period
        self.actions = actions or []
''',
    'launch/substitutions.py': '''
class LaunchConfiguration(object):
    def __init__(self, name, default=None):
        self.name = name
        self.default = default

    def perform(self, context):
        return context.get(self.name, self.default)
''',
    'launch_ros/__init__.py': '',
    'launch_ros/actions.py': '''
class Node(object):
    def __init__(self, **kwargs):
        self.kwargs = kwargs

    def __repr__(self):
        return 'Node(%s)' % self.kwargs.get('package')
''',
    'rclpy/__init__.py': '''
class _StubError(RuntimeError):
    pass


def init(**kwargs):
    # The probe cannot run without a ROS graph; the launch file must handle that.
    raise _StubError('rclpy is stubbed in this test')
''',
    'rclpy/context.py': '''
class Context(object):
    def shutdown(self):
        pass
''',
    'rclpy/executors.py': '''
class SingleThreadedExecutor(object):
    def __init__(self, context=None):
        pass

    def add_node(self, node):
        pass

    def spin_once(self, timeout_sec=None):
        pass

    def remove_node(self, node):
        pass

    def shutdown(self):
        pass
''',
}


def build_stubs(root):
    for rel, body in STUB_SOURCES.items():
        path = os.path.join(root, rel)
        os.makedirs(os.path.dirname(path), exist_ok=True)
        with open(path, 'w') as handle:
            handle.write(body)


def load_launch_module(installed, path=None):
    os.environ['STUB_INSTALLED_PACKAGES'] = ','.join(installed)
    for name in ('ament_index_python.packages', 'launch.actions', 'launch.substitutions',
                 'launch_ros.actions', 'can_msgs.msg', 'launch', 'rclpy'):
        sys.modules.pop(name, None)
    spec = importlib.util.spec_from_file_location('chassis_driver_launch',
                                                  path or LAUNCH_FILE)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def default_context(overrides=None):
    ctx = {
        'frame_id': 'body',
        'rate': '200.0',
        'chassis_motor_type': 'auto',
        'chassis_can_interface': 'can3',
        'chassis_probe_timeout': '0.3',
        'chassis_probe_retries': '2',
        'chassis_bridge_wait_timeout': '3.0',
        'chassis_probe_fallback': 'zlac',
    }
    ctx.update(overrides or {})
    return ctx


def opaque_of(description):
    for entity in description.entities:
        actions = getattr(entity, 'actions', None)
        if actions:
            for action in actions:
                if isinstance(action, __import__('launch.actions', fromlist=['x']).OpaqueFunction):
                    return action
    raise AssertionError('no OpaqueFunction found in the launch description')


def main():
    import argparse
    parser = argparse.ArgumentParser()
    parser.add_argument('--control', default='',
                        help='pre-fix copy of chassis_driver.launch.py; must fail to generate')
    args = parser.parse_args()

    sandbox = tempfile.mkdtemp(prefix='haier-syntorn-')
    build_stubs(sandbox)
    sys.path.insert(0, sandbox)
    try:
        if args.control:
            print('== S0: the pre-fix launch file must fail without syntorn_motor ==')
            old = load_launch_module(['zlac8015d_ros2'], path=args.control)
            try:
                old.generate_launch_description()
                check(False, 'S0: pre-fix file was expected to fail, but generated')
            except Exception as error:                  # noqa: BLE001 - expected
                check(type(error).__name__ == 'PackageNotFoundError',
                      'S0: pre-fix file raised PackageNotFoundError',
                      '%s: %s' % (type(error).__name__, error))

        print('== S1/S2: only zlac8015d_ros2 installed ==')
        module = load_launch_module(['zlac8015d_ros2', 'ros2socketcan_bridge'])
        lookup_module = sys.modules['ament_index_python.packages']
        lookup_module.LOOKUPS[:] = []
        try:
            description = module.generate_launch_description()
            ok = True
            err = ''
        except Exception as error:                       # noqa: BLE001 - the point
            ok = False
            err = '%s: %s' % (type(error).__name__, error)
            description = None
        check(ok, 'S1: generate_launch_description succeeds without syntorn_motor', err)
        check('syntorn_motor' not in lookup_module.LOOKUPS,
              'S2: generate no longer resolves syntorn_motor at build time',
              str(lookup_module.LOOKUPS))
        check('zlac8015d_ros2' not in lookup_module.LOOKUPS,
              'S2: symmertically, zlac is resolved lazily as well',
              str(lookup_module.LOOKUPS))

        print('== S3: syntorn requested but not installed ==')
        opaque = opaque_of(description)
        actions = opaque.call(default_context({'chassis_motor_type': 'syntorn'}))
        nodes = [a for a in actions if a.__class__.__name__ == 'Node']
        messages = ' '.join(getattr(a, 'msg', '') for a in actions)
        check(not nodes, 'S3: no driver node is started', str(nodes))
        check('syntorn' in messages and 'not installed' in messages,
              'S3: the refusal is explicit in the log', messages)

        print('== S4: zlac requested and installed ==')
        actions = opaque.call(default_context({'chassis_motor_type': 'zlac'}))
        nodes = [a for a in actions if a.__class__.__name__ == 'Node']
        check(len(nodes) == 1, 'S4: exactly one driver node is started', str(nodes))
        if nodes:
            params = nodes[0].kwargs.get('parameters') or []
            config = [p for p in params if isinstance(p, str)]
            check(config and 'zlac8015d_ros2' in config[0],
                  'S4: the zlac config path is used', str(config))

        print('== S5: auto probe fails, fallback parameter decides ==')
        actions = opaque.call(default_context(
            {'chassis_motor_type': 'auto', 'chassis_probe_fallback': 'zlac'}))
        nodes = [a for a in actions if a.__class__.__name__ == 'Node']
        messages = ' '.join(getattr(a, 'msg', '') for a in actions)
        check(len(nodes) == 1, 'S5: the documented fallback starts one node', str(nodes))
        check('falling back to zlac' in messages,
              'S5: the fallback is logged, not silent', messages)
        actions = opaque.call(default_context(
            {'chassis_motor_type': 'auto', 'chassis_probe_fallback': 'none'}))
        nodes = [a for a in actions if a.__class__.__name__ == 'Node']
        check(not nodes, 'S5: fallback=none starts no driver', str(nodes))
    finally:
        sys.path.remove(sandbox)
        import shutil
        shutil.rmtree(sandbox, ignore_errors=True)

    print()
    if fails == 0:
        print('syntorn optional tests: PASS')
        return 0
    print('syntorn optional tests: FAIL (%d failure(s))' % fails)
    return 1


if __name__ == '__main__':
    sys.exit(main())
