"""Exercise the actual startup functions without serial I/O or ROS processes.

Only launch action constructors/config lookup are substituted on macOS; the
functions are compiled directly from the launch source, not copied here.
"""
import ast
import math
from pathlib import Path
import types
import unittest


class Action:
    def __init__(self, **kwargs):
        self.kwargs = kwargs


class LogInfo(Action):
    pass


class TimerAction(Action):
    pass


class Node(Action):
    pass


class OpaqueFunction(Action):
    pass


class LaunchConfiguration:
    def __init__(self, name):
        self.name = name

    def perform(self, context):
        return context[self.name]


class StartupTest(unittest.TestCase):
    def setUp(self):
        source = Path(__file__).resolve().parents[1] / 'launch/uart_bms.launch.py'
        parsed = ast.parse(source.read_text())
        selected = [node for node in parsed.body if isinstance(node, ast.FunctionDef) and
                    node.name in ('_as_bool', '_retry_startup', '_launch_selected_driver')]
        self.now = 0.0
        self.present = False
        self.detect_calls = 0
        self.protocol = 'legacy'

        def detect(**kwargs):
            self.detect_calls += 1
            if isinstance(self.protocol, Exception):
                raise self.protocol
            return self.protocol

        self.namespace = {
            'math': math, 'time': types.SimpleNamespace(monotonic=lambda: self.now),
            'os': types.SimpleNamespace(path=types.SimpleNamespace(exists=lambda _: self.present)),
            '_detect_protocol': detect, 'LogInfo': LogInfo, 'TimerAction': TimerAction,
            'Node': Node, 'OpaqueFunction': OpaqueFunction, 'LaunchConfiguration': LaunchConfiguration,
        }
        exec(compile(ast.Module(body=selected, type_ignores=[]), str(source), 'exec'), self.namespace)
        self.context = dict(protocol='auto', serial_port='/dev/tty_bms', log_level='info',
                            startup_timeout='30', startup_retry_interval='2', baud_rate='9600',
                            detect_timeout='0.8', detect_retries='2', rs485_use_dtr_direction='true',
                            rs485_tx_active_high='false', rs485_pre_tx_delay_us='10000',
                            rs485_post_tx_delay_us='10000')

    def start(self):
        return self.namespace['_launch_selected_driver'](self.context, 'config.yaml')

    def retry(self, actions):
        timers = [action for action in actions if isinstance(action, TimerAction)]
        self.assertEqual(len(timers), 1)
        timer = timers[0]
        opaque = timer.kwargs['actions'][0]
        return opaque.kwargs['function'](self.context, **opaque.kwargs['kwargs'])

    def test_device_appears_later_starts_once_without_initial_probe(self):
        waiting = self.start()
        self.assertEqual(self.detect_calls, 0)
        self.now, self.present = 2.0, True
        ready = self.retry(waiting)
        nodes = [action for action in ready if isinstance(action, Node)]
        self.assertEqual(len(nodes), 1)
        self.assertEqual(nodes[0].kwargs['executable'], 'uart_bms_node')
        self.assertFalse(any(isinstance(action, TimerAction) for action in ready))

    def test_deadline_does_not_reset_and_stops_retrying(self):
        waiting = self.start()
        self.now = 29.5
        final_wait = self.retry(waiting)
        self.assertEqual(final_wait[1].kwargs['period'], 0.5)
        self.now = 30.0
        stopped = self.retry(final_wait)
        self.assertEqual(len(stopped), 1)
        self.assertIn('NOT started', stopped[0].kwargs['msg'])
        self.assertEqual(self.detect_calls, 0)

    def test_probe_error_then_recovery(self):
        self.present = True
        self.protocol = OSError('device disappeared')
        waiting = self.start()
        self.protocol, self.now = 'kvms', 2
        ready = self.retry(waiting)
        self.assertEqual(ready[1].kwargs['executable'], 'uart_bms_kvms_node')

    def test_no_valid_response_retries_without_guessing_protocol(self):
        self.present, self.protocol = True, None
        waiting = self.start()
        self.assertTrue(any(isinstance(action, TimerAction) for action in waiting))
        self.assertFalse(any(isinstance(action, Node) for action in waiting))

    def test_invalid_budget_interval_or_protocol_never_probe(self):
        for field, value in (('startup_timeout', 'nan'), ('startup_timeout', '0'),
                             ('startup_timeout', '121'), ('startup_retry_interval', '0'),
                             ('startup_retry_interval', 'inf'), ('detect_timeout', 'inf'),
                             ('detect_retries', '0'), ('protocol', 'unknown')):
            with self.subTest(field=field, value=value):
                previous = self.context[field]
                self.context[field] = value
                self.assertEqual(len(self.start()), 1)
                self.context[field] = previous
        self.assertEqual(self.detect_calls, 0)

    def test_late_success_does_not_start_after_deadline(self):
        self.present = True
        def late(**kwargs):
            self.assertEqual(kwargs['deadline'], 30.0)
            self.now = 33.2
            return 'legacy'
        self.namespace['_detect_protocol'] = late
        actions = self.start()
        self.assertEqual(len(actions), 1)
        self.assertIn('NOT started', actions[0].kwargs['msg'])

    def test_explicit_protocol_still_waits_for_device_and_skips_probe(self):
        self.context['protocol'] = 'kvms'
        waiting = self.start()
        self.present, self.now = True, 2
        ready = self.retry(waiting)
        self.assertEqual(ready[1].kwargs['executable'], 'uart_bms_kvms_node')
        self.assertEqual(self.detect_calls, 0)


if __name__ == '__main__':
    unittest.main()
