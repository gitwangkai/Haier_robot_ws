import array
import fcntl
import os
import select
import termios
import time

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


KVMS_REQUEST = bytes.fromhex('81 03 00 00 00 7F 1B EA')
LEGACY_REQUEST = bytes.fromhex('DD A5 03 00 FF FD 77')


def _as_bool(value):
    return value.strip().lower() in ('1', 'true', 'yes', 'on')


def _crc16_modbus(data):
    crc = 0xFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ 0xA001 if crc & 1 else crc >> 1
    return crc


def _has_valid_kvms_response(data):
    for start in range(max(0, len(data) - 4)):
        if data[start:start + 2] == b'\x51\x83' and len(data) >= start + 5:
            frame = data[start:start + 5]
            crc = _crc16_modbus(frame[:-2])
            if frame[-2] == (crc & 0xFF) and frame[-1] == (crc >> 8):
                return True
        if data[start:start + 2] != b'\x51\x03' or len(data) < start + 3:
            continue
        frame_size = 3 + data[start + 2] + 2
        if len(data) < start + frame_size:
            continue
        frame = data[start:start + frame_size]
        crc = _crc16_modbus(frame[:-2])
        if frame[-2] == (crc & 0xFF) and frame[-1] == (crc >> 8):
            return True
    return False


def _has_valid_legacy_response(data):
    for start in range(len(data)):
        if data[start:start + 2] != b'\xDD\x03' or len(data) < start + 4:
            continue
        frame_size = 7 + data[start + 3]
        if len(data) < start + frame_size:
            continue
        frame = data[start:start + frame_size]
        if frame[-1] != 0x77:
            continue
        checksum = (-sum(frame[2:-3])) & 0xFFFF
        received = (frame[-3] << 8) | frame[-2]
        if checksum == received:
            return True
    return False


def _configure_serial(fd, baud_rate):
    baud_map = {
        9600: termios.B9600,
        19200: termios.B19200,
        38400: termios.B38400,
        57600: termios.B57600,
        115200: termios.B115200,
    }
    if baud_rate not in baud_map:
        raise RuntimeError(f'Unsupported detection baud rate: {baud_rate}')

    attrs = termios.tcgetattr(fd)
    attrs[0] = 0
    attrs[1] = 0
    attrs[2] &= ~(termios.PARENB | termios.CSTOPB | termios.CSIZE)
    attrs[2] |= termios.CS8 | termios.CLOCAL | termios.CREAD
    if hasattr(termios, 'CRTSCTS'):
        attrs[2] &= ~termios.CRTSCTS
    attrs[3] = 0
    attrs[4] = baud_map[baud_rate]
    attrs[5] = baud_map[baud_rate]
    attrs[6][termios.VMIN] = 0
    attrs[6][termios.VTIME] = 0
    termios.tcsetattr(fd, termios.TCSANOW, attrs)


def _set_dtr(fd, asserted):
    flag = array.array('i', [termios.TIOCM_DTR])
    request = termios.TIOCMBIS if asserted else termios.TIOCMBIC
    fcntl.ioctl(fd, request, flag, True)


def _read_response(fd, timeout, validator):
    deadline = time.monotonic() + timeout
    response = bytearray()
    while time.monotonic() < deadline:
        remaining = deadline - time.monotonic()
        readable, _, _ = select.select([fd], [], [], max(0.0, remaining))
        if not readable:
            break
        chunk = os.read(fd, 512)
        if chunk:
            response.extend(chunk)
            if validator(response):
                return True
    return validator(response)


def _probe(fd, request, validator, timeout, use_dtr, tx_active_high,
           pre_tx_delay, post_tx_delay):
    termios.tcflush(fd, termios.TCIOFLUSH)
    if use_dtr:
        _set_dtr(fd, tx_active_high)
        time.sleep(pre_tx_delay)
    os.write(fd, request)
    termios.tcdrain(fd)
    if use_dtr:
        time.sleep(post_tx_delay)
        _set_dtr(fd, not tx_active_high)
    return _read_response(fd, timeout, validator)


def _wait_for_device(serial_port, wait_s):
    """开机时 CH9344 枚举较慢，/dev/tty_bms 可能晚于 launch 出现。"""
    deadline = time.monotonic() + max(0.0, wait_s)
    while True:
        if os.path.exists(serial_port):
            return True
        if time.monotonic() >= deadline:
            return False
        time.sleep(0.2)


def _detect_protocol(serial_port, baud_rate, timeout, retries, use_dtr,
                     tx_active_high, pre_tx_delay, post_tx_delay,
                     device_wait=30.0):
    if not _wait_for_device(serial_port, device_wait):
        raise RuntimeError(
            f'{serial_port} not found within {device_wait:.0f}s')
    fd = os.open(serial_port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    try:
        _configure_serial(fd, baud_rate)
        if use_dtr:
            _set_dtr(fd, not tx_active_high)

        probes = (
            ('kvms', KVMS_REQUEST, _has_valid_kvms_response),
            ('legacy', LEGACY_REQUEST, _has_valid_legacy_response),
        )
        for _ in range(retries):
            for protocol, request, validator in probes:
                if _probe(
                        fd, request, validator, timeout, use_dtr,
                        tx_active_high, pre_tx_delay, post_tx_delay):
                    return protocol
        return None
    finally:
        if use_dtr:
            try:
                _set_dtr(fd, not tx_active_high)
            except OSError:
                pass
        os.close(fd)


def _launch_selected_driver(context, config_file):
    protocol = LaunchConfiguration('protocol').perform(context).lower()
    serial_port = LaunchConfiguration('serial_port').perform(context)
    log_level = LaunchConfiguration('log_level').perform(context)

    if protocol == 'auto':
        try:
            protocol = _detect_protocol(
                serial_port=serial_port,
                baud_rate=int(LaunchConfiguration('baud_rate').perform(context)),
                timeout=float(LaunchConfiguration('detect_timeout').perform(context)),
                retries=int(LaunchConfiguration('detect_retries').perform(context)),
                device_wait=float(
                    LaunchConfiguration('device_wait').perform(context)),
                use_dtr=_as_bool(
                    LaunchConfiguration('rs485_use_dtr_direction').perform(context)),
                tx_active_high=_as_bool(
                    LaunchConfiguration('rs485_tx_active_high').perform(context)),
                pre_tx_delay=int(
                    LaunchConfiguration('rs485_pre_tx_delay_us').perform(context)) / 1e6,
                post_tx_delay=int(
                    LaunchConfiguration('rs485_post_tx_delay_us').perform(context)) / 1e6,
            )
        except (OSError, RuntimeError, ValueError) as error:
            return [LogInfo(msg=f'BMS protocol detection failed: {error}')]

    executables = {
        'legacy': 'uart_bms_node',
        'kvms': 'uart_bms_kvms_node',
    }
    executable = executables.get(protocol)
    if executable is None:
        return [LogInfo(msg=f'Unsupported BMS protocol: {protocol}')]

    return [
        LogInfo(msg=f'Detected BMS protocol: {protocol}; starting {executable}'),
        Node(
            package='uart_bms',
            executable=executable,
            name='uart_bms_node',
            output='screen',
            parameters=[config_file, {'serial_port': serial_port}],
            arguments=['--ros-args', '--log-level', log_level],
            emulate_tty=True,
        ),
    ]


def generate_launch_description():
    pkg_share = get_package_share_directory('uart_bms')
    config_file = os.path.join(pkg_share, 'config', 'uart_bms.yaml')

    return LaunchDescription([
        DeclareLaunchArgument('log_level', default_value='info'),
        DeclareLaunchArgument('protocol', default_value='auto',
                              description='auto, legacy, or kvms'),
        DeclareLaunchArgument('serial_port', default_value='/dev/tty_bms'),
        DeclareLaunchArgument('baud_rate', default_value='9600'),
        DeclareLaunchArgument('detect_timeout', default_value='0.8'),
        DeclareLaunchArgument('detect_retries', default_value='2'),
        DeclareLaunchArgument('device_wait', default_value='30.0',
                              description='等待串口设备出现的最大秒数'),
        DeclareLaunchArgument('rs485_use_dtr_direction', default_value='true'),
        DeclareLaunchArgument('rs485_tx_active_high', default_value='false'),
        DeclareLaunchArgument('rs485_pre_tx_delay_us', default_value='10000'),
        DeclareLaunchArgument('rs485_post_tx_delay_us', default_value='10000'),
        OpaqueFunction(
            function=_launch_selected_driver,
            kwargs={'config_file': config_file},
        ),
    ])


