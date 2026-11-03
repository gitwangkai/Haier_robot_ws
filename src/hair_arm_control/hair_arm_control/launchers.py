import os
import sys

# 必须先于 rclpy：RMW_IMPLEMENTATION=rmw_cyclonedds_cpp 时，import rclpy 会先
# 加载系统 libcrypto.so.3；conda 的 _ssl 需要 OPENSSL_3.3.0+，顺序反了会 ImportError。
import ssl  # noqa: F401

import rclpy


def _ensure_web_conda_runtime():
    """两个 Web 节点强制使用 conda 解释器。

    ``ros2 run`` / ``ros2 launch`` 执行的是 console script，其 shebang 是构建时的
    系统 python。这里在 ``rclpy.init()`` 之前 re-exec 到 conda python，
    保证 flask / openssl 都来自 conda 环境（ros2 launch 里带 conda 前缀时不会触发）。
    """
    if os.environ.get('HAIR_WEB_CONDA_REEXEC'):
        return
    try:
        from hair_arm_control.web_view.conda_env import CONDA_PYTHON
    except Exception:
        return
    try:
        if os.path.realpath(sys.executable) == os.path.realpath(CONDA_PYTHON):
            return
    except OSError:
        return
    if not os.path.exists(CONDA_PYTHON):
        return

    # 剔除 LD_PRELOAD 里的系统 openssl，否则 conda 的 _ssl 会报 OPENSSL_3.3.0 缺失
    preload = os.environ.get('LD_PRELOAD', '')
    if preload:
        kept = [p for p in preload.split()
                if 'libcrypto' not in p and 'libssl' not in p]
        if kept:
            os.environ['LD_PRELOAD'] = ' '.join(kept)
        else:
            os.environ.pop('LD_PRELOAD', None)

    os.environ['HAIR_WEB_CONDA_REEXEC'] = '1'
    os.execv(CONDA_PYTHON,
             [CONDA_PYTHON, os.path.abspath(sys.argv[0])] + sys.argv[1:])


def run_servo_control():
    from hair_arm_control.servo_control_node import main as servo_main
    servo_main()


def run_fisheye_bluetooth():
    from hair_arm_control.fisheye_bluetooth_node import main as fisheye_bluetooth_main
    fisheye_bluetooth_main()


def run_pico_reader():
    from hair_arm_control.pico_reader_node import main as pico_reader_main
    pico_reader_main()

def run_hand_fixing_operation():
    _ensure_web_conda_runtime()
    from hair_arm_control.web_view.handle_fixing_operation import main as hand_fixing_main
    hand_fixing_main()

def run_servo_status():
    _ensure_web_conda_runtime()
    from hair_arm_control.web_view.servo_status_node import main as servo_status_main
    servo_status_main()
