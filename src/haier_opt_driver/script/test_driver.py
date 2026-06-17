#!/usr/bin/env python3
"""Interactive keyboard test for Haier KUKA Arm Driver (fish_driver_node).

Communicates with the running fish_driver_node via ROS2:
  - Service  /arm_control_act  (aid_robot_msgs/ArmControl)
      start / stop / init / open / close / move / reset_joint
  - Subscribe /arm_status  (std_msgs/String, JSON)
      {"left":"ready","right":"idle","left_robot_info":{...},...}
  - Shared memory  arm_joint_target_{left,right}  (RCU, optional direct joint write)

Keys:
  ── 关节控制 (写共享内存) ──
  TAB      : switch active arm (left / right)
  q / e    : select previous / next joint (0-6)
  w / s    : increase / decrease selected joint by step
  +/-      : increase / decrease step size
  ── 服务指令 ──
  d / a    : start / stop selected arm
  o / c    : open / close gripper
  r        : reset joints (homing)
  i        : init (request reset)
  m        : toggle move mode
  ── 其他 ──
  t / g    : pitch auto ± (toggle, 0.05°/0.1s, range ±12°)
  f / h    : roll auto ± (toggle, 0.05°/0.1s, range ±6°)
  y        : sync targets from current feedback
  p        : run ellipse test on wrist joints (5,6), press again to stop
  space    : print latest arm status snapshot
  esc / q  : exit

Pass --shm to enable shared-memory direct joint write (requires numpy).
"""

import json
import os
import select
import sys
import termios
import threading
import time
from dataclasses import dataclass, field
from typing import Optional

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from std_msgs.msg import String
from aid_robot_msgs.srv import ArmControl

# ── Shared memory (optional, only with --shm flag) ───────────────────────────
_HAS_SHM = False
try:
    import struct
    import numpy as np
    from multiprocessing import shared_memory
    from multiprocessing.resource_tracker import unregister
    _HAS_SHM = True

    def _safe_unregister(name: str):
        try:
            unregister(name, 'shared_memory')
        except KeyError:
            pass
except ImportError:
    pass

_SHM_SIZE = 200
_RCU_CONTROL_OFFSET = 0
_SLOTS_BASE_OFFSET = 8
_SLOT_STRIDE = 64
_DATA_COUNT = 8


class JointStateShm:
    """RCU  shared memory writer for direct joint-angle commands."""
    def __init__(self, side: str, prefix: str = "arm_joint_target"):
        self._shm_name = f"/{prefix}_{side}"
        self._shm: Optional[shared_memory.SharedMemory] = None
        self._attached = False

    def open(self) -> bool:
        if self._attached:
            return True
        try:
            try:
                self._shm = shared_memory.SharedMemory(
                    name=self._shm_name, create=True, size=_SHM_SIZE)
                self._shm.buf[:_SHM_SIZE] = b'\x00' * _SHM_SIZE
                init_ctrl = (1 << 32) | 0
                struct.pack_into('<Q', self._shm.buf,
                                 _RCU_CONTROL_OFFSET, init_ctrl)
            except FileExistsError:
                self._shm = shared_memory.SharedMemory(
                    name=self._shm_name, create=False)
                _safe_unregister(self._shm_name)
            self._attached = True
            return True
        except Exception:
            return False

    def write(self, joints: list):
        if not self._attached and not self.open():
            return
        buf = self._shm.buf
        ctrl = struct.unpack_from('<Q', buf, _RCU_CONTROL_OFFSET)[0]
        active = ctrl & 0xFFFFFFFF
        gen = (ctrl >> 32) & 0xFFFFFFFF
        next_slot = (active + 1) % 3
        data = np.array(joints[:_DATA_COUNT], dtype=np.float64)
        if len(data) < _DATA_COUNT:
            data = np.pad(data, (0, _DATA_COUNT - len(data)))
        off = _SLOTS_BASE_OFFSET + next_slot * _SLOT_STRIDE
        buf[off:off + _SLOT_STRIDE] = data.tobytes()
        next_gen = (gen + 1) & 0xFFFFFFFF
        new_ctrl = (next_gen << 32) | next_slot
        struct.pack_into('<Q', buf, _RCU_CONTROL_OFFSET, new_ctrl)

    def close(self):
        if self._shm:
            self._shm.close()
            self._shm = None
            self._attached = False


# ── Non-blocking keyboard reader ─────────────────────────────────────────────

class KeyboardInput:
    def __init__(self):
        self.settings = termios.tcgetattr(sys.stdin)
        self.running = True
        self.key_states: dict[str, bool] = {}
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()

    def _get_key(self) -> str:
        fd = sys.stdin.fileno()
        new = termios.tcgetattr(fd)
        new[0] &= ~(termios.BRKINT | termios.ICRNL |
                    termios.INPCK | termios.ISTRIP | termios.IXON)
        new[2] = (new[2] & ~(termios.CSIZE | termios.PARENB)) | termios.CS8
        new[3] &= ~(termios.ECHO | termios.ICANON |
                    termios.IEXTEN | termios.ISIG)
        new[6][termios.VMIN] = 1
        new[6][termios.VTIME] = 0
        termios.tcsetattr(fd, termios.TCSANOW, new)
        rlist, _, _ = select.select([sys.stdin], [], [], 0.1)
        key = sys.stdin.read(1) if rlist else ''
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self.settings)
        return key

    def _loop(self):
        while self.running:
            key = self._get_key()
            if not key:
                continue
            if key == '\x1b':
                self.key_states['esc'] = True
                self.running = False
                break
            self.key_states[key] = True
            time.sleep(0.05)
            self.key_states[key] = False

    def get(self) -> dict[str, bool]:
        return self.key_states.copy()

    def stop(self):
        self.running = False
        self._thread.join(timeout=1)
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self.settings)


# ── Arm status ───────────────────────────────────────────────────────────────

@dataclass
class ArmInfo:
    status: str = "unknown"
    error_code: int = 0
    robot_state: int = 0
    joint_angles_deg: list = field(default_factory=lambda: [0.0] * 7)


@dataclass
class ArmState:
    left: ArmInfo = field(default_factory=ArmInfo)
    right: ArmInfo = field(default_factory=ArmInfo)
    fisheye_left_online: bool = False
    fisheye_right_online: bool = False


# ── ROS2 node ────────────────────────────────────────────────────────────────

class HaierTestNode(Node):
    def __init__(self, use_shm: bool = True):
        super().__init__('haier_test_driver_node')

        self._ctrl_cli = self.create_client(ArmControl, '/arm_control_act')

        rt_qos = QoSProfile(depth=1,
                            reliability=ReliabilityPolicy.BEST_EFFORT,
                            history=HistoryPolicy.KEEP_LAST)
        self._state = ArmState()
        self._state_lock = threading.Lock()
        self.create_subscription(
            String, '/arm_status', self._cb_arm_status, rt_qos)

        self._shm: dict[str, JointStateShm] = {}
        self._use_shm = use_shm and _HAS_SHM
        if self._use_shm:
            for side in ('left', 'right'):
                shm = JointStateShm(side)
                if shm.open():
                    self._shm[side] = shm
                    self.get_logger().info(f'SHM {side} opened')
                else:
                    self.get_logger().warn(f'SHM {side} open failed')

        self._reqid = 0

    def _cb_arm_status(self, msg: String):
        try:
            data = json.loads(msg.data)
            with self._state_lock:
                for side in ('left', 'right'):
                    info = self._parse_side(data, side)
                    setattr(self._state, side, info)
                fisheye = data.get('fisheye', {})
                self._state.fisheye_left_online = fisheye.get('left_online', False)
                self._state.fisheye_right_online = fisheye.get('right_online', False)
        except Exception:
            pass

    @staticmethod
    def _parse_side(data: dict, side: str) -> ArmInfo:
        ri = data.get(f'{side}_robot_info', {})
        return ArmInfo(
            status=data.get(side, 'unknown'),
            error_code=ri.get('error_code', 0),
            robot_state=ri.get('robot_state', 0),
            joint_angles_deg=ri.get('joint_angles_deg', [0.0] * 7),
        )

    def get_state(self) -> ArmState:
        with self._state_lock:
            return ArmState(
                left=ArmInfo(status=self._state.left.status,
                             error_code=self._state.left.error_code,
                             robot_state=self._state.left.robot_state,
                             joint_angles_deg=list(self._state.left.joint_angles_deg)),
                right=ArmInfo(status=self._state.right.status,
                              error_code=self._state.right.error_code,
                              robot_state=self._state.right.robot_state,
                              joint_angles_deg=list(self._state.right.joint_angles_deg)),
                fisheye_left_online=self._state.fisheye_left_online,
                fisheye_right_online=self._state.fisheye_right_online,
            )

    def call_action(self, side: str, action: str,
                    extra_data: Optional[dict] = None) -> tuple:
        """Call /arm_control_act.  Returns (ok: bool, msg: str)."""
        if not self._ctrl_cli.wait_for_service(timeout_sec=2.0):
            return False, 'service not available'

        act = f'{side}_{action}'
        self._reqid += 1
        payload = {'act': act, 'reqid': self._reqid}
        if extra_data:
            payload['data'] = json.dumps(extra_data)

        req = ArmControl.Request()
        req.request = json.dumps(payload)

        future = self._ctrl_cli.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=30.0)
        if not future.done():
            return False, 'timeout'

        try:
            res = json.loads(future.result().response)
            return res.get('code', 400) == 200, res.get('msg', '')
        except Exception:
            return False, 'parse error'

    def shm_write_joints(self, side: str, joints_rad: list):
        if side not in self._shm:
            if not self._use_shm:
                print('\n  [WARN] SHM not enabled (pass --shm)')
            return
        data = list(joints_rad[:7]) + [0.0]
        self._shm[side].write(data)

    def destroy_node(self):
        for shm in self._shm.values():
            shm.close()
        super().destroy_node()


# ── Display ──────────────────────────────────────────────────────────────────

SHORT_NAMES = [
    "shld_pitch", "shld_roll", "shld_yaw",
    "elbow",
    "wrist_roll", "wrist_pitch", "wrist_yaw",
]


def _fmt(vals) -> str:
    return '[' + ', '.join(f'{v:+.3f}' for v in vals) + ']'


def _status_icon(status: str) -> str:
    icons = {
        'idle':         '\033[90m● IDLE\033[0m',
        'initializing': '\033[93m◐ INIT\033[0m',
        'ready':        '\033[92m● READY\033[0m',
        'resetting':    '\033[93m◑ RESET\033[0m',
        'stopping':     '\033[91m◑ STOP\033[0m',
    }
    return icons.get(status, f'? {status}')


def _print_state(state: ArmState, active_side: str,
                 arm_targets: dict, selected: int, step_deg: float,
                 show_help: bool = False):
    lines = [
        '',
        f'  Active: \033[1m{active_side.upper()}\033[0m'
        f'  │  Joint[\033[1m{selected}\033[0m]: {SHORT_NAMES[selected]}'
        f'  │  Step: {step_deg:.1f}°',
    ]
    if show_help:
        lines += [
            '  ──────────────────────────────────────────────',
            '  TAB=switch  q/e=joint  w/s=±step  +/-=step',
            '  t/g=pitch_auto±(±12°)  f/h=roll_auto±(±6°)',
            '  d=start  a=stop  o/c=gripper  r=reset  m=move',
            '  y=sync_fb  p=ellipse_test  SPACE=snapshot  ESC=exit',
            '  ──────────────────────────────────────────────',
        ]
    for side in ('left', 'right'):
        info = state.left if side == 'left' else state.right
        marker = ' ◄' if side == active_side else ''
        fb_str = _fmt(info.joint_angles_deg[:7]) if info.joint_angles_deg else '(no fb)'
        tgt = arm_targets[side]
        tgt_rad_str = '[' + ', '.join(f'{r:+.4f}' for r in tgt) + ']'
        tgt_deg_str = '[' + ', '.join(f'{r*57.2958:+.1f}°' for r in tgt) + ']'
        lines += [
            f'  {side:>5}{marker}  {_status_icon(info.status)}',
            f'         fb  : {fb_str}',
            f'         tgt : {tgt_rad_str} rad',
            f'         deg : {tgt_deg_str}',
        ]
    lines.append('─' * 62)
    sys.stdout.write(f'\033[{len(lines) + 1}A\033[J')
    print('\n'.join(lines), flush=True)


# ── Main ─────────────────────────────────────────────────────────────────────

def main():
    import math
    rclpy.init()
    node = HaierTestNode(use_shm=True)
    kb = KeyboardInput()

    active_side = 'right'
    selected = 0
    step_deg = 5.0
    move_mode = False
    arm_targets = {'left': [0.0]*7, 'right': [0.0]*7}
    first_frame = True  # 第一帧显示帮助
    ellipse_running = False
    ellipse_thread = None

    # ── Pitch/Roll kinematics engine ──────────────────────────────
    pitch_roll_step_deg = 0.05
    kinematics_engine = None
    try:
        sys.path.insert(0, '/home/ros2/ik_test')
        from second_version import DecoupledWristKinematics
        kinematics_engine = DecoupledWristKinematics()
        print('  ✓ Wrist kinematics engine loaded')
    except Exception as e:
        print(f'  ⚠ Wrist kinematics not available: {e}')

    # ── Auto pitch/roll state ─────────────────────────────────────
    pitch_auto_dir = 0   # 0=off, 1=inc, -1=dec
    roll_auto_dir = 0
    pitch_roll_auto_running = False
    pitch_roll_auto_thread = None

    def _auto_pitch_roll():
        nonlocal pitch_roll_auto_running
        while pitch_roll_auto_running:
            if pitch_auto_dir == 0 and roll_auto_dir == 0:
                time.sleep(0.05)
                continue
            try:
                tgt = arm_targets[active_side]
                cur_pitch, cur_roll = kinematics_engine.forward_kinematics(
                    tgt[5], tgt[6])
                cur_pitch += pitch_auto_dir * pitch_roll_step_deg
                cur_roll += roll_auto_dir * pitch_roll_step_deg
                # Clamp to safe range
                cur_pitch = max(-12.0, min(12.0, cur_pitch))
                cur_roll = max(-6.0, min(6.0, cur_roll))
                new_j5, new_j6 = kinematics_engine.inverse_kinematics(
                    cur_pitch, cur_roll, update_memory=True)
                tgt[5] = new_j5
                tgt[6] = new_j6
                _write_joints(active_side)
                # ── Real-time status: cmd vs feedback FK ──────────
                st = node.get_state()
                info = st.left if active_side == 'left' else st.right
                fb = info.joint_angles_deg
                if len(fb) > 6:
                    fb_j5r = math.radians(fb[5])
                    fb_j6r = math.radians(fb[6])
                    fb_pitch, fb_roll = kinematics_engine.forward_kinematics(
                        fb_j5r, fb_j6r)
                    sys.stdout.write(
                        f'\r\033[K  [auto] pitch cmd:{cur_pitch:+.2f}° fb:{fb_pitch:+.2f}° | '
                        f'roll cmd:{cur_roll:+.2f}° fb:{fb_roll:+.2f}° | '
                        f'j5 cmd:{math.degrees(new_j5):+.1f}° fb:{fb[5]:+.1f}° | '
                        f'j6 cmd:{math.degrees(new_j6):+.1f}° fb:{fb[6]:+.1f}°')
                else:
                    sys.stdout.write(
                        f'\r\033[K  [auto] pitch cmd:{cur_pitch:+.2f}° | '
                        f'roll cmd:{cur_roll:+.2f}° | '
                        f'j5 cmd:{math.degrees(new_j5):+.1f}° | '
                        f'j6 cmd:{math.degrees(new_j6):+.1f}°')
                sys.stdout.flush()
            except Exception:
                pass
            time.sleep(0.1)

    def _do(side: str, action: str, label: str, **kw):
        ok, msg = node.call_action(side, action, **kw)
        print(f'\n  {side} {label}: {"✓" if ok else "✗"}  {msg}')

    def _do_both(action: str, label: str, **kw):
        for s in ('left', 'right'):
            _do(s, action, label, **kw)

    def _write_joints(side: str):
        if side in node._shm:
            node.shm_write_joints(side, arm_targets[side])

    def _ellipse_test(side: str):
        """从当前腕部 FK 正解获取起点相位，IK 逆解沿椭圆轨迹运动，每 0.02s 写 SHM。"""
        nonlocal ellipse_running

        sys.path.insert(0, '/home/ros2/ik_test')
        from second_version import DecoupledWristKinematics
        engine = DecoupledWristKinematics()

        a_deg, b_deg = 12.0, 6.0    # 椭圆半轴 (度)
        step_deg = 0.1
        interval = 0.05
        total = int(360.0 / step_deg)

        # ── 1. 读取当前 j5/j6 反馈 → FK → 计算椭圆起点相位 t0 ──
        state = node.get_state()
        info = state.left if side == 'left' else state.right
        fb = info.joint_angles_deg
        cur_j5_rad = math.radians(fb[5]) if len(fb) > 5 else 0.0
        cur_j6_rad = math.radians(fb[6]) if len(fb) > 6 else 0.0

        cur_pitch, cur_roll = engine.forward_kinematics(cur_j5_rad, cur_j6_rad)
        # pitch = a*cos(t), roll = b*sin(t)  →  t0 = atan2(roll/b, pitch/a)
        t0_deg = math.degrees(math.atan2(
            max(-1.0, min(1.0, cur_roll / max(b_deg, 0.01))),
            max(-1.0, min(1.0, cur_pitch / max(a_deg, 0.01)))))

        print(f'\n  ▶ Ellipse test START [{side}]: '
              f'j5={math.degrees(cur_j5_rad):.2f}° j6={math.degrees(cur_j6_rad):.2f}° '
              f'→ FK(pitch={cur_pitch:.2f}°, roll={cur_roll:.2f}°) → t0={t0_deg:.1f}°')
        print(f'     ellipse ±{a_deg}°×±{b_deg}°, {total}pts@{interval}s')

        t_start = time.time()
        for i in range(total):
            if not ellipse_running:
                print(f'\n  ■ Ellipse test STOPPED [{side}] at pt {i}/{total}')
                return
            t_deg = (t0_deg + i * step_deg) % 360.0
            pitch_d = a_deg * math.cos(math.radians(t_deg))
            roll_d  = b_deg * math.sin(math.radians(t_deg))

            th6_phys, th7_phys = engine.inverse_kinematics(pitch_d, roll_d, update_memory=True)

            targets = list(arm_targets[side])
            targets[5] = th6_phys
            targets[6] = th7_phys
            arm_targets[side] = targets
            _write_joints(side)
            time.sleep(interval)

        elapsed = time.time() - t_start
        print(f'\n  ✓ Ellipse test DONE [{side}]: {total} pts in {elapsed:.1f}s '
              f'(avg {elapsed/total*1000:.1f}ms/pt)')
        ellipse_running = False

    print('\n' * 16)  # 预留显示空间

    try:
        while rclpy.ok() and kb.running:
            t0 = time.time()
            rclpy.spin_once(node, timeout_sec=0.0)
            keys = kb.get()
            state = node.get_state()

            if keys.get('esc') or keys.get('q'):
                break

            # ── Switch arm ──────────────────────────────────────────
            if keys.get('\t'):
                active_side = 'left' if active_side == 'right' else 'right'
                print(f'\n  ▶ Active: {active_side.upper()}')

            # ── Joint control ───────────────────────────────────────
            if keys.get('q'):
                selected = (selected - 1) % 7
            if keys.get('e'):
                selected = (selected + 1) % 7

            delta = 0.0
            if keys.get('w'):
                delta = math.radians(step_deg)
            if keys.get('s'):
                delta = -math.radians(step_deg)
            if delta != 0.0:
                arm_targets[active_side][selected] += delta
                _write_joints(active_side)
                name = SHORT_NAMES[selected]
                val = arm_targets[active_side][selected]
                print(f'\n  {active_side} {name}[{selected}] → {val*57.2958:+.1f}°')

            # ── Step size ────────────────────────────────────────────
            if keys.get('+') or keys.get('='):
                step_deg = min(step_deg + 1.0, 30.0)
            if keys.get('-'):
                step_deg = max(step_deg - 1.0, 0.5)

            # ── Pitch/Roll auto control (toggle on/off) ──────────────
            if kinematics_engine and (keys.get('t') or keys.get('g') or
                                       keys.get('f') or keys.get('h')):
                was_active = (pitch_auto_dir != 0 or roll_auto_dir != 0)

                # Any pitch key (t/g) stops pitch if running, else starts in that direction
                if keys.get('t'):
                    pitch_auto_dir = 0 if pitch_auto_dir != 0 else 1
                if keys.get('g'):
                    pitch_auto_dir = 0 if pitch_auto_dir != 0 else -1
                # Any roll key (f/h) stops roll if running, else starts in that direction
                if keys.get('f'):
                    roll_auto_dir = 0 if roll_auto_dir != 0 else 1
                if keys.get('h'):
                    roll_auto_dir = 0 if roll_auto_dir != 0 else -1

                is_active = (pitch_auto_dir != 0 or roll_auto_dir != 0)

                if is_active and not pitch_roll_auto_running:
                    pitch_roll_auto_running = True
                    pitch_roll_auto_thread = threading.Thread(
                        target=_auto_pitch_roll, daemon=True)
                    pitch_roll_auto_thread.start()
                    dirs = []
                    if pitch_auto_dir:
                        dirs.append(f'pitch {"+" if pitch_auto_dir>0 else "-"}{pitch_roll_step_deg}°')
                    if roll_auto_dir:
                        dirs.append(f'roll {"+" if roll_auto_dir>0 else "-"}{pitch_roll_step_deg}°')
                    sys.stdout.write(f'\n  ▶ Auto started [{active_side}]: {", ".join(dirs)} @0.1s\n')
                    sys.stdout.flush()
                elif not is_active and was_active:
                    pitch_roll_auto_running = False
                    sys.stdout.write(f'\r\033[K\n  ■ Auto stopped [{active_side}]\n')
                    sys.stdout.flush()

            # ── Service commands ──────────────────────────────────
            if keys.get('d'):   _do(active_side, 'start', 'start')
            if keys.get('a'):   _do(active_side, 'stop', 'stop')
            if keys.get('o'):   _do(active_side, 'open', 'open')
            if keys.get('c'):   _do(active_side, 'close', 'close')
            if keys.get('i'):   _do(active_side, 'init', 'init')
            if keys.get('r'):   _do(active_side, 'reset_joint', 'reset_joint')
            if keys.get('m'):
                move_mode = not move_mode
                _do(active_side, 'move', f'move={move_mode}',
                    extra_data={'moving': move_mode})

            # ── Sync feedback → target + SHM ────────────────────────
            if keys.get('y'):
                for s in ('left', 'right'):
                    info = state.left if s == 'left' else state.right
                    if info.joint_angles_deg and len(info.joint_angles_deg) >= 7:
                        arm_targets[s] = [math.radians(a) for a in info.joint_angles_deg[:7]]
                        _write_joints(s)
                print('\n  ✓ Targets synced from feedback → SHM')

            # ── Ellipse test ──────────────────────────────────────
            if keys.get('p'):
                if ellipse_running:
                    ellipse_running = False
                    print('\n  ■ Stopping ellipse test...')
                else:
                    ellipse_running = True
                    ellipse_thread = threading.Thread(
                        target=_ellipse_test, args=(active_side,), daemon=True)
                    ellipse_thread.start()

            # ── Snapshot ────────────────────────────────────────────
            if keys.get(' '):
                print(f'\n  === State Snapshot ===')
                for s in ('left', 'right'):
                    info = state.left if s == 'left' else state.right
                    j = ', '.join(f'{a:+.1f}°' for a in info.joint_angles_deg[:7])
                    print(f'  {s:>5}: {info.status:>12}  joints=[{j}]')
                for s in ('left', 'right'):
                    print(f'  {s:>5} tgt: {_fmt(arm_targets[s])} rad')

            # ── Display (skip full refresh during auto mode) ─────
            if not pitch_roll_auto_running:
                _print_state(state, active_side, arm_targets, selected, step_deg,
                             show_help=first_frame)
                first_frame = False

            elapsed = time.time() - t0
            if elapsed < 0.05:
                time.sleep(0.05 - elapsed)

    except KeyboardInterrupt:
        pass
    finally:
        ellipse_running = False
        if ellipse_thread and ellipse_thread.is_alive():
            ellipse_thread.join(timeout=2.0)
        pitch_roll_auto_running = False
        if pitch_roll_auto_thread and pitch_roll_auto_thread.is_alive():
            pitch_roll_auto_thread.join(timeout=2.0)
        kb.stop()
        node.destroy_node()
        rclpy.shutdown()
        print('\nExited.')


if __name__ == '__main__':
    main()
