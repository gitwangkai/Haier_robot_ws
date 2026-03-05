#!/usr/bin/env python3
"""Interactive test for MotorArmDriver using keyboard input.

Keys:
  q/e : select previous/next joint (0..5)
  w/s : increase/decrease selected joint by step
  o   : power ON (SetPower)
  l   : power OFF
  g   : start RT control (ArmRtCtrl goal 'TeleopJ')
  h   : stop RT control (cancel or Stop goal)
  space: print latest ArmState
  f   : print current joint angles
  esc : exit

Run as package (ros2 run ...) or directly with python.
"""
from __future__ import annotations

import select
import sys
import termios
import threading
import time
import tty
import queue

import rclpy

from servo_body_arm_control.motor.motor_arm_driver import MotorArmDriver


class KeyboardInput:
    """Non-blocking keyboard input producing single events per key press."""
    def __init__(self):
        self.settings = termios.tcgetattr(sys.stdin)
        self.running = True
        self.key_states = {
            'w': False, 's': False, 'g': False, 'h': False,
            'q': False, 'e': False,
            'z': False, 'x': False, 'o': False, 'l': False,
            'r': False, 'f': False,
            'space': False, 'esc': False
        }
        self.thread = threading.Thread(target=self._input_loop)
        self.thread.daemon = True
        self.thread.start()

    def _get_key(self):
        tty.setraw(sys.stdin.fileno())
        rlist, _, _ = select.select([sys.stdin], [], [], 0.1)
        if rlist:
            key = sys.stdin.read(1)
        else:
            key = ''
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self.settings)
        return key
    def _input_loop(self):
        while self.running:
            key = self._get_key()
            if key == '\x1b':  # ESC
                self.key_states['esc'] = True
                self.running = False
                break
            elif key == ' ':
                self.key_states['space'] = True
                # Auto reset space after a short delay to act as trigger
                time.sleep(0.1)
                self.key_states['space'] = False
            elif key in self.key_states:
                self.key_states[key] = True
                # Reset key state after short delay to simulate press
                # This is a simple way to handle non-blocking input without key-up events
                time.sleep(0.05)
                self.key_states[key] = False
    def get_state(self):
        return self.key_states.copy()

    def stop(self):
        self.running = False
        self.thread.join()
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self.settings)

def main():
    rclpy.init()
    node = rclpy.create_node('test_motor_arm')

    driver = MotorArmDriver(node)
    driver.initialize_power_and_wait()
    print('Controls: o=power on, l=power off, g=start RT, h=stop RT, q/e select joint, w/s +/- angle, space=print state, f=print joints, esc=exit')

    kb = KeyboardInput()
    selected = 0
    step = 0.05
    targets = driver.get_current_joint_angles()
    if len(targets) < 6:
        targets = [0.0] * 6


    try:
        while rclpy.ok() and kb.running:
            start_time = time.time()
            keys = kb.get_state()
            
            if keys['esc']: break
            if keys['q']:
                selected = (selected - 1) % 6
                print(f'Selected joint: {selected}')
            if keys['e']:
                selected = (selected + 1) % 6
                print(f'Selected joint: {selected}')
            if keys['w']:
                targets[selected] += step
                driver.set_target_angles(list(targets))
                print(f'Joint {selected} -> {targets[selected]:.3f}')
            if keys['s']:
                targets[selected] -= step
                driver.set_target_angles(list(targets))
                print(f'Joint {selected} -> {targets[selected]:.3f}')
            if keys['o']:
                ok, msg = driver.set_power(True)
                print('set_power on ->', ok, msg)
            if keys['l']:
                ok, msg = driver.set_power(False)
                print('set_power off ->', ok, msg)
            if keys['g']:         
                ok, msg = driver.start_rt_control('TeleopJ')
                print('start_rt_control ->', ok, msg)   
            if keys['h']:
                ok, msg = driver.stop_rt_control()
                print('stop_rt_control ->', ok, msg)
            if keys['space']:
                st = driver.get_latest_state()
                if st is None:
                    print('No state yet')
                else:
                    print('ArmState joint_angles:', ['{:.3f}'.format(x) for x in st.joint_angles])

            elapsed = time.time() - start_time
            if elapsed < 0.05:
                time.sleep(0.05 - elapsed)
    except KeyboardInterrupt:
        pass
    finally:
        kb.stop()
        print('Shutting down driver...')
        try:
            driver.stop()
        except Exception:
            pass


if __name__ == '__main__':
    main()
