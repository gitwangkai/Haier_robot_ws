#!/usr/bin/env python3
import argparse
import select
import sys
import termios
import threading
import time
import math
import tty
import rclpy
# from opt.opt_arm_driver import OptArmDriver
from servo_body_arm_control.opt.opt_emi_arm_driver import OptArmDriver


class KeyboardInput:
    def __init__(self):
        self.settings = termios.tcgetattr(sys.stdin)
        self.key_states = {
            'w': False, 's': False, 'a': False, 'd': False,
            'q': False, 'e': False, 'space': False, 'esc': False
        }
        self.lock = threading.Lock()
        self.running = True
        
        # 修正：启动时设置一次 raw 模式，避免循环切换导致打印错位
        tty.setraw(sys.stdin.fileno())
        
        self.thread = threading.Thread(target=self._input_loop)
        self.thread.daemon = True
        self.thread.start()

    def _get_key(self):
        # 修正：这里不再反复调用 tcsetattr
        rlist, _, _ = select.select([sys.stdin], [], [], 0.1)
        if rlist:
            key = sys.stdin.read(1)
            return key
        return ''

    def _input_loop(self):
        while self.running:
            key = self._get_key()
            if not key:
                continue
            
            target_key = None
            if key == '\x1b': target_key = 'esc'
            elif key == ' ': target_key = 'space'
            elif key in self.key_states: target_key = key

            if target_key:
                with self.lock:
                    self.key_states[target_key] = True

    def pop_state(self):
        with self.lock:
            current = self.key_states.copy()
            for k in self.key_states:
                self.key_states[k] = False
            return current

    def stop(self):
        self.running = False
        # 恢复终端属性
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self.settings)

def safe_print(msg):
    """
    在 Raw 模式下,print 需要手动添加 \r 才能对齐行首
    """
    sys.stdout.write(str(msg) + '\r\n')
    sys.stdout.flush()

def main():
    d2r = math.pi / 180.0 
    parser = argparse.ArgumentParser()
    parser.add_argument('--ip', required=True, help='Controller IP address')
    parser.add_argument('--step', type=float, default=1.0, help='Angle step in degrees')
    parser.add_argument('--timeout', type=float, default=10.0, help='Init timeout (s)')
    args = parser.parse_args()

    rclpy.init()
    node = rclpy.create_node('test_opt_driver')
    driver = OptArmDriver(node, network_ip=args.ip, rt_freq=100.0)

    # 这里的打印在 KeyboardInput 初始化前，是正常的
    print(f"Connecting to {args.ip}...")
    ok, msg = driver.initialize_power_and_wait(timeout=args.timeout)
    if not ok:
        print('Init failed:', msg)
        driver.stop()
        return

    kb = KeyboardInput()
    selected = 0
    step = float(args.step)

    try:
        state = driver.get_full_state()
        joints = state[:7]
        gr = state[7]
        current_angle = driver.get_current_joint_angles()
        
        # 使用 safe_print 替代 print
        safe_print(f"current {current_angle}  state:{state}")
        driver.set_init_success(True, joints)
        
        safe_print('--- Ready ---')
        safe_print('q/e: Switch Joint | w/s: +/- Angle | space: Status | esc: Exit')

        while rclpy.ok():
            ks = kb.pop_state()
            
            if ks['esc']:
                break
            
            if ks['q']:
                selected = (selected - 1) % 7
                safe_print(f"[*] Selected joint: {selected}")
                
            if ks['e']:
                selected = (selected + 1) % 7
                safe_print(f"[*] Selected joint: {selected}")
                
            if ks['w']:
                joints[selected] += step*d2r
                driver.set_target_angles(joints + [gr])
                safe_print(f" Joint {selected} +{step} -> {joints[selected]:.3f}")
                
            if ks['s']:
                joints[selected] -= step*d2r
                driver.set_target_angles(joints + [gr])
                safe_print(f" Joint {selected} -{step} -> {joints[selected]:.3f}")
                
            if ks['space']:
                full = driver.get_full_state()
                formatted = ['{:.3f}'.format(x) for x in full]
                safe_print(f">> Full state: {formatted}")

            time.sleep(0.01)
    except KeyboardInterrupt:
        pass
    finally:
        kb.stop() # 这里会恢复终端，必须执行
        driver.stop()
        print("\nProgram exited.")

if __name__ == '__main__':
    main()