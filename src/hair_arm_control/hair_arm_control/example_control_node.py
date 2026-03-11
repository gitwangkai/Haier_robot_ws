#!/usr/bin/env python3
"""ROS 2 node wrapping the VR-driven servo body arm control application."""
import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor

import time
import threading


from hair_arm_control.fisheye.fisheye_gamepad import FishEyeGamepad

LOG = rclpy.logging.get_logger('example_control_node')


class VRSystem(Node):
    def __init__(self):
        super().__init__('example_control_node')
        self._right_arm_needs_init = True
        self.fisheye_gamepad = FishEyeGamepad(self,self.ActionCallback)
        self._lock = threading.Lock()
        self._common_state = {
            "right": {
                "moving": False,
                "resetting": False,
                "is_busy": False,   
            }
        }
        self.__running = False


    def __set_arm_busy(self, side, busy: bool):
        with self._lock:
            if not busy == self._common_state[side]['is_busy']:
                self.get_logger().info(f"Setting {side} arm busy state to {busy}")
            self._common_state[side]['is_busy'] = busy

    def __set_arm_moving(self, side, moving: bool):
        with self._lock:
            if not moving == self._common_state[side]['moving']:
                self.get_logger().info(f"Setting {side} arm moving state to {moving}")
            self._common_state[side]['moving'] = moving

    def __set_arm_resetting(self, side, resetting: bool):
        with self._lock:
            if not resetting == self._common_state[side]['resetting']:
                self.get_logger().info(f"Setting {side} arm resetting state to {resetting}")    
            self._common_state[side]['resetting'] = resetting

    def __get_resetting(self, side):
        with self._lock:
            return self._common_state[side].get('resetting', False)

    def ActionCallback(self, act:str,side:str='right', moving:bool=False):
        ok = True
        msg = ""
        if not side in ["right","left"]:
           return False,"未知机械臂参数"
        if not act == "start" and self._right_arm_needs_init:
            return False, "机械臂未上电"
        if act == "start":
            self.__set_arm_busy(side, True)
            time.sleep(3)
            self._right_arm_needs_init = False if ok else self._right_arm_needs_init
            self.__set_arm_busy(side, False)
        elif act == "stop":
            self.__set_arm_busy(side, True)
            if not self.__get_resetting(side):
                self.__set_arm_resetting(side, True)
                time.sleep(3)
                self._right_arm_needs_init = True if ok else self._right_arm_needs_init
                self.__set_arm_resetting(side, False)
            self.__set_arm_busy(side, False)
        elif act == "init":
            self.__set_arm_busy(side, True)
            if not self.__get_resetting(side):
                self.__set_arm_resetting(side, True)
                time.sleep(3)
                self.__set_arm_resetting(side, False)
            self.__set_arm_busy(side, False)    
        elif act == "open":
           pass
        elif act == "close":
            pass  
        elif act == "move":
            self.__set_arm_moving(side=side, moving=moving)
        else:
            ok = False
            msg = "未知指令"
            self.get_logger().info(f"Unknown action command: {act}")

        return ok,msg


    def InitSystem(self):
        self._run_thread = threading.Thread(target=self.__Run, daemon=True)
        self._run_thread.start()

    def __Run(self):
        self.__running = True

        self.loop_freq = 30.0
        self.loop_period = 1.0 / self.loop_freq

        next_loop_time = time.perf_counter()

        while self.__running:
            now = time.perf_counter()

            # === 固定节拍睡眠 ===
            sleep_time = next_loop_time - now
            if sleep_time > 0:
                time.sleep(sleep_time)
            next_loop_time += self.loop_period

            continue


    def stop(self):
        self.fisheye_gamepad.stop()
        self.__running = False

def main(args=None):
    rclpy.init()
    vr = None
    try:
        vr = VRSystem()
        vr.InitSystem()
        executor = MultiThreadedExecutor()
        executor.add_node(vr)
        executor.spin()
    except KeyboardInterrupt:
        pass
    except Exception as e:  
        pass
    finally:
        if vr is not None:
            try:
                vr.stop()
            except Exception:
                pass
