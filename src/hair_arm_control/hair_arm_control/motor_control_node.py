#!/usr/bin/env python3
"""ROS 2 node wrapping the VR-driven servo body arm control application."""
import collections
import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor

import os
import time
from dataclasses import dataclass
from typing import Optional
import threading

import casadi
import meshcat.geometry as g
import numpy as np
import pinocchio as pin
from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from pinocchio import casadi as cpin
from pinocchio.visualize import MeshcatVisualizer
from scipy.spatial.transform import Rotation

from hair_arm_control.fisheye.fisheye_gamepad import FishEyeGamepad
from hair_arm_control.motor.motor_arm_driver import MotorArmDriver

LOG = rclpy.logging.get_logger('motor_control_node')


def pose_to_matrix(pose_list):
    x, y, z, r, p, ya = pose_list
    mat = np.eye(4)
    mat[:3, :3] = Rotation.from_euler('zyx', [ya, p, r], degrees=False).as_matrix()
    mat[:3, 3] = [x, y, z]
    return mat


@dataclass
class ArmConfig:
    init_q: np.ndarray
    arm_driver: Optional[object] = None
    model: Optional[pin.Model] = None
    visual_model: Optional[pin.GeometryModel] = None
    collision_model: Optional[pin.GeometryModel] = None
    vis: Optional[MeshcatVisualizer] = None


class ArmIK:
    def __init__(self, config: ArmConfig):
        self.driver = config.arm_driver
        self.model = config.model
        self.visual_model = config.visual_model
        self.vis = config.vis
        self.init_q = config.init_q.copy()

        arm_joint_names = [f"joint{i}" for i in range(1, 7)]
        self.arm_indices = [
            self.model.getJointId(name)
            for name in arm_joint_names
            if self.model.existJointName(name)
        ]
        self.q_indices = [self.model.idx_qs[j_id] for j_id in self.arm_indices]

        ee_name = "joint7"
        self.ee_id = self.model.getFrameId(ee_name)

        self.data = self.model.createData()
        pin.framesForwardKinematics(self.model, self.data, self.init_q)
        self.zero_mat = self.data.oMf[self.ee_id].copy()

        self.nq_total = self.model.nq
        self.nq_arm = len(self.arm_indices)
        LOG.info(f"nq:{self.nq_total}  nq_ar:{self.nq_arm}")

        self.geom_model = getattr(config, "collision_model", None)
        if self.geom_model is None:
            LOG.info("No collision model provided, skipping collision detection.")
        else:
            self.geometry_data = pin.GeometryData(self.geom_model)

        self.__init_ik_model()
        self.__init_visualization()

    def __init_visualization(self):
        if self.vis is not None:
            self.target_node = "target_right"
            try:
                self.vis.viewer[self.target_node].set_object(g.triad(0.15))
                self.vis.viewer[self.target_node].set_transform(self.zero_mat.homogeneous)
            except Exception:
                LOG.info("Meshcat visualization initialization failed; disabling vis for this IK instance.")
                self.vis = None

    def __init_ik_model(self):
        self.cmodel = cpin.Model(self.model)
        self.cdata = self.cmodel.createData()

        self.opti = casadi.Opti()
        self.var_q_active = self.opti.variable(self.nq_arm)
        self.param_q_full_init = self.opti.parameter(self.nq_total)
        self.param_tf = self.opti.parameter(4, 4)

        sx_q_full = casadi.SX.sym("q_sx", self.nq_total)
        sx_tf = casadi.SX.sym("tf_sx", 4, 4)

        cpin.framesForwardKinematics(self.cmodel, self.cdata, sx_q_full)
        ee_pose = self.cdata.oMf[self.ee_id]
        error_vec_sx = cpin.log6(ee_pose.inverse() * cpin.SE3(sx_tf)).vector
        self.kin_error_func = casadi.Function("kin_error", [sx_q_full, sx_tf], [error_vec_sx])

        q_full_list = [self.param_q_full_init[i] for i in range(self.nq_total)]
        for i, q_idx in enumerate(self.q_indices):
            q_full_list[q_idx] = self.var_q_active[i]
        var_q_full_mx = casadi.vertcat(*q_full_list)
        error_vec = self.kin_error_func(var_q_full_mx, self.param_tf)

        pos_error = error_vec[:3]
        ori_error = error_vec[3:]
        weight_position = 1.0
        weight_orientation = 0.1
        self.totalcost = casadi.sumsqr(weight_position * pos_error) + casadi.sumsqr(weight_orientation * ori_error)
        self.regularization = casadi.sumsqr(self.var_q_active)

        arm_min = self.model.lowerPositionLimit[self.q_indices]
        arm_max = self.model.upperPositionLimit[self.q_indices]
        self.opti.subject_to(self.opti.bounded(arm_min, self.var_q_active, arm_max))

        self.smooth_cost = casadi.sumsqr(self.var_q_active - self.param_q_full_init[self.q_indices])
        self.opti.minimize(30 * self.totalcost + 0.01 * self.regularization + 1.5 * self.smooth_cost)

        opts = {'ipopt': {'print_level': 0, 'max_iter': 50, 'tol': 1e-4}, 'print_time': False}
        self.opti.solver("ipopt", opts)

        self.threshold_deg = 20.0
        self.min_move_threshold_m = 0.001
        self.min_move_threshold_deg = 0.5

    def check_self_collision(self, q, verbose=False):
        if self.geom_model is None:
            return False

        pin.framesForwardKinematics(self.model, self.data, q)
        pin.updateGeometryPlacements(self.model, self.data, self.geom_model, self.geometry_data)
        collision = pin.computeCollisions(self.geom_model, self.geometry_data, stop_at_first_collision=True)

        if collision and verbose:
            for k, pair in enumerate(self.geom_model.collisionPairs):
                cr = self.geometry_data.collisionResults[k]
                if cr.isCollision():
                    name1 = self.geom_model.geometryObjects[pair.first].name
                    name2 = self.geom_model.geometryObjects[pair.second].name
                    LOG.info(f"COLLISION: {name1} <-> {name2}")
                    break
        return collision

    def solve_ik(self, target_mat, current_full_q):
        self.opti.set_value(self.param_tf, target_mat)
        self.opti.set_value(self.param_q_full_init, current_full_q)
        self.opti.set_initial(self.var_q_active, current_full_q[self.q_indices])

        try:
            sol = self.opti.solve_limited()
            q_active_sol = sol.value(self.var_q_active)
            q_full_sol = current_full_q.copy()
            for i, q_idx in enumerate(self.q_indices):
                q_full_sol[q_idx] = q_active_sol[i]

            joint_diffs = np.abs(q_full_sol[self.q_indices] - current_full_q[self.q_indices])
            max_diff_rad = np.max(joint_diffs)
            max_diff_deg = np.degrees(max_diff_rad)

            threshold_warn = np.radians(5.0)
            if max_diff_rad > threshold_warn:
                large_changes = joint_diffs > threshold_warn
                changed_indices = np.where(large_changes)[0]
                if changed_indices.size:
                    change_details = [
                        f"J{self.arm_indices[i]}:{np.degrees(joint_diffs[i]):.1f}°"
                        for i in changed_indices
                    ]
                    LOG.info(f"Significant move >5°: {', '.join(change_details)}")

            threshold_crit = np.radians(self.threshold_deg)
            if max_diff_rad > threshold_crit:
                LOG.info(f"IK jump blocked. Diff: {max_diff_deg:.1f}° > {self.threshold_deg}°")
                return current_full_q, False

            if self.check_self_collision(q_full_sol, verbose=False):
                LOG.info("IK solution rejected due to collision")
                return current_full_q, False

            if self.vis is not None:
                self.vis.viewer[self.target_node].set_transform(target_mat)
            return q_full_sol, True

        except Exception as exc:  # pragma: no cover - solver errors are runtime dependent
            LOG.debug(f"IK solver failed to converge. {exc}")
            return current_full_q, False

class VRSystem(Node):
    def __init__(self):
        super().__init__('motor_control_node')
        self.declare_parameter('enable_drivers', False)
        self.declare_parameter('enable_visualization', False)

        self.enable_drivers = bool(self.get_parameter('enable_drivers').value)
        self.enable_visualization = bool(self.get_parameter('enable_visualization').value)

        if not self.enable_drivers:
            self.enable_visualization = True

        self.get_logger().info(f"ENABLE_DRIVERS={int(self.enable_drivers)} ENABLE_VISUALIZATION={int(self.enable_visualization)}")


        self._right_arm_driver = None
        self._right_arm_needs_init = False
        if self.enable_drivers:
            self._right_arm_driver = MotorArmDriver(self)
            self._right_arm_needs_init = True

        self.__init_model()
        right_cfg = ArmConfig(
            init_q=self.init_model_q,
            arm_driver=self._right_arm_driver,
            model=self.model,
            visual_model=self.visual_model,
            vis=self.vis,
            collision_model=self.collision_model,
        )
        self.ik_right = ArmIK(right_cfg)

        self.fisheye_gamepad = FishEyeGamepad(self,self.ActionCallback)
        self._lock = threading.Lock()
        self._common_state = {
            "right": {
                "moving": False,
                "resetting": False,
                "is_busy": False,   
            }
        }
        self.state = {
            'right': {
                'pressing': False,
                'base_hand_mat': self.ik_right.zero_mat.homogeneous.copy(),
                'actual_start_ee': self.ik_right.zero_mat.copy()
            }
        }
        self.__show_current_vis()
        self.__running = False

    def __show_current_vis(self):
        if self.vis:
            try:
                self.vis.display(self.current_q)
            except Exception:
                self.get_logger().info("Meshcat display failed during init")

    def __init_angle(self):
        angles = pin.neutral(self.model)
        jid = self.model.getJointId('joint2')
        q_idx = self.model.idx_qs[jid]
        angles[q_idx] = -1.57
        return angles.copy()
    
    def __get_joint_angles(self):
        raw = None
        try:
            raw = self._right_arm_driver.get_current_joint_angles()
        except Exception:
            raw = None
        if raw is None:
            arr = self.__init_angle()
        else:
            arr = np.asarray(raw, dtype=float)[:6]
            if arr.size < 6:
                pad = np.zeros(6, dtype=float)
                pad[: arr.size] = arr
                arr = pad
        return arr
    
    def __init_model(self):
        try:
            servo_share = get_package_share_directory('axis_arm_urdf')
        except PackageNotFoundError:
            servo_share = '/home/ros2/workspace/haier_urdf_ws/src/axis_arm_urdf'

        urdf_path = os.path.join(servo_share, 'urdf', 'axis_arm_urdf.urdf')
        package_dirs = [servo_share]

        model_full, collision_model_full, visual_model_full = pin.buildModelsFromUrdf(
            urdf_path, package_dirs=package_dirs
        )

        # locked_names = ['left_wheel_joint', 'right_wheel_joint', 'neck_joint','arm_base_joint']
        locked_names = ['world_to_base', 'joint7']
        locked_ids = [model_full.getJointId(n) for n in locked_names if model_full.existJointName(n)]
        q_ref = pin.neutral(model_full)
        self.model, self.visual_model = pin.buildReducedModel(model_full, visual_model_full, locked_ids, q_ref)
        _, self.collision_model = pin.buildReducedModel(model_full, collision_model_full, locked_ids, q_ref)


        self.init_model_q = self.__init_angle()
        self.current_q = self.init_model_q.copy()
        if self.enable_visualization:
            try:
                self.vis = MeshcatVisualizer(self.model, self.visual_model, self.visual_model)
                self.vis.initViewer(open=False)
                self.vis.loadViewerModel()
            except Exception:
                self.get_logger().info("Failed to initialize Meshcat visualizer; continuing without visualization.")
                self.vis = None
        else:
            self.vis = None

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

    def __is_controllable(self, side):
        """检查手臂是否处于可以接收控制指令的状态"""
        with self._lock:
            state = self._common_state[side]
            driver_ready = True
            if self.enable_drivers:
                driver_ready = not getattr(self, f'_{side}_arm_needs_init', True)
            
            return not state['is_busy'] and not state.get('resetting', False) and driver_ready
        
    def ActionCallback(self, act:str,side:str='right', moving:bool=False):
        ok = True
        msg = ""
        if not side in ["right","left"]:
           return False,"未知机械臂参数"
        if not act == "start" and self._right_arm_driver is not None and self._right_arm_needs_init:
            return False, "机械臂未上电"
        if act == "start":
            self.__set_arm_busy(side, True)
            if self.enable_drivers:
                ok, msg = self._right_arm_driver.initialize_power_and_wait(power_enable=True, timeout=10.0)
                self.get_logger().info(f"Right arm init result: {ok}, {msg}")
                self._right_arm_needs_init = False if ok else self._right_arm_needs_init
                if ok and msg == "ok":
                    try:
                        angles = self.__get_joint_angles()
                        self.get_logger().info(f'Right arm current angles: {angles}')
                    except Exception:
                        angles = self.__init_angle()
                    self.current_q = angles.copy()
                    self._right_arm_driver.set_init_success(True, angles)
                    self.__show_current_vis()
                msg = "" if ok else "上电后状态异常"
            self.__set_arm_busy(side, False)
        elif act == "stop":
            self.__set_arm_busy(side, True)
            if not self.__get_resetting(side):
                self.__set_arm_resetting(side, True)
                self._execute_reset(side)
            if self.enable_drivers:
                self._right_arm_driver.set_init_success(False, None)
                ok, msg = self._right_arm_driver.ExitArmMotorControl()
                self.get_logger().info(f"Right arm driver stopped. Result: {ok}, {msg}")
                self._right_arm_needs_init = True if ok else self._right_arm_needs_init
            self.__set_arm_busy(side, False)
        elif act == "init":
            self.__set_arm_busy(side, True)
            if not self.__get_resetting(side):
                self.__set_arm_resetting(side, True)
                self._execute_reset(side)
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

    def process_arm(self, side, current_hand_mat, is_pressing):
        st = self.state[side]
        ik_eng = self.ik_right

        if is_pressing:
            if not st['pressing']:
                pin.framesForwardKinematics(self.model, ik_eng.data, self.current_q)
                st['actual_start_ee'] = ik_eng.data.oMf[ik_eng.ee_id].copy()
                st['base_hand_mat'] = current_hand_mat
                st['pressing'] = True

            rel_hand = np.linalg.inv(st['base_hand_mat']) @ current_hand_mat
            delta_pos_world = rel_hand[:3, 3]
            delta_rot_world = rel_hand[:3, :3]

            target_mat = pin.SE3.Identity()
            target_mat.translation = st['actual_start_ee'].translation + delta_pos_world
            target_mat.rotation = delta_rot_world @ st['actual_start_ee'].rotation

            new_q, success = ik_eng.solve_ik(target_mat.homogeneous, self.current_q)
            if success:
                self.current_q = new_q
                if self.vis is not None:
                    try:
                        self.vis.display(self.current_q)
                    except Exception:
                        pass

                arm_angles = self.current_q[ik_eng.q_indices].tolist()
                if self.enable_drivers and ik_eng.driver is not None:
                    try:
                        ik_eng.driver.set_target_angles(arm_angles)
                    except Exception:
                        self.get_logger().info(f"Failed to send angles to {side} driver.")
        else:
            st['pressing'] = False

    def reset_arm(self, side, num_steps=50):
        ik_eng = self.ik_right
        st = self.state[side]
        neutral_q_full = self.init_model_q.copy()
        start_q_full = self.current_q.copy()
        target_q = np.array(self.init_model_q, copy=True, dtype=np.float64)

        trajectory = np.linspace(start_q_full, neutral_q_full, num_steps)
        safe_trajectory = []
        for q in trajectory:
            if ik_eng.check_self_collision(q):
                self.get_logger().info(f"reset_to_home: collision detected for {side}")
                return False
            safe_trajectory.append(q)

        dt = 0.02
        for interp_q_full in safe_trajectory:
            if self.__running == False:
                return False
            arm_angles = interp_q_full[ik_eng.q_indices].tolist()
            if self.enable_drivers and ik_eng.driver is not None:
                try:
                    ik_eng.driver.set_target_angles(arm_angles)
                except Exception:
                    self.get_logger().info(f"Failed to send reset angles to driver for {side}.")

            if self.vis is not None:
                try:
                    pin.forwardKinematics(self.model, ik_eng.data, interp_q_full)
                    pin.updateFramePlacements(self.model, ik_eng.data)
                    current_ee_mat = ik_eng.data.oMf[ik_eng.ee_id].homogeneous
                    self.vis.viewer[ik_eng.target_node].set_transform(current_ee_mat)
                    self.vis.display(interp_q_full)
                except Exception:
                    self.get_logger().debug("Visualization update failed during reset step")
            time.sleep(dt)

        self.current_q = target_q
        st['actual_start_ee'] = ik_eng.zero_mat.copy()
        st['pressing'] = False

        if self.vis is not None:
            try:
                self.vis.viewer[ik_eng.target_node].set_transform(ik_eng.zero_mat.homogeneous)
            except Exception:
                self.get_logger().debug("Failed to set Meshcat reset transform")

        self.get_logger().info(f"{side.capitalize()} arm reset complete.")
        return True

    def _execute_reset(self, side):
        try:
            ok = self.reset_arm(side)
            if ok:
                self.get_logger().info(f"{side.capitalize()} arm resetted and re-aligned.")
        finally:
            self.__set_arm_resetting(side, False)
            pass

    def InitSystem(self):
        self._run_thread = threading.Thread(target=self.__Run, daemon=True)
        self._run_thread.start()

    def __Run(self):
        self.__running = True

        if self.vis is not None:
            try:
                self.get_logger().info(f"Meshcat: {self.vis.viewer.url()}")
            except Exception:
                self.get_logger().info("Failed to get Meshcat URL")

        self.loop_freq = 30.0
        self.loop_period = 1.0 / self.loop_freq

        next_loop_time = time.perf_counter()
        last_times = collections.deque(maxlen=100)  # 滑动窗口
        count = 0

        while self.__running:
            now = time.perf_counter()

            # === 固定节拍睡眠 ===
            sleep_time = next_loop_time - now
            if sleep_time > 0:
                time.sleep(sleep_time)

            loop_start = time.perf_counter()
            next_loop_time += self.loop_period

            # === 等待驱动初始化 ===
            if self.enable_drivers and getattr(self, '_right_arm_needs_init', False):
                continue

            count += 1
            last_times.append(loop_start)

            # === 频率统计（滑动窗口）===
            if count % 200 == 0 and len(last_times) >= 2:
                dt = last_times[len(last_times) -1] - last_times[0]
                avg_freq = (len(last_times) - 1) / dt
                self.get_logger().info(f"IK Average Frequency: {avg_freq:.2f} Hz")

            transforms = self.fisheye_gamepad.get_status()
            if transforms['position'] is None:
                continue

            if self.__is_controllable('right'):
                with self._lock:
                    moving = self._common_state['right']['moving']
                self.process_arm('right', transforms['position'], moving)


    def stop(self):
        if self.enable_drivers:
            self._right_arm_driver.stop()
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
