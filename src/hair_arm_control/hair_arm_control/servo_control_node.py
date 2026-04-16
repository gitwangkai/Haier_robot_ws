#!/usr/bin/env python3
"""ROS 2 node wrapping the VR-driven servo body arm control application."""
import collections
import os
import time
from dataclasses import dataclass
from typing import Optional
import threading

import rclpy
from rclpy.node import Node

import casadi
import meshcat.geometry as g
import numpy as np
import pinocchio as pin
from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from pinocchio import casadi as cpin
from pinocchio.visualize import MeshcatVisualizer
from scipy.spatial.transform import Rotation

# module logger for non-Node classes
LOG = rclpy.logging.get_logger('servo_control_node')

# from hair_arm_control.fisheye.fisheye_interactor import FishEyeInteractor
from hair_arm_control.fisheye.fisheye_interactor_test import FishEyeInteractor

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
    vis: Optional[MeshcatVisualizer] = None,
    arm_side: str = "right"  # "left" or "right" 


class ArmIK:
    def __init__(self, config: ArmConfig):
        self.driver = config.arm_driver
        self.model = config.model
        self.visual_model = config.visual_model
        self.vis = config.vis
        self.init_q = config.init_q.copy()
        self.side = config.arm_side.lower() 

        arm_joint_names = [f"J{i}-0" for i in range(1, 8)]
        self.arm_indices = [
            self.model.getJointId(name)
            for name in arm_joint_names
            if self.model.existJointName(name)
        ]
        self.q_indices = [self.model.idx_qs[j_id] for j_id in self.arm_indices]

        ee_name = "joint8"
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
            # self.geometry_data = pin.GeometryData(self.geom_model)
            self.__InitCollision()

        self.__init_ik_model()
        self.__init_visualization()
    
    def __InitCollision(self):
            """
            初始化碰撞检测：
            1. 双臂之间的碰撞检测
            2. 手臂与基座的碰撞检测
            3. 手臂内部关节的自碰撞检测
            
            注意：由于左右两个ArmIK实例共享同一个collision_model,
            使用类级别标志避免重复添加碰撞对
            """
            # 每个实例都维护自己的 monitored_pair_ids
            self.monitored_pair_ids = []

            # 使用类级别的标志来确保只初始化一次
            if not hasattr(ArmIK, '_collision_initialized'):
                def get_geom_id(name):
                    """根据名称获取几何体ID"""
                    for i, obj in enumerate(self.geom_model.geometryObjects):
                        if name in obj.name:
                            return i
                    return None
                
                # 1. 双臂之间的碰撞对：左臂末端 vs 右臂末端
                # left_arm_end_parts = ["left_J4_Link", "left_J5_Link", "left_J6_Link", "left_J7_Link"]
                right_arm_end_parts = ["Link3", "Link4", "Link5", "Link6", "Link7","joint8_Link"]
                
                # 2. 手臂与基座/本体的碰撞检测
                base_parts = ["base_link", "neck_Link", "arm_base_Link"]
                
                # 右臂末端与基座的碰撞
                for right_part in right_arm_end_parts:
                    right_idx = get_geom_id(right_part)
                    if right_idx is None:
                        continue
                    for base_part in base_parts:
                        base_idx = get_geom_id(base_part)
                        if base_idx is not None:
                            self.geom_model.addCollisionPair(pin.CollisionPair(right_idx, base_idx))
            
                
                # 4. 右臂内部自碰撞：J1-J2-J3 vs J5-J6-J7
                right_arm_base_parts = ["Link1", "Link2", "Link3"]
                for base_part in right_arm_base_parts:
                    base_idx = get_geom_id(base_part)
                    if base_idx is None:
                        continue
                    for end_part in ["Link5", "Link6", "Link7","joint8_Link"]:
                        end_idx = get_geom_id(end_part)
                        if end_idx is not None:
                            self.geom_model.addCollisionPair(pin.CollisionPair(base_idx, end_idx))
                
                LOG.info(f"[COLLISION] Added {len(self.geom_model.collisionPairs)} collision pairs for Haier robot.")
                ArmIK._collision_initialized = True
            else:
                LOG.info("[COLLISION] Collision pairs already initialized, skipping add.")

            # 当前实例只检查当前模型里已有的碰撞对
            self.monitored_pair_ids = list(range(len(self.geom_model.collisionPairs)))
            self._print_collision_pairs()

            # 每个实例都需要自己的 geometry_data
            self.geometry_data = pin.GeometryData(self.geom_model)
            LOG.info("Collision detection initialized.")

    def _print_collision_pairs(self):
        """打印当前用于碰撞检测的碰撞对。"""
        if self.geom_model is None:
            return
        total = len(self.monitored_pair_ids) if hasattr(self, 'monitored_pair_ids') else 0
        LOG.info(f"[COLLISION] monitored pairs count: {total}")
        for i, pair_id in enumerate(self.monitored_pair_ids, start=1):
            pair = self.geom_model.collisionPairs[pair_id]
            name1 = self.geom_model.geometryObjects[pair.first].name
            name2 = self.geom_model.geometryObjects[pair.second].name
            LOG.info(f"[COLLISION] pair[{i}/{total}] {pair.first}:{name1} <-> {pair.second}:{name2}")

    def __init_visualization(self):
        if self.vis is not None:
            self.target_node = f"arm_{self.side}"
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

        self._arm_min = self.model.lowerPositionLimit[self.q_indices]
        self._arm_max = self.model.upperPositionLimit[self.q_indices]
        self.opti.subject_to(self.opti.bounded(self._arm_min, self.var_q_active, self._arm_max))

        self.smooth_cost = casadi.sumsqr(self.var_q_active - self.param_q_full_init[self.q_indices])
        self.opti.minimize(30 * self.totalcost + 0.01 * self.regularization + 1.5 * self.smooth_cost)

        opts = {'ipopt': {'print_level': 0, 'max_iter': 50, 'tol': 1e-4}, 'print_time': False}
        self.opti.solver("ipopt", opts)

        self.threshold_deg = 20.0


    def check_self_collision(self, q, verbose=False) -> bool:
        # return False
    
        if self.geom_model is None or self.geometry_data is None:
            return False
            # 1. 更新运动学（包括所有帧）
        pin.framesForwardKinematics(self.model, self.data, q)
        
        # 2. 更新几何体位置
        pin.updateGeometryPlacements(self.model, self.data, self.geom_model, self.geometry_data)
        # 3. 计算碰撞（已使用 stop_at_first_collision 优化）
        collision = pin.computeCollisions(self.geom_model, self.geometry_data, stop_at_first_collision=True)
        # 只在 verbose 模式或需要调试时才打印详细信息
        if collision and verbose:
            # 查找第一个碰撞对（因为已经 stop_at_first_collision）
            for k in range(len(self.geom_model.collisionPairs)):
                cr = self.geometry_data.collisionResults[k]
                if cr.isCollision():
                    pair = self.geom_model.collisionPairs[k]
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

            threshold_crit = np.radians(self.threshold_deg)
            if max_diff_rad > threshold_crit:
                max_diff_deg = np.degrees(max_diff_rad)
                LOG.info(f"IK jump blocked. Diff: {max_diff_deg:.1f}° > {self.threshold_deg}°")
                return current_full_q, False

            if self.check_self_collision(q_full_sol, verbose=False):
                LOG.info("IK solution rejected due to collision")
                return current_full_q, False

            if self.vis is not None:
                self.vis.viewer[self.target_node].set_transform(target_mat)
            return q_full_sol, True

        except Exception as exc:  # pragma: no cover - solver errors are runtime dependent
            LOG.info(f"IK solver failed to converge. {exc}")
            return current_full_q, False


class VRSystem(Node):
    def __init__(self):
        super().__init__('servo_control_node')
        self.declare_parameter('enable_drivers', False)
        self.declare_parameter('enable_visualization', False)
        self.declare_parameter('enable_left_arm', False)
        self.declare_parameter('enable_right_arm', True)
        self.declare_parameter('left_arm_ip', '192.168.3.101')
        self.declare_parameter('right_arm_ip', '192.168.3.100')

        self.enable_drivers = bool(self.get_parameter('enable_drivers').value)
        self.enable_visualization = bool(self.get_parameter('enable_visualization').value)
        self.enable_left_arm = bool(self.get_parameter('enable_left_arm').value)
        self.enable_right_arm = bool(self.get_parameter('enable_right_arm').value)
        self.left_arm_ip = str(self.get_parameter('left_arm_ip').value)
        self.right_arm_ip = str(self.get_parameter('right_arm_ip').value)
        if not self.enable_drivers:
            self.enable_visualization = True

        self.get_logger().info(f"ENABLE_DRIVERS={int(self.enable_drivers)} ENABLE_VISUALIZATION={int(self.enable_visualization)}")
        self.get_logger().info(f"ENABLE_LEFT_ARM={int(self.enable_left_arm)} LEFT_ARM_IP={self.left_arm_ip}")
        self.get_logger().info(f"ENABLE_RIGHT_ARM={int(self.enable_right_arm)} RIGHT_ARM_IP={self.right_arm_ip}")

        # 初始化左臂驱动器
        self._left_arm_driver = None
        self._left_arm_needs_init = False
        if self.enable_drivers and self.enable_left_arm:
            try:
                from hair_arm_control.opt.opt_emi_fisheye_driver import OptArmDriver
                self._left_arm_driver = OptArmDriver(self, self.left_arm_ip, side="left")
                self._left_arm_needs_init = True
            except Exception as ex:
                self.get_logger().info(f"Left arm driver to initialize: {ex}")
                raise

        # 初始化右臂驱动器
        self._right_arm_driver = None
        self._right_arm_needs_init = False
        if self.enable_drivers and self.enable_right_arm:
            try:
                from hair_arm_control.opt.opt_emi_fisheye_driver import OptArmDriver
                self._right_arm_driver = OptArmDriver(self, self.right_arm_ip, side="right")
                self._right_arm_needs_init = True
            except Exception as ex:
                self.get_logger().info(f"Right arm driver to initialize: {ex}")
                raise
        self.__init_model()
        
        # 初始化左臂IK
        self.ik_left = None
        if self.enable_left_arm:
            left_cfg = ArmConfig(
                init_q=self.init_model_q,
                arm_driver=self._left_arm_driver,
                model=self.model,
                visual_model=self.visual_model,
                vis=self.vis,
                collision_model=self.collision_model,
                arm_side="left"
            )
            try:
                self.ik_left = ArmIK(left_cfg)
                self.get_logger().info("Left arm IK initialized successfully")
            except Exception as ex:
                self.get_logger().info(f"Left arm IK failed to initialize: {ex}")
                raise
        
        # 初始化右臂IK
        self.ik_right = None
        if self.enable_right_arm:
            right_cfg = ArmConfig(
                init_q=self.init_model_q,
                arm_driver=self._right_arm_driver,
                model=self.model,
                visual_model=self.visual_model,
                vis=self.vis,
                collision_model=self.collision_model,
                arm_side="right"
            )
            try:
                self.ik_right = ArmIK(right_cfg)
                self.get_logger().info("Right arm IK initialized successfully")
            except Exception as ex:
                self.get_logger().info(f"Right arm IK failed to initialize: {ex}")
                raise
        try:

            self.fisheye_gamepad = FishEyeInteractor(self, self.ActionCallback)
            self.fisheye_gamepad.start()
        except Exception as ex:
            self.get_logger().info(f"Failed to initialize FishEyeInteractor: {ex}")
            raise
        self._lock = threading.Lock()
        self._common_state = {}
        self.state = {}
        
        # 初始化左臂状态
        if self.enable_left_arm and self.ik_left:
            self._common_state["left"] = {
                "moving": False,
                "resetting": False,
                "is_busy": False,   
            }
            self.state['left'] = {
                'pressing': False,
                'base_hand_mat': self.ik_left.zero_mat.homogeneous.copy(),
                'actual_start_ee': self.ik_left.zero_mat.copy()
            }
        
        # 初始化右臂状态
        if self.enable_right_arm and self.ik_right:
            self._common_state["right"] = {
                "moving": False,
                "resetting": False,
                "is_busy": False,   
            }
            self.state['right'] = {
                'pressing': False,
                'base_hand_mat': self.ik_right.zero_mat.homogeneous.copy(),
                'actual_start_ee': self.ik_right.zero_mat.copy()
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
        return angles.copy()
    
    def __get_joint_angles(self, side='right'):
        raw = None
        arm_driver = self._left_arm_driver if side == "left" else self._right_arm_driver
        try:
            if arm_driver:
                raw = arm_driver.get_current_joint()
        except Exception:
            raw = None
        if raw is None:
            arr = self.__init_angle()
        else:
            arr = np.asarray(raw, dtype=float)[:7]
            if arr.size < 7:
                pad = np.zeros(7, dtype=float)
                pad[: arr.size] = arr
                arr = pad
        return arr    
    
    def __init_model(self):
        try:
             servo_share = get_package_share_directory('haier_robot_urdf')
        except PackageNotFoundError:
             servo_share = '/home/ros2/workspace/haier_urdf_ws/src/haier_robot_urdf'

        urdf_path = os.path.join(servo_share, 'urdf', 'haier_robot_urdf.urdf')

        # try:
        #    servo_share = get_package_share_directory('servo_axix_arm')
        # except PackageNotFoundError:
        #    servo_share = '/home/ros2/workspace/haier_urdf_ws/src/servo_axix_arm'
           
        # urdf_path = os.path.join(servo_share, 'urdf', 'servo_axix_arm.urdf')
           
        try:
        
            package_dirs = [servo_share]
            model_full, collision_model_full, visual_model_full = pin.buildModelsFromUrdf(
                urdf_path, package_dirs=package_dirs
            )

            locked_names = ['left_wheel_joint', 'right_wheel_joint', 'neck_joint','arm_base_joint']
            # locked_names = ['world_to_base', 'joint8']
            locked_ids = [model_full.getJointId(n) for n in locked_names if model_full.existJointName(n)]
            q_ref = pin.neutral(model_full)
            self.model, self.visual_model = pin.buildReducedModel(model_full, visual_model_full, locked_ids, q_ref)
            _, self.collision_model = pin.buildReducedModel(model_full, collision_model_full, locked_ids, q_ref)

            self.init_model_q = self.__init_angle()
            self.current_q = self.init_model_q.copy()
            
            # 如果左臂启用且已初始化，获取左臂角度
            if self.enable_left_arm and not self._left_arm_needs_init and self.enable_drivers and self._left_arm_driver:  
                try:
                    left_angles = self.__get_joint_angles('left')
                    self.current_q = left_angles.copy()
                    self._left_arm_driver.set_init_success(True, list(left_angles))
                    self.get_logger().info(f"Left arm initial angles: {left_angles}")
                except Exception:
                    pass
            
            # 如果右臂启用且已初始化，获取右臂角度
            if self.enable_right_arm and not self._right_arm_needs_init and self.enable_drivers and self._right_arm_driver:  
                try:
                    right_angles = self.__get_joint_angles('right')
                    self.current_q = right_angles.copy()
                    self._right_arm_driver.set_init_success(True, list(right_angles))
                    self.get_logger().info(f"Right arm initial angles: {right_angles}")
                except Exception:
                    pass
    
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
        except Exception as e:
            self.get_logger().info(f"Model initialization failed: {e}")
            raise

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

    def __get_arm_moving(self, side):
        with self._lock:
            return self._common_state[side].get('moving', False)
        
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
        if side not in ["right","left"]:
            return False, "未知机械臂参数"
        
        # 检查该侧机械臂是否启用
        if side == "left" and not self.enable_left_arm:
            return False, "左臂未启用"
        if side == "right" and not self.enable_right_arm:
            return False, "右臂未启用"
        
        # 获取对应侧的驱动器和初始化状态
        arm_driver = self._left_arm_driver if side == "left" else self._right_arm_driver
        arm_needs_init = self._left_arm_needs_init if side == "left" else self._right_arm_needs_init
        
        if not act == "start" and arm_driver is not None and arm_needs_init:
            return False, f"{side}臂未上电"
        if act == "start":
            self.__set_arm_busy(side, True)
            if self.enable_drivers and arm_driver:
                ok, msg = arm_driver.initialize_power_and_wait()
                self.get_logger().info(f"{side.capitalize()} arm init result: {ok}, {msg}")
                if side == "left":
                    self._left_arm_needs_init = False if ok else self._left_arm_needs_init
                else:
                    self._right_arm_needs_init = False if ok else self._right_arm_needs_init
                
                if ok and msg == "ok":
                    try:
                        angles = self.__get_joint_angles(side)
                        self.get_logger().info(f'{side.capitalize()} arm current angles: {angles}')
                    except Exception:
                        angles = self.__init_angle()
                    self.current_q = angles.copy()
                    arm_driver.set_init_success(True, list(angles))
                    self.__show_current_vis()
                msg = "" if ok else "上电异常"
            self.__set_arm_busy(side, False)
        elif act == "stop":
            self.__set_arm_busy(side, True)
            if not self.__get_resetting(side):
                self.__set_arm_resetting(side, True)
                self._execute_reset(side)
            if self.enable_drivers and arm_driver:
                # arm_driver.set_init_success(False, None)
                arm_driver.stop()
                self.get_logger().info(f"{side.capitalize()} arm driver stopped")
                if side == "left":
                    self._left_arm_needs_init = True if ok else self._left_arm_needs_init
                else:
                    self._right_arm_needs_init = True if ok else self._right_arm_needs_init
                    
            self.__set_arm_busy(side, False)
        elif act == "init":
            self.__set_arm_busy(side, True)
            if not self.__get_resetting(side):
                self.__set_arm_resetting(side, True)
                self._execute_reset(side)
            self.__set_arm_busy(side, False)    
        elif act == "open":
            if self.enable_drivers and arm_driver:
                arm_driver.set_gripper_status(True)
        elif act == "close":
            if self.enable_drivers and arm_driver:
                arm_driver.set_gripper_status(False)
        elif act == "move":
            self.__set_arm_moving(side=side, moving=moving)
        elif act == "reset_joint":
            if self.__get_arm_moving(side) or self.__get_resetting(side):
                return False, "当前机械臂正在移动或复位中"
            self.__set_arm_busy(side, True)
            try:
                # 1. 触发驱动层回到限位/预定义零位
                self.get_logger().info(f"Executing joint reset for {side} arm...")
                success,current_joint = arm_driver.start_joint_move() 
                if not success or current_joint is None:
                    self.get_logger().info(f"{side.capitalize()} arm joint reset failed")
                    return False, f"{side}臂关节复位失败"
            
                with self._lock:
                    # 更新当前关节角数组
                    self.current_q = np.array(current_joint).copy()
                    # 如果有对应的 IK 实例，更新其内部的起始位姿参考
                    st = self.state[side]
                    st['pressing'] = False # 强制重置交互状态
                    
                self.__show_current_vis()
                
                arm_driver.set_init_success(True, list(current_joint))
                self.get_logger().info(f"{side.capitalize()} arm joint reset and state synced.")
                
            except Exception as e:
                self.get_logger().info(f"Error during joint reset: {e}")
            finally:
                self.__set_arm_busy(side, False)
        else:
            ok = False
            msg = "未知指令"
            self.get_logger().info(f"Unknown action command: {act}")

        return ok,msg


    def process_arm(self, side, current_hand_mat, is_pressing):
        if side not in self.state:
            return
        st = self.state[side]
        ik_eng = self.ik_left if side == "left" else self.ik_right
        if ik_eng is None:
            return

        if is_pressing:
            if not st['pressing']:
                pin.framesForwardKinematics(self.model, ik_eng.data, self.current_q)
                st['actual_start_ee'] = ik_eng.data.oMf[ik_eng.ee_id].copy()
                # 刚体变换逆矩阵解析公式（仅按下瞬间计算一次，后续帧复用）
                # T=[R,t;0,1]  =>  T^-1=[R^T, -R^T*t; 0, 1]
                R_T = current_hand_mat[:3, :3].T
                inv_mat = np.eye(4, dtype=current_hand_mat.dtype)
                inv_mat[:3, :3] = R_T
                inv_mat[:3, 3] = -(R_T @ current_hand_mat[:3, 3])
                st['base_hand_mat'] = inv_mat

                st['pressing'] = True

            rel_hand = st['base_hand_mat'] @ current_hand_mat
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
        if side not in self.state:
            return False
        ik_eng = self.ik_left if side == "left" else self.ik_right
        if ik_eng is None:
            return False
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
                    self.get_logger().info("Visualization update failed during reset step")
            time.sleep(dt)

        self.current_q = target_q
        st['actual_start_ee'] = ik_eng.zero_mat.copy()
        st['pressing'] = False

        if self.vis is not None:
            try:
                self.vis.viewer[ik_eng.target_node].set_transform(ik_eng.zero_mat.homogeneous)
            except Exception:
                self.get_logger().info("Failed to set Meshcat reset transform")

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

    def Run(self):
        self.__running = True
        if self.vis is not None:
            try:
                self.get_logger().info(f"Meshcat: {self.vis.viewer.url()}")
            except Exception:
                self.get_logger().info("Failed to get Meshcat URL")

        self.loop_freq = 50.0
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

            count += 1
            last_times.append(loop_start)

            # === 频率统计（滑动窗口）===
            if count % 200 == 0 and len(last_times) >= 2:
                dt = last_times[len(last_times) -1] - last_times[0]
                avg_freq = (len(last_times) - 1) / dt
                self.get_logger().info(f"IK Average Frequency: {avg_freq:.2f} Hz")

            transforms = self.fisheye_gamepad.get_status()
            if transforms['left'] is None or transforms['right'] is None:
                continue

            if self.enable_left_arm:
                with self._lock:
                    ls = self._common_state.get('left', {})
                    left_ok = (not ls.get('is_busy', True)
                               and not ls.get('resetting', False)
                               and (not self.enable_drivers or not self._left_arm_needs_init))
                    left_moving = ls.get('moving', False) if left_ok else False
                if left_ok:
                    self.process_arm('left', transforms['left'], left_moving)

            if self.enable_right_arm:
                with self._lock:
                    rs = self._common_state.get('right', {})
                    right_ok = (not rs.get('is_busy', True)
                                and not rs.get('resetting', False)
                                and (not self.enable_drivers or not self._right_arm_needs_init))
                    right_moving = rs.get('moving', False) if right_ok else False
                if right_ok:
                    self.process_arm('right', transforms['right'], right_moving)


    def stop(self):
        if self.enable_drivers:
            if self._left_arm_driver:
                self._left_arm_driver.stop()
            if self._right_arm_driver:
                self._right_arm_driver.stop()
        self.fisheye_gamepad.stop()
        self.__running = False


def main(args=None):
    rclpy.init()
    vr = None
    try:
        vr = VRSystem()
        vr.Run()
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


if __name__ == '__main__':
    main()