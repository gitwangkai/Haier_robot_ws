#!/usr/bin/env python3
"""ROS 2 node wrapping the VR-driven servo body arm control application."""
import collections
import json
import os
import time
from dataclasses import dataclass
from turtle import left
from typing import Optional
import threading

import rclpy
from rclpy.node import Node
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup

import casadi
import meshcat.geometry as g
import numpy as np
import pinocchio as pin
from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from pinocchio import casadi as cpin
from pinocchio.visualize import MeshcatVisualizer
from std_msgs.msg import Bool
from aid_robot_msgs.srv import ArmControl


LOG = rclpy.logging.get_logger('dual_arm_control_node')

# # from hair_arm_control.fisheye.fisheye_interactor import FishEyeInteractor
# from hair_arm_control.fisheye.fisheye_interactor_test import FishEyeInteractor
from hair_arm_control.pico.pico_reader import PicoReader 
from hair_arm_control.filter.weighted_moving_filter import WeightedMovingFilter
from hair_arm_control.fisheye.joint_state_shared_memory import JointStateSharedMemory

@dataclass
class DualArmConfig:
    init_q: np.ndarray
    model: Optional[pin.Model] = None
    visual_model: Optional[pin.GeometryModel] = None
    collision_model: Optional[pin.GeometryModel] = None
    vis: Optional[MeshcatVisualizer] = None
    enable_left: bool = False
    enable_right: bool = True


class DualArmIK:
    def __init__(self, config: DualArmConfig):
        self.model = config.model
        self.visual_model = config.visual_model
        self.vis = config.vis
        self.meshcat_enabled = False
        self.init_q = config.init_q.copy()
        self.enable_left = config.enable_left
        self.enable_right = config.enable_right

        # 左臂关节
        self.left_arm_indices = []
        self.left_q_indices = []
        if self.enable_left:
            left_joint_names = [
                'left_arm_J1_joint', 'left_arm_J2_joint', 'left_arm_J3_joint',
                'left_arm_J4_joint', 'left_arm_J5_joint',
                'left_arm_J6_wrist_2_joint', 'left_arm_J6_wrist_1_joint'
            ]
            self.left_arm_indices = [
                self.model.getJointId(name)
                for name in left_joint_names
                if self.model.existJointName(name)
            ]
            self.left_q_indices = [self.model.idx_qs[j_id] for j_id in self.left_arm_indices]

        # 右臂关节
        self.right_arm_indices = []
        self.right_q_indices = []
        if self.enable_right:
            right_joint_names = [
                'right_arm_J1_joint', 'right_arm_J2_joint', 'right_arm_J3_joint',
                'right_arm_J4_joint', 'right_arm_J5_joint',
                'right_arm_J6_wrist_2_joint', 'right_arm_J6_wrist_1_joint'
            ]
            self.right_arm_indices = [
                self.model.getJointId(name)
                for name in right_joint_names
                if self.model.existJointName(name)
            ]
            self.right_q_indices = [self.model.idx_qs[j_id] for j_id in self.right_arm_indices]

        # 所有臂关节索引（用于优化变量）
        self.q_indices = self.left_q_indices + self.right_q_indices
        self.nq_total = self.model.nq
        self.nq_arm = len(self.q_indices)

        # 末端执行器帧（wrist_1_Link 为手腕末端TCP）
        self.L_ee_id = self.model.getFrameId("left_joint8_Link") if self.enable_left else None
        self.R_ee_id = self.model.getFrameId("right_joint8_Link") if self.enable_right else None

        self.data = self.model.createData()
        pin.framesForwardKinematics(self.model, self.data, self.init_q)
        self.left_zero_mat = self.data.oMf[self.L_ee_id].copy() if self.enable_left else None
        self.right_zero_mat = self.data.oMf[self.R_ee_id].copy() if self.enable_right else None

        LOG.info(f"DualArmIK: nq_total={self.nq_total} nq_arm={self.nq_arm} "
                 f"left_joints={len(self.left_arm_indices)} right_joints={len(self.right_arm_indices)}")
        LOG.info(f"DualArmIK: enable_left={self.enable_left} enable_right={self.enable_right}")

        self.geom_model = getattr(config, "collision_model", None)
        if self.geom_model is None:
            LOG.info("No collision model provided, skipping collision detection.")
        else:
            self.__InitCollision()

        self.__init_ik_model()
        self.__init_visualization()

    def __InitCollision(self):
        self.monitored_pair_ids = []

        def get_geom_id(name):
            for i, obj in enumerate(self.geom_model.geometryObjects):
                if name in obj.name:
                    return i
            return None

        # 双臂末端互碰
        left_end_parts = ["left_arm_J4_Link", "left_arm_J5_Link", 
                        "left_arm_J6_wrist_1_Link","left_index_finger_1_Link",
                        "left_middle_finger_2_Link","left_thumb_finger_2_Link"]
        right_end_parts = ["right_arm_J4_link", "right_arm_J5_link", 
                           "right_arm_J6_wrist_1_Link","right_index_finger_1_Link",
                           "right_middle_finger_2_Link","right_thumb_finger_2_Link"]
        for lp in left_end_parts:
            li = get_geom_id(lp)
            if li is None:
                continue
            for rp in right_end_parts:
                ri = get_geom_id(rp)
                if ri is not None:
                    self.geom_model.addCollisionPair(pin.CollisionPair(li, ri))

        # 手臂与基座碰撞
        base_parts = ["base_link"]
        for side_parts in [left_end_parts, right_end_parts]:
            for arm_part in side_parts:
                ai = get_geom_id(arm_part)
                if ai is None:
                    continue
                for bp in base_parts:
                    bi = get_geom_id(bp)
                    if bi is not None:
                        self.geom_model.addCollisionPair(pin.CollisionPair(ai, bi))

        # 臂内自碰撞
        left_base_ps = ["left_arm_J2_link", "left_arm_J3_link"]
        left_end_self = ["left_arm_J5_Link", "left_arm_J6_wrist_1_Link","left_index_finger_1_Link","left_middle_finger_2_Link","left_thumb_finger_2_Link"]
        right_base_ps = ["right_arm_J2_link", "right_arm_J3_link"]
        right_end_self = ["right_arm_J5_link", "right_arm_J6_wrist_1_Link","right_index_finger_1_Link","right_middle_finger_2_Link","right_thumb_finger_2_Link"]
        for base_ps, end_ps in [(left_base_ps, left_end_self), (right_base_ps, right_end_self)]:
            for bp in base_ps:
                bi = get_geom_id(bp)
                if bi is None:
                    continue
                for ep in end_ps:
                    ei = get_geom_id(ep)
                    if ei is not None:
                        self.geom_model.addCollisionPair(pin.CollisionPair(bi, ei))

        LOG.info(f"[COLLISION] Added {len(self.geom_model.collisionPairs)} collision pairs.")
        self.monitored_pair_ids = list(range(len(self.geom_model.collisionPairs)))
        self.geometry_data = pin.GeometryData(self.geom_model)

    def set_vis(self, vis):
        """动态设置/清除 meshcat visualizer(用于延迟初始化)"""
        self.vis = vis
        if vis is not None:
            self.__init_visualization()

    def __init_visualization(self):
        if self.vis is None:
            return
        try:
            if self.enable_left:
                self.vis.viewer['arm_left'].set_object(g.triad(0.15))
                self.vis.viewer['arm_left'].set_transform(self.left_zero_mat.homogeneous)
            if self.enable_right:
                self.vis.viewer['arm_right'].set_object(g.triad(0.15))
                self.vis.viewer['arm_right'].set_transform(self.right_zero_mat.homogeneous)
        except Exception:
            LOG.info("Meshcat visualization initialization failed; disabling vis.")
            self.vis = None

    def __init_ik_model(self):
        self.cmodel = cpin.Model(self.model)
        self._solvers = {}

        if self.enable_left:
            self._solvers['left'] = self._build_arm_solver(
                self.left_q_indices, self.right_q_indices, self.L_ee_id)
        if self.enable_right:
            self._solvers['right'] = self._build_arm_solver(
                self.right_q_indices, self.left_q_indices, self.R_ee_id)

        self.init_data = np.zeros(self.nq_total)
        self.threshold_deg = 20.0

    def _build_arm_solver(self, arm_q_indices, other_q_indices, ee_frame_id):
        """为单臂构建独立的IPOPT求解器(6变量)使用log6误差"""
        cdata = self.cmodel.createData()
        n_arm = len(arm_q_indices)

        # SX域：构建log6误差函数
        sx_q_full = casadi.SX.sym("q_full", self.nq_total)
        sx_tf = casadi.SX.sym("tf", 4, 4)
        cpin.framesForwardKinematics(self.cmodel, cdata, sx_q_full)
        ee_pose = cdata.oMf[ee_frame_id]
        error_vec_sx = cpin.log6(ee_pose.inverse() * cpin.SE3(sx_tf)).vector
        kin_error_func = casadi.Function("kin_error", [sx_q_full, sx_tf], [error_vec_sx])

        # MX域：Opti问题
        opti = casadi.Opti()
        var_q_active = opti.variable(n_arm)
        param_q_full_init = opti.parameter(self.nq_total)
        param_tf = opti.parameter(4, 4)

        # 构建完整q向量（MX域）：用param_q_full_init作为基础，替换臂关节为优化变量
        q_full_list = [param_q_full_init[i] for i in range(self.nq_total)]
        for i, q_idx in enumerate(arm_q_indices):
            q_full_list[q_idx] = var_q_active[i]
        var_q_full_mx = casadi.vertcat(*q_full_list)

        error_vec = kin_error_func(var_q_full_mx, param_tf)
        pos_error = error_vec[:3]
        ori_error = error_vec[3:]
        totalcost = casadi.sumsqr(1.0 * pos_error) + casadi.sumsqr(0.1 * ori_error)
        reg_cost = casadi.sumsqr(var_q_active)
        smooth_cost = casadi.sumsqr(var_q_active - param_q_full_init[arm_q_indices])

        lower = np.array([self.model.lowerPositionLimit[i] for i in arm_q_indices])
        upper = np.array([self.model.upperPositionLimit[i] for i in arm_q_indices])
        opti.subject_to(opti.bounded(lower, var_q_active, upper))
        opti.minimize(30 * totalcost + 0.01 * reg_cost + 1.5 * smooth_cost)

        opts = {
            'expand': True,
            'detect_simple_bounds': True,
            'calc_lam_p': False,
            'print_time': False,
            'structure_detection': 'none',
            'fatrop.max_iter': 30,
            # 'fatrop.tol': 1e-4,
            'fatrop.tol': 1e-3,
            'fatrop.accept_every_trial_step': False,
            'fatrop.warm_start_init_point': True,
            'fatrop.print_level': 0,
        }
        opti.solver("fatrop", opts)
        return {
            'opti': opti,
            'var_q_active': var_q_active,
            'param_q_full_init': param_q_full_init,
            'param_tf': param_tf,
            'arm_q_indices': arm_q_indices,
            'other_q_indices': other_q_indices,
            'ee_frame_id': ee_frame_id,
        }

    def check_self_collision(self, q, verbose=False) -> bool:
        if self.geom_model is None or self.geometry_data is None:
            return False
        pin.framesForwardKinematics(self.model, self.data, q)
        pin.updateGeometryPlacements(self.model, self.data, self.geom_model, self.geometry_data)
        collision = pin.computeCollisions(self.geom_model, self.geometry_data, stop_at_first_collision=True)
        if collision and verbose:
            for k in range(len(self.geom_model.collisionPairs)):
                cr = self.geometry_data.collisionResults[k]
                if cr.isCollision():
                    pair = self.geom_model.collisionPairs[k]
                    name1 = self.geom_model.geometryObjects[pair.first].name
                    name2 = self.geom_model.geometryObjects[pair.second].name
                    LOG.info(f"COLLISION: {name1} <-> {name2}")
                    break
        return collision

    def solve_arm_ik(self, side, target_mat, current_full_q):
        """单臂独立IK求解(6变量)。返回 (new_full_q, success)"""
        if side not in self._solvers:
            return current_full_q, False

        s = self._solvers[side]
        arm_q = np.array([current_full_q[i] for i in s['arm_q_indices']])

        s['opti'].set_initial(s['var_q_active'], arm_q)
        s['opti'].set_value(s['param_q_full_init'], current_full_q)
        s['opti'].set_value(s['param_tf'], target_mat)

        try:
            sol = s['opti'].solve_limited()
            sol_arm_q = np.array(sol.value(s['var_q_active'])).flatten()

            diffs = np.abs(sol_arm_q - arm_q)
            if np.max(diffs) > np.radians(self.threshold_deg):
                LOG.info(f"IK jump blocked ({side}). Diff: {np.degrees(np.max(diffs)):.1f}°")
                return current_full_q, False

            result_q = current_full_q.copy()
            for i, idx in enumerate(s['arm_q_indices']):
                result_q[idx] = sol_arm_q[i]

            if self.check_self_collision(result_q):
                LOG.info(f"IK solution rejected due to collision ({side})")
                return current_full_q, False

            if self.vis is not None and self.meshcat_enabled:
                target_node = 'arm_left' if side == 'left' else 'arm_right'
                self.vis.viewer[target_node].set_transform(target_mat)

            return result_q, True

        except Exception as exc:
            LOG.info(f"IK solver failed ({side}). {exc}")
            return current_full_q, False
        
class VRSystem(Node):
    _COMMON_PARAMS = [
        ('enable_left_arm',  True),
        ('enable_right_arm', True)
    ]

    def __init__(self):
        super().__init__('servo_control_node')
        self.declare_parameter('enable_drivers', True)
        self.declare_parameter('enable_visualization', True)
        for name, default in self._COMMON_PARAMS:
            self.declare_parameter(name, default)

        self.enable_drivers = bool(self.get_parameter('enable_drivers').value)
        self.enable_visualization = bool(self.get_parameter('enable_visualization').value)
        self.enable_left_arm = bool(self.get_parameter('enable_left_arm').value)
        self.enable_right_arm = bool(self.get_parameter('enable_right_arm').value)
        self.enable_left_arm = True
        self.enable_right_arm = True
        if not self.enable_drivers:
            self.enable_visualization = True
        # self.enable_visualization = False
        self.get_logger().info(f"ENABLE_DRIVERS={int(self.enable_drivers)} ENABLE_VISUALIZATION={int(self.enable_visualization)}")
        self.get_logger().info(f"ENABLE_LEFT_ARM={int(self.enable_left_arm)} ENABLE_RIGHT_ARM={int(self.enable_right_arm)}")


        self._left_arm_needs_init = True if (self.enable_drivers and self.enable_left_arm) else False
        self._right_arm_needs_init = True if (self.enable_drivers and self.enable_right_arm) else False

        # 回调组
        self._service_cb_group = MutuallyExclusiveCallbackGroup()

        self._joint_target_shm = {}
        for side, enabled in [('left', self.enable_left_arm), ('right', self.enable_right_arm)]:
            if enabled:
                shm = JointStateSharedMemory(side, create=True, prefix='arm_joint_target')
                shm.open()
                self._joint_target_shm[side] = shm
        self._current_joint_targets = {'left': [0.0] * 7, 'right': [0.0] * 7}

        # meshcat显示开关（默认关闭，收到True时开启）
        self._meshcat_display_enabled = False
        self.create_subscription(Bool, '/enable_meshcat_display', self._on_meshcat_display, 1)


        # /arm_driver_notify 服务（fish_driver_node 调用，同步状态）
        self.create_service(ArmControl, '/arm_driver_notify', self._handle_driver_notify, callback_group=self._service_cb_group)
        self.__init_model()
        
        # 初始化双臂联合IK
        self.dual_ik = None
        dual_cfg = DualArmConfig(
            init_q=self.init_model_q,
            model=self.model,
            visual_model=self.visual_model,
            collision_model=self.collision_model,
            vis=self.vis,
            enable_left=self.enable_left_arm,
            enable_right=self.enable_right_arm,
        )
        try:
            self.dual_ik = DualArmIK(dual_cfg)
            self.get_logger().info("DualArmIK initialized successfully")
        except Exception as ex:
            self.get_logger().info(f"DualArmIK failed to initialize: {ex}")
            raise

        try:
            self.fisheye_gamepad = PicoReader("192.168.112.79", 12345)
            self.fisheye_gamepad.start()

            # self.fisheye_gamepad = FishEyeInteractor(self)
            # self.fisheye_gamepad.start()
        except Exception as ex:
            self.get_logger().info(f"Failed to initialize FishEyeInteractor: {ex}")
            raise
        self._lock = threading.Lock()
        self._common_state = {}
        self.state = {}
        
        # 初始化左臂状态
        if self.enable_left_arm and self.dual_ik:
            self._common_state["left"] = {
                "moving": False,
                "resetting": False,
                "is_busy": False,   
            }
            self.state['left'] = {
                'pressing': False,
                'base_hand_mat': self.dual_ik.left_zero_mat.homogeneous.copy(),
                'actual_start_ee': self.dual_ik.left_zero_mat.copy()
            }
        
        # 初始化右臂状态
        if self.enable_right_arm and self.dual_ik:
            self._common_state["right"] = {
                "moving": False,
                "resetting": False,
                "is_busy": False,   
            }
            self.state['right'] = {
                'pressing': False,
                'base_hand_mat': self.dual_ik.right_zero_mat.homogeneous.copy(),
                'actual_start_ee': self.dual_ik.right_zero_mat.copy()
            }

        # 关节角滤波器（加权滑动平均）
        filter_weights = [0.4, 0.3, 0.2, 0.1]
        self._joint_filters = {}
        if self.enable_left_arm:
            self._joint_filters['left'] = WeightedMovingFilter(filter_weights, data_size=7)
        if self.enable_right_arm:
            self._joint_filters['right'] = WeightedMovingFilter(filter_weights, data_size=7)

        self.__show_current_vis(force=True)
        self.__running = False

        self._filter_log = {'raw': [], 'filtered': [], 'timestamps': []}

    def __show_current_vis(self, force=False):
        if self.vis and (self._meshcat_display_enabled or force):
            try:
                self.vis.display(self.current_q)
            except Exception:
                self.get_logger().info("Meshcat display failed")

    def _on_meshcat_display(self, msg: Bool):
        if self._meshcat_display_enabled == msg.data:
            return
        self._meshcat_display_enabled = msg.data
        if self.dual_ik is not None:
            self.dual_ik.meshcat_enabled = msg.data
        if msg.data:
            self._ensure_meshcat()
            # 切回启用时刷新一次当前姿态
            if self.vis is not None:
                try:
                    self.vis.display(self.current_q)
                except Exception:
                    pass
        self.get_logger().info(f"Meshcat display {'enabled' if msg.data else 'disabled'}")

    def _ensure_meshcat(self):
        """首次启用时创建 meshcat(只创建一次,之后复用同一实例避免泄漏)"""
        if not self.enable_visualization:
            return
        if self.vis is not None:
            return
        try:
            self.vis = MeshcatVisualizer(self.model, self.visual_model, self.visual_model)
            self.vis.initViewer(open=False)
            self.vis.loadViewerModel()
            self.vis.display(self.current_q)
            if self.dual_ik is not None:
                self.dual_ik.set_vis(self.vis)
            self.get_logger().info(f"Meshcat initialized: {self.vis.viewer.url()}")
        except Exception as e:
            self.get_logger().info(f"Failed to initialize Meshcat: {e}")
            self.vis = None

    def _publish_joint_target(self, side: str, angles: list):
        """发布合并关节目标话题(fish_driver_node 订阅后下发到驱动）"""
        self._current_joint_targets[side] = [float(v) for v in angles[:7]]
        shm = self._joint_target_shm.get(side)
        if shm:
            shm.write(self._current_joint_targets[side] + [-1.0])  # gripper: -1 = 不变

    def __init_model(self):
        try:
            servo_share = get_package_share_directory('haier_robot_urdf')
        except PackageNotFoundError:
            servo_share = '/home/ros2/workspace/hair_optmation_ws/src/haier_robot_urdf'

        urdf_path = os.path.join(servo_share, 'urdf', 'haier_robot_urdf.urdf')

        try:
        
            package_dirs = [servo_share]
            model_full, collision_model_full, visual_model_full = pin.buildModelsFromUrdf(
                urdf_path, package_dirs=package_dirs
            )

            locked_names = [
                'left_wheel_joint', 'right_wheel_joint', 'bozi_joint',
                'left_arm_base_joint', 'right_arm_base_joint',
                'left_index_finger_1_joint', 'left_index_finger_2_joint',
                'left_middle_finger_1_joint', 'left_middle_finger_2_joint',
                'left_thumb_finger_1_joint', 'left_thumb_finger_2_joint',
                'right_index_finger_1_joint', 'right_index_finger_2_joint',
                'right_middle_finger_1_joint', 'right_middle_finger_2_joint',
                'right_thumb_finger_1_joint', 'right_thumb_finger_2_joint',
            ]
            locked_ids = [model_full.getJointId(n) for n in locked_names if model_full.existJointName(n)]
            q_ref = pin.neutral(model_full)
            self.model, self.visual_model = pin.buildReducedModel(model_full, visual_model_full, locked_ids, q_ref)
            _, self.collision_model = pin.buildReducedModel(model_full, collision_model_full, locked_ids, q_ref)

            self.init_model_q = pin.neutral(self.model)
            self.current_q = self.init_model_q.copy()

            # meshcat 延迟初始化：仅在 _meshcat_display_enabled=True 时创建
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
            self.get_logger().info(f"Setting {side} arm resetting state to {resetting}")
            if not resetting == self._common_state[side]['resetting']:
                self.get_logger().info(f"Setting {side} arm resetting state to {resetting}")    
            self._common_state[side]['resetting'] = resetting

    def __get_resetting(self, side):
        with self._lock:
            return self._common_state[side].get('resetting', False)

        
    # ================================================================
    #  /arm_driver_notify 服务处理（由 fish_driver_node 调用同步状态）
    # ================================================================
    def _handle_driver_notify(self, request, response):
        res_data = {"code": 200, "msg": "ok"}
        try:
            data = json.loads(request.request)
            act = data.get('act', '')
            side = data.get('side', 'right')
            payload = data.get('data', {})

            if side not in ['left', 'right']:
                res_data = {"code": 400, "msg": "未知side"}
                response.response = json.dumps(res_data, ensure_ascii=False)
                return response

            if act == 'power_on':
                angles = payload.get('angles', [])
                if angles and len(angles) >= 7:
                    arr = np.asarray(angles[:7], dtype=float)
                    q_indices = self.dual_ik.left_q_indices if side == 'left' else self.dual_ik.right_q_indices
                    for i, idx in enumerate(q_indices[:7]):
                        self.current_q[idx] = arr[i]
                    self._publish_joint_target(side, arr.tolist())
                    self.get_logger().info(f'{side} arm power on, angles synced: {arr.tolist()}')
                if side == 'left':
                    self._left_arm_needs_init = False
                else:
                    self._right_arm_needs_init = False
                self.__show_current_vis()

            elif act == 'power_off':
                if side == 'left':
                    self._left_arm_needs_init = True
                else:
                    self._right_arm_needs_init = True
                self.get_logger().info(f'{side} arm powered off')

            elif act == 'set_moving':
                moving = payload.get('moving', False)
                self.__set_arm_moving(side=side, moving=moving)

            elif act == 'set_busy':
                busy = payload.get('busy', False)
                self.__set_arm_busy(side, busy)

            elif act == 'request_reset':
                self.__set_arm_busy(side, True)
                if side in self._common_state:
                    if not self.__get_resetting(side):
                        self.__set_arm_resetting(side, True)
                        self._execute_reset(side)
                self.get_logger().info(f'{side} arm reset done')
                self.__set_arm_busy(side, False)

            elif act == 'joint_reset_done':
                angles = payload.get('angles', [])
                if angles and len(angles) >= 7:
                    with self._lock:
                        arr = np.asarray(angles[:7], dtype=float)
                        q_indices = self.dual_ik.left_q_indices if side == 'left' else self.dual_ik.right_q_indices
                        for i, idx in enumerate(q_indices[:7]):
                            self.current_q[idx] = arr[i]
                        if side in self.state:
                            self.state[side]['pressing'] = False
                    self._publish_joint_target(side, arr.tolist())
                    self.__show_current_vis()
                    self.get_logger().info(f'{side} arm joint reset synced: {arr.tolist()}')
            else:
                res_data = {"code": 400, "msg": f"未知通知: {act}"}

        except Exception as e:
            res_data = {"code": 400, "msg": str(e)}

        response.response = json.dumps(res_data, ensure_ascii=False)
        return response

    def _apply_joint_filter(self):
        """对current_q中的臂关节应用滤波,写回current_q"""
        if self.enable_left_arm and 'left' in self._joint_filters:
            raw = self.current_q[self.dual_ik.left_q_indices].copy()
            self._joint_filters['left'].add_data(raw)
            filtered = self._joint_filters['left'].filtered_data
            for i, idx in enumerate(self.dual_ik.left_q_indices):
                self.current_q[idx] = filtered[i]
        if self.enable_right_arm and 'right' in self._joint_filters:
            raw = self.current_q[self.dual_ik.right_q_indices].copy()
            self._joint_filters['right'].add_data(raw)
            filtered = self._joint_filters['right'].filtered_data
            for i, idx in enumerate(self.dual_ik.right_q_indices):
                self.current_q[idx] = filtered[i]

    def _compute_target(self, side, current_hand_mat, is_pressing):
        """计算单臂目标SE3矩阵,返回4x4 homogeneous或None(不需要更新时)"""
        if side not in self.state:
            return None
        st = self.state[side]
        ee_id = self.dual_ik.L_ee_id if side == "left" else self.dual_ik.R_ee_id

        if is_pressing:
            if not st['pressing']:
                pin.framesForwardKinematics(self.model, self.dual_ik.data, self.current_q)
                st['actual_start_ee'] = self.dual_ik.data.oMf[ee_id].copy()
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
            
            return target_mat.homogeneous
        else:
            st['pressing'] = False
            return None

    def process_dual_arm(self, transforms, buttons, left_ok, right_ok):
        """独立求解每只臂的IK(各6变量),互不干扰"""
        if self.dual_ik is None:
            return

        left_pressing = buttons.get('LG', False) if left_ok else False
        right_pressing = buttons.get('RG', False) if right_ok else False

        any_solved = False

        # 左臂
        if self.enable_left_arm and left_ok and left_pressing:
            left_target = self._compute_target('left', transforms['l'], True)
            if left_target is not None:
                # t0 = time.perf_counter()
                new_q, ok = self.dual_ik.solve_arm_ik('left', left_target, self.current_q)
                # dt_ms = (time.perf_counter() - t0) * 1000
                # LOG.info(f"IK left: {dt_ms:.1f}ms ok={ok}")
                if ok:
                    self.current_q = new_q
                    any_solved = True
        elif self.enable_left_arm and left_ok:
            self._compute_target('left', transforms['l'], False)

        # 右臂
        if self.enable_right_arm and right_ok and right_pressing:
            right_target = self._compute_target('right', transforms['r'], True)
            if right_target is not None:
                # t0 = time.perf_counter()
                new_q, ok = self.dual_ik.solve_arm_ik('right', right_target, self.current_q)
                # dt_ms = (time.perf_counter() - t0) * 1000
                # LOG.info(f"IK right: {dt_ms:.1f}ms ok={ok}")
                if ok:
                    self.current_q = new_q
                    any_solved = True
        elif self.enable_right_arm and right_ok:
            self._compute_target('right', transforms['r'], False)

        if any_solved:
            # 记录滤波前
            # raw_q = self.current_q.copy()

            # 滤波处理
            self._apply_joint_filter()

            # # 记录滤波对比（用右臂或左臂的关节）
            # side_indices = self.dual_ik.right_q_indices if self.enable_right_arm else self.dual_ik.left_q_indices
            # if side_indices:
            #     self._filter_log['raw'].append(raw_q[side_indices].copy())
            #     self._filter_log['filtered'].append(self.current_q[side_indices].copy())
            #     self._filter_log['timestamps'].append(time.perf_counter())

            # 可视化（仅在 meshcat 启用时更新）
            if self.vis is not None and self._meshcat_display_enabled:
                try:
                    self.vis.display(self.current_q)
                except Exception:
                    pass
            # 发布关节：滤波后左右臂一起发布
            if self.enable_drivers:
                if self.enable_left_arm:
                    self._publish_joint_target('left', list(self.current_q[self.dual_ik.left_q_indices][:7]))
                if self.enable_right_arm:
                    self._publish_joint_target('right', list(self.current_q[self.dual_ik.right_q_indices][:7]))

    def _plan_collision_free_path(self, side, start_q, goal_q, q_indices, max_iter=500, step_size=0.1):
        """RRT-Connect 关节空间避障路径规划，仅对指定臂的关节采样"""
        import random

        lower = np.array([self.dual_ik.model.lowerPositionLimit[i] for i in q_indices])
        upper = np.array([self.dual_ik.model.upperPositionLimit[i] for i in q_indices])

        def get_arm_q(full_q):
            return np.array([full_q[i] for i in q_indices])

        def set_arm_q(full_q, arm_q):
            q = full_q.copy()
            for i, idx in enumerate(q_indices):
                q[idx] = arm_q[i]
            return q

        def random_sample():
            return lower + np.random.random(len(q_indices)) * (upper - lower)

        def distance(a, b):
            return np.linalg.norm(a - b)

        def steer(from_q, to_q, max_step):
            diff = to_q - from_q
            dist = np.linalg.norm(diff)
            if dist <= max_step:
                return to_q
            return from_q + diff * (max_step / dist)

        def is_collision_free_edge(arm_q1, arm_q2, n_checks=5):
            for alpha in np.linspace(0, 1, n_checks):
                q_interp = arm_q1 + alpha * (arm_q2 - arm_q1)
                full_q = set_arm_q(start_q, q_interp)
                if self.dual_ik.check_self_collision(full_q):
                    return False
            return True

        start_arm = get_arm_q(start_q)
        goal_arm = get_arm_q(goal_q)

        # 检查起点和终点
        if self.dual_ik.check_self_collision(start_q):
            self.get_logger().info(f"RRT: start config in collision for {side}")
            return []
        if self.dual_ik.check_self_collision(goal_q):
            self.get_logger().info(f"RRT: goal config in collision for {side}")
            return []

        # 双树 RRT
        tree_a = [(start_arm, -1)]  # (node, parent_idx)
        tree_b = [(goal_arm, -1)]

        def nearest(tree, q):
            dists = [distance(node[0], q) for node in tree]
            return int(np.argmin(dists))

        def extend(tree, q_target):
            idx = nearest(tree, q_target)
            q_near = tree[idx][0]
            q_new = steer(q_near, q_target, step_size)
            if is_collision_free_edge(q_near, q_new):
                tree.append((q_new, idx))
                return len(tree) - 1, q_new
            return None, None

        def connect(tree, q_target):
            while True:
                idx, q_new = extend(tree, q_target)
                if idx is None:
                    return None
                if distance(q_new, q_target) < 1e-3:
                    return idx

        def extract_path(tree, idx):
            path = []
            while idx != -1:
                path.append(tree[idx][0])
                idx = tree[idx][1]
            path.reverse()
            return path

        for _ in range(max_iter):
            q_rand = random_sample() if random.random() > 0.1 else goal_arm
            idx_a, q_new_a = extend(tree_a, q_rand)
            if idx_a is not None:
                idx_b = connect(tree_b, q_new_a)
                if idx_b is not None:
                    path_a = extract_path(tree_a, idx_a)
                    path_b = extract_path(tree_b, idx_b)
                    path_b.reverse()
                    full_path = path_a + path_b
                    # 转为 full_q 轨迹并细分
                    result = []
                    for i in range(len(full_path) - 1):
                        n_sub = max(2, int(distance(full_path[i], full_path[i+1]) / 0.02))
                        for alpha in np.linspace(0, 1, n_sub, endpoint=(i == len(full_path) - 2)):
                            arm_q = full_path[i] + alpha * (full_path[i+1] - full_path[i])
                            result.append(set_arm_q(start_q, arm_q))
                    self.get_logger().info(f"RRT: found path with {len(result)} waypoints for {side}")
                    return result
            # 交换树
            tree_a, tree_b = tree_b, tree_a

        return []

    def reset_arm(self, side, num_steps=50):
        if side not in self.state:
            return False
        if self.dual_ik is None:
            return False
        st = self.state[side]
        ee_id = self.dual_ik.L_ee_id if side == "left" else self.dual_ik.R_ee_id
        q_indices = self.dual_ik.left_q_indices if side == "left" else self.dual_ik.right_q_indices
        zero_mat = self.dual_ik.left_zero_mat if side == "left" else self.dual_ik.right_zero_mat
        target_node = 'arm_left' if side == "left" else 'arm_right'
        neutral_q_full = self.init_model_q.copy()
        start_q_full = self.current_q.copy()

        # 只插值该臂的关节，另一臂保持不变
        trajectory = []
        for alpha in np.linspace(0.0, 1.0, num_steps):
            q_step = start_q_full.copy()
            for idx in q_indices:
                q_step[idx] = start_q_full[idx] + alpha * (neutral_q_full[idx] - start_q_full[idx])
            trajectory.append(q_step)
        safe_trajectory = []
        # for q in trajectory:
        #     if self.dual_ik.check_self_collision(q):
        #         self.get_logger().info(f"reset_to_home: collision detected for {side}")
        #         return False
        #     safe_trajectory.append(q)
        collision_found = False
        for q in trajectory:
            if self.dual_ik.check_self_collision(q):
                collision_found = True
                break
            safe_trajectory.append(q)

        if collision_found:
            self.get_logger().info(f"reset_to_home: linear path has collision for {side}, using RRT planner")
            safe_trajectory = self._plan_collision_free_path(side, start_q_full, neutral_q_full, q_indices)

        if not safe_trajectory:
            self.get_logger().info(f"reset_to_home: no collision-free path found for {side}")
            return False
        dt = 0.02
        for interp_q_full in safe_trajectory:
            if self.__running == False:
                return False
            self.current_q = interp_q_full.copy()
            self._apply_joint_filter()
            arm_angles = self.current_q[q_indices].tolist()
            if self.enable_drivers:
                self._publish_joint_target(side, arm_angles)

            if self.vis is not None and self._meshcat_display_enabled:
                try:
                    pin.forwardKinematics(self.model, self.dual_ik.data, interp_q_full)
                    pin.updateFramePlacements(self.model, self.dual_ik.data)
                    current_ee_mat = self.dual_ik.data.oMf[ee_id].homogeneous
                    self.vis.viewer[target_node].set_transform(current_ee_mat)
                    self.vis.display(interp_q_full)
                except Exception:
                    self.get_logger().info("Visualization update failed during reset step")
            time.sleep(dt)

        self.current_q = safe_trajectory[-1].copy()
        st['actual_start_ee'] = zero_mat.copy()
        st['pressing'] = False

        if self.vis is not None and self._meshcat_display_enabled:
            try:
                self.vis.viewer[target_node].set_transform(zero_mat.homogeneous)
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

        self.loop_freq = 100.0
        self.loop_period = 1.0 / self.loop_freq

        next_loop_time = time.perf_counter()
        last_times = collections.deque(maxlen=100)  # 滑动窗口
        count = 0

        while self.__running:
            try:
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

                transforms, buttons = self.fisheye_gamepad.get_transformations_and_buttons()
                
                if 'r' not in transforms or transforms['r'] is  None or 'l' not in transforms or transforms['l'] is None:
                    continue

                # 判断左右臂是否可用
                left_ok = False
                right_ok = False

                if self.enable_left_arm:
                    with self._lock:
                        ls = self._common_state.get('left', {})
                        left_ok = (not ls.get('is_busy', True)
                                and not ls.get('resetting', False)
                                and (not self.enable_drivers or not self._left_arm_needs_init))
                    if left_ok and buttons.get('X', False):
                        if not self.__get_resetting('left'):
                            self.__set_arm_resetting('left', True)
                            self._execute_reset('left')

                if self.enable_right_arm:
                    with self._lock:
                        rs = self._common_state.get('right', {})
                        right_ok = (not rs.get('is_busy', True)
                                    and not rs.get('resetting', False)
                                    and (not self.enable_drivers or not self._right_arm_needs_init))
                    if right_ok and buttons.get('A', False):
                        if not self.__get_resetting('right'):
                            self.__set_arm_resetting('right', True)
                            self._execute_reset('right')

                self.process_dual_arm(transforms, buttons, left_ok, right_ok)
            except Exception as e:
                self.get_logger().info(f"Loop error: {e}")
                break


    def stop(self):
        self.__running = False
        self.fisheye_gamepad.stop()
        for shm in self._joint_target_shm.values():
            shm.unlink()
            shm.close()
        #self._plot_filter_comparison()
        time.sleep(0.1)  
     

    def _plot_filter_comparison(self):
        """绘制滤波前后关节角度对比曲线"""
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt

        log = self._filter_log
        if not log['raw']:
            return

        raw = np.array(log['raw'])
        filtered = np.array(log['filtered'])
        t = np.array(log['timestamps'])
        t -= t[0]  # 归零

        n_joints = raw.shape[1]
        fig, axes = plt.subplots(n_joints, 1, figsize=(12, 3 * n_joints), sharex=True)
        if n_joints == 1:
            axes = [axes]

        for j in range(n_joints):
            axes[j].plot(t, np.degrees(raw[:, j]), 'r-', alpha=0.5, label='Raw (IK)')
            axes[j].plot(t, np.degrees(filtered[:, j]), 'b-', label='Filtered')
            axes[j].set_ylabel(f'Joint {j+1} (deg)')
            axes[j].legend(loc='upper right')
            axes[j].grid(True)

        axes[-1].set_xlabel('Time (s)')
        fig.suptitle('Joint Angle: Raw vs Filtered')
        fig.tight_layout()
        path = '/home/ros2/workspace/hair_optmation_ws/filter_comparison.png'
        fig.savefig(path, dpi=100)
        plt.close(fig)
        LOG.info(f"Filter comparison plot saved to {path}")


def main(args=None):
    rclpy.init()
    vr = None
    try:
        vr = VRSystem()

        executor = rclpy.executors.MultiThreadedExecutor(num_threads=1)
        executor.add_node(vr)
  
        spin_thread = threading.Thread(target=executor.spin, daemon=True)
        spin_thread.start()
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