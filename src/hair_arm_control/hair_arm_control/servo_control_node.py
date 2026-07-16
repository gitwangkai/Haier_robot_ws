#!/usr/bin/env python3
"""ROS 2 node wrapping the VR-driven servo body arm control application."""
import collections
import json
import os
import time
import math
from dataclasses import dataclass
from typing import Optional
import threading

import rclpy
from rclpy.node import Node
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup

import casadi
import numpy as np
import pinocchio as pin
from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from pinocchio import casadi as cpin

from std_msgs.msg import Bool
from aid_robot_msgs.srv import ArmControl

LOG = rclpy.logging.get_logger('dual_arm_control_node')

from hair_arm_control.fisheye.fisheye_interactor import FishEyeInteractor
from hair_arm_control.pico.pico_reader import PicoReader
from hair_arm_control.filter.weighted_moving_filter import WeightedMovingFilter
from hair_arm_control.filter.rrt_planner import RRTPlanner
from hair_arm_control.filter.ik_function import DecoupledWristKinematics
from hair_arm_control.fisheye.joint_state_shared_memory import JointStateSharedMemory
from hair_arm_control.web_view.web_visualizer import WebVisualizer


@dataclass
class DualArmConfig:
    init_q: np.ndarray
    model: Optional[pin.Model] = None
    visual_model: Optional[pin.GeometryModel] = None
    collision_model: Optional[pin.GeometryModel] = None
    enable_left: bool = False
    enable_right: bool = True


class DualArmIK:
    def __init__(self, config: DualArmConfig):
        self.model = config.model
        self.visual_model = config.visual_model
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
                'left_arm_J6_wrist_1_joint', 'left_arm_J6_wrist_2_joint'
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
                'right_arm_J6_wrist_1_joint', 'right_arm_J6_wrist_2_joint'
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

    def __InitCollision(self):
        self.monitored_pair_ids = []

        def get_geom_id(name):
            for i, obj in enumerate(self.geom_model.geometryObjects):
                if name in obj.name:
                    return i
            return None
        #屏幕和关节2、3的碰撞
        screen_parts = ["pingmu_Link"]
        joint23_parts = ["left_arm_J2_link", "left_arm_J3_link","left_arm_J4_Link","left_arm_J5_Link",
                        "right_arm_J2_link", "right_arm_J3_link","right_arm_J4_link", "right_arm_J5_link"]
        for sp in screen_parts:
            si = get_geom_id(sp)
            if si is None:
                continue
            for jp in joint23_parts:
                ji = get_geom_id(jp)
                if ji is not None:
                    self.geom_model.addCollisionPair(pin.CollisionPair(si, ji))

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
        LOG.info(f"lower:{lower}     high:{upper}")
        opti.subject_to(opti.bounded(lower, var_q_active, upper))
        # =========================================================================
        var_pitch = var_q_active[-2]  # 第6轴
        var_roll  = var_q_active[-1]  # 第7轴

        # 直接使用 upper 里的弧度值（-2 对应 pitch 轴上限，-1 对应 roll 轴上限）
        # 这样即使以后在 URDF 里把 12度/6度 改成了别的值，代码也完全不用动
        pitch_limit = upper[-2]
        roll_limit  = upper[-1]

        # 施加非线性内切椭圆约束
        ellipse_constraint = (var_pitch / pitch_limit)**2 + (var_roll / roll_limit)**2
        opti.subject_to(ellipse_constraint <= 1.0)
        # =========================================================================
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

            return result_q, True

        except Exception as exc:
            LOG.info(f"IK solver failed ({side}). {exc}")
            return current_full_q, False
        
class VRSystem(Node):
    _COMMON_PARAMS = [
        ('enable_left_arm',  True),
        ('enable_right_arm', True)
    ]
    def __LoadParameters(self):
        self.declare_parameter('enable_drivers', True)
        self.declare_parameter('enable_pico', False)
        self.declare_parameter('pico_ip', '192.168.112.79')
        self.declare_parameter('pico_port', 12345)
        self.declare_parameter('reset_deg_per_step', 1.0)
        self.declare_parameter('rrt_step_size', 0.1)
        self.declare_parameter('rrt_sub_step_res', 0.02)
        self.declare_parameter('left_arm_pick_angles', [0.0, 0.0, 0.0, 1.50, 0.0, 0.0, 0.0])
        self.declare_parameter('right_arm_pick_angles', [0.0, 0.0, 0.0, 1.50, 0.0, 0.0, 0.0])
        for name, default in self._COMMON_PARAMS:
            self.declare_parameter(name, default)

        self.enable_drivers = bool(self.get_parameter('enable_drivers').value)
        self.enable_pico = bool(self.get_parameter('enable_pico').value)
        self.pico_ip = str(self.get_parameter('pico_ip').value)
        self.pico_port = int(self.get_parameter('pico_port').value)
        self.enable_left_arm = bool(self.get_parameter('enable_left_arm').value)
        self.enable_right_arm = bool(self.get_parameter('enable_right_arm').value)
        self.reset_deg_per_step = float(self.get_parameter('reset_deg_per_step').value)
        self.rrt_step_size = np.deg2rad(float(self.get_parameter('rrt_step_size').value))
        self.rrt_sub_step_res = np.deg2rad(float(self.get_parameter('rrt_sub_step_res').value))
        _default_pick = [0.0, 0.0, 0.0, 1.50, 0.0, 0.0, 0.0]
        _left_pick = [float(v) for v in self.get_parameter('left_arm_pick_angles').value]
        self.left_arm_pick_angles = _left_pick if len(_left_pick) == 7 else _default_pick
        _right_pick = [float(v) for v in self.get_parameter('right_arm_pick_angles').value]
        self.right_arm_pick_angles = _right_pick if len(_right_pick) == 7 else _default_pick

        self.get_logger().info(f"ENABLE_DRIVERS={int(self.enable_drivers)} ENABLE_PICO={int(self.enable_pico)} "
                               f"ENABLE_LEFT_ARM={int(self.enable_left_arm)} ENABLE_RIGHT_ARM={int(self.enable_right_arm)}")
        self.get_logger().info(f"pico_ip={self.pico_ip} pico_port={self.pico_port}")
        self.get_logger().info(f"reset_deg_per_step={self.reset_deg_per_step}° "
                               f"rrt_step_size={np.rad2deg(self.rrt_step_size):.1f}° "
                               f"rrt_sub_step_res={np.rad2deg(self.rrt_sub_step_res):.2f}°")
        self.get_logger().info(f"left_arm_pick_angles={self.left_arm_pick_angles}")
        self.get_logger().info(f"right_arm_pick_angles={self.right_arm_pick_angles}")
    def __init__(self):
        super().__init__('servo_control_node')
        self.__LoadParameters()
        from hair_arm_control.version.version import __version__, __build_time__
        self._version = __version__
        self._build_time = __build_time__
        self.get_logger().info(f"Version: {__version__} Build Time: {__build_time__}")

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

        # Web可视化显示开关（默认关闭，收到True时开启）
        self._vis_display_enabled = False
        self._web_vis = None
        self.create_subscription(Bool, '/enable_meshcat_display', self._on_vis_display, 1)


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
            enable_left=self.enable_left_arm,
            enable_right=self.enable_right_arm,
        )
        try:
            self.dual_ik = DualArmIK(dual_cfg)
            self.get_logger().info("DualArmIK initialized successfully")
        except Exception as ex:
            self.get_logger().info(f"DualArmIK failed to initialize: {ex}")
            raise

        # RRT 路径规划器（用于无碰撞轨迹规划）
        self._rrt_planner = RRTPlanner(
            self.dual_ik, self.get_logger(),
            rrt_step_size=self.rrt_step_size,
            rrt_sub_step_res=self.rrt_sub_step_res,
        )

        # ── 手腕运动学引擎 (pitch/roll FK/IK 校验) ──
        self._wrist_kinematics = DecoupledWristKinematics()
        self._wrist_pitch_roll = {}   # side → (pitch_deg, roll_deg) FK 正解值
        self._last_wrist_joints = {}  # side → (j5_rad, j6_rad) 上次成功 IK 结果

        try:
            if self.enable_pico:
                self.fisheye_gamepad = PicoReader(self.pico_ip, self.pico_port)
                self.get_logger().info(f"Using PicoReader at {self.pico_ip}:{self.pico_port}")
            else:
                self.fisheye_gamepad = FishEyeInteractor(self)
                self.get_logger().info("Using FishEyeInteractor (shared memory)")
            self.fisheye_gamepad.start()
        except Exception as ex:
            self.get_logger().info(f"Failed to initialize input source: {ex}")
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

        self._last_vis_update = 0.0
        self.__show_current_vis(force=True)
        self.__running = False
        self._pico_grip_prev = {'left': False, 'right': False}  # Pico 扳机上一帧状态

        self._filter_log = {'raw': [], 'filtered': [], 'timestamps': []}

    def __show_current_vis(self, force=False):
        if self._web_vis and (self._vis_display_enabled or force):
            self._update_web_vis()

    def _update_web_vis(self):
        """将当前关节角和末端IK目标推送到WebVisualizer（和meshcat一样）"""
        if self._web_vis is None:
            return
        left_angles = None
        right_angles = None
        if self.enable_left_arm and self.dual_ik:
            left_angles = self.current_q[self.dual_ik.left_q_indices].tolist()
        if self.enable_right_arm and self.dual_ik:
            right_angles = self.current_q[self.dual_ik.right_q_indices].tolist()
        self._web_vis.update_joints(left_angles, right_angles)

    def _on_vis_display(self, msg: Bool):
        if self._vis_display_enabled == msg.data:
            return
        self._vis_display_enabled = msg.data
        if msg.data:
            self._ensure_web_vis()
            self._update_web_vis()
        else:
            if self._web_vis is not None:
                self._web_vis.stop()
                self._web_vis = None
        self.get_logger().info(f"Web visualizer {'enabled' if msg.data else 'disabled'}")

    def _ensure_web_vis(self):
        """首次启用时创建 WebVisualizer"""
        if self._web_vis is not None:
            return
        try:
            left_names = [
                'left_arm_J1_joint', 'left_arm_J2_joint', 'left_arm_J3_joint',
                'left_arm_J4_joint', 'left_arm_J5_joint',
                'left_arm_J6_wrist_1_joint', 'left_arm_J6_wrist_2_joint'
            ] if self.enable_left_arm else []
            right_names = [
                'right_arm_J1_joint', 'right_arm_J2_joint', 'right_arm_J3_joint',
                'right_arm_J4_joint', 'right_arm_J5_joint',
                'right_arm_J6_wrist_1_joint', 'right_arm_J6_wrist_2_joint'
            ] if self.enable_right_arm else []
            self._web_vis = WebVisualizer(
                urdf_package_name='haier_robot_urdf',
                urdf_package_dir=self._urdf_package_dir,
                port=7000,
                left_joint_names=left_names,
                right_joint_names=right_names,
            )
            self._web_vis.start()
            self.get_logger().info("WebVisualizer started on port 7000")
        except Exception as e:
            self.get_logger().info(f"Failed to initialize WebVisualizer: {e}")
            self._web_vis = None

    def _publish_joint_target(self, side: str, angles: list):
        """将关节目标写入共享内存（fish_driver_node 读取后下发到驱动）

        angles[5], angles[6] = Pinocchio 虚拟轴 pitch, roll (rad)
        _current_joint_targets 存储：[j0..j4(rad), pitch(deg), roll(deg)]
        shm.write 下发：[j0..j4(rad), j5_motor(rad), j6_motor(rad), gripper]

        通过 IK 将 pitch/roll → 电机 j5/j6；失败回退上次成功值。
        """
        arr = [float(v) for v in angles[:7]]
        # angles[5]=pitch(rad), angles[6]=roll(rad) — Pinocchio 虚拟轴
        pitch_deg = math.degrees(arr[5])
        roll_deg = math.degrees(arr[6])
        # Clamp to safe range
        self._wrist_pitch_roll[side] = (pitch_deg, roll_deg)

        # IK: pitch/roll → 电机物理 j5/j6
        try:
            new_j5, new_j6 = self._wrist_kinematics.inverse_kinematics(pitch_deg, roll_deg)
            self._last_wrist_joints[side] = (new_j5, new_j6)
        except Exception as e:
            self.get_logger().info(
                f'[{side}] wrist IK failed before shm.write: {e}, '
                f'using last good j5/j6')
            if side in self._last_wrist_joints:
                new_j5, new_j6 = self._last_wrist_joints[side]
            else:
                new_j5, new_j6 = 0.0, 0.0

        # 存储：j0..j4 电机弧度 + pitch/roll 角度值
        self._current_joint_targets[side] = arr[:5] + [pitch_deg, roll_deg]
        # 下发：j0..j4 电机弧度 + 电机 j5/j6 弧度
        shm = self._joint_target_shm.get(side)
        if shm:
            shm.write(arr[:5] + [new_j5, new_j6] + [-1.0])  # gripper: -1 = 不变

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

            # 保存URDF包目录供WebVisualizer使用
            self._urdf_package_dir = servo_share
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

            # 不依赖 side 的 act，提前处理
            if act == 'get_status':
                arms_info = {}
                for s in ('left', 'right'):
                    if s in self._common_state:
                        with self._lock:
                            cs = self._common_state[s]
                            arms_info[s] = {
                                'enabled': self.enable_left_arm if s == 'left' else self.enable_right_arm,
                                'needs_init': self._left_arm_needs_init if s == 'left' else self._right_arm_needs_init,
                                'is_busy': cs.get('is_busy', False),
                                'resetting': cs.get('resetting', False),
                                'moving': cs.get('moving', False),
                            }
                res_data = {
                    "code": 200,
                    "mode": "pico" if self.enable_pico else "fisheye",
                    "pico_ip": self.pico_ip,
                    "pico_connected": (
                        self.fisheye_gamepad.is_connected()
                        if isinstance(self.fisheye_gamepad, PicoReader) else False
                    ),
                    "version": self._version,
                    "build_time": self._build_time,
                    "arms": arms_info,
                }
                response.response = json.dumps(res_data, ensure_ascii=False)
                return response

            if act in ('switch_fish_mode', 'switch_pico_mode'):
                new_ip = payload.get('ip', self.pico_ip) if act == 'switch_pico_mode' else None
                ok, msg = self._switch_interactor(act == 'switch_pico_mode', new_ip)
                if not ok:
                    res_data = {"code": 400, "msg": msg}
                response.response = json.dumps(res_data, ensure_ascii=False)
                return response

            if side not in ['left', 'right']:
                res_data = {"code": 400, "msg": "未知side"}
                response.response = json.dumps(res_data, ensure_ascii=False)
                return response

            if act == 'power_on':
                angles = payload.get('angles', [])
                if angles and len(angles) >= 7:
                    arr = np.asarray(angles[:7], dtype=float)
                    # FK: 电机反馈 j5/j6 → pitch/roll, Pinocchio 虚拟轴存 pitch/roll(rad)
                    try:
                        j5_phys = float(arr[5])
                        j6_phys = float(arr[6])
                        pitch, roll = self._wrist_kinematics.forward_kinematics(j5_phys, j6_phys)
                        self._wrist_pitch_roll[side] = (pitch, roll)
                        arr[5] = np.radians(pitch)
                        arr[6] = np.radians(roll)
                        self.get_logger().info(
                            f'{side} wrist FK: motor j5={j5_phys:.4f} j6={j6_phys:.4f} '
                            f'→ pitch={pitch:.2f}° roll={roll:.2f}°')
                    except Exception as e:
                        self.get_logger().info(f'{side} wrist FK failed: {e}')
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
                # 上电完成后打开夹爪
                self._pico_grip_prev[side] = True  # 强制触发状态变化
                self._apply_pico_gripper(side, False)
                self.__set_arm_busy(side, True)
                self._execute_arm_move_pick(side)
                self.get_logger().info(f'{side} arm go to pick arm status')
                self.__set_arm_busy(side, False)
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
                        # FK: 电机反馈 j5/j6 → pitch/roll, Pinocchio 虚拟轴存 pitch/roll(rad)
                        try:
                            j5_phys = float(arr[5])
                            j6_phys = float(arr[6])
                            pitch, roll = self._wrist_kinematics.forward_kinematics(j5_phys, j6_phys)
                            self._wrist_pitch_roll[side] = (pitch, roll)
                            arr[5] = np.radians(pitch)
                            arr[6] = np.radians(roll)
                        except Exception as e:
                            self.get_logger().info(f'{side} wrist FK failed: {e}')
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

    def _switch_interactor(self, enable_pico: bool, pico_ip: str = None):
        """Switch between PicoReader and FishEyeInteractor. Only allowed when all arms are idle."""
        target_ip = pico_ip or self.pico_ip

        if enable_pico == self.enable_pico and ((enable_pico and target_ip == self.pico_ip) or not enable_pico):
            return True, "already in requested mode"

        # 检查所有启用的臂均处于空闲状态
        for side, enabled in [('left', self.enable_left_arm), ('right', self.enable_right_arm)]:
            if not enabled:
                continue
            with self._lock:
                s = self._common_state.get(side, {})
                if s.get('is_busy', False) or s.get('resetting', False) or s.get('moving', False):
                    return False, f"{side} arm not idle, cannot switch mode"

        # 停止当前输入源
        try:
            self.fisheye_gamepad.stop()
        except Exception as e:
            self.get_logger().info(f"Error stopping current interactor: {e}")

        # 切换并启动新输入源
        try:
            if enable_pico:
                if target_ip:
                    self.pico_ip = target_ip
                self.fisheye_gamepad = PicoReader(self.pico_ip, self.pico_port)
            else:
                self.fisheye_gamepad = FishEyeInteractor(self)
            self.fisheye_gamepad.start()
            self.enable_pico = enable_pico
            # 重置所有臂的 pressing 和 moving 状态，防止误触
            with self._lock:
                for side in self.state:
                    self.state[side]['pressing'] = False
                for side in self._common_state:
                    self._common_state[side]['moving'] = False
            mode_name = 'Pico' if enable_pico else 'FishEye'
            self.get_logger().info(f"Switched to {mode_name} mode")
            return True, "ok"
        except Exception as e:
            self.get_logger().info(f"Error switching interactor: {e}")
            return False, str(e)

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

    def process_dual_arm(self, transforms, left_pressing,right_pressing, left_ok, right_ok):
        """独立求解每只臂的IK(各6变量),互不干扰"""
        if self.dual_ik is None:
            return

        any_solved = False
        # 左臂
        if self.enable_left_arm and left_ok and left_pressing:
            left_target = self._compute_target('left', transforms['left'], True)
            if left_target is not None:
                # t0 = time.perf_counter()
                new_q, ok = self.dual_ik.solve_arm_ik('left', left_target, self.current_q)
                # dt_ms = (time.perf_counter() - t0) * 1000
                # LOG.info(f"IK left: {dt_ms:.1f}ms ok={ok}")
                if ok:
                    self.current_q = new_q
                    any_solved = True
        elif self.enable_left_arm and left_ok:
            self._compute_target('left', transforms['left'], False)

        # 右臂
        if self.enable_right_arm and right_ok and right_pressing:
            right_target = self._compute_target('right', transforms['right'], True)
            if right_target is not None:
                # t0 = time.perf_counter()
                new_q, ok = self.dual_ik.solve_arm_ik('right', right_target, self.current_q)
                # dt_ms = (time.perf_counter() - t0) * 1000
                # LOG.info(f"IK right: {dt_ms:.1f}ms ok={ok}")
                if ok:
                    self.current_q = new_q
                    any_solved = True
        elif self.enable_right_arm and right_ok:
            self._compute_target('right', transforms['right'], False)

        if any_solved:
            # 滤波处理
            self._apply_joint_filter()

            # 可视化更新
            if self._web_vis is not None and self._vis_display_enabled:
                self._update_web_vis()
            # 发布关节：滤波后左右臂一起写入共享内存
            if self.enable_drivers:
                if self.enable_left_arm:
                    self._publish_joint_target('left', list(self.current_q[self.dual_ik.left_q_indices][:7]))
                if self.enable_right_arm:
                    self._publish_joint_target('right', list(self.current_q[self.dual_ik.right_q_indices][:7]))

    # ── trajectory helpers ──────────────────────────────────────────

    def _linear_interpolate(self, side, target_q_full, min_steps=50):
        """Linearly interpolate arm joints from *current_q* to *target_q_full*.

        Returns a list of full-configuration waypoints (includes both
        start and goal).  Step count is driven by
        ``reset_deg_per_step``.
        """
        q_indices = (self.dual_ik.left_q_indices if side == "left"
                     else self.dual_ik.right_q_indices)
        start_q_full = self.current_q.copy()
        max_diff = 0.0
        for idx in q_indices:
            diff = abs(target_q_full[idx] - start_q_full[idx])
            if diff > max_diff:
                max_diff = diff
        deg_per_step = np.deg2rad(self.reset_deg_per_step)
        num_steps = max(min_steps, int(np.ceil(max_diff / deg_per_step)))
        self.get_logger().info(
            f"linear_interpolate {side}: max_joint_diff={np.rad2deg(max_diff):.2f}°, "
            f"num_steps={num_steps}"
        )
        trajectory = []
        for alpha in np.linspace(0.0, 1.0, num_steps):
            q_step = start_q_full.copy()
            for idx in q_indices:
                q_step[idx] = start_q_full[idx] + alpha * (
                    target_q_full[idx] - start_q_full[idx])
            trajectory.append(q_step)
        return trajectory

    def _execute_trajectory(self, side, trajectory, reset_ee=True, dt=0.02):
        """Step through a pre-computed joint-space trajectory.

        Publishes joint targets, updates the filter and web
        visualiser at every step.  Optionally resets the end-effector
        reference frame at the end.
        """
        q_indices = (self.dual_ik.left_q_indices if side == "left"
                     else self.dual_ik.right_q_indices)
        for q_step in trajectory:
            if self.__running is False:
                return False
            self.current_q = q_step.copy()
            self._apply_joint_filter()
            arm_angles = self.current_q[q_indices].tolist()
            if self.enable_drivers:
                self._publish_joint_target(side, arm_angles)
            if self._web_vis is not None and self._vis_display_enabled:
                self._update_web_vis()
            time.sleep(dt)

        self.current_q = trajectory[-1].copy()
        if reset_ee and side in self.state:
            zero_mat = (self.dual_ik.left_zero_mat if side == "left"
                        else self.dual_ik.right_zero_mat)
            self.state[side]['actual_start_ee'] = zero_mat.copy()
            self.state[side]['pressing'] = False
        if self._web_vis is not None and self._vis_display_enabled:
            self._update_web_vis()
        return True

    # ── reset / move helpers ────────────────────────────────────────

    def _move_arm_to_target(self, side, target_q_full, reset_ee=True):
        """Move *side* arm to *target_q_full* with collision-aware planning.

        Tries a linear path first; falls back to the RRT planner when
        the linear path contains collisions.
        """
        if side not in self.state or self.dual_ik is None:
            return False
        q_indices = (self.dual_ik.left_q_indices if side == "left"
                     else self.dual_ik.right_q_indices)
        start_q_full = self.current_q.copy()

        # 1.  linear interpolation
        linear_traj = self._linear_interpolate(side, target_q_full)

        # 2.  collision check
        safe_trajectory = []
        collision_found = False
        for q in linear_traj:
            if self.dual_ik.check_self_collision(q):
                collision_found = True
                break
            safe_trajectory.append(q)

        if collision_found:
            self.get_logger().info(
                f"_move_arm_to_target: linear path has collision for {side}, "
                f"using RRT planner"
            )
            safe_trajectory = self._rrt_planner.plan(
                side, start_q_full, target_q_full, q_indices)

        if not safe_trajectory:
            self.get_logger().info(
                f"_move_arm_to_target: no collision-free path found for {side}")
            return False

        return self._execute_trajectory(side, safe_trajectory, reset_ee=reset_ee)

    def reset_arm(self, side):
        """Reset *side* arm to the neutral model configuration."""
        ok = self._move_arm_to_target(side, self.init_model_q.copy(), reset_ee=True)
        if ok:
            self.get_logger().info(f"{side.capitalize()} arm reset complete.")
        return ok

    def move_arm_linear(self, side, target_q_full):
        """Linearly move *side* arm to *target_q_full* (no collision check)."""
        if side not in self.state or self.dual_ik is None:
            return False
        trajectory = self._linear_interpolate(side, target_q_full)
        return self._execute_trajectory(side, trajectory, reset_ee=False)

    def _execute_reset(self, side):
        try:
            ok = self.reset_arm(side)
            if ok:
                self.get_logger().info(
                    f"{side.capitalize()} arm resetted and re-aligned.")
        finally:
            self.__set_arm_resetting(side, False)

    def _execute_arm_move_pick(self, side):
        """Move arm to pick configuration after power on.

        Uses left_arm_pick_angles / right_arm_pick_angles parameters;
        falls back to neutral model q if not configured.
        """
        try:
            pick_angles = self.left_arm_pick_angles if side == 'left' else self.right_arm_pick_angles
            if pick_angles and len(pick_angles) >= 7:
                q_indices = self.dual_ik.left_q_indices if side == 'left' else self.dual_ik.right_q_indices
                target_q = self.current_q.copy()
                for i, idx in enumerate(q_indices[:7]):
                    target_q[idx] = pick_angles[i]
            else:
                target_q = self.init_model_q.copy()

            ok = self._move_arm_to_target(side, target_q, reset_ee=False)
            if ok:
                self.get_logger().info(
                    f"{side.capitalize()} arm pick move complete.")
            else:
                self.get_logger().info(
                    f"{side.capitalize()} arm pick move failed.")
        except Exception as e:
            self.get_logger().info(f"Error in pick move for {side} arm: {e}")
        

    def _apply_pico_gripper(self, side: str, close: bool):
        """Pico 模式夹爪控制：状态变化时才写入共享内存（按住扳机=关闭，松开=打开）。

        _current_joint_targets 存储 pitch/roll,下发时需 IK 转换为电机 j5/j6。
        """
        if side == 'left' and not self.enable_left_arm:
            return
        if side == 'right' and not self.enable_right_arm:
            return
        if self._pico_grip_prev.get(side) == close:
            return
        self._pico_grip_prev[side] = close
        shm = self._joint_target_shm.get(side)
        if shm:
            gripper_val = 1.0 if close else 0.0
            tgt = self._current_joint_targets[side]
            # IK: pitch/roll → motor j5/j6
            try:
                j5, j6 = self._wrist_kinematics.inverse_kinematics(tgt[5], tgt[6])
                self._last_wrist_joints[side] = (j5, j6)
            except Exception:
                if side in self._last_wrist_joints:
                    j5, j6 = self._last_wrist_joints[side]
                else:
                    j5, j6 = 0.0, 0.0
            shm.write(tgt[:5] + [j5, j6, gripper_val])
        self.get_logger().info(f"[Pico] {side} gripper {'closed' if close else 'opened'}")

    def _get_arm_ok(self, side: str) -> bool:
        """Check if arm is ready to receive commands."""
        needs_init = self._left_arm_needs_init if side == 'left' else self._right_arm_needs_init
        with self._lock:
            s = self._common_state.get(side, {})
            return (not s.get('is_busy', True)
                    and not s.get('resetting', False)
                    and (not self.enable_drivers or not needs_init))


    def _poll_inputs(self):
        """Poll input source. Returns (transforms, left_pressing, right_pressing, left_ok, right_ok, left_grip, right_grip)."""
        left_ok = right_ok = left_pressing = right_pressing = False
        left_grip = right_grip = False
        transforms = {'left': None, 'right': None}

        if isinstance(self.fisheye_gamepad, PicoReader):
            transforms, buttons = self.fisheye_gamepad.get_transformations_and_buttons()
            if 'left' in transforms and transforms['left'] is not None:
                if self.enable_left_arm and transforms['left'] is not None:
                    left_ok = self._get_arm_ok('left')
                    left_pressing = buttons.get('LG', False) if left_ok else False
                    if left_ok and buttons.get('X', False) and not self.__get_resetting('left'):
                        self.__set_arm_resetting('left', True)
                        self._execute_reset('left')
                        left_ok = False
                    else:
                        self.__set_arm_moving('left', left_pressing)
            if 'right' in transforms and transforms['right'] is not None:
                if self.enable_right_arm and transforms['right'] is not None:
                    right_ok = self._get_arm_ok('right')
                    right_pressing = buttons.get('RG', False) if right_ok else False
                    if right_ok and buttons.get('A', False) and not self.__get_resetting('right'):
                        self.__set_arm_resetting('right', True)
                        self._execute_reset('right')
                        right_ok = False
                    else:
                        self.__set_arm_moving('right', right_pressing)
            # 扳机键控制夹爪：按住(>0.5)关闭，松开打开
            if self.enable_left_arm:
                left_grip = float(buttons.get('leftTrig', 0.0)) > 0.5
            if self.enable_right_arm:
                right_grip = float(buttons.get('rightTrig', 0.0)) > 0.5
        else:
            transforms = self.fisheye_gamepad.get_status()
            if self.enable_left_arm and transforms['left'] is not None:
                left_ok = self._get_arm_ok('left')
                with self._lock:
                    left_pressing = self._common_state.get('left', {}).get('moving', False) if left_ok else False
            if self.enable_right_arm and transforms['right'] is not None:
                right_ok = self._get_arm_ok('right')
                with self._lock:
                    right_pressing = self._common_state.get('right', {}).get('moving', False) if right_ok else False

        return transforms, left_pressing, right_pressing, left_ok, right_ok, left_grip, right_grip
    def Run(self):
        self.__running = True

        self.loop_freq = 100.0
        self.loop_period = 1.0 / self.loop_freq

        next_loop_time = time.perf_counter()
        last_times = collections.deque(maxlen=100)  # 滑动窗口
        count = 0
        last_logged_freq = None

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
                    if last_logged_freq is None or abs(avg_freq - last_logged_freq) > 0.1:
                        self.get_logger().info(f"IK Average Frequency: {avg_freq:.2f} Hz")
                        last_logged_freq = avg_freq

                transforms, left_pressing, right_pressing, left_ok, right_ok, left_grip, right_grip = self._poll_inputs()
                self.process_dual_arm(transforms, left_pressing, right_pressing, left_ok, right_ok)
                if self.enable_drivers and isinstance(self.fisheye_gamepad, PicoReader):
                    self._apply_pico_gripper('left', left_grip)
                    self._apply_pico_gripper('right', right_grip)
            except Exception as e:
                import traceback
                self.get_logger().info(f"Loop error: {e}\n{traceback.format_exc()}")
                continue

    def stop(self):
        self.__running = False
        self.fisheye_gamepad.stop()
        if self._web_vis is not None:
            self._web_vis.stop()
        for shm in self._joint_target_shm.values():
            shm.unlink()
            shm.close()
        time.sleep(0.1)  
     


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