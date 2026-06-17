#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import numpy as np
import math

class DecoupledWristKinematics:
    def __init__(self):
        # ---------------- 1. 机构核心几何参数 ----------------
        self.L6 = 0.11629  # 6号连杆长 (米)
        self.L7 = 0.09105  # 7号连杆长 (米)
        self.a = 0.010     # 摇臂半径 (米)

        # 基座固定点坐标
        self.d_motor = 0.008
        self.P_m6 = np.array([0.01952, -self.d_motor, 0.11295])
        self.P_m7 = np.array([0.01952,  self.d_motor, 0.08745])

        # 动平台局部铰链点坐标
        self.d_tip = 0.014
        self.P_tip6_local = np.array([self.d_tip, -self.d_tip, -0.003])
        self.P_tip7_local = np.array([self.d_tip,  self.d_tip, -0.003])

        # ---------------- 2. 软硬件物理方向对齐层 ----------------
        #  核心修改点：通过符号矩阵，完美对齐“向上为正/负”的硬件特性
        self.sign_pitch = 1.0   # 空间 Pitch 正负修正
        self.sign_roll = -1.0   # 空间 Roll 正负修正
        
        # 6号电机：摆臂向上为正(与数学同向) -> 保持 1.0
        self.sign_m6 = 1.0      
        # 7号电机：摆臂向上为负(与数学反向) -> 核心修改为 -1.0
        self.sign_m7 = -1.0     

        # ---------------- 3. 状态记忆与零位自校准 ----------------
        self.theta6_last = 0.0
        self.theta7_last = 0.0

        # 自动解算纯数学右手系下的绝对零位偏置
        th6_0, th7_0 = self._raw_ik_backend(0.0, 0.0)
        self.theta6_zero = th6_0
        self.theta7_zero = th7_0


    def _get_rotation_matrix(self, pitch_rad, roll_rad):
        """标准右手空间旋转矩阵 (Ry * Rx)"""
        cp, sp = np.cos(pitch_rad), np.sin(pitch_rad)
        cr, sr = np.cos(roll_rad), np.sin(roll_rad)
        return np.array([
            [cp,    sp*sr,  sp*cr],
            [0,     cr,     -sr],
            [-sp,   cp*sr,  cp*cr]
        ])

    def _solve_single_loop(self, P_tip, P_motor, L, prev_theta):
        """单闭环空间几何解析器（带多解分支智能锁存）"""
        dx = P_tip[0] - P_motor[0]
        L_eff_sq = L**2 - dx**2
        if L_eff_sq < 0:
            raise ValueError("【运动学无解】末端拉伸超限，连杆长度不足")
        L_eff = np.sqrt(L_eff_sq)

        Y = P_tip[1] - P_motor[1]
        Z = P_tip[2] - P_motor[2]

        M = -2 * self.a * Y
        N = -2 * self.a * Z
        K = L_eff**2 - self.a**2 - Y**2 - Z**2

        D = M**2 + N**2 - K**2
        if D < 0:
            raise ValueError("【数学边界越界】发生运动学奇异，圆与球面不相交")
        sqrtD = np.sqrt(D)

        base = np.arctan2(N, M)
        delta = np.arctan2(sqrtD, K)

        t1 = base - delta
        t2 = base + delta

        if prev_theta is None:
            return t1
        return min([t1, t2], key=lambda t: abs(t - prev_theta))

    def _raw_ik_backend(self, pitch_deg_math, roll_deg_math, prev_th6=None, prev_th7=None):
        """纯数学域逆运动学解算内核 (内部完全不受硬件安装方向干扰)"""
        p = np.radians(pitch_deg_math)
        r = np.radians(roll_deg_math)
        Rot = self._get_rotation_matrix(p, r)

        P6_tip = Rot @ self.P_tip6_local
        P7_tip = Rot @ self.P_tip7_local

        th6_abs = self._solve_single_loop(P6_tip, self.P_m6, self.L6, prev_th6)
        th7_abs = self._solve_single_loop(P7_tip, self.P_m7, self.L7, prev_th7)
        return th6_abs, th7_abs

    # =========================================================================
    # 核心接口 1：位置级解耦逆运动学 (IK)
    # =========================================================================
    def inverse_kinematics(self, pitch_deg, roll_deg, update_memory=True):
        """
        输入：期望的物理空间姿态角 (Pitch, Roll) 单位：度
        输出：解耦并转换方向后、可直接下发给电机的绝对物理弧度指令 (theta6_phys, theta7_phys)
        """
        # 第一层拦截映射：物理期望目标 -> 纯数学右手系域
        p_math = pitch_deg * self.sign_pitch
        r_math = roll_deg * self.sign_roll
        
        p_th6 = self.theta6_last if update_memory else None
        p_th7 = self.theta7_last if update_memory else None

        # 数学内核纯净解算
        th6_abs, th7_abs = self._raw_ik_backend(p_math, r_math, p_th6, p_th7)
        
        if update_memory:
            self.theta6_last = th6_abs
            self.theta7_last = th7_abs

        # 相对运动增量计算 (以数学零位为基准)
        th6_cmd_math = th6_abs - self.theta6_zero
        th7_cmd_math = th7_abs - self.theta7_zero
        
        # 第二层拦截映射：数学增量指令 -> 适配物理电机真实旋转朝向
        # 当需要向上摆动时，th7_cmd_math为正，乘 -1.0 后输出给电机的物理指令变为负，完美匹配需求！
        th6_physical = th6_cmd_math * self.sign_m6
        th7_physical = th7_cmd_math * self.sign_m7
        
        return th6_physical, th7_physical

    # =========================================================================
    # 核心接口 2：微分/速度级全系统解耦雅可比矩阵 (Full Jacobian)
    # =========================================================================
    def get_full_decoupled_jacobian(self, pitch_deg, roll_deg):
        """
        计算满足 d_theta_physical = J_sys @ d_phi_physical 的完整 2x2 雅可比矩阵。
        """
        p_math = pitch_deg * self.sign_pitch
        r_math = roll_deg * self.sign_roll
        th6_abs, th7_abs = self._raw_ik_backend(p_math, r_math, self.theta6_last, self.theta7_last)
        
        p = np.radians(p_math)
        r = np.radians(r_math)
        Rot = self._get_rotation_matrix(p, r)
        P6 = Rot @ self.P_tip6_local
        P7 = Rot @ self.P_tip7_local

        # 1. 计算约束隐函数对关节角 theta 的偏导数矩阵 A
        def calc_df_dtheta(P_tip, P_motor, theta):
            Y, Z = P_tip[1] - P_motor[1], P_tip[2] - P_motor[2]
            M, N = -2 * self.a * Y, -2 * self.a * Z
            return -M * np.sin(theta) + N * np.cos(theta)

        df1_dth6 = calc_df_dtheta(P6, self.P_m6, th6_abs)
        df2_dth7 = calc_df_dtheta(P7, self.P_m7, th7_abs)
        A = np.array([[df1_dth6, 0.0], [0.0, df2_dth7]])

        # 2. 计算约束隐函数对操作空间姿态角 phi 的偏导数矩阵 B
        def _eval_constraints_vector(p_rad, r_rad, t6, t7):
            R_t = self._get_rotation_matrix(p_rad, r_rad)
            P6_t, P7_t = R_t @ self.P_tip6_local, R_t @ self.P_tip7_local
            
            def _loop_val(P_t, P_m, L, t):
                dx = P_t[0] - P_m[0]
                Y, Z = P_t[1] - P_m[1], P_t[2] - P_m[2]
                M, N = -2 * self.a * Y, -2 * self.a * Z
                K = (L**2 - dx**2) - self.a**2 - Y**2 - Z**2
                return M * np.cos(t) + N * np.sin(t) - K
            return np.array([_loop_val(P6_t, self.P_m6, self.L6, t6), _loop_val(P7_t, self.P_m7, self.L7, t7)])

        eps = 1e-6
        f_base = _eval_constraints_vector(p, r, th6_abs, th7_abs)
        f_dp = _eval_constraints_vector(p + eps, r, th6_abs, th7_abs)
        f_dr = _eval_constraints_vector(p, r + eps, th6_abs, th7_abs)

        B = np.column_stack(((f_dp - f_base) / eps, (f_dr - f_base) / eps))

        # 数学域雅可比矩阵
        J_math = - np.linalg.inv(A) @ B

        # 3. 关联软硬件映射变换：使用链式法则，自动将 7 号轴的速度极性取反
        T_motor = np.diag([self.sign_m6, self.sign_m7])
        T_space = np.diag([self.sign_pitch, self.sign_roll])
        
        J_physical = T_motor @ J_math @ T_space
        return J_physical


    # =========================================================================
    # 核心接口 4：多变量高精度正运动学 (FK)
    # =========================================================================
    def forward_kinematics(self, th6_physical, th7_physical, guess_pitch=0.0, guess_roll=0.0):
        """
        输入：两路电机的真实物理反馈弧度（遵守 6号上正下负，7号上负下正）
        输出：通过全系统雅可比多变量牛顿法迭代解算出的高精度物理末端姿态 (Pitch, Roll)
        """
        # 物理反馈反向映射回数学域指令角（进行符号解耦）
        th6_cmd_math = th6_physical * self.sign_m6
        th7_cmd_math = th7_physical * self.sign_m7
        
        th6_abs = th6_cmd_math + self.theta6_zero
        th7_abs = th7_cmd_math + self.theta7_zero

        # 初始猜测值映射
        p_math = guess_pitch * self.sign_pitch
        r_math = guess_roll * self.sign_roll
        
        max_iters = 20
        tolerance = 1e-7

        for _ in range(max_iters):
            p_rad, r_rad = np.radians(p_math), np.radians(r_math)
            
            # 计算当前几何残差
            R_t = self._get_rotation_matrix(p_rad, r_rad)
            P6_t, P7_t = R_t @ self.P_tip6_local, R_t @ self.P_tip7_local
            
            def _eval_f(P_t, P_m, L, t):
                dx = P_t[0] - P_m[0]
                Y, Z = P_t[1] - P_m[1], P_t[2] - P_m[2]
                M, N = -2 * self.a * Y, -2 * self.a * Z
                K = (L**2 - dx**2) - self.a**2 - Y**2 - Z**2
                return M * np.cos(t) + N * np.sin(t) - K

            f = np.array([_eval_f(P6_t, self.P_m6, self.L6, th6_abs), _eval_f(P7_t, self.P_m7, self.L7, th7_abs)])
            
            if np.linalg.norm(f) < tolerance:
                break

            # 借用隐函数数值差分求当前对姿态的偏导 B
            eps = 1e-6
            f_dp = np.array([_eval_f(self._get_rotation_matrix(p_rad+eps, r_rad) @ self.P_tip6_local, self.P_m6, self.L6, th6_abs),
                             _eval_f(self._get_rotation_matrix(p_rad+eps, r_rad) @ self.P_tip7_local, self.P_m7, self.L7, th7_abs)])
            f_dr = np.array([_eval_f(self._get_rotation_matrix(p_rad, r_rad+eps) @ self.P_tip6_local, self.P_m6, self.L6, th6_abs),
                             _eval_f(self._get_rotation_matrix(p_rad, r_rad+eps) @ self.P_tip7_local, self.P_m7, self.L7, th7_abs)])
            B = np.column_stack(((f_dp - f) / eps, (f_dr - f) / eps))

            # 协同更新多元增量步长
            delta_phi = - np.linalg.inv(B) @ f
            p_math += np.degrees(delta_phi[0])
            r_math += np.degrees(delta_phi[1])

        # 映射回物理输出
        pitch_phys = p_math * self.sign_pitch
        roll_phys = r_math * self.sign_roll
        return pitch_phys, roll_phys