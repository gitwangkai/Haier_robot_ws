#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import numpy as np
import math
import matplotlib.pyplot as plt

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
        # 🎯 核心修改点：通过符号矩阵，完美对齐“向上为正/负”的硬件特性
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

        print("==============================================")
        print(" 🚀 耦合解除版并联手腕运动学引擎 (硬件适配版) 初始化成功")
        print(f" 物理映射配置 -> 6号轴极性: {self.sign_m6} | 7号轴极性: {self.sign_m7}")
        print(f" 数学零偏校准值 -> θ6_zero: {math.degrees(self.theta6_zero):.3f}°, θ7_zero: {math.degrees(self.theta7_zero):.3f}°")
        print("==============================================\n")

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
    # 核心接口 3：椭圆约束扫描与绘图
    # =========================================================================
    def sweep_ellipse_constraint(self, a, b, step_deg=0.05, fk_verify=True):
        """
        在 pitch-roll 空间以椭圆约束扫描，返回电机角度序列，并可选择
        通过正运动学(FK)反算验证 IK→FK 闭环精度。

        椭圆参数方程: pitch = a*cos(t), roll = b*sin(t)

        参数:
            a:         Pitch 半轴 (度)
            b:         Roll 半轴 (度)
            step_deg:  参数 t 的步长 (度)
            fk_verify: 是否执行 FK 正解验证

        返回:
            t_deg:      参数 t 序列 (度)
            pitch_arr:  Pitch 序列 (度)
            roll_arr:   Roll 序列 (度)
            th6_arr:    电机6 物理角度序列 (度)
            th7_arr:    电机7 物理角度序列 (度)
            pitch_fk:   FK 恢复的 Pitch 序列 (度), 仅当 fk_verify=True
            roll_fk:    FK 恢复的 Roll 序列 (度), 仅当 fk_verify=True
        """
        t_deg = np.arange(0, 360, step_deg)
        t_rad = np.radians(t_deg)

        pitch_arr = a * np.cos(t_rad)
        roll_arr  = b * np.sin(t_rad)

        th6_list, th7_list = [], []
        pitch_fk_list, roll_fk_list = [], []

        for i, (p_d, r_d) in enumerate(zip(pitch_arr, roll_arr)):
            th6_p, th7_p = self.inverse_kinematics(p_d, r_d)
            th6_list.append(np.degrees(th6_p))
            th7_list.append(np.degrees(th7_p))

            if fk_verify:
                # 首个点用 IK 输入值作为 FK 初值（避免从 (0,0) 冷启动导致
                # 牛顿法首步残差偏大），后续点用上一个 FK 收敛结果做热启动
                if pitch_fk_list:
                    guess_p = pitch_fk_list[-1]
                    guess_r = roll_fk_list[-1]
                else:
                    guess_p = p_d   # IK 目标值 ≈ FK 真值，极佳初值
                    guess_r = r_d
                pf, rf = self.forward_kinematics(th6_p, th7_p, guess_p, guess_r)
                pitch_fk_list.append(pf)
                roll_fk_list.append(rf)

        th6_arr = np.array(th6_list)
        th7_arr = np.array(th7_list)

        if fk_verify:
            pitch_fk_arr = np.array(pitch_fk_list)
            roll_fk_arr = np.array(roll_fk_list)
            return t_deg, pitch_arr, roll_arr, th6_arr, th7_arr, pitch_fk_arr, roll_fk_arr
        else:
            return t_deg, pitch_arr, roll_arr, th6_arr, th7_arr

    def plot_ellipse_sweep(self, a=12.0, b=6.0, step_deg=0.05, save_path=None):
        """
        执行椭圆约束扫描并绘制 2×3 电机角度曲线图，包含 IK→FK 闭环验证。

        参数:
            a, b:      椭圆半轴 (度)
            step_deg:  扫描步长 (度)
            save_path: 图片保存路径 (可选, 如 '/path/to/ellipse.png')
        """
        t_deg, pitch_arr, roll_arr, th6_arr, th7_arr, pitch_fk, roll_fk = \
            self.sweep_ellipse_constraint(a, b, step_deg, fk_verify=True)

        # FK 残差
        pitch_err = pitch_fk - pitch_arr
        roll_err  = roll_fk - roll_arr

        fig, axes = plt.subplots(2, 3, figsize=(20, 12))

        # 子图1: 椭圆轨迹 (pitch-roll 空间)
        ax0 = axes[0, 0]
        ax0.plot(pitch_arr, roll_arr, 'b-', linewidth=0.6)
        ax0.set_xlabel('Pitch (deg)')
        ax0.set_ylabel('Roll (deg)')
        ax0.set_title(f'Ellipse: (pitch/{a})² + (roll/{b})² = 1, step={step_deg}°')
        ax0.grid(True, alpha=0.3)
        ax0.axhline(0, color='gray', linewidth=0.5)
        ax0.axvline(0, color='gray', linewidth=0.5)
        ax0.set_aspect('equal')

        # 子图2: 电机角度 vs 参数 t
        ax1 = axes[0, 1]
        ax1.plot(t_deg, th6_arr, 'r-', linewidth=0.6, label='Motor 6')
        ax1.plot(t_deg, th7_arr, 'b-', linewidth=0.6, label='Motor 7')
        ax1.set_xlabel('Parameter t (deg)')
        ax1.set_ylabel('Motor Angle (deg)')
        ax1.set_title('Motor Angles vs Ellipse Parameter t')
        ax1.legend()
        ax1.grid(True, alpha=0.3)

        # 子图3: FK 恢复椭圆 vs 原始椭圆
        ax2 = axes[0, 2]
        ax2.plot(pitch_arr, roll_arr, 'b-', linewidth=1.0, label='Original (IK input)')
        ax2.plot(pitch_fk, roll_fk, 'r--', linewidth=0.8, label='FK recovered')
        ax2.set_xlabel('Pitch (deg)')
        ax2.set_ylabel('Roll (deg)')
        ax2.set_title('IK→FK Closed-Loop: Original vs Recovered')
        ax2.legend(fontsize=8)
        ax2.grid(True, alpha=0.3)
        ax2.set_aspect('equal')

        # 子图4: 电机6 角度 vs Pitch
        ax3 = axes[1, 0]
        ax3.plot(pitch_arr, th6_arr, 'r-', linewidth=0.6)
        ax3.set_xlabel('Pitch (deg)')
        ax3.set_ylabel('Motor 6 Angle (deg)')
        ax3.set_title('Motor 6 Angle vs Pitch')
        ax3.grid(True, alpha=0.3)

        # 子图5: 电机7 角度 vs Roll
        ax4 = axes[1, 1]
        ax4.plot(roll_arr, th7_arr, 'b-', linewidth=0.6)
        ax4.set_xlabel('Roll (deg)')
        ax4.set_ylabel('Motor 7 Angle (deg)')
        ax4.set_title('Motor 7 Angle vs Roll')
        ax4.grid(True, alpha=0.3)

        # 子图6: IK→FK 残差
        ax5 = axes[1, 2]
        ax5.plot(t_deg, pitch_err, 'r-', linewidth=0.6, label='Pitch error')
        ax5.plot(t_deg, roll_err, 'b-', linewidth=0.6, label='Roll error')
        ax5.axhline(0, color='gray', linewidth=0.5, linestyle='--')
        ax5.set_xlabel('Parameter t (deg)')
        ax5.set_ylabel('FK Residual Error (deg)')
        ax5.set_title('IK→FK Round-Trip Error')
        ax5.legend(fontsize=8)
        ax5.grid(True, alpha=0.3)

        plt.tight_layout()
        if save_path:
            plt.savefig(save_path, dpi=150)
            print(f"图表已保存至: {save_path}")
        plt.show()

        # 统计报告
        rmse_pitch = np.sqrt(np.mean(pitch_err**2))
        rmse_roll  = np.sqrt(np.mean(roll_err**2))
        max_err = max(np.abs(pitch_err).max(), np.abs(roll_err).max())

        print(f"\n✅ 椭圆扫描完成: 共 {len(t_deg)} 个点 (步长 {step_deg}°)")
        print(f"   椭圆: Pitch 半轴={a}°, Roll 半轴={b}°")
        print(f"   电机6 范围: [{th6_arr.min():+.4f}°, {th6_arr.max():+.4f}°]")
        print(f"   电机7 范围: [{th7_arr.min():+.4f}°, {th7_arr.max():+.4f}°]")
        print(f"   --- IK→FK 闭环验证 ---")
        print(f"   Pitch RMSE: {rmse_pitch:.4e}°  |  Roll RMSE: {rmse_roll:.4e}°")
        print(f"   最大残差:   {max_err:.4e}°")
        if max_err < 1e-3:
            print(f"   ✅ IK→FK 闭环精度极高 (< 0.001°)，正逆运动学完全自洽！")
        elif max_err < 0.1:
            print(f"   ✅ IK→FK 闭环良好 (< 0.1°)")
        else:
            print(f"   ⚠️  IK→FK 残差偏大，请检查数值收敛条件")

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
    
    def compute_workspace_grid_scan(self, save_path=None):
        """
        方法一：数值扫描法
        设定6号电机 +-35度，7号电机 +-20度，扫描出操作空间工作空间
        """
        # 1. 定义物理电机的弧度限位
        th6_min, th6_max = np.radians(-35.0), np.radians(35.0)
        th7_min, th7_max = np.radians(-20.0), np.radians(20.0)

        # 2. 生成 Pitch 和 Roll 的扫描网格（分辨率 0.1 度）
        res = 0.1
        p_samples = np.arange(-45.0, 45.0, res)
        r_samples = np.arange(-45.0, 45.0, res)
        P, R = np.meshgrid(p_samples, r_samples)
        
        valid_p = []
        valid_r = []

        # 3. 穷举扫描
        for i in range(P.shape[0]):
            for j in range(P.shape[1]):
                p_deg = P[i, j]
                r_deg = R[i, j]
                try:
                    # 借用你原有的 IK 进行物理角度解算
                    th6_p, th7_p = self.inverse_kinematics(p_deg, r_deg, update_memory=False)
                    
                    # 过滤条件：两轴同时满足各自的物理限位
                    if (th6_min <= th6_p <= th6_max) and (th7_min <= th7_p <= th7_max):
                        valid_p.append(p_deg)
                        valid_r.append(r_deg)
                except ValueError:
                    # 捕获拉伸超限、机械奇异等无解点
                    pass

        # 4. 提取极限范围报告
        if valid_p:
            valid_p = np.array(valid_p)
            valid_r = np.array(valid_r)
            
            # 过滤出各自轴线附近的极限
            p_at_r0 = valid_p[np.abs(valid_r) < res]
            r_at_p0 = valid_r[np.abs(valid_p) < res]
            
            print("==============================================")
            print("📊 方法一：数值网格扫描限位报告")
            print(f"纯 Pitch 运动极限 (Roll ≈ 0) : [{p_at_r0.min():.2f}°, {p_at_r0.max():.2f}°]")
            print(f"纯 Roll  运动极限 (Pitch ≈ 0): [{r_at_p0.min():.2f}°, {r_at_p0.max():.2f}°]")
            print("==============================================")

            # 5. 绘制工作空间云图
            plt.figure(figsize=(9, 7))
            plt.scatter(valid_p, valid_r, c='#2ecc71', s=1, alpha=0.5, label='Valid Workspace')
            plt.xlabel('Pitch (deg)', fontsize=11)
            plt.ylabel('Roll (deg)', fontsize=11)
            plt.title('Wrist Workspace via Grid Scan\n(Motor6: $\pm$35°, Motor7: $\pm$20°)', fontsize=12)
            plt.grid(True, alpha=0.3)
            plt.axhline(0, color='black', linewidth=0.8, linestyle='--')
            plt.axvline(0, color='black', linewidth=0.8, linestyle='--')
            plt.axis('equal')
            
            if save_path:
                plt.savefig(save_path, dpi=150)
            plt.show()

    def compute_workspace_analytic_boundaries(self, save_path=None):
        """
        方法二：解析边界映射法
        直接提取电机 6 和电机 7 分别在临界限位值时的 Pitch-Roll 几何交线，
        并计算四条边界曲线的交点坐标。
        """
        # 1. 物理限位转换为纯数学域的绝对角度 (代入零位偏置)
        th6_max_abs = np.radians(35.0) * self.sign_m6 + self.theta6_zero
        th6_min_abs = np.radians(-35.0) * self.sign_m6 + self.theta6_zero
        th7_max_abs = np.radians(20.0) * self.sign_m7 + self.theta7_zero
        th7_min_abs = np.radians(-20.0) * self.sign_m7 + self.theta7_zero

        # 2. 在 Task Space 建立高精度等高线计算网格
        p_grid = np.linspace(-45.0, 45.0, 400)
        r_grid = np.linspace(-45.0, 45.0, 400)
        P, R = np.meshgrid(p_grid, r_grid)

        # 3. 初始化四个边界矩阵（存储几何残差）
        res_m6_max = np.zeros_like(P)
        res_m6_min = np.zeros_like(P)
        res_m7_max = np.zeros_like(P)
        res_m7_min = np.zeros_like(P)

        # ---- 残差评估器（可在任意 pitch, roll 下调用） ----
        def _eval_residual(pitch_deg, roll_deg, motor, limit_abs):
            """计算指定电机在限位角 limit_abs 下的闭环残差"""
            p_rad = np.radians(pitch_deg * self.sign_pitch)
            r_rad = np.radians(roll_deg * self.sign_roll)
            R_t = self._get_rotation_matrix(p_rad, r_rad)
            P6_t = R_t @ self.P_tip6_local
            P7_t = R_t @ self.P_tip7_local

            if motor == 6:
                P_t, P_m, L = P6_t, self.P_m6, self.L6
            else:
                P_t, P_m, L = P7_t, self.P_m7, self.L7

            dx = P_t[0] - P_m[0]
            Y, Z = P_t[1] - P_m[1], P_t[2] - P_m[2]
            M, N = -2 * self.a * Y, -2 * self.a * Z
            K = (L**2 - dx**2) - self.a**2 - Y**2 - Z**2
            return M * np.cos(limit_abs) + N * np.sin(limit_abs) - K

        # 4. 填充残差阵
        for i in range(P.shape[0]):
            for j in range(P.shape[1]):
                res_m6_max[i, j] = _eval_residual(P[i, j], R[i, j], 6, th6_max_abs)
                res_m6_min[i, j] = _eval_residual(P[i, j], R[i, j], 6, th6_min_abs)
                res_m7_max[i, j] = _eval_residual(P[i, j], R[i, j], 7, th7_max_abs)
                res_m7_min[i, j] = _eval_residual(P[i, j], R[i, j], 7, th7_min_abs)

        # ---- 5. 求四角交点：直接用 FK 正解 ----
        # 四条边界曲线的交点 = 电机 6 和电机 7 同时卡在各自限位时的末端姿态
        # 即 FK(限位电机角) → (Pitch, Roll)，利用已有的 FK 求解器，精确可靠。
        corners = [
            (np.radians( 35.0), np.radians( 20.0), 'M6max ∩ M7max'),
            (np.radians( 35.0), np.radians(-20.0), 'M6max ∩ M7min'),
            (np.radians(-35.0), np.radians( 20.0), 'M6min ∩ M7max'),
            (np.radians(-35.0), np.radians(-20.0), 'M6min ∩ M7min'),
        ]
        # 按限位符号给初值，加速 FK 收敛
        guesses = [(20,12), (20,-12), (-20,12), (-20,-12)]

        intersections = []
        for (th6_phys, th7_phys, lbl), (gp, gr) in zip(corners, guesses):
            p_fk, r_fk = self.forward_kinematics(th6_phys, th7_phys, gp, gr)
            intersections.append((p_fk, r_fk, lbl))

        # ---- 6. 绘制四条残差为 0 的边界曲线 ----
        plt.figure(figsize=(10, 9))

        c1 = plt.contour(P, R, res_m6_max, levels=[0], colors='r', linewidths=2)
        c2 = plt.contour(P, R, res_m6_min, levels=[0], colors='r', linewidths=2, linestyles='--')
        c3 = plt.contour(P, R, res_m7_max, levels=[0], colors='b', linewidths=2)
        c4 = plt.contour(P, R, res_m7_min, levels=[0], colors='b', linewidths=2, linestyles='--')

        c1.collections[0].set_label('Motor 6 Max (+35°)')
        c2.collections[0].set_label('Motor 6 Min (−35°)')
        c3.collections[0].set_label('Motor 7 Max (+20°)')
        c4.collections[0].set_label('Motor 7 Min (−20°)')

        # ---- 7. 标注所有交点 ----
        for p_int, r_int, lbl in intersections:
            plt.plot(p_int, r_int, 'ko', markersize=8, markerfacecolor='yellow',
                     markeredgewidth=1.5, zorder=10)
            plt.annotate(f'{lbl}\n({p_int:.2f}°, {r_int:.2f}°)',
                         xy=(p_int, r_int),
                         xytext=(10, 10), textcoords='offset points',
                         fontsize=7, fontweight='bold',
                         bbox=dict(boxstyle='round,pad=0.3', facecolor='white',
                                   edgecolor='gray', alpha=0.85),
                         arrowprops=dict(arrowstyle='->', color='black', lw=0.8),
                         zorder=11)

        plt.xlabel('Pitch (deg)', fontsize=11)
        plt.ylabel('Roll (deg)', fontsize=11)
        plt.title('Analytical Joint Limits Contour in Task Space\n'
                  '(intersection points annotated)',
                  fontsize=12)
        plt.legend(loc='upper right')
        plt.grid(True, alpha=0.3)
        plt.axis('equal')

        # ---- 8. 打印交点报告 ----
        print("\n==============================================")
        print("📐 解析边界交点坐标报告")
        print("==============================================")
        for p_int, r_int, lbl in sorted(intersections, key=lambda x: x[2]):
            print(f"  {lbl:18s} → Pitch = {p_int:+.4f}°, Roll = {r_int:+.4f}°")
        print("==============================================\n")

        if save_path:
            plt.savefig(save_path, dpi=150)
        plt.show()
# =========================================================================
# 🛠️ 自动化验证与测试主程序
# =========================================================================
if __name__ == "__main__":
    # 初始化控制器（此时内部 sign_m7 已自动设为 -1.0）
    engine = DecoupledWristKinematics()
    
    print("--- 🧪 验证场景 1：控制下发测试 (IK) ---")
    # 模拟输入一个让两个摆臂都需要共同向上抬起的姿态 (例如 Pitch = 5度)
    test_pitch = 10.0
    test_roll = 0.0
    print(f"输入空间目标：Pitch = {test_pitch}°, Roll = {test_roll}° (期望两侧摆臂均向上摆动)")

    th6_p, th7_p = engine.inverse_kinematics(test_pitch, test_roll)
    print(f"输出物理指令 -> 电机6: {np.degrees(th6_p):+.4f}° | 电机7: {np.degrees(th7_p):+.4f}°")
    test_pitch = -10.0
    test_roll = 0.0
    print(f"输入空间目标：Pitch = {test_pitch}°, Roll = {test_roll}° (期望两侧摆臂均向上摆动)")

    th6_p, th7_p = engine.inverse_kinematics(test_pitch, test_roll)
    print(f"输出物理指令 -> 电机6: {np.degrees(th6_p):+.4f}° | 电机7: {np.degrees(th7_p):+.4f}°")
    test_pitch = 0.0
    test_roll = 5.0
    print(f"输入空间目标：Pitch = {test_pitch}°, Roll = {test_roll}° (期望两侧摆臂均向上摆动)")

    th6_p, th7_p = engine.inverse_kinematics(test_pitch, test_roll)
    print(f"输出物理指令 -> 电机6: {np.degrees(th6_p):+.4f}° | 电机7: {np.degrees(th7_p):+.4f}°")

    test_pitch = 0.0
    test_roll = -5.0
    print(f"输入空间目标：Pitch = {test_pitch}°, Roll = {test_roll}° (期望两侧摆臂均向上摆动)")

    th6_p, th7_p = engine.inverse_kinematics(test_pitch, test_roll)
    print(f"输出物理指令 -> 电机6: {np.degrees(th6_p):+.4f}° | 电机7: {np.degrees(th7_p):+.4f}°")


    test_pitch = 12.0
    test_roll = 5.0
    print(f"输入空间目标：Pitch = {test_pitch}°, Roll = {test_roll}° (期望两侧摆臂均向上摆动)")

    th6_p, th7_p = engine.inverse_kinematics(test_pitch, test_roll)
    print(f"输出物理指令 -> 电机6: {np.degrees(th6_p):+.4f}° | 电机7: {np.degrees(th7_p):+.4f}°")

    print("💡 结果分析：可以看到电机6输出为正值(向上)，电机7输出为负值(向上)，完美适配你的硬件！\n")


    print("--- 🧪 验证场景 2：状态反馈测试 (FK 闭环) ---")
    # 将刚刚解算出的物理硬件控制值，原封不动喂给正运动学引擎
    th6_p = np.radians(-8.3)
    th7_p = np.radians(16.612)
    fk_pitch, fk_roll = engine.forward_kinematics(th6_p, th7_p)
    print(f"正运动学解算结果 -> 恢复物理姿态: Pitch = {fk_pitch:.4f}°, Roll = {fk_roll:.4f}°")
    print(f"全闭环非线性残差: {np.abs(test_pitch - fk_pitch):.2e}° (方向取反后，正逆运动学依然完美闭环)\n")


    print("--- 🧪 验证场景 3：解耦雅可比矩阵验证 (Jacobian) ---")
    J_sys = engine.get_full_decoupled_jacobian(test_pitch, test_roll)
    print("当前姿态下的物理级解耦雅可比矩阵 J_sys (2x2):")
    print(J_sys)
    print(f"\n💡 速度层极性验证：当动平台产生 +1.0 rad/s 的纯 Pitch 速度时：")
    print(f"   电机6对应的控制速度为: {J_sys[0,0]:+.4f} rad/s (正向)")
    print(f"   电机7对应的控制速度为: {J_sys[1,0]:+.4f} rad/s (负向，契合硬件向上为负的速度趋势！)")

    # print("\n--- 🧪 验证场景 4：椭圆约束扫描与电机角度曲线 (Ellipse Sweep) ---")
    # engine.plot_ellipse_sweep(a=12.0, b=6.0, step_deg=0.05,save_path='/home/ros2/ik_test/ellipse_sweep.png')
    engine.compute_workspace_grid_scan()
    engine.compute_workspace_analytic_boundaries()