"""Bi-directional RRT path planner with B-spline path smoothing.

Provides collision-free joint-space paths for dual-arm robots using
Pinocchio collision models.
"""

import logging
import os
import random
import time

import numpy as np


class RRTPlanner:
    """Bi-directional RRT-Connect planner with two-stage path smoothing.

    Plans collision-free paths in joint space for a single arm at a time.
    Uses the Pinocchio geometry model from a DualArmIK instance for
    collision checking.

    Smoothing pipeline (fast + endpoint-safe):
      1. **Shortcut pruning** — removes redundant zigzag waypoints while
         preserving the exact start and goal configurations.
      2. **B-spline interpolation** (``s=0``) — fits a cubic spline
         *through* every remaining waypoint, guaranteeing zero endpoint
         drift.  ``s=0`` solves a banded linear system (no iterative
         optimisation), so it is computationally cheap.

    Falls back gracefully to dense-shortcut when scipy is unavailable or
    the interpolated path contains collisions.

    Parameters
    ----------
    dual_ik : DualArmIK
        The dual-arm IK instance providing the collision model and
        joint limit information.
    logger : logging.Logger, optional
        Logger instance; a module-level logger is created if omitted.
    plot_dir : str
        Directory for saving smoothing-comparison charts.
    enable_plot : bool
        Whether to generate comparison charts.
    smooth_factor : float
        Reserved for future use (currently ``s=0`` interpolation is
        always used after shortcut pruning).
    rrt_step_size : float
        RRT tree extension step size in radians (default 0.1).
    rrt_sub_step_res : float
        Sub-step interpolation resolution for output trajectory in
        radians (default 0.02).
    """

    def __init__(self, dual_ik, logger=None,
                 plot_dir='/home/ros2/workspace/haier_opt_upgrade/rrt_plots',
                 enable_plot=False, smooth_factor=0.5,
                 rrt_step_size=0.1, rrt_sub_step_res=0.02):
        self._dual_ik = dual_ik
        self._log = logger or logging.getLogger(__name__)
        self._plot_dir = plot_dir
        self._enable_plot = enable_plot
        self._smooth_factor = smooth_factor
        self._rrt_step_size = rrt_step_size
        self._rrt_sub_step_res = rrt_sub_step_res

    # ------------------------------------------------------------------
    # Public API
    # ------------------------------------------------------------------

    def plan(self, side, start_q, goal_q, q_indices,
             max_iter=500, step_size=None, smooth_factor=None,
             sub_step_res=None):
        """Plan a collision-free path from *start_q* to *goal_q*."""
        if smooth_factor is None:
            smooth_factor = self._smooth_factor
        if step_size is None:
            step_size = self._rrt_step_size
        if sub_step_res is None:
            sub_step_res = self._rrt_sub_step_res
        return self._plan_collision_free_path(
            side, start_q, goal_q, q_indices,
            max_iter=max_iter, step_size=step_size,
            smooth_factor=smooth_factor,
            sub_step_res=sub_step_res,
        )

    # ------------------------------------------------------------------
    # Internal helpers
    # ------------------------------------------------------------------

    def _smooth_rrt_path(self, path_arm_q, start_q, q_indices,
                         n_iterations=200, smooth_factor=0.5):
        """优化后的双阶段平滑算法：引入安全动态碰撞检测、样条检测与全路径稠密化兜底

        **Stage 1 – Shortcut pruning**:
        移除冗余折线，合理设置控制点保留上限，为后续 B-spline 拟合预留几何空间。

        **Stage 2 – B-spline interpolation**:
        利用 scipy 进行三次样条曲线精确穿点拟合。若验证有碰撞，则退回到稠密化的
        Pruned 路径，防止因控制点稀疏导致图表截断及机械臂突变。
        """
        if len(path_arm_q) <= 2:
            return path_arm_q[:]

        # --- collision helpers ---
        def _set_arm_q(full_q, arm_q):
            q = full_q.copy()
            for i, idx in enumerate(q_indices):
                q[idx] = arm_q[i]
            return q

        # 动态步长检测，杜绝稀疏点对轻薄障碍物的碰撞漏检
        def _edge_clear(arm_q1, arm_q2, max_step=0.03):
            dist = np.linalg.norm(arm_q2 - arm_q1)
            n_checks = max(10, int(dist / max_step))
            for alpha in np.linspace(0.0, 1.0, n_checks):
                q_interp = arm_q1 + alpha * (arm_q2 - arm_q1)
                if self._dual_ik.check_self_collision(_set_arm_q(start_q, q_interp)):
                    return False
            return True

        orig_len = len(path_arm_q)
        
        # ── Stage 1: Shortcut 剪枝 (保留至少 35% 的节点，避免过于极端的直线导致样条变形) ──
        min_keep = max(6, int(orig_len * 0.35))
        pruned = self._shortcut_smooth_rrt_path(
            path_arm_q, start_q, q_indices,
            n_iterations=min(80, orig_len * 2),
            min_keep=min_keep,
        )
        start_arm = pruned[0].copy()
        goal_arm = pruned[-1].copy()

        # ── Stage 2: B-spline 插值 ──
        try:
            from scipy import interpolate

            path = np.asarray(pruned)
            n_pts, n_dim = path.shape

            if n_pts <= 3:
                # 节点数过少不适合进行标准三次样条插值，直接退回到稠密化
                self._log.info("Waypoints too few for cubic spline, using dense-shortcut directly.")
                return self._densify_path(pruned, orig_len)

            k = min(3, n_pts - 1)
            # s=0: 严格穿过控制点的插值样条
            tck, u = interpolate.splprep(
                [path[:, d] for d in range(n_dim)],
                s=0, k=k,
            )
            
            # 【核心改进】采样点数强行与原始/目标密度挂钩，保证画图不被“截断”
            n_sample = max(orig_len, 40)
            u_new = np.linspace(0, 1, n_sample)
            interp = np.column_stack(interpolate.splev(u_new, tck))

            # 严格对齐首尾，杜绝漂移
            interp[0] = start_arm
            interp[-1] = goal_arm

            # ── 拟合路径的碰撞安全验证 ──
            spline_ok = True
            for i in range(len(interp) - 1):
                if not _edge_clear(interp[i], interp[i + 1]):
                    self._log.info(
                        "B-spline interpolated path has collision → "
                        "backing up to Dense-Shortcut result."
                    )
                    spline_ok = False
                    break

            if spline_ok:
                self._log.info(
                    f"Path smoothing: shortcut {orig_len}→{len(pruned)} "
                    f"→ B-spline interp {len(interp)} pts"
                )
                return [interp[i] for i in range(len(interp))]

        except ImportError:
            self._log.info("scipy not available, using dense-shortcut")

        # ── 核心兜底策略 ──
        # 当 Spline 碰撞或失败时，决不能直接返回稀疏点。
        # 必须将 pruned 折线进行等间距稠密化插值，保持与原始路径相当的数据点规模。
        return self._densify_path(pruned, orig_len)

    def _densify_path(self, path_list, target_count):
        """辅助函数：将简枝后的稀疏轨迹均匀重采样，恢复稠密点数量防止截断错觉。"""
        path = np.array(path_list)
        n_pts, n_dim = path.shape
        x_old = np.linspace(0, 1, n_pts)
        x_new = np.linspace(0, 1, max(target_count, 35))
        
        dense_path = []
        for d in range(n_dim):
            dense_path.append(np.interp(x_new, x_old, path[:, d]))
        
        dense_matrix = np.column_stack(dense_path)
        return [dense_matrix[i] for i in range(len(dense_matrix))]

    def _shortcut_smooth_rrt_path(self, path_arm_q, start_q, q_indices,
                                  n_iterations=50, min_keep=5):
        """Shortcut-based path pruning."""
        if len(path_arm_q) <= min_keep:
            return path_arm_q[:]

        def set_arm_q(full_q, arm_q):
            q = full_q.copy()
            for i, idx in enumerate(q_indices):
                q[idx] = arm_q[i]
            return q

        def is_collision_free_edge(arm_q1, arm_q2, n_checks=12):
            for alpha in np.linspace(0.0, 1.0, n_checks):
                q_interp = arm_q1 + alpha * (arm_q2 - arm_q1)
                full_q = set_arm_q(start_q, q_interp)
                if self._dual_ik.check_self_collision(full_q):
                    return False
            return True

        path = path_arm_q[:]

        for _ in range(n_iterations):
            if len(path) <= min_keep:
                break
            i = random.randint(0, len(path) - 2)
            j = random.randint(i + 1, len(path) - 1)
            if j - i <= 1:
                continue
            if is_collision_free_edge(path[i], path[j]):
                path = path[:i + 1] + path[j:]

        return path

    def _plot_smoothing_comparison(self, side, raw_path, smoothed_path,
                                   q_indices):
        """Plot per-joint trajectories before vs. after smoothing."""
        if not self._enable_plot:
            return
        try:
            import matplotlib
            matplotlib.use('Agg')
            import matplotlib.pyplot as plt
        except ImportError:
            self._log.info("matplotlib not available, skipping plot")
            return

        raw = np.array(raw_path)
        smoothed = np.array(smoothed_path)
        n_joints = raw.shape[1]
        joint_count = len(q_indices)

        n_plot = min(n_joints, joint_count)

        fig, axes = plt.subplots(n_plot, 1, figsize=(12, 2.5 * n_plot),
                                 sharex=False, squeeze=False)  # Sharex 改为 False 更加准确反映索引规模
        axes = axes.flatten()

        for j in range(n_plot):
            ax = axes[j]
            ax.plot(range(len(raw)), raw[:, j], 'r.--', alpha=0.6,
                    markersize=3, linewidth=1.0, label='Raw RRT')
            ax.plot(range(len(smoothed)), smoothed[:, j], 'b.-', alpha=0.8,
                    markersize=3, linewidth=1.2, label='Smoothed')
            ax.set_ylabel(f'Joint {q_indices[j]} (rad)')
            ax.legend(fontsize=8, loc='best')
            ax.grid(True, alpha=0.3)

        axes[-1].set_xlabel('Waypoint index')
        fig.suptitle(f'{side.capitalize()} Arm — RRT Path Smoothing Comparison',
                     fontsize=13, fontweight='bold')
        plt.tight_layout()

        os.makedirs(self._plot_dir, exist_ok=True)
        timestamp = time.strftime('%Y%m%d_%H%M%S')
        filename = os.path.join(
            self._plot_dir,
            f'rrt_smooth_compare_{side}_{timestamp}.png',
        )
        plt.savefig(filename, dpi=150, bbox_inches='tight')
        plt.close(fig)
        self._log.info(f'Smoothing comparison chart saved → {filename}')

    def _plan_collision_free_path(self, side, start_q, goal_q, q_indices,
                                  max_iter=500, step_size=0.1,
                                  smooth_factor=0.5, sub_step_res=0.02):
        """Bi-directional RRT-Connect in joint space (arm joints only)."""
        lower = np.array(
            [self._dual_ik.model.lowerPositionLimit[i] for i in q_indices]
        )
        upper = np.array(
            [self._dual_ik.model.upperPositionLimit[i] for i in q_indices]
        )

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
            if dist < 1e-9:
                return to_q.copy()
            if dist <= max_step:
                return to_q.copy()
            return from_q + diff * (max_step / dist)

        def is_collision_free_edge(arm_q1, arm_q2, n_checks=10):
            for alpha in np.linspace(0.0, 1.0, n_checks):
                q_interp = arm_q1 + alpha * (arm_q2 - arm_q1)
                full_q = set_arm_q(start_q, q_interp)
                if self._dual_ik.check_self_collision(full_q):
                    return False
            return True

        start_arm = get_arm_q(start_q)
        goal_arm = get_arm_q(goal_q)

        if self._dual_ik.check_self_collision(start_q):
            self._log.info(f"RRT: start config in collision for {side}")
            return []

        if self._dual_ik.check_self_collision(goal_q):
            self._log.info(f"RRT: goal config in collision for {side}")
            return []

        tree_a = [(start_arm, -1)]
        tree_b = [(goal_arm, -1)]
        tree_a_is_start = True

        def nearest(tree, q):
            dists = [distance(node[0], q) for node in tree]
            return int(np.argmin(dists))

        def extend(tree, q_target):
            idx_near = nearest(tree, q_target)
            q_new = steer(tree[idx_near][0], q_target, step_size)
            if is_collision_free_edge(tree[idx_near][0], q_new):
                tree.append((q_new, idx_near))
                return len(tree) - 1, q_new
            return None, None

        def connect(tree, q_target, max_connect_iter=50):
            last_idx = None
            for _ in range(max_connect_iter):
                idx, q_new = extend(tree, q_target)
                if idx is None:
                    return None
                last_idx = idx
                if distance(q_new, q_target) < 1e-3:
                    return last_idx
            return None

        def extract_path(tree, idx):
            path = []
            while idx != -1:
                path.append(tree[idx][0])
                idx = tree[idx][1]
            path.reverse()
            return path

        for _ in range(max_iter):
            q_rand = goal_arm if random.random() < 0.1 else random_sample()
            idx_a, q_new_a = extend(tree_a, q_rand)

            if idx_a is not None:
                idx_b = connect(tree_b, q_new_a)

                if idx_b is not None:
                    path_a = extract_path(tree_a, idx_a)
                    path_b = extract_path(tree_b, idx_b)

                    if tree_a_is_start:
                        path_b.reverse()
                        full_path = path_a + path_b[1:]
                    else:
                        path_a.reverse()
                        full_path = path_b + path_a[1:]

                    if (distance(full_path[0], start_arm) >
                            distance(full_path[-1], start_arm)):
                        full_path.reverse()

                    # ── B-spline / Dense-Shortcut smoothing ──
                    raw_full_path = [p.copy() for p in full_path]
                    full_path = self._smooth_rrt_path(
                        full_path, start_q, q_indices,
                        smooth_factor=smooth_factor,
                    )
                    
                    # 此时绘制出的曲线，无论是纯样条还是经过兜底的平滑路径，点数规模均会与原始路径保持一致或更优
                    self._plot_smoothing_comparison(
                        side, raw_full_path, full_path, q_indices,
                    )

                    # ── 将平滑完的路径细分转换成最终输出形式 ──
                    result = []
                    for i in range(len(full_path) - 1):
                        q1 = full_path[i]
                        q2 = full_path[i + 1]
                        seg_dist = distance(q1, q2)
                        n_sub = max(2, int(seg_dist / sub_step_res))
                        is_last = (i == len(full_path) - 2)
                        for alpha in np.linspace(
                            0.0, 1.0, n_sub, endpoint=is_last,
                        ):
                            arm_q = q1 + alpha * (q2 - q1)
                            result.append(set_arm_q(start_q, arm_q))

                    self._log.info(
                        f"RRT: found path with {len(result)} waypoints "
                        f"for {side}"
                    )
                    return result

            tree_a, tree_b = tree_b, tree_a
            tree_a_is_start = not tree_a_is_start

        self._log.info(f"RRT: failed to find path for {side}")
        return []