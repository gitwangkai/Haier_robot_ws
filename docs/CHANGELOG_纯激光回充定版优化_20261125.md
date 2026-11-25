# 海尔 S01 纯激光回充系统定版变更说明（2026-11-25）

> **目标分支**：`wk-ladardocking`（GitHub：`gitwangkai/Haier_robot_ws`）  
> **实机验证平台**：海尔 S01（`172.168.100.146`，ROS 2 Humble / CycloneDDS）  
> **本次定版目标**：解决脱桩即充多余外移与第一次倒车偏移、根治大横偏调整死循环、消除 6 大底盘抖动源、将指令延迟从 5.8~11.9s 降至毫秒级，并开放常用速度与切角参数的实时热更新能力。

---

## 一、 核心修改文件总览（共 8 个文件）

| 序号 | 文件路径 | 核心修改内容 |
|---|---|---|
| 1 | `src/opennav_docking/opennav_docking/include/opennav_docking/docking_server.hpp` | 新增 `smartBackAwayToCenter()` 声明；新增 4 个可实时热更新成员变量（`align_max_intercept_deg_`、`align_speed_fast_`、`align_speed_slow_`、`undock_speed_`）。 |
| 2 | `src/opennav_docking/opennav_docking/src/docking_server.cpp` | 实现情况 1 脱桩原地直连对桩、静止 6 帧激光去滞后采样、前向直瞄桩中心线、纠偏式后撤、远场先导航防干等、6 大抗抖动平滑、防甩尾笔直倒车压桩及动态参数热更新。 |
| 3 | `src/robot_bringup/param/robot_docking_lidar.yaml` | 开放并调优回充速度与滤波参数（`filter_coef: 0.40`、`ema_alpha: 0.25`、`rotate_to_heading_angular_vel: 0.60`、`max_angular_accel: 0.6`、`dock_reverse_speed_fast: 0.13` 等）。 |
| 4 | `src/robot_bringup/src/auto_docking.cpp` | 彻底消除 3 处临时 `rclcpp::Node` 新建及重复 `getDockPose` 调用，改用唯一持久化内部节点 `auto_docking_helper_client_node`（禁用全局参数防重名）与 4 个持久 client，指令往返延迟从 11.9s 降至 2~10ms。 |
| 5 | `src/robot_bringup/src/map_utils.cpp` | 为 `GetCurrentMapId` / `GetCurrentMapPath` 的临时节点增加 `rclcpp::NodeOptions().use_global_arguments(false)`，消除 `rcl.logging_rosout` 节点重名告警。 |
| 6 | `src/robot_bringup/param/cyclonedds.xml` | 新增 `<Internal><SocketReceiveBufferSize min="10MB"/></Internal>`，消除本机 679 个服务 SEDP 元数据洪峰导致的 UDP 224KB 缓冲爆包丢包，大幅降低 DDS 发现耗时。 |
| 7 | `src/robot_bringup/launch/robot_timer.launch.py` | 将默认 `docking_mode` 切换为 `lidar`（纯激光雷达双反光柱回充模式）。 |
| 8 | `src/aid_navigation2/behavior_trees/aid_behavior_tree.xml` | 在 `ClearingActions` 清除全局代价地图后追加 `<ComputePathToPose name="ReplanAfterClearing" .../>`，清图后立即重新规划绕障路径。 |

---

## 二、 逐项详细修改说明

### 1. 情况 1：脱桩即充 & 原地直连对桩（`docking_server.cpp`）
* **原问题**：在桩脱桩前进一段后原地执行回充，旧版因近场 `atan2(y, D)` 走廊角虚高（6cm 横偏即超 10°）及 `dist < 0.40m` 强制微退，导致机器人频繁向外移动甚至调 Nav2 跑到 0.85m 外；且停转瞬间抓第 1 帧带旋转滞后的激光桩位，引起第一次直连倒车时车身偏斜。
* **修改内容**：
  * **粗距离前置分流**：离桩 `> 1.35m` 先走 Nav2 导航至 0.85m 预备点，绝不在远场干等 30s 激光；已在桩前（`≤ 1.35m`）则原地转向面桩。
  * **静止 6 帧去滞后采样**：停转静置 `150ms` 后连续静止采 6 帧 `getRefinedPose`，彻底洗掉旋转残留滞后，拿到纯净静态桩位；若 2.5s 内未扫到（如侧方盲区），立即自动转 Nav2 前往正前方 0.85m，不卡死 30s。
  * **直连判定 `can_direct_dock`**：当 `|y_dock| ≤ 8.0cm`、`|e_theta| ≤ 15.0°`、`D ∈ [0.25m, 0.70m]` 且 TF 有效时，**不调整位置、不往外移动**，直接原地 180° 精确转回（容差收紧至 `0.025 rad ≈ 1.43°`）并笔直倒车压桩。
  * **状态安全保护**：临时覆盖 `max_contact_travel_` 后使用局部变量恢复，绝不永久污染成员变量；完整保留 `requireMotionAllowed()`、急停与 cancel/preempt 立即退出检查。

### 2. 前向直瞄中心线 + 纠偏式后撤（`docking_server.cpp`）
* **原问题**：旧版前向对齐公式 `0.16 + intercept_scale * s_remaining` 在 `D=0.5~0.6m` 时将切入角强行压扁至 11°~14°，大横偏几何上无法回到中心线；且 `backAwayFromDockFacing` 沿歪斜车头直退导致“越退越偏”（实测从 `8.6cm` 退成 `23.1cm`），陷入死循环直到 240s 超时。
* **修改内容**：
  * **直瞄中心线目标点 `(align_distance_, 0)`**：横偏 `> 2.5cm` 时直接计算指向中心线目标点的真实几何角 `atan2(y_dock, max(s_remaining, 0.08))`（最大上限由动态参数 `align_max_intercept_deg` 默认 `42°` 控制）；偏角未对准切入方向前先微速/原地转向再斜切，横偏收敛至 2.5cm 内自动平滑摆正。
  * **新增 `smartBackAwayToCenter()` 纠偏式后撤**：后撤前先原地转至拉回角 `asin(y_dock / distance)`（限幅 `±22°`）再笔直倒退，倒退的同时直接将横偏拉回 `y = 0` 中心线。

### 3. 全链路 6 大底盘抖动消除（`docking_server.cpp` + `robot_docking_lidar.yaml`）
1. **原地旋转收尾防急刹**：`rotate_to_heading_max_angular_accel` 从 `2.0` 降至 `0.6`，`rotateToDock` / `rotateFacingDock` 增加 `< 0.30 rad` 平滑比例减速与 `±0.06 rad/s` 角速度斜坡限幅。
2. **终点死区防左右抽搐**：`s_remaining < -0.02` 分支改用带阻尼柔和 P 控制（最小角速降至 `0.040 rad/s`）并统一接入 `last_omega` 斜坡限幅。
3. **Stage A/B 施密特滞回 + 线速度斜坡**：加入滞回防止临界高频横跳，全过程增加线速度斜坡限幅（`±0.020 m/s`）。
4. **倒车防甩尾**：`approachDock` 减速段改连续线性平滑 + 双斜坡限幅；中段角速度压紧至 `≤ 0.06 rad/s`，**最后 15cm 压桩触点段严格锁定 `angular.z = 0.0` 笔直顶入**。
5. **激光位姿平滑滤波**：`robot_dock.filter_coef` 从 `0.75` 调为 `0.40`，`dock_pose_detector.ema_alpha` 从 `0.35` 调为 `0.25`。

### 4. 命令高延迟根治（`auto_docking.cpp` + `map_utils.cpp` + `cyclonedds.xml`）
* 消除 `auto_docking.cpp` 中 `getDockPose`、`setDockPose`、`Undock`、`GetCurrentMapId` 共 4 处临时新建 `rclcpp::Node` 及 1 处重复查询，全部复用持久化内部辅助节点 `auto_docking_helper_client_node`（带 `use_global_arguments(false)` 与线程安全锁）。
* `cyclonedds.xml` 增大 UDP 接收缓冲至 `10MB`，实测业务常驻调用 `/cmd_dock` 往返耗时从 `6~11.9s` 降至 **`2.2 ~ 9.8 ms`**，命令行冷启动降至 **`2.08s`**。

---

## 三、 新增可实时热更新的 ROS 2 动态参数（无需重启，1 秒生效）

在机器人空闲未执行回充时，可直接在终端通过 `ros2 param set` 实时调整：

```bash
# 1. 前向直瞄中心线最大切入角（默认 42.0°，允许范围 15~55°）
ros2 param set /docking_server align_max_intercept_deg 45.0

# 2. 前向对准最大巡航速度 / 最低收敛速度（默认 0.14 / 0.04 m/s）
ros2 param set /docking_server align_speed_fast 0.18
ros2 param set /docking_server align_speed_slow 0.05

# 3. 脱桩直线前进速度（默认 0.10 m/s）
ros2 param set /docking_server undock_speed 0.14

# 4. 倒车压桩前半程速度 / 末端慢速 / 180° 转向速度（默认 0.13 / 0.05 / 0.60）
ros2 param set /docking_server dock_reverse_speed_fast 0.15
ros2 param set /docking_server dock_reverse_speed_slow 0.05
ros2 param set /docking_server controller.rotate_to_heading_angular_vel 0.65

# 5. 导航避障膨胀半径与衰减系数热调（解决窄区卡死）
ros2 param set /local_costmap/local_costmap inflation_layer.inflation_radius 0.30
ros2 param set /local_costmap/local_costmap inflation_layer.cost_scaling_factor 12.0
ros2 param set /global_costmap/global_costmap inflation_layer.inflation_radius 0.30
ros2 param set /global_costmap/global_costmap inflation_layer.cost_scaling_factor 12.0
ros2 param set /controller_server FollowPath.ObstaclesCritic.inflation_radius 0.30
ros2 param set /controller_server FollowPath.ObstaclesCritic.cost_scaling_factor 12.0
```
