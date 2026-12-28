# Temi ROBOX 对标 Sflare-H1 分级修改计划与技术路线图（`P0` / `P1` / `P2`）

> **执行变更注记（2026-12-28）**：按实车评估决策，**所有 P0 安全与控车链路改动（`cmd_vel_arbiter_node`、6 路 `/cmd_vel` 隔离重映射、底盘持续零速补发、`command_policy.hpp` fail-closed 与 `/chassis_stop` 改向）已回退至 `5e938a4`**，仅保留非侵入式 P1 加固项（`docking_server` `park_hold` epoch + 丢 TF 保护、激光回充 V 槽/`±π`/歧义门槛、`auto_docking` `375s` 看门狗 + `map_id+ts`、`map_save_transaction` 回滚 + `fsync`、`cliff_layer` `UNKNOWN` 能力等），并按方案 A 精选合入新 ReID 人体跟随与 `tools/robot_slam_mcp`。

- **目标分支**：`wk-temi-1228-base1208`（基于 `github/wk-ladardocking-global-initialpose-1208` @ `5e938a4a6ef5304802fad31627b2328fc2c7bd35`）
- **权威工作区**：`/Users/wk/Sflare/6-gemini/Haier_robot_ws_global_relocalization`
- **编制日期**：2026-12-28
- **适用原则**：保留并加固 Sflare-H1 的现代 ROS 2 导航栈（Cartographer 2D、SmacPlanner2D、PurePursuitShim + MPPI、双反光条+V 槽纯激光回充、YOLOv8s+ReID 跟人与 `CommandGate`），**先清零 P0 安全与契约阻塞项，再完成 P1 模块硬化与配置/文档对齐，将大型 P2 业务策略与网络/HIL 能力纳入分阶段路线图**，同时严守 Temi 逆向踩坑反模式红线。

---

## 1. 参考依据与基线演进核对（`7cb1ec1 -> 943ace2 -> 5e938a4`）

### 1.1 权威参考资料索引
1. **逐模块对标报告**：`/Users/wk/Sflare/6-gemini/temi底盘导航算法/Gemini-12-21-01-Temi_ROBOX与Sflare-H1导航算法逐模块对比及修改建议.docx`（及 `.pdf` 镜像）—— 提出 11 模块加权评分（`Temi 3.574` vs `H1 3.572`）、6 路直发 `/cmd_vel` 绕门图（图 3）、12 项整改路线图与 4 层验收矩阵。
2. **深度竞品分析报告**：`/Users/wk/Sflare/6-gemini/temi底盘导航算法/Temi_ROBOX底盘导航算法深度竞品分析与适配评估报告.docx`（及 `.pdf` 镜像）—— 提供 Temi ROBOX OS `138.05` 的通信、双端 LPM、7 源局部图、绿道/单向墙/小窗借道/限速区、两道刹车门及附录 B.9/E.2 缺陷防御清单。
3. **跨模块终审报告（`943ace2`）**：`FINAL_REPORT.md`（覆盖 `7cb1ec1..943ace2` 12 个演进提交与 `exports/` 离线交付包全量逐行核验）。
4. **代码核验纪要**：`/Users/wk/Documents/OBS/王凯/AI记忆/海尔S01机器人/2026-12-22_Temi_ROBOX与Sflare-H1导航算法对比及943ace2代码核验.md`。

### 1.2 从 `943ace2` 到 `5e938a4` 的增量变化（Delta）
在 `FINAL_REPORT.md` 审计的 `943ace2`（`v1.0.65`）之后、本计划基线 `5e938a4` 之前，主干新增 2 个提交：
1. **`8c0dbc2`**（`feat(reloc,docking): manual rotate trigger, Strategy B pre-dock gate, map match quality & dock feedback`）：
   - `src/aid_cartographer/scripts/global_relocalization.py`（扩至 `936` 行）：将 `enable_stop_and_rotate` 默认值从 `True` 改为 **`False`**，新增 `/global_relocalization/rotate_trigger`（`Bool`）、`/global_relocalization/rotate_status`（`String`）、`2 Hz` `/global_relocalization/quality`（`Float32`）及导航中触发质量门控（`nav_active`）；但 `/e_stop` 仍为 `VOLATILE` 深度 `1`（未订 `/chassis_stop` `TRANSIENT_LOCAL`），旋转态仍直发 `/cmd_vel`，`load_last_docked_pose()` 仍缺时间戳/年龄校验。
   - `src/robot_bringup/include/robot_bringup/dock_precheck_policy.hpp`（`236` 行）与 `src/robot_bringup/src/auto_docking.cpp`（扩至 `2076` 行）：新增 Strategy B 回充前定位质量门控（`NO_MAP` / `NO_DOCK_POSE` / `DOCK_FALLBACK_LIDAR_ONLY` / `RELOCALIZING_BEFORE_DOCK` `90 s` / `LOCALIZATION_FAILED`）及 `/dock_feedback` JSON；但 `scan_eval_frames` 截断为 `2`、`evaluateDockWatchdog()` 硬编码 `270.0 s`、以及 `last_docked_pose` 缺 `map_id` 与时间戳等问题仍存在。
   - `src/aid_cartographer/docs/global_relocalization.md`（`590` 行）：新增手动旋转接口章节，但保留了“默认 `/global_costmap/localization_map` vs `/global_relocalization_map`”和“支持运动中重定位”两处内部矛盾及 `confirm_score = 0.55` 参数漂移。
   - `tests/test_global_relocalization_node.py` 扩展至 29 项节点单测（连同 `test_global_scan_matcher.py` 5 项共 `34/34 PASS`）；新增 `tests/regression/test_dock_precheck_policy.cpp`。
2. **`5e938a4`**（`feat(ota): harden hooks, add xcdl channel & wk-lidar distinction, add beginner guide`）：
   - 加固 OTA 打包与安装钩子（`ota/examples/*`、`ota/tools/publish_ros_ota.sh`、`.gitlab-ci.yml`）并更新 `src/robot_bringup/param/release_info.yaml`。

### 1.3 `5e938a4` 基线初始验证快照
修改前在 `5e938a4` 实测：
- `PYTHONDONTWRITEBYTECODE=1 python3 tests/regression/conformance_checks.py`：**退出码 `1`（`13 PASS / 4 FAIL`）**：
  - `FAIL C2.holding_timeout_is_finite_positive`（误读旧文件 `src/robot_bringup/param/robot_docking.yaml`，未读活跃配置 `robot_docking_lidar.yaml`）；
  - `FAIL C3.estop_default_state_is_unknown`、`FAIL C3.estop_unknown_blocks_output`、`FAIL C3.estop_forget_returns_to_unknown`（`command_policy.hpp` 未知态 fail-open）。
- `PYTHONDONTWRITEBYTECODE=1 /usr/bin/python3 -m unittest discover -s tests -p 'test_global_*.py' -v`：**`34/34 PASS`**。
- 约束声明：不触动 `master`、不向内部 `origin` 推送、保留未跟踪 `artifacts/`；除刻意修改的 `src/aid_navigation2/param/nav2_params.yaml`（同步更新 `docs/driver_config_manifest.tsv` 中对应 `sha256_16`）外，不改动 `config/` 或 `src/aid-ros-driver/src/**/*.yaml` 标定配置。

---

## 2. 如何开始与总体执行顺序

### 2.1 起手步骤
1. **分支与基线锁定**：从 `5e938a4` 拉出独立工作分支 `wk-temi-1228-base1208`，确认 `git status` 仅见未跟踪 `artifacts/`，确保后续改动可按模块原子验证与回退。
2. **先立契约与计划，再动核心控制链**：先落盘本计划文档与静态配置/文档清理（`M1`），避免团队在文档与配置口径不一致的情况下并行改写安全门。
3. **严格按“安全止血 -> 通道收口 -> 模块硬化 -> 回归验证”四步推进**：
   - **第一阶段（P0 安全止血，M2–M3）**：先关闭控制器未知急停 fail-open 与底盘断流停发零速漏洞，统一 `/chassis_stop`（`TRANSIENT_LOCAL + RELIABLE`），再建立 `cmd_vel_arbiter_node` 并把全机 6 路直发 `/cmd_vel` 全部收口进 `collision_monitor -> /cmd_vel_safe`。
   - **第二阶段（P1 模块硬化与配置卫生，M1/M4/M5）**：修复自动回充 V 槽绕过/`±π` 拆簇/`30s` 交接/`270s` 冲突/`last_docked_pose` 校验，补齐 `aid_person_follow` 空转门控与 `unittest` 套件，清理 `aid_sensor_monitor`/`cliff_layer`/4 深度辅节点/`map_save_transaction`/`cyclonedds.xml`/`nav2_params.yaml`/`undistortion.yaml`/`global_relocalization.md`。
   - **第三阶段（静态契约与多端验证，M6）**：修复 `conformance_checks.py` 与 `test_estop_chain.py`，补齐 C++17 与仲裁器/回充/地图事务单测；本地全量回归后，若 `.146` ROS 2 Humble 主机可达则执行增量 `colcon build` / `colcon test`（不可达则明确记录原因并保持本地全套检查通过）。
   - **第四阶段（P2 路线图灰度，后续迭代）**：仅在 P0/P1 清零并通过架空/落地 HIL 后，按灰度节奏逐步落地绿道、单向墙、限速区、分级 BT 恢复、连续健康分、外部 watchdog、LPM 及 `rosbridge` 加固。

### 2.2 里程碑与文件所有权编排

| 阶段 | 里程碑 | 核心目标 | 覆盖范围 |
| :--- | :--- | :--- | :--- |
| 计划与卫生 | **M1** | `R2` 修改计划 + `P1` 文档/基础配置对齐 | `docs/temi_robox_alignment_modification_plan_20261228.md`、`global_relocalization.md`、`cyclonedds.xml`、`aid_sensor_monitor/config/config.yaml`、`undistortion.yaml` |
| P0 安全内核 | **M2** | 未知急停闭环、底盘断流零速、Nav2 `/chassis_stop` 与旧块清理 | `command_policy.hpp`、`command_policy_test.cpp`、`differential_drive_node.cpp`、`nav2_params.yaml`、`driver_config_manifest.tsv`、`cliff_layer.cpp` |
| P0 通道收口 | **M3** | `cmd_vel_arbiter_node` + 关闭 6 路 `/cmd_vel` 绕门 + 深度辅节点门控 | `cmd_vel_arbiter.py`、`setup.py`、`collision_monitor_params.yaml`、`collision_monitor.launch.py`、`chassis_driver.launch.py`、`robot_timer.launch.py`、`navigation2.launch.py`、`robot_docking_*.launch.py`、`servo_control.launch.py`、`sensor_diagnostics.launch.py`、`global_relocalization.py` |
| P1 回充与地图 | **M4** | 回充检测/交接/超时/先验硬化 + `MapSaveTransaction` 回滚 | `lidar_dock_detector_core.hpp`、`dock_pose_detector.cpp`、`robot_docking_lidar.yaml`、`docking_server.hpp/.cpp`、`auto_docking.cpp`、`map_save_transaction.hpp` |
| P1 人体跟随 | **M5** | 跟随空转门控、参数统一与离线 `unittest` 测试集 | `person_tracker_node.py`、`person_path_planner_node.py`、`person_path_follower.launch.py`、`src/aid_person_follow/test/*` |
| 回归门禁 | **M6** | 契约检查清零、C++17/Python 新增单测、存量脚本对齐 | `conformance_checks.py`、`run_tests.sh`、`test_lidar_dock_detector_hardening.cpp`、`test_map_save_transaction.cpp`、`test_cmd_vel_arbiter.py`、`test_hold_publish_race.py`、`test_estop_chain.py`、`test_global_relocalization_node.py` |

---

## 3. P0 阻塞项：安全链路与契约修复（本轮必做）

### `P0-1` 控制器未知急停 Fail-Closed（`aid_pure_pursuit_shim_controller`）
- **现状问题**：`command_policy.hpp` 默认 `estop_state_{0}`、`blocked()` 判 `> 0`、`forget()` 置 `0`，导致初始未收到或遗忘急停状态时放行控制指令，与 `test_estop_unknown.cpp` 及底盘 `CommandGate` 契约冲突（`conformance_checks.py` C3 全部失败）。
- **修改目标**：
  - `src/aid_pure_pursuit_shim_controller/include/aid_pure_pursuit_shim_controller/command_policy.hpp`：将 `estop_state_` 默认值改为 `-1`，`blocked(bool enabled)` 改为 `enabled && estop_state_.load() != 0`，`forget()` 改为 `estop_state_.store(-1)`。仅当收到显式 `event(0)` 时解除阻断。
  - `src/aid_pure_pursuit_shim_controller/test/command_policy_test.cpp`：对齐断言为初始状态与 `forget()` 后在 `enabled=true` 下均返回 `blocked(true)`、`!blocked(false)`。

### `P0-2` 统一上层急停与充电互锁话题 `/chassis_stop`（`TRANSIENT_LOCAL + RELIABLE`）
- **现状问题**：底盘已通过 `can_sensor_node` 聚合原始急停与充电互锁至 `/chassis_stop`（`TRANSIENT_LOCAL`），但上层仍订阅 `/e_stop`，且 `global_relocalization.py` 使用默认 `VOLATILE` QoS，错失锁存首帧与有线充电阻断。
- **修改目标**：
  - `src/aid_navigation2/param/nav2_params.yaml`：将 `FollowPath.estop_topic` 设为 `"/chassis_stop"`（保留 `estop_transient_local: true`；保持 C++ 默认 `"e_stop"` 兼容单测）。
  - `src/aid_cartographer/scripts/global_relocalization.py`：引入 `ReliabilityPolicy`，声明 `estop_topic` 参数（默认 `'/chassis_stop'`），订阅 `QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)`，确保收到 `-1`/`1` 立即阻断旋转并复位搜索。
  - `src/opennav_docking/opennav_docking/include/opennav_docking/docking_server.hpp` & `src/opennav_docking/opennav_docking/src/docking_server.cpp`：声明并读取 `estop_topic` 参数（在 `get_parameter("base_frame", ...)` 之后读取以保留契约切片），以 `transient_local().reliable()` QoS 订阅。
  - `src/robot_bringup/param/robot_docking_lidar.yaml` 设 `estop_topic: "/chassis_stop"`，并在 `robot_docking_with_lidar.launch.py` 与 `robot_docking_with_apriltag_real.launch.py` 为 `docking_server` 添加 `('/e_stop', '/chassis_stop')` 重映射。

### `P0-3` 关闭全机 6 路 `/cmd_vel` 绕门，建立统一仲裁 + 安全门拓扑
- **现状问题**：`velocity_smoother`、`docking_server`、`global_relocalization`、`person_path_planner`、`handle_fixing_operation`、`sensor_diagnostics_node` 6 个活跃节点直发 `/cmd_vel`，完全绕过 `collision_monitor`；`collision_monitor` 仅监管 `/cmd_vel_remote_ctrl`。
- **目标拓扑（单发布者独占 `/cmd_vel_safe`）**：
  - **常规模式**：`7 路运动源 -> cmd_vel_arbiter_node -> /cmd_vel_arbiter_out -> collision_monitor -> /cmd_vel_monitored -> cmd_vel_arbiter_node -> /cmd_vel_safe -> differential_drive_node`
  - **回充末段接触受控模式**：仅当 `dock` 赢得仲裁且收到新鲜 `/docking_terminal_mode == true`（`age <= 0.5 s` TTL）、命令有限且处于严格末段包络内（`|linear.x| <= 0.145 m/s`、`|angular.z| <= 0.36 rad/s`）、且 `/chassis_stop` 放行时，由 `cmd_vel_arbiter_node` 将限幅指令转发至 `/cmd_vel_safe`（同时向 `/cmd_vel_arbiter_out` 发零速使 `collision_monitor` 静默）。`forwdApproachDock` 等中近距阶段保持 `terminal_mode=false` 走 `collision_monitor`。
- **具体修改**：
  - 新增 `src/aid_robot_py/aid_robot_py/cmd_vel_arbiter.py`（在 `src/aid_robot_py/setup.py` 注册 `cmd_vel_arbiter_node`）：
    - 严格降序优先级：`remote_ctrl`（`/cmd_vel_remote_ctrl`）> `handle_op`（`/cmd_vel_handle`）> `diag`（`/cmd_vel_diag`）> `dock`（`/cmd_vel_dock`）> `reloc`（`/cmd_vel_reloc`）> `follow_pid`（`/cmd_vel_follow`）> `nav`（`/cmd_vel_nav_smoothed`），默认通道超时 `0.5 s`。
    - 对 `remote_ctrl` 保留限幅（`0.30 m/s`、`0.50 rad/s`）与加减速斜坡（`0.50 m/s²`、`1.00 rad/s²` @ `20 Hz`），同时不压低 Nav2 `0.50 m/s` 上限。
    - 实现 `NaN/Inf` 拦截、所有权切换当拍先发 `(0, 0)` 清零、进入 `IDLE` 后输出 `0.5 s` 零速保持再静默（配合底盘 `park_hold` 与断流保护），发布 `/cmd_vel_arbiter/active_source`。
  - `src/robot_bringup/param/collision_monitor_params.yaml`：输入改为 `/cmd_vel_arbiter_out`、输出改为 `/cmd_vel_monitored`；将 `SafetyZone`（`circle, r=0.23`）的 `time_before_collision` 设为 **`1.0`**，确保 `forwdApproachDock`（`0.38 m` 对准 `0.14 m/s`）与跟人 `1.0 m` 悬停不被误限速，同时维持 `1.0 s` 前瞻避障。
  - `src/robot_bringup/launch/collision_monitor.launch.py`：拉起 `cmd_vel_arbiter_node`。
  - `src/robot_bringup/launch/chassis_driver.launch.py`：为 `differential_drive_node` 重映射 `('cmd_vel', '/cmd_vel_safe')` 与 `('cmd_vel_remote_ctrl_safe', '/cmd_vel_remote_ctrl_safe_unused')`，彻底堵死旁路直注。
  - **6 路生产者重映射与让权联动**：
    1. `src/aid_navigation2/launch/navigation2.launch.py`（普通与组合节点两处）：`velocity_smoother` 的 `cmd_vel_smoothed -> /cmd_vel_nav_smoothed`。
    2. `robot_docking_with_lidar.launch.py` / `robot_docking_with_apriltag_real.launch.py`：`docking_server` 的 `cmd_vel -> /cmd_vel_dock`、`cmd_vel_remote_ctrl_safe -> /cmd_vel_remote_ctrl`；`docking_server.cpp` 订阅 `/cmd_vel_arbiter/active_source`，一旦被非 `dock`/`idle` 源抢占即触发 `hold_ownership_.remoteEvent(); yieldChargingHolding();` 撤销保压与 `park_hold` 重试。
    3. `src/aid_cartographer/scripts/global_relocalization.py`：`cmd_vel_topic` 默认改为 `'/cmd_vel_reloc'`。
    4. `src/aid_person_follow/launch/person_path_follower.launch.py` & `person_path_planner_node.py`：`cmd_vel_topic` 统一默认 `'/cmd_vel_follow'`。
    5. `src/hair_arm_control/launch/servo_control.launch.py`：`handle_fixing_operation` 重映射 `('/cmd_vel', '/cmd_vel_handle')`。
    6. `src/sensor_diagnostics/launch/sensor_diagnostics.launch.py`：`sensor_diagnostics_node` 重映射 `('cmd_vel', '/cmd_vel_diag')`。

### `P0-4` 底盘断流持续零速保持与 `motion_allowed()` 一致性
- **现状问题**：`differential_drive_node.cpp` 在命令沉默 `>= 2.0 s` 后停止发送 `set_velocity(0, 0)`；`remoteCmdVelCallback()` 检查 `estop_active()` 而非 `motion_allowed()`。
- **修改目标**：
  - `src/aid-ros-driver/src/zlac_diff_drive_controller/src/differential_drive_node.cpp`：
    - 在 `publishOdometry()` 断流兜底分支移除 `< 2.0` 上限，保留 `> 1.0` 且显式增加 `!park_hold_active_` 保护（不刷新 `last_set_speed_time_`），使速度模式下断流后持续周期下发 `(0, 0)`。
    - `remoteCmdVelCallback()` 改用 `if (!gate_->motion_allowed())`，确保电机手动 `release` 状态下同样拦截遥控速度。（注：`zlac8015d_sdk.cpp` 已实写 `0x2000` 离线保护寄存器，驱动器实机断线动作归入 P2 架空 HIL 验证。）

### `P0-5` 静态契约测试基线清零
- **修改目标**：修复 `tests/regression/conformance_checks.py`（将 `C2` 指向活跃的 `robot_docking_lidar.yaml`，配合 `P0-1` 清零 `C3` 3 项失败，达成 **`17/17 PASS`**），并对齐 `tests/shell/test_estop_chain.py` 对 `CommandGate` 重构与 `/chassis_stop` 参数化后的检查逻辑。

---

## 4. P1 模块硬化、配置与文档对齐（本轮实施）

### `P1-1` 自动回充鲁棒性与交接硬化
- **V 槽、包络线、次优竞争与回退参数（`lidar_dock_detector_core.hpp`、`dock_pose_detector.cpp`、`robot_docking_lidar.yaml`）**：
  - `FindBestPair()` 在 `mid_range <= v_groove_strict_max_range` 时，对 `vres.evaluated == false` 或 `!vres.valid` 均严格拒收（消除点数不足绕过 V 槽漏洞）。
  - `ClusterBeams()` 增加全周扫描 `±π` 首尾跨索引环合逻辑；新增共享最短弧间隙计算 `CollectGapIndices()` 供 `VerifyValley()` 与 `EvaluateVGroove()` 共用（空谷值索引直接返回 `false`）。
  - 新增 `pair_min_score_margin`（YAML 与热更新设为 `0.005`），对不相交竞争候选检查分差防止多桩/杂波歧义；同步清理 C++ 默认 fallback 常量（`115.0 / 100.0 / 0.158 / 95.0`）。
- **`30 s` 保压转 `park_hold` 确认交接与末段 TF 保护（`docking_server.hpp/.cpp`）**：
  - 引入单调递增 `park_hold_epoch_` 与非阻塞重试定时器 `park_hold_retry_timer_`（`200 ms` 间隔最多 3 次）：`30 s` 到时发布零速并带 `epoch` 异步请求 `park_hold`，新目标/脱桩/取消/抢占立即递增 `epoch` 并取消定时器；若 `park_hold` 失败打印 `RCLCPP_ERROR` 并依靠 `P0-4` 持续零速保持防溜车。
  - 在 `approachDock()`/`chargingHoldingLoop()`/`undockRobot()` 等末段接触阶段发布 `/docking_terminal_mode`；`approachDock()` 增加 TF 丢失 `> 1.0 s` 急停抛错保护。
- **帧数截断、`270 s / 360 s` 超时与 `last_docked_pose` 时效绑定（`auto_docking.cpp`、`global_relocalization.py`）**：
  - `auto_docking.cpp`：取消 `scan_eval_frames` 硬编码 `2` 帧上限（改为 `std::clamp(cfg.scan_eval_frames, 1, 9)`）；将 `evaluateDockWatchdog()` 硬编码 `270.0` 替换为参数 `dock_watchdog_timeout_sec`（默认 `375.0`，YAML 同步显式配置 `> total_docking_timeout: 360.0`）；在 `PersistedDockPose` 中持久化 `map_id` 与 epoch 时间戳 `ts`，校验 `map_id` 匹配且年龄不超过 `last_docked_pose_max_age_sec`（默认 `604800.0` 秒 / 7 天）。
  - `global_relocalization.py`：`load_last_docked_pose()` 增加 `last_docked_pose_max_age_sec`（默认 `604800.0`）校验，对带有效 `ts` 的过期先验予以拒绝（同时兼容无 `ts` 的旧测试夹具）。

### `P1-2` 动态跟人空闲门控、参数统一与离线单测补齐（`aid_person_follow`）
- `src/aid_person_follow/aid_person_follow/person_tracker_node.py`：
  - 在 `on_cloud()` 与 `on_scan()` 入口门控 `if not (self._enabled or self._preview): return`（保留 `preview=True` 调试可视化，彻底消除默认关闭时的空转解码与算力消耗）；启动 `enable=false` 时延迟初始化 `TransformListener` 与 `QNNPersonTracker`。
- `src/aid_person_follow/aid_person_follow/person_path_planner_node.py` & `launch/person_path_follower.launch.py`：
  - 延迟创建 `TransformListener`；关闭时 `tick()` 跳过 TF 并降频状态发布，`_rot_tick()` 在非启用且无零速冲刷时直接返回。
  - 双端统一参数默认值：`keep_last_goal_on_lost: false`（丢目标即停，不再盲追旧目标点）、`close_hysteresis: 0.15`、`cmd_vel_topic: "/cmd_vel_follow"`。
- `src/aid_person_follow/test/`：补齐纯标准库 `unittest` 离线测试套件（`test_geometry_utils.py`、`test_target_identity.py`、`test_simple_tracker.py`、`test_path_planner.py`、`test_tracker_idle_gating.py` 及 `README.md`）。

### `P1-3` 传感器监控错配、悬崖层 Fail-Safe 与空转深度节点门控
- `src/aid_sensor_monitor/config/config.yaml`：
  - 修正 3 项启动误报：`camera."0".topic` 改为 `/rear_camera/image_raw`（`switch: false`）、`node_list."0"`（`apriltag_node`）设 `switch: false`、`node_list."6"` 重命名为 `auto_docking_server`（`switch: true`）；将 `cliff."0".."3".switch` 设为 `false` 与 `can_sensor.yaml` 统一。（注：`can_sensor_node.cpp` 仍发布 `/cliff_*`，若需完全静默可在后续驱动调整中按 `cliff_*_valid` 门控。）
- `src/aid_costmap_plugin/src/cliff_layer.cpp`：
  - 将 `if (s.second != BoolSensor::TRIGGERED) continue;` 改为 `if (s.second == BoolSensor::NOT_TRIGGERED) continue;` 并对 `BoolSensor::UNKNOWN` 打节流告警，保证一旦未来重新启用 `CliffLayer`，未知态 fail-closed 写入致命代价而非放行。
- 停用 4 个空转深度辅助节点（`robot_timer.launch.py` & `collision_monitor.launch.py`）：
  - 在 `robot_timer.launch.py` 声明 `enable_depth_cameras`（默认 `'false'`），用 `IfCondition(enable_depth_cameras)` 门控 `rgbd_pose_calibration_node` 与 `dual_depth_calibrator_node`，并向 `collision_monitor.launch.py` 透传 `enable_depth_cameras` 门控 `cloud_filter_up_rgbd_node`、向 `person_tracker.launch.py` 透传 `start_cloud_merge` 门控 `cloud_merge_node`；同步修正 `robot_timer.launch.py` 中过时的 `apriltag (默认)` 注释。

### `P1-4` 原子地图保存事务半提交回滚（`map_save_transaction.hpp`）
- `src/robot_bringup/include/robot_bringup/map_save_transaction.hpp`：在 `Commit()` 中记录已成功 `::link()` 的路径列表 `linked_paths`；任一 `::link()` 失败时保存 `errno` 并逐一 `::unlink()` 已建硬链接再抛异常，全部成功后对 `directory_` 执行 `::fsync()` 落盘。

### `P1-5` 残留配置与文档矛盾清理
- `src/robot_bringup/param/cyclonedds.xml`：由 `wlan0` / `AllowMulticast=spdp` / `172.168.101.64` 统一收敛为 `lo` / `AllowMulticast=false` / `<Peer address="localhost" />`（保留 `<Internal><SocketReceiveBufferSize min="10MB"/></Internal>`），与实机及离线 `exports/` 交付包一致。
- `src/aid_navigation2/param/nav2_params.yaml`：删除尾部失效旧 `collision_monitor` 块（`L928–972`）、删除重复 `decay_time: 1.0`、将未入 `plugins` 的 `cliff_sensor_layer.enabled` 与两处 `voxel_layer.enabled` 设为 `false`，并同步更新 `docs/driver_config_manifest.tsv` 中 `nav2_params.yaml` 的 `sha256_16`。
- `src/laser_undistortion/params/undistortion.yaml`：移除 `lidar_motion_undistortion.cpp` 从未读取的死参数 `enable_ground_filter` 与 `ground_filter_max_z`。
- `src/aid_cartographer/docs/global_relocalization.md`：消除“默认地图话题”和“`stationary` 静止门控”两处自相矛盾，修正 `confirm_score = 0.45`、补充 Tier 2（`score >= 0.50, margin >= 0.10`）、`/chassis_stop`（`TRANSIENT_LOCAL + RELIABLE`）、`/cmd_vel_reloc` 仲裁路由及 `enable_stop_and_rotate=False`（`8c0dbc2`）现状。

---

## 5. P2 路线图：Temi 业务化能力借鉴与验收深化（本轮保留在计划中，不跨界实施）

在 P0 与 P1 全部闭环后，按以下 8 个工作包（WP）灰度推进 P2 演进：

| WP | 借鉴/深化方向 | 核心设计要点与前置条件 |
| :-: | :--- | :--- |
| **P2-1** | **常走道 / 绿道（Preferred Lanes）** | 在全局代价图或 `SmacPlanner2D` 中新增可配置软代价偏好层（仅降低绿道走廊 Traversal Cost，不把非绿道封死为不可行），保留绕障切换能力。 |
| **P2-2** | **单向虚拟墙与起终点小窗借道** | 在规划图边代价/有向插件层支持单向通行约束；借鉴 Temi 起终点距离边界较远时的 `±1.2 m` 临时小窗借道策略，并严格限定仅作用于起终点脱困而不放宽全局禁行区。 |
| **P2-3** | **地图限速区与坡道限速** | 扩展 `Keepout` / `SpeedFilter` 语义，支持区域最高线/角速度上限及坡道下坡限速封顶，经 `velocity_smoother` 与 `cmd_vel_arbiter` 联合限幅。 |
| **P2-4** | **时间预算分级恢复行为树** | 扩充 `aid_behavior_tree.xml` 为多级时间预算恢复（重规划 → 局部代价图温和松弛 → 保守短距退避 → 告警求助人工介入），**严守 `xy_goal_tolerance=0.10 m`、`yaw_goal_tolerance=0.18 rad` 真实到达语义**。 |
| **P2-5** | **连续定位健康分与重定位解耦** | 除现有 `2 Hz` `/global_relocalization/quality` 外，输出三态健康等级（`reliable / degraded / lost`）给调度/前端；解耦 `global_relocalization.py` 对 `map->base_footprint` TF 的硬依赖并收紧 `0.35 m` 复验容差；补齐 `localization_2d.launch.py` 去畸变 `/scan_undistortion` 评估。 |
| **P2-6** | **外部真心跳看门狗与进程自愈** | 在 `robot_status_manager` 实现真实心跳周期检查（兑现 `navigation2.launch.py` 注释声明）、`launch_manager` 增加崩溃退避自动拉起、将 `node_manage.cpp` 500 ms `ros2 node list` 轮询升级为话题/服务活性探测。 |
| **P2-7** | **双端空闲 LPM、安全与存储治理** | 引入 Temi 式双端空闲确认低功耗模式（LPM：空闲休眠雷达/电机并可唤醒）；加固两处 `rosbridge_websocket_launch.py`（默认绑定受控网段/TLS/Token 鉴权/topic-service glob 白名单）；推进 SQLite `schema_version` 与 `map_server`/`cartographer` 跨节点 `map_id` 互校；清理交付物 `.bak_*` 与历史 `onnx_pipeline` 冗余文件；明确产品手册中的纯激光+前向超声物理盲区（跌落、玻璃、低矮、悬空）。 |
| **P2-8** | **多场景 HIL 与 P99 时延基准** | 建立 4 层完整验收体系：① 架空 HIL（急停/充电/未知态注入停机时延、`2 s` 断流续发零速、`0x2000` 驱动器硬件离线实测）；② `0.50 m/s` 提速与 `pp_collision_margin=0.02` 的 A/B HIL 准入评测；③ 强反光条/多桩并列/玻璃/低矮/拥挤人群/长时热稳（CPU 与 `can0` 总线负载）专项；④ 输出控制与感知链 P99 时延基线。 |

---

## 6. 强制防坑红线（禁止照搬 Temi 的反模式）

任何 P0/P1/P2 改动严禁引入以下经逆向证实的高危反模式：
1. **禁止 `<0.5 m + 15 s` 假成功判到达**：必须坚持 `0.10 m / 0.18 rad` 真实收敛或显式失败上报，不得用超时伪造到达成功。
2. **禁止 `data == 100` 无符号下溢漏洞**：代价/占用值判断必须使用显式有符号范围或安全饱和算术，防止 `-1` 未知或边界值溢出为高可信度。
3. **禁止近桩 `< 1 m` 自动关闭悬崖保护**：近桩仅允许合法受控几何缩窄/盲区隔离，不得以距离简单粗暴屏蔽防跌落传感。
4. **禁止 `unknown` / 丢图 / 暂停态 Fail-Open**：急停未知（`-1`）、地图缺失、传感器超时或安全门暂停态一律 fail-closed 阻断运动输出。
5. **禁止单布尔悬崖忽略 `UNKNOWN`**：成本层与感知层必须区分 `NOT_TRIGGERED` 与 `UNKNOWN`，未知态不得当作安全空闲放行。
6. **禁止 `±π` 角度算术平均与线性索引拆簇**：角度平均与集群分割必须采用圆周矢量平均与 `±π` 模运算最短弧处理。
7. **禁止每搜索启百级裸线程、固定路径删图、7 m 抽稀与 146 通配开放端口**：保持单后台受控线程、`MapSaveTransaction` 原子事务与受控服务暴露面。

---

## 7. 验收与完成判据

1. **本地静态与离线回归（全部退出码 `0`）**：
   - `python3 tests/regression/conformance_checks.py`（`17/17 PASS`）
   - `bash tests/regression/run_tests.sh`（全部 C++17 策略/硬化单测 + `command_policy_test` + `test_dock_precheck_policy` + 契约检查通过）
   - `/usr/bin/python3 -m unittest discover -s tests -p 'test_global_*.py' -v`（`>= 34 PASS`）
   - `/usr/bin/python3 -m unittest discover -s src/aid_person_follow/test -v`（新增标准库 `unittest` 全数通过）
   - `/usr/bin/python3 tests/regression/test_cmd_vel_arbiter.py`（优先级抢占、遥控 `0.5/1.0` 斜坡、切换清零、`NaN` 拒绝、末段 TTL 与 `/chassis_stop` 门控通过）
   - `tests/shell/` 下 `test_estop_chain.py`、`test_syntorn_optional.py`、`test_broadcast_parity.py`、`test_resolve_priority.py`、`test_startup_env.sh`、`test_net_init_stub.sh` 通过，且所有修改的 `.yaml`/`.xml`/`.py`/`.launch.py` 语法校验通过。
2. **远端 ROS 2 Humble 实机环境验证（`.146`）**：
   - 检查 Tailscale 与 `aidlux@172.168.100.146` 连通性；若可达且安全则在隔离构建路径下对改动包执行 `colcon build` 与 `colcon test`；若不可达（如 Tailscale 未启动），记录确切原因并依据上述全套本地 C++17/Python/静态验证结果交付。
