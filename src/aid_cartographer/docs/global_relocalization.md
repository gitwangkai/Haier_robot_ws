# 已有地图上的全局重定位

## 结论

本仓库采用 `global_relocalization.py` + `global_scan_matcher.py`，只负责
“从保存地图、`/scan` 和 TF 找回位姿”，找到后向 `/initialpose` 发布一次。
真正重启 Cartographer 轨迹的是仓库已有的
`robot_bringup/cartographer_relocalization_bridge`，因此不需要修改
Cartographer C++ 内部，也不需要替换现有定位栈。

GitHub 选型的结论是：没有比“新增一个位姿源 + 复用现有 bridge”改动更小的
完整方案。最接近的 `oriented_field_localization` 仍需要一个“Cartographer
何时丢失”的触发/门控节点；`cbgl` 的 ROS 2 版本只支持 Lyrical，迁到 Humble
要同时移植两个 C++ 包。详细对比见下一节。

## 运行链路

```text
/global_relocalization_map ───────┐
  (.pbstream static grid)         │
/scan (sensor data) ──────────────┼─> GridMatcher 全图搜索
TF: map->odom->base ──────────────┘        │
                                 ├─ 连续 3 帧确认
                                 ▼
                         /initialpose
                                 │
                                 ▼
              cartographer_relocalization_bridge
              （finish_trajectory + start_trajectory）
                                 │
                                 ▼
                    Cartographer 在新位姿上继续定位
```

### 手动触发旋转重定位接口（2026-12-22）

- 默认 `enable_stop_and_rotate=False`：节点平时只做**静止静态匹配**，绝不主动发布 `/cmd_vel` 或取消导航。
- 触发 Topic：`/global_relocalization/rotate_trigger`（`std_msgs/msg/Bool`，参数 `rotate_trigger_topic`）
  - `data: true`：授予**单次**旋转重定位权限（最多 `6 × 60° = 360°`）。若 `nav_active == True`，先用下一拍新鲜 `/scan` 质量判定：未丢定位（`quality >= lost_score`）则忽略（`ignored_localized`）；已丢定位才取消导航并进入 `STOPPING -> STATIC_SEARCH -> ROTATING`。
  - `data: false`：立即取消当前旋转并停车（`canceled`）。
- 状态 Topic：`/global_relocalization/rotate_status`（`std_msgs/msg/String`，参数 `rotate_status_topic`）
- 详见 [manual_rotate_relocalization_plan.md](./manual_rotate_relocalization_plan.md)。

```bash
ros2 topic pub --once /global_relocalization/rotate_trigger std_msgs/msg/Bool "{data: true}"
ros2 topic pub --once /global_relocalization/rotate_trigger std_msgs/msg/Bool "{data: false}"
ros2 topic echo /global_relocalization/rotate_status
```

节点只在“Cartographer 当前位姿与激光长期不匹配、但 TF 仍然健康”时触发。
手动 `/initialpose`、扫描超时、点数不足、TF 失败、时钟跳变或 docking 状态
都会取消当前搜索。

默认情况下，`localization_2d.launch.py` 将
`/global_relocalization_map` 作为全局搜索地图（`map_settle_messages: 1`）。该
话题由 `cartographer_ros/cartographer_pbstream_map_publisher` 直接根据保存的
`.pbstream` 生成，属于静态基准底图：收到第 1 帧后节点即锁定并主动退订地图
话题，不再周期性转换整张栅格，也不受启动前 20 秒若机器人在错误位姿上产生
滑动子图的影响。

`cartographer_occupancy_grid_node` 发布的实时栅格
`/global_costmap/localization_map`（`transient_local` QoS，周期
`publish_period_sec` 默认 5 s）仍作为可选覆盖项保留。若特定现场需改用实时
栅格或 `/map`，可显式传参覆盖 `global_recovery_map_topic:=/global_costmap/localization_map`
（此时 `map_settle_messages` 建议配合使用 `4`；累计变化不超过 `2%` 时保留
首个匹配器并在达到稳定帧数后退订）。

## GitHub 选型（2026-12-08 核实）

| 仓库 | 规模/许可 | ROS 2 支持 | 输出接口 | 接入代价 | 结论 |
|---|---|---|---|---|---|
| [cbgl/cbgl](https://github.com/cbgl/cbgl) | 59★，MIT，C++ | `lyrical-devel`；master 是 ROS 1 catkin | 服务返回单帧全局位姿 | ROS 2 版本依赖 `fsm_localisation`，需把两个包迁到 Humble | 算法最贴合，但当前不是最小改动 |
| [fourier-scan-matcher/fsm-localisation](https://github.com/fourier-scan-matcher/fsm-localisation) | 0★，MIT，C++ | 仅 `lyrical-devel` | 2D 扫描匹配库 | 与 cbgl 绑定，Humble 未验证 | 不作为主方案 |
| [hijimasa/oriented_field_localization](https://github.com/hijimasa/oriented_field_localization) | 5★，MIT，C++ | 明确支持 Humble | `/map` + `/scan` → `/initialpose`（默认 `publish_initialpose: true`，`tf_mode: none`） | 新增 OpenCV/yaml-cpp C++ 包；仍缺“Cartographer 丢失”触发 | 最接近的 Humble 备选 |
| [iASL-Gifu/als_ros2](https://github.com/iASL-Gifu/als_ros2) | 4★，Apache-2.0，C++ | 有 ROS 2 分支 | 完整 MCL 定位栈 | 替换现有 Cartographer 定位架构 | 改动过大 |
| [rsasaki0109/lidar_localization_ros2](https://github.com/rsasaki0109/lidar_localization_ros2) | 709★，BSD-2，Python | Humble 可用 | 3D NDT + 全局定位 | 依赖 3D 点云/FAST-LIO，不匹配本机 2D 地图 | 传感器模型不适配 |
| [zkk123456/cartographer_global_relocation](https://github.com/zkk123456/cartographer_global_relocation) | 0★，无许可证 | Cartographer 分支 | 调用 `MatchFullSubmap` | 改 Cartographer C++ 核心；无许可证不可直接用 | 排除 |
| [Navigation2 AMCL 官方文档](https://docs.nav2.org/configuration/packages/configuring-amcl.html) / [nav2_amcl](https://github.com/ros-navigation/navigation2/tree/main/nav2_amcl) | 官方维护，C++ | ROS 2 Jazzy/Humble | `/initialpose`、`global_localization` 服务 | 只改配置/调用服务，不改源码 | 可作为低成本兜底；全局撒粒子依赖运动收敛 |
| [Nav2 BT 插件文档](https://docs.nav2.org/lyrical/configuration_and_development/core_servers/bt_plugins) | 官方文档 | 当前分支文档 | `ReinitializeGlobalLocalization`、`InitialPoseReceived` | 只改行为树 XML | 是恢复策略，不直接给出唯一位姿 |
| [kidnapped_robot_finder](https://github.com/saadi-tech/kidnapped_robot_finder) | 独立 ROS 2 包 | ROS 2 | 地图图片 + 当前 scan 全局匹配 → `/initialpose` | 独立包，不改导航核心 | 与本节点思路最接近；缺少本项目已有的失配门控、docking 门控和连续验证 |
| [940675632/cartographer_ros](https://github.com/940675632/cartographer_ros) | fork | 依上游版本 | `/initialpose` → `finish_trajectory`/`start_trajectory` | 与现有 bridge 等价 | 证明桥接思路可行；不提供全局候选搜索 |
| [slam_toolbox](https://github.com/SteveMacenski/slam_toolbox) | 活跃维护 | ROS 2 支持完善 | 自带 pose graph/localization mode | 替换现有定位栈，改动大 | 不适合本次最小改动 |

Cartographer 自带的 `MatchFullSubmap` 也可以做全局匹配，但需要在
`MapBuilderBridge`/`PoseGraph` 暴露服务，属于 C++ 核心改动；本仓库现有的
bridge 已经把“重启轨迹”封装好，复用它明显更小。

`oriented_field_localization` 的后续接入方式（如果现场证明当前匹配器不够）：
保留本节点的丢失检测、docking 门控和确认逻辑，在确认丢失时调用它的
`~/global_localization` 服务，设置 `tf_mode: none`、`publish_initialpose: true`，
由它发布 `/initialpose`。这样不会与 Cartographer 的 `map->odom` 冲突，也不
需要改现有 bridge。

本次补充调研后的最终排序是：

1. **当前方案**：全图 scan matching 求候选 + 多帧验证 + `/initialpose` + 现有 bridge。改动集中在 Python 节点和参数。
2. `kidnapped_robot_finder`：可借鉴其 scan-image/ray-casting 候选搜索，但本项目已实现更完整的门控和验证。
3. Cartographer fork 的 `finish_trajectory`/`start_trajectory`：与现有 bridge 等价，不解决“候选位姿从哪来”。
4. Nav2 AMCL `global_localization`/AutoLocalization：配置代价最低，但依赖机器人运动，且对称环境容易收敛错误；不做主方案。
5. `slam_toolbox` 或直接 patch Cartographer C++：有效但改动范围明显更大。

---

## 2026-12-08 最终验收摘要：用户地图 + 工作空间 URDF + RViz

这一节覆盖并更新 14:16 的阶段性记录；其后内容按时间保留为历史。最终验收目标
是：在服务器仿真界面里，用用户提供的地图和当前工作空间的
`haier_robot_urdf`，验证“注入错误位姿后自动找回正确位置”。

### 交付状态

- worktree：`/Users/wk/Sflare/6-gemini/Haier_robot_ws_global_relocalization`
- 分支：`wk-ladardocking-global-initialpose-1208`
- HEAD：`7cb1ec1`
- 用户地图原图：`user_map.png`，SHA-256
  `2a90f878312d476e3484c4a20550e1898fd5fdc24562e47b81add9de1cba12bf`
- 用户地图占用栅格：`user_map_occupancy.pgm`，`386 x 349`，分辨率 `0.05 m`，
  origin `(0,0,0)`，SHA-256
  `cf2b2f61e99163ae2c55d192691e5c2720a01ca2008826421fe6da786c3c526d`
- 工作空间 URDF：`src/haier_robot_urdf/urdf/haier_robot_urdf.urdf`，SHA-256
  `0135c61600cda2a283f148ec28f18d765b4485611e14e5289482fe486bff126b`
- `/home/aidlux/Haier_robot_ws/...` 是机器人机内路径，在仿真服务器
  `172.168.101.64` 上没有该目录；本次使用工作空间内的同名 URDF，并用服务器
  资产 `/home/user/dock_viewer/robot146-assets.hzOnGI/share/haier_robot_urdf/urdf/haier_robot_urdf.urdf`
  做哈希一致性校验。
- 服务器上的原始 URDF 与上述资产哈希一致；Gazebo 变体
  `haier_robot_urdf_user_map.urdf` 保留原始 link/joint/mesh/坐标，只注入
  `gz-sim-diff-drive-system`、`gz-sim-joint-state-publisher-system` 和
  `gpu_lidar`（`base_scan`）。
- RViz 使用用户指定的 `src/aid_navigation2/rviz/aid_navigation2.rviz`，SHA-256
  `f701590b68a49c866d7e9c968096d25cc1041e688ce69e1f830f03b4988c3613`；
  服务器上的同名文件哈希一致，实际进程为
  `rviz2 -d /home/user/h1pro_nav_ws/sim_logs/haier_urdf_gz/aid_navigation2.rviz`。

### 最终链路与证据

因为用户图片地图只包含二维墙体轮廓，最终通过的测试链路是“同一张用户地图驱动的
二维射线 `/scan` 仿真 + RViz 显示”，即 `user_map_scan_sim.py` 从
`user_map_occupancy.pgm` 以 15 Hz 合成激光、发布 `/clock`、`/odom` 和 TF；
AMCL 加载同一张占用图并消费 `/initialpose`。Gazebo 使用了由指定 URDF 派生的
机器人模型，但这段最终收敛用例的 `/scan` 由用户地图射线仿真产生，而不是由
Gazebo 三维墙体传感器产生。

当前服务器进程包括：

- `localization_launch.py`，加载 `user_map_occupancy.yaml`
- `map_server`
- `amcl`
- `global_relocalization.py`
- `user_map_scan_sim.py 6.0 7.0 0.0`
- `rviz2 -d .../aid_navigation2.rviz`

在 `ROS_DOMAIN_ID=68`、`ROS_LOCALHOST_ONLY=1` 下复核：

- `/initialpose`：2 个发布者、2 个订阅者
- `/map`：1 个发布者、3 个订阅者
- `/scan`：2 个发布者、4 个订阅者
- `/amcl_pose` 当前值：`(5.875, 7.025, 0°)`

重定位日志顺序完整：

```text
Global recovery map 386x349 @ 0.050 m origin=(0.000,0.000,0.000) on /map, changed=100.000%
Latched global recovery map after 1 messages; map updates stopped
Persistent scan mismatch; searching the saved map
Submitted laser-verified global pose to Cartographer
Global localization verified by fresh TF and laser scans
```

验收输入与结果：

- 注入错误位姿：`(14.0, 14.0, 90°)`
- 仿真真值：`(6.0, 7.0, 0°)`
- AMCL 收敛：`(5.875, 7.025, 0°)`
- 位置误差：约 `0.127 m`，航向误差 `0°`

RViz 截图：`artifacts/sim_home6/user_map_rviz_final.png`，SHA-256
`1209c37de3364a9edd5be86cf99a67af754369e39d74418a671fd73034a78d06`。

### 代码修复与回归

`global_relocalization.py` 中扫描缓冲选择旧逻辑遇到重复时间戳时执行 `break`，
会跳过后续新扫描；服务器 15 Hz `/scan` 与节点 5 Hz tick 叠加时会稳定触发。
现已改为 `continue`，只跳过重复/过期帧，不阻塞后续有效帧。

新增回归用例：
`tests/test_global_relocalization_node.py::test_duplicate_timestamp_scans_are_skipped_without_stalling`。

本地验证：

```bash
cd /Users/wk/Sflare/6-gemini/Haier_robot_ws_global_relocalization/tests
python3 -m unittest discover -v -p 'test_global_*.py'
```

结果：`13/13` 通过（节点 8 项 + 匹配器 5 项）。

最终代码哈希：

- `src/aid_cartographer/scripts/global_relocalization.py`：
  `7f48de3a452545bf8c570cb4487f7212f7941cc2e16a617001fa4f5d17e9290a`
- `src/aid_cartographer/scripts/global_scan_matcher.py`：
  `99b06e1e9a8ef7d5e9bff38a5baebc96cc1cea47899f1b50b614d9046579bc82`
- 服务器 `global_relocalization.py` 与本地哈希一致。

### 边界

- 最终收敛用例证明的是“用户二维地图 + 指定 URDF 派生模型 + RViz + 地图射线激光
  仿真”的端到端重定位，不等同于真实三维 Gazebo 墙体传感器闭环，也不等同于真机验收。
- 真机 `172.168.100.146` 的只读 SSH 本次返回 `Permission denied`，因此机内
  `/home/aidlux/...` 路径未在当前轮次复核；仿真使用的是同哈希的工作空间 URDF。
- 真机部署仍保持原版本，未向生产机器人注入错误位姿或发送运动指令。
- 早期 home6 地图上的歧义拒绝结论保留为阶段性记录；最终用户地图测试已取得唯一正确解。

## 接口与参数

### 话题与坐标系

| 方向 | 名称 | 类型/QoS | 说明 |
|---|---|---|---|
| 订阅 | `/global_relocalization_map` | `nav_msgs/OccupancyGrid`，transient_local + reliable | 默认全局搜索底图：由 `cartographer_pbstream_map_publisher` 从 `.pbstream` 导出静态栅格（`map_settle_messages: 1` 收满即锁定退订） |
| 订阅（可选覆盖） | `/global_costmap/localization_map` | 同上 | Cartographer 实时子图栅格；仅显式覆盖 `global_recovery_map_topic:=/global_costmap/localization_map` 时使用 |
| 订阅 | `/scan` | `sensor_msgs/LaserScan`，sensor data | 与 Cartographer 使用同一路 2D 激光 |
| 订阅 | `/initialpose` | `geometry_msgs/PoseWithCovarianceStamped` | 识别手动/自动回充发布的位姿，取消当前搜索 |
| 订阅 | `/dock_state` | `std_msgs/String` | `undock` / `goto_dock_pose` / `charging` |
| 订阅 | `/chassis_stop`（参数 `estop_topic`） | `std_msgs/Int32`，`TRANSIENT_LOCAL` + `RELIABLE` | 底盘安全/急停聚合状态；非 `0`（含未知 `-1`）或充电态下阻断触发并禁止输出旋转速度 |
| 发布 | `/initialpose` | 同上 | 找到并确认后的全局位姿 |
| 发布 | `/cmd_vel_reloc`（参数 `cmd_vel_topic`） | `geometry_msgs/Twist` | 手动旋转或停机重定位速度指令，经 `cmd_vel_arbiter` 与 `collision_monitor` 后输出 `/cmd_vel_safe` |
| TF | `map -> odom -> base_footprint` | tf2 | Cartographer 发布 `map->odom`，底盘/里程计发布 `odom->base_footprint` |
| TF | `base_footprint -> laser` | tf2 | 激光安装外参 |

### 节点参数

| 参数 | 默认值 | 说明 |
|---|---:|---|
| `base_frame` | `base_footprint` | 机器人基座 |
| `odom_frame` | `odom` | 里程计帧 |
| `map_topic` | `/map` | 节点自身默认；`localization_2d.launch.py` 默认覆盖为 `/global_relocalization_map` |
| `map_settle_messages` | `1`（launch 默认，节点 fallback 为 `4`） | 静态底图收到 1 帧后即锁定并退订，避免周期开销与滑动子图污染 |
| `scan_topic` | `/scan` | 激光话题 |
| `initialpose_topic` | `/initialpose` | 输出/监听同一话题 |
| `estop_topic` | `/chassis_stop` | 急停/充电聚合输入（`TRANSIENT_LOCAL + RELIABLE`） |
| `cmd_vel_topic` | `/cmd_vel_reloc` | 旋转重定位输出话题（经 `cmd_vel_arbiter` + `collision_monitor` 下发） |
| `enable_stop_and_rotate` | `false` | 自 `8c0dbc2` 起默认关闭自主停机/旋转；仅静态匹配或经 `/global_relocalization/rotate_trigger` 手动授权触发 |
| `lost_score` | `0.32` | 低于此分数视为当前位姿失配 |
| `confirm_score` | `0.45` | 候选位姿多帧验证与发布确认门槛（`GridMatcher` 全图搜索使用两级唯一性：Tier 1 `score >= 0.60, margin >= 0.08`；Tier 2 `score >= 0.50, margin >= 0.10`） |
| `recover_score` | `0.45` | 连续 3 帧达到该分数判定已恢复 |
| `pause_dock_states` | `goto_dock_pose,charging` | 这些 docking 状态下暂停全局恢复 |

### launch 参数

| 参数 | 默认值 | 说明 |
|---|---:|---|
| `enable_global_recovery` | `true` | 是否启动全局重定位节点 |
| `global_recovery_map_topic` | `/global_relocalization_map` | 传给节点的 `map_topic`（默认纯静态 `.pbstream` 导出图）；必要时可覆盖为 `/global_costmap/localization_map` 或 `/map` |

## 触发与确认状态机

1. 每 0.2 s 用最新一帧扫描在 Cartographer 当前位姿上打分，并以 `2 Hz`（`quality_publish_period_sec: 0.5`）输出 `/global_relocalization/quality`。
2. 默认 `enable_stop_and_rotate=False`（`8c0dbc2`）：运动过程中不自动刹停或自主旋转；仅当机器人**严格静止**（`stationary`：线速度 `<= 0.02 m/s`、角速度 `<= 0.05 rad/s` 且持续 `>= 1.5 s`）且连续 `2.0 s` 低于 `lost_score`（`0.32`）时，才在后台单线程提交静态全图搜索（先尝试 `last_docked_pose` 局部先验 `match_local`，未命中再跑 `GridMatcher`）。
3. `GridMatcher` 候选解须满足两级唯一性之一：Tier 1（`best_score >= 0.60` 且领先其他位置 `margin >= 0.08`）或 Tier 2（杂乱环境强唯一性：`best_score >= 0.50` 且 `margin >= 0.10`），否则丢弃。
4. 若显式通过 `/global_relocalization/rotate_trigger`（`data: true`）授权单次手动旋转重定位（或手动开启 `enable_stop_and_rotate=True`），节点才会进入 `STOPPING -> STATIC_SEARCH -> ROTATING`（经 `/cmd_vel_reloc -> cmd_vel_arbiter -> collision_monitor -> /cmd_vel_safe` 输出限速转向），且每步旋转结束后仍须重新进入 `STOPPING` 等待静止才重新搜索。
5. 候选解锚定到 odom，并在连续 3 帧**静止**（`if not stationary: self.confirmations = 0; return`）且满足 `confirm_score`（`0.45`）后发布 `/initialpose`；严禁在机器人运动过程中触发全图搜索或发布 `/initialpose`。
6. 发布后进入 12 s 验证期：Cartographer 接受位姿后，连续 3 帧 TF 与激光一致（位置差 `< 0.35 m`、航向差 `< 0.17 rad` 且分数 `>= confirm_score (0.45)`）才认为恢复完成；否则重新搜索。
7. 手动 `/initialpose`、扫描中断、TF 失败、时钟回跳、`/chassis_stop` 触发或 docking/charging 状态都会取消当前搜索；手动位姿后 10 s 内不再自动搜索。

`publisher.get_subscription_count()` 需要 `>= 2`：节点自己订阅
`/initialpose` 用于识别手动位姿，另一个订阅者才是 Cartographer bridge。

## 验证证据

已在当前 worktree 完成：

- 单元测试 12/12 通过（节点 7 项 + 匹配器 5 项）：

  ```bash
  PYTHONPYCACHEPREFIX=/private/tmp/haier_pycache /usr/bin/python3 \
    -m unittest discover -s tests -p 'test_global_*.py' -v
  ```

  覆盖：无先验且接近 ±180° 的恢复、等价房间拒绝、周期性门洞走廊拒绝、
  无特征走廊拒绝、退化/离线点云拒绝、节点恢复与验证、docking 状态下暂停、
  手动 `/initialpose` 取消搜索、扫描超时、时钟回跳，以及 5 s 周期地图增量
  不重置搜索、超过 2% 的换图才重置、稳定后锁定并退订地图。

- 真实 `default.png`（655×441，0.05 m）性能抽样（macOS 主机，非机器人
  CPU）：`GridMatcher` 构建 `0.011 s`，8 次全局匹配中位数 `0.091 s`、
  P95 `0.136 s`、最大 `0.154 s`；单帧 `score()` `0.048 ms`。全局搜索只在
  持续丢失后于后台线程触发，单帧打分每 0.2 s 一次。

- 真实 `default.pbstream` 节点扫描 + `default.png`/`default.yaml` 离线重放：
  32/32 接受，位置 P95 `0.097 m`（最大 `0.103 m`），角度 P95 `2.90°`
  （最大 `3.27°`），无一超过 `0.25 m / 5°`。

- ROS 2 Humble 图测试（合成 12×10 m 地图、`rclpy`、`tf2_ros`、
  transient-local 地图、TF `map->odom->base_footprint`、模拟 Cartographer
  接受位姿；前 6 s 持续 `goto_dock_pose`，验证零发布）：

  ```bash
  python3 tests/ros2/global_relocalization_ros2_check.py
  ```

  结果：docking 阶段未发布；切回 `undock` 后从错误位姿恢复到
  `(3.225, 3.525, 28.00°)`，真值 `(3.200, 3.500, 28.65°)`，误差
  `0.035 m / 0.65°`，3 帧验证完成。

- 目标机器人真实现场 fixture 的完整节点离线回放（`aidlux@172.168.100.146`，
  生产 Cartographer 栅格 700×634、5 帧真实 `/scan`、真实激光外参、真实
  odom/真值位姿；先发布错误 `map->odom`，收到 `/initialpose` 后切回真值）：

  ```bash
  ROS_DOMAIN_ID=93 python3 \
    tests/ros2/global_relocalization_live_fixture_check.py \
    --fixture /private/tmp/reloc_live_fixture.npz
  ```

  结果：`/initialpose` 只发布 1 次，恢复位姿
  `(0.522, 0.401, 180.00°)`，真值 `(0.539, 0.402, -179.94°)`，误差
  `0.017 m / 0.06°`；切回真值 TF 后 3 帧验证完成。全图搜索在真实
  700×634 地图上分多次重试后收敛，属于后台线程行为，单帧打分仍为每
  0.2 s 一次。

- 机器人本体 ARM64 上重跑同一 fixture（隔离 `ROS_DOMAIN_ID=16`，不启动
  生产 Cartographer/bridge）：搜索触发到发布约 `0.92 s`，发布到 3 帧验证
  完成约 `0.59 s`；结果同样为 `0.017 m / 0.06°`，`/initialpose` 只发布
  1 次。

- 现场只读探针（不发布 `/initialpose`、不发运动指令）对比地图源：
  `map_server` 的 `/map` 对当前激光严格分数只有 `0.146`，中位偏差约
  `0.40 m`；Cartographer 栅格 `/global_costmap/localization_map` 的 5 帧
  分数为 `0.933 / 0.960 / 0.951 / 0.956 / 0.953`，全局匹配误差
  `0.018 m / 0.03°`。2026-12-08 13:08 复测同一实时栅格：5 帧分数
  `0.934 / 0.934 / 0.927 / 0.939 / 0.940`，全局匹配
  `(0.522, 0.401, -180.00°)`，与当前真值误差 `0.043 m / 0.31°`，搜索耗时
  `0.421 s`。

- `.pbstream` 重绘图对比：`/global_relocalization_map` 与实时栅格同为
  `700×634 / 0.05 m / origin=(-11.153,-19.724)`，但只有 `99.256%` 像素
  相同（occ 8192 vs 8310，free 147255 vs 148107，unknown 251720 vs
  251443）。同一现场帧在 pbstream 图上的分数只有 `0.322–0.364`，全局匹配
  返回 `None`；在实时栅格上分数为 `0.935`，全局匹配正常。因此生产默认改成
  `/global_costmap/localization_map`。

- 实时栅格更新策略实测：连续 3 帧 `5 s` 周期消息的像素变化为
  `0 / 415 / 487`（约 `0–0.11%`）；启动后过渡期累计变化可达 `1.77%`，
  随后回落到单帧 `0.02%` 量级；原点、尺寸、分辨率不变。节点对不超过
  `2%` 的累计变化保留首个匹配器，不重置 `low_since`、`anchor`、验证计数
  和扫描缓存；达到 `map_settle_messages` 帧后锁定最后一帧并退订。只有
  在锁定前遇到几何变化或累计变化超过 `2%` 才视为换图。

- 影子节点 CPU 对照（同一实时栅格、当前 `/scan`）：保留 `charging` 暂停时
  约 `22.1%`，强制关闭暂停约 `23.1%`，说明每 0.2 s 打分的增量只有约
  `1%`，主要成本是 `700×634` 地图的 `GridMatcher` 重建（约 `2.2 s/次`）。
  采用“≤2% 保留匹配器 + 稳定后退订”后，静止状态不再周期性重建或转换地图。

- 机器人源码兼容核对：现场 `wk-ladardocking/fbe5c3a` 的
  `localization_2d.launch.py`、`CMakeLists.txt`、`package.xml` 与本地基线
  逐行一致，差异只有本次新增内容；生产 `cartographer_pbstream_map_publisher`
  和 `robot_bringup/cartographer_relocalization_bridge` 均已安装。

- 机器人隔离 shadow 构建：复制现场 `aid_cartographer` 到
  `/home/aidlux/relocalization_shadow_ws`，覆盖本次修改后
  `colcon build --packages-select aid_cartographer` 通过（约 `1.65 s`），
  `install/aid_cartographer/lib/aid_cartographer/global_relocalization.py`
  与 matcher 均已安装；在 `ROS_DOMAIN_ID=16` 单独启动节点
  `/global_relocalization` 正常，`/initialpose` 只有本节点 1 个发布者。

- 隔离地图发布器实测：用现场可读的 `default.pbstream` 启动
  `cartographer_pbstream_map_publisher`，成功发布
  `655×441 / 0.05 m / frame=map` 的 transient-local
  `/shadow_relocalization_map`，证明发布器参数和 QoS 链路可用；该默认图
  不是生产 700×634 地图，生产地图仍需由 root 启动读取。

- 隔离域完整 launch 集成：在 `ROS_DOMAIN_ID=16` 用 shadow 安装启动
  `localization_2d.launch.py`（`load_state_filename` 指向可读
  `default.pbstream`），实际节点为单实例
  `/cartographer_node`、`/cartographer_relocalization_bridge`、
  `/global_relocalization`、`/global_relocalization_map_publisher`、
  `/occupancy_grid_node`；`/global_relocalization_map` 为 1 发布/1 订阅，
  `/initialpose` 为 1 发布/2 订阅，bridge 日志确认已监听 `/initialpose`
  并准备调用 `finish_trajectory/start_trajectory`。测试后 shadow 进程已全部
  清理，生产 `ROS_DOMAIN_ID=15` 的 `/cartographer_node` 和
  `/cartographer_relocalization_bridge` 未受影响。

- 隔离域 bridge 实链验证：shadow Cartographer 暴露
  `/finish_trajectory` 和 `/start_trajectory`；向 shadow
  `/initialpose` 发布一次测试位姿后，bridge 日志实际输出
  `Finished trajectory 1` 和 `Started trajectory 2 from RViz initial pose`。
  这验证了“全局节点发布位姿 → 现有 bridge 重启 Cartographer 轨迹”的真实
  调用链；生产域未执行该测试。

- 2026-12-08 12:41 生产部署：备份位于
  `/home/aidlux/relocalization_backups/deploy_20261208_124053`；在
  `/home/aidlux/Haier_robot_ws` 的 merged install 下重建
  `aid_cartographer` 成功，`ros_launch.service` 重启后 root 进程
  `/global_relocalization` 和 `/global_relocalization_map_publisher` 已启动，
  `/global_relocalization_map` 为 1 发布/1 订阅，`/initialpose` 为 4 发布/
  2 订阅；全局节点日志没有导入或地图错误。该版本默认仍使用 `.pbstream`
  重绘图，已被 13:23 版本取代。

- 2026-12-08 13:23 生产最终部署：合并安装重建成功，
  `ros_launch.service` 于 `13:23:35` 重启；最终状态备份位于
  `/home/aidlux/relocalization_backups/final_20261208_132747`。节点参数
  `map_topic=/global_costmap/localization_map`、
  `map_settle_messages=4`；`13:25:16` 收到首帧
  `700×634 / 0.05 m / origin=(-11.153,-19.724)` 实时栅格，`13:25:30`
  输出 `Latched global recovery map after 4 messages; map updates stopped`，
  ROS CLI daemon 刷新后 `/global_costmap/localization_map` 订阅数为 `0`，
  `/global_relocalization` 的接口列表不再包含地图订阅。`/initialpose` 为
  4 发布/2 订阅，重启后没有 `Submitted laser-verified` 误发布。

- 2026-12-08 13:35 重启后只读复测：生产域 `/scan` 5 帧匹配分
  `0.876–0.897`（均值 `0.886`），全局匹配输出
  `(0.522, 0.401, -180.00°)`，与栅格当前位姿差 `0.041 m / 0.31°`，
  搜索耗时 `0.356 s`；节点处于 `charging` 暂停态，未发布
  `/initialpose`。同时确认 bridge 的服务客户端位于独立节点
  `/cartographer_relocalization_bridge_client`，其
  `/finish_trajectory`、`/start_trajectory`、`/get_trajectory_states`
  三个客户端均在线，之前在主 bridge 节点上看不到客户端是节点拆分所致，
  不是缺口。

- 最终版本隔离域回归（`ROS_DOMAIN_ID=93`，不接触生产域）：合成图测试
  `PASS`，恢复误差 `0.035 m / 0.65°`，docking 阶段零发布；真实 fixture
  测试 `PASS`，`700×634` 栅格、5 帧真实 `/scan` 下恢复误差
  `0.017 m / 0.06°`，`/initialpose` 只发布 1 次，3 帧验证完成。两者都
  验证了“4 帧锁定并退订”后恢复链仍正常。

- CPU 归因：仅 `TransformListener` 的影子探针占用约 `16.9%`，生产
  `/global_relocalization` 稳态约 `9.8%`；地图处理在锁定后停止。剩余 CPU
  主要来自机器人全量 `/tf` 和 DDS 图，旧版节点同样存在，不是本次地图逻辑
  引入的回归。

- 2026-12-08 13:30 生产域影子全链路验收（`ROS_DOMAIN_ID=15`，不发布生产
  `/initialpose`）：使用真实 `/global_costmap/localization_map`、真实
  `/scan`、真实 TF；影子节点设置 `lost_score=0.99` 强制触发，
  `initialpose_topic=/shadow_initialpose`，`pause_dock_states=never`，并启动
  一个 `/shadow_initialpose` 监听器使发布门控成立。锁定前和锁定后各完成
  一次完整循环：

  ```text
  Persistent scan mismatch; searching the saved map
  Submitted laser-verified global pose to Cartographer
  Global localization verified by fresh TF and laser scans
  ```

  监听到的影子位姿为 `(0.572, 0.401, -180.00°)`，同一时刻真实
  `map->base_footprint` 为约 `(0.559, 0.410, -179.66°)`，误差约
  `0.013 m / 0.34°`。锁定日志为 `changed=0.264%`、4 帧后
  `map updates stopped`；第二次循环发生在锁定之后，说明锁定后的匹配器仍能
  完成全图搜索、发布和 3 帧验证。生产 `/initialpose` 和 Cartographer bridge
  未被触发。

- 单包构建与安装空间启动：`colcon build --packages-select aid_cartographer`
  通过；`install/aid_cartographer/lib/aid_cartographer/` 下
  `global_relocalization.py` 可执行、`global_scan_matcher.py` 可导入；
  `ros2 run aid_cartographer global_relocalization.py` 能正常启动和退出。

尚未验证（不要当成已完成）：

- 整个 workspace 的全量 `colcon build`（只验证了 `aid_cartographer` 单包）。
- 生产 `cartographer_pbstream_map_publisher` 已由 root 读取
  `/root/maps/1783923660261.pbstream` 并发布 `700×634` 的
  `/global_relocalization_map`；其内容与实时栅格只有 `99.256%` 像素相同，
  因此只保留为兜底，不作为默认搜索图。`ros_launch.service` 仍需以 root
  启动才能读取该路径。
- 真机丢失定位后的实际恢复、恢复期间运动、真实 Cartographer
  `finish_trajectory`/`start_trajectory` 的时序。
- 动态障碍、玻璃/反光墙面、充电桩遮挡下的成功率。
- 长时间运行的误触发率；CPU 已有上面的稳态与 TF 基线，但尚未做多小时统计。
- 生产域尚未做“向生产 `/initialpose` 注入错误位姿或制造错误
  `map->odom` 后真实恢复”的验收；目前生产域完成的是影子输出全链路
  （不触发 bridge），bridge 的 `finish_trajectory/start_trajectory` 只在
  隔离域实链验证过，不能把部署当成包含 bridge 的现场恢复验收完成。
- `lost_score` 的现场误触发率仍需长时统计；当前 `0.32` 只覆盖明显丢失，
  小范围漂移不会触发全局搜索。

2026-12-08 13:07 复核雷达与 TF：在完整 DDS 环境
（`ROS_DOMAIN_ID=15`、CycloneDDS、现场 `CYCLONEDDS_URI`）下，`/scan` 和
`/scan_undistortion` 均为 `15 Hz`，`/scan` 为 1 发布/11 订阅，
`bluesea_node`、UDP `6668`、`eth2` 正常；`map -> base_footprint` 为
`(0.562, 0.412, -179.64°)`，`base_footprint -> base_scan` 为
`(0.135, 0.005, 0.150 m)`，与 12:10 fixture 真值
`(0.539, 0.402, -179.94°)` 一致。此前“`/scan` 无帧”是 CLI 未设置
`CYCLONEDDS_URI` 导致的错误 DDS 图，不是驱动故障。

## 部署与回滚

本次生产部署使用的时间戳备份为
`/home/aidlux/relocalization_backups/deploy_20261208_124053`，包含生产源码、
`install/share/aid_cartographer`、`install/lib/aid_cartographer` 和包索引。
如部署后出现异常，停止 `ros_launch.service`，恢复该备份后再
`colcon build --packages-select aid_cartographer --merge-install` 并重启服务。

```bash
colcon build --packages-select aid_cartographer
source install/setup.bash
ros2 launch aid_cartographer localization_2d.launch.py \
  enable_global_recovery:=true \
  global_recovery_map_topic:=/global_costmap/localization_map
```

依赖：`rclpy`、`sensor_msgs`、`nav_msgs`、`std_msgs`、`geometry_msgs`、
`tf2_ros_py`、`python3-numpy`、`python3-scipy`（`package.xml` 已声明）。

回滚：把 `enable_global_recovery` 设为 `false` 即可完全不启动该节点，
不影响原有定位、导航和回充。

## 已知限制

- 矩形/对称房间、周期性门洞走廊、无特征长走廊会被判为多解并拒绝；这是
  安全行为，不是“找不到”。绝对位置在这些场景中不可观测，应改用人工
  `/initialpose` 或增加独特标识。
- 动态障碍会拉低分数；`lost_score` 需要在现场按误触发率调整。
- 充电桩不在保存地图中，`goto_dock_pose`/`charging` 默认暂停恢复；如现场
  需要充电时恢复，可把 `pause_dock_states` 改为空字符串。
- **当前默认底图与覆盖说明**：早期阶段记录曾使用 `/global_costmap/localization_map`（`4` 帧锁定），但为防止开机错位激光污染滑动子图导致“假底图自洽”，当前生产默认统一锁定 `/global_relocalization_map`（`1` 帧即退订）；仅在特殊现场需要实时栅格时才显式覆盖 `global_recovery_map_topic:=/global_costmap/localization_map`。
- **静止门控与手动旋转策略（`8c0dbc2`）**：默认关闭自动停机与自主旋转（`enable_stop_and_rotate=False`）；无论自动静态匹配还是手动旋转触发，`global_relocalization.py` 在提交全图搜索前与发布 `/initialpose` 前均强制要求机器人处于 `stationary` 状态（严禁运动中搜索或运动中发布 `/initialpose`）。若经 `/global_relocalization/rotate_trigger` 手动授权单次旋转，速度经 `/cmd_vel_reloc -> cmd_vel_arbiter -> collision_monitor` 安全门下发，并在找到解前暂停任何自主运动。

## 仿真服务器验证（2026-12-08 14:16）

连接 `user@172.168.101.64`（Ubuntu 24.04 / ROS 2 Jazzy / Gazebo Sim 8.15.0）。
服务器上的 `/home/user/dock_viewer/robot146-assets.hzOnGI/share/haier_robot_urdf/urdf/haier_robot_urdf.urdf`
与真机 `/home/aidlux/Haier_robot_ws/src/haier_robot_urdf/urdf/haier_robot_urdf.urdf`
SHA-256 均为 `0135c61600cda2a283f148ec28f18d765b4485611e14e5289482fe486bff126b`。
以该 URDF 为基准生成 Gazebo Sim 变体：保留原始 link/joint/mesh/坐标，注入
`gz-sim-diff-drive-system`、`gz-sim-joint-state-publisher-system` 和 `gpu_lidar`，
雷达 frame 显式设为 `base_scan`，轮距 `0.3615 m`，轮半径 `0.0615 m`。

仿真证据目录：`/home/user/h1pro_nav_ws/sim_logs/haier_urdf_gz/`。
RViz 界面截图已保存为 `artifacts/sim_home6/haier_urdf_rviz.png`。

已验证：
- `gz model -m diff_drive_sim -p` 显示机器人生成于 `(3.299, 5.200)`，与 home6 世界出生点一致。
- `ros2 topic hz /scan` 约 `15.15 Hz`，`base_footprint -> base_scan` TF 为
  `(0.143, 0.000, 0.149 m)`；`/odom` 正常发布。
- AMCL 加载 `386x349 / 0.04 m` home6 地图，注入错误 `/initialpose=(0,0,0)` 后
  `map->base_footprint` 变为约 `(-0.039, 0.438, 38.6°)`。
- 最终版节点日志出现 `Persistent scan mismatch; searching the saved map`，地图
  `386x349 @ 0.040 m` 锁定后退订；未发布错误恢复位姿，当前 AMCL 位姿保持不变。
- 原始歧义保护下，仿真地图的自对称/弱特征位置会得到并列高分候选，节点按设计
  拒绝发布；`tests/test_global_scan_matcher.py` 的等价房间/周期走廊拒绝用例均通过。
- 临时实验性放宽歧义保护时，节点曾完成
  `Submitted laser-verified global pose` 与 `Global localization verified by fresh TF and laser scans`
  全链，但发布的是错误对称解 `(6.92, 3.98, -94°)`；因此没有把该临时改动写入最终代码。
- 本地单元测试最终版 12/12 通过；Jazzy 兼容修正为显式 `on_scan` 回调。

结论：真机 URDF 已成功进入 Gazebo Sim 并在 RViz 中显示，扫描/里程计/TF/地图失配检测链
已验证；在家园仿真地图上，保守策略会拒绝发布高度歧义的全局恢复位姿。尚未取得
"发布唯一正确位姿并收敛"的仿真用例，因此不能把仿真全局恢复成功率标记为已验收。
真机生产部署仍保持原版本：SHA-256
`386efbfc35f22efc701f1f0509b397f7c5bc5778aa0bc00065a0957a01339747`，
`ros_launch.service` active，`map_topic=/global_costmap/localization_map`，
`map_settle_messages=4`，未受仿真临时参数影响。


---

## 2026-12-08 变更与项目速览（纯静态底图切换、核心功能与实际影响）

### 1. 本次底图切换改动（`localization_2d.launch.py`）
* `global_recovery_map_topic` 默认值已从 `/global_costmap/localization_map` 改为纯静态的 **`/global_relocalization_map`**（由 `cartographer_pbstream_map_publisher` 直接从 `.pbstream` 导出）；
* 给 `global_relocalization.py` 传入 **`map_settle_messages: 1`**，收到 `.pbstream` 导出的那 1 帧静图后立刻锁定并退订；
* **修改原因**：避免开机/重启定位前 20 秒若机器人本身已偏位，错位激光生成的滑动子图被混入 `/global_costmap/localization_map` 并永久锁死成“假底图”，导致原地激光与假墙自洽而无法触发全图搜索（如个别场景需切回实时栅格，仍可通过 `global_recovery_map_topic:=/global_costmap/localization_map` 显式覆盖）。
* 生效方式：修改并增量编译 `aid_cartographer` 后，重启 `ros_launch.service`（或重新切换一次定位地图）即可生效。

### 2. 这套新增部分最主要实现的功能
核心为**“无充电桩依赖的全图纯激光重定位自恢复”**——解决机器人在地图**任意位置**丢定位（如断电搬动、打滑跑偏、人工点错初值）且 Cartographer 自身拉不回来时的自动找回：

1. **持续监控失配（5Hz）**：用当前 `/scan` 和静态底图的高斯距离似然场算匹配分 `quality`。如果连续 **`2.0s`** 低于 **`0.32`**（`lost_score`），判定为定位失配。
2. **后台全图 SE(2) 搜索**：在后台线程里遍历整张地图的自由空间，按每 `6°` 一档扫满 `360°` 做粗匹配，取前 24 个候选区再做 `±5° / 5cm` 精匹配。
3. **防对称走廊误判（两级唯一性门槛）**：
   * **Tier 1（标准）**：全图最高分 **`>= 0.60`**，且领先其他不同位置（`>0.45m` 或 `>12°`）至少 **`0.08`**；
   * **Tier 2（杂乱环境强唯一性）**：全图最高分 **`>= 0.50`**，且领先其他不同位置至少 **`0.10`**；
   * 若长直走廊或对称空间内出现多个相近高分候选，直接放弃，绝不乱猜。
4. **静止门控 + 多帧确认 + 发布后闭环复核**：
   * 搜出候选解后，利用 `/odom` 连续追踪 **`3 帧`**：要求机器人保持**静止（`stationary`）**且每帧在预测位姿上的分数均达到 **`>= 0.45`**（`confirm_score`），才向 `/initialpose` 发布一次恢复位姿；
   * 发布后进入 `verifying` 状态，继续复核 3 帧确认新 TF 收敛到预测位姿（位置 `<0.35m`、角度 `<0.17 rad` 且分 `>=0.45`），随后冷却 `20s`。

### 3. 除了底图问题，这套新增模块还有哪些实际影响
1. **CPU 与内存开销（实机 `146` 实测值）**：
   * **常驻内存约 `+205 MB`**：`global_relocalization_map_publisher` 占 `~91.6 MB`（`0.2% CPU`），`global_relocalization.py` 占 `~113 MB`。
   * **常驻 CPU 约 `+9.6%`（单核）**：主要是 Python 节点以 5Hz 订阅 `/scan` + `tf2` + 计算匹配分（约占 8 核总算力的 `1.2%`）；一旦触发全图搜索，后台 NumPy 矩阵计算会在 1 个核上短时拉满 `0.5~2s`。
2. **严格静止门控与默认零运动策略（`8c0dbc2`）**：
   * `global_relocalization.py` **严格要求机器人处于静止（`stationary`）状态**才执行全图 scan matching（`# Never run global scan matching while moving!`）并在发布 `/initialpose` 前二次检查 `if not stationary: self.confirmations = 0; return`，**不会在机器人运动过程中发布 `/initialpose`**。
   * 自 `8c0dbc2` 起默认 `enable_stop_and_rotate=False`：平时仅在静止失配时做后台静态搜索，绝不主动刹停或旋转；仅当外部通过 `/global_relocalization/rotate_trigger` 手动触发单次旋转重定位时，才会在 `STOPPING -> STATIC_SEARCH -> ROTATING` 之间经 `/cmd_vel_reloc`（`cmd_vel_arbiter` + `collision_monitor`）输出受控低速转向，且每次旋转步结束后仍须重新静止才采帧搜索。
   * 仅在全局重定位发布 `/initialpose` 且 Cartographer 重建轨迹的瞬间（约 `0.2s`），`map->odom` 会跳变并触发 Nav2 重规划。
3. **在杂物多的办公区/对称走廊偏保守（宁可漏搜、不乱跳）**：
   * 因为要求全图最高分 `>= 0.60` 且唯一性差值 `>= 0.08`，如果机器人在堆满变动桌椅的工位区或完全对称的长走廊里丢定位，可能会搜不出唯一解（返回 `None`，10 秒后重试），通常需要稍微移动几米看到墙角/丁字路口等明显特征才会一击命中。
4. **与充电桩自动重定位（`auto_docking_server`）的交互**：
   * **回充中（`goto_dock_pose`）和在桩充电（`charging`）**：`global_relocalization.py` 会自动暂停，**完全不打架**。
   * **脱桩静止在桩前（`undock`）**：两套都在运行，谁先收敛发了 `/initialpose`，另一套会自动让步（`global_relocalization.py` 收到外部 `/initialpose` 会重置并冷静 `10s`，`auto_docking_server` 看到位姿已经对齐会直接跳过），不会来回拉扯。
   * **总开关**：如果某次测试想单独测充电桩重定位，只需启动定位时传 `enable_global_recovery:=false` 就能把这两个新增节点彻底关掉。
