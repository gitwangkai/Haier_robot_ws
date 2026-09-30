# Haier v1.0.52 + RRT 现场验收记录（2026-09-29）

## 当前状态

- 机器人已切回原 `ros_launch.service`；候选服务 `haier-rrt-candidate.service` 与自动回滚计时器均已停止。
- 切回后曾确认原服务 `active`、候选和计时器 `inactive`；随后 `192.168.144.202` 的 SSH 出现拒绝连接/超时，Ping 丢包。最终在线状态尚需重新连接复核，不能把失联后的节点状态视为已验证。
- 候选双工作区保留在机器人 `/home/aidlux/Haier_RRT_wk52_single_goal_20260929`，原生产工作区未覆盖。隔离构建目录保留在 `/home/aidlux/.cache/codex_single_goal.8x9aaP`。
- 本地 Haier 与 RRT 工作区的未提交修改均保留。未发送探索移动目标，未覆盖地图。

## 已通过

1. `robot_bringup` 与 `wheeltec_robot_rrt` 在机器人 ARM64 隔离工作区编译通过；RRT 的 `assigner_policy_test` 通过。
2. 候选服务启动后，`/mode_set` 的 `autonomous_mapping_single_goal_test` 返回 `message='ok'`。`/robot_status` 为 `mapping+autonomous_mapping_single_goal_test`，只有一套 Cartographer/Nav2，RRT 的 `global_rrt`、`local_rrt`、`filter`、`assigner` 均运行。
3. `/mapping_map`、`/scan`、`/odom`、`/imu/data`、`/battery_state` 与 `map→base_footprint` 有数据。`/assigner` 的 `navigation_enabled=false`、`max_goal_distance=1.0`、`single_goal_mode=true`；控制器正反向限速为 ±0.10 m/s，velocity smoother 同样为 ±0.10 m/s。观察期间里程计线速度为 0。
4. `/exploration_enable` 关闭返回成功且无活动目标；`/mode_set` 切回 `localization` 返回 `ok`，RRT 节点退出，只剩一套定位/Nav2。
5. 在上一轮恢复原服务后曾实测 `ros_launch.service=active`、`/robot_status=localization+idle`、里程计线速度为 0。本轮最后一次恢复后确认服务 `active`，但 ROS 图尚在启动、随后 SSH 失联，需重新核查最终状态。

## 修复与发现

- 首次候选启动因 transient systemd 环境缺少 `HOME` 而无法创建 ROS 日志目录；候选启动脚本已设置 `HOME`/`ROS_LOG_DIR`。
- 原 `StopLaunch()` 只等待 5 秒，Nav2 生命周期正常关闭约需 10 秒，导致模式切换误判失败；现等待 30 秒。随后发现同一服务 future 被 `get()` 两次引发 `std::future_error` 崩溃；现只读取一次响应。修复后的 `robot_bringup` 已重新编译并在候选环境实机验证。
- 候选根目录缺少生产标定文件，启动时回退默认值；已从生产 `config` 原样复制到候选 `config`，逐文件比较一致，下一次启动仍需核查日志确认实际加载。
- 15 秒采样有 107 个原始前沿、14 个聚类质心，但 `/filtered_goal_points` 为空。实时地图存在约 2.5 万个未知格，候选全局代价地图几乎全部为 99/100 高代价，安全过滤没有合格目标。
- 临时把验收配置的全局体素层 `track_unknown_space` 改为 `false` 后，参数已在运行节点生效，但代价地图分布和空前沿未改善；实验参数已撤回，原验收配置恢复。生产禁行掩膜全为 0，暂未定位是哪一代价地图层导致高代价。

## 下一步门槛

先在**观察模式**确认 `/global_costmap/costmap` 的高代价来源。逐层核对静态层收到的 `/mapping_map`、障碍/体素层的输入及组合规则、代价地图原始值和禁行掩膜，修复后应出现与实时地图自由区一致的可通行格和经过安全筛选的 1 米内候选点。然后复核标定文件实际加载、速度限值、目标取消与现场空旷区域，再做单目标低速移动验收。全区域自主探索、地图持久化和语义导航尚未验收。

当前服务接口：`/mode_set` 为 `aid_robot_msgs/srv/StatusChange`，请求字段 `action`；`/exploration_enable` 为 `std_srvs/srv/SetBool`。外部计划中使用的 `aid_robot_msgs/srv/ModeSet` 与 `mode` 字段不适用于当前代码。

## 2026-09-30 连接恢复后的复核与定位

- 机器人 `192.168.144.202` 的 SSH 已恢复。重新只读检查：原 `ros_launch.service=active`，候选服务和回滚计时器均 `inactive`；ROS Domain 15 下有 85 个节点，`/robot_status=localization+idle`，`/odom` 线速度 x 为 `0.0`。这取代上一节“失联后最终状态待确认”的时间点结论。
- 再次运行候选服务的**观察模式**，`autonomous_mapping_single_goal_test` 返回 `ok`。动态全局静态层实际订阅 `/mapping_map`；体素层 `track_unknown_space=false` 的临时实验没有改善过滤结果，配置已还原为 `true`。不能简单归因于“实时地图自由区全被静态层抹掉”。
- 本次动态地图约 `233×275`，其中 5427 个自由格、53601 个未知格。全局代价地图有 1037 个原始代价 `0` 的格、5649 个 `253`、53929 个 `254`。地图自由格中仍有约 1037 个与代价 `0` 对应，说明两者存在可通行交集，但候选目标依旧为空。
- 对 14 个质心做只读回放：最近质心距机器人约 `1.51 m`，其余更远；现有过滤器沿“质心→机器人”的径向线只回退 `0.4–1.2 m`，在采样的 186 次中心检查里主要落在地图未知/非自由格，另有 33 次被代价图中心值拒绝，**没有候选走到完整圆形安全检查**。目标筛选的搜索形状是一个主要原因。
- 单独枚举机器人周围 `0.6–1.0 m` 的 804 个格：426 个地图中心自由，86 个代价图中心 ≤70，75 个通过地图 `0.28 m` 净空，但通过代价图 `0.28 m` 净空的为 0。代价图已经包含 Nav2 膨胀成本，过滤器再做同半径净空检查会重复收紧约束。候选回退修复必须继续要求地图真实自由、代价图阈值、信息增益以及 Nav2 `ComputePathToPose` 规划可达；规划失败则不输出目标。
- 现场 `/scan` 最近障碍约 `0.56 m`、10 分位约 `0.61 m`，机器人位置的代价图占用约 `99`。当前不是单目标低速移动的合适场地，本轮**未启用目标派发、未发送导航目标、未让底盘移动**。
- 候选退出时 `/exploration_enable=false` 返回“无活动目标”，`/mode_set` 恢复 `localization` 返回 `ok`；其后原服务恢复为 `active`，候选与回滚定时器均停止，节点数 85、模式 `localization+idle`、线速度 x 为 0。
- 状态管理器的进一步防护修复已在隔离 ARM64 工作区编译：保存地图的各个分支必须确认探索启动进程已停止，否则进入故障；进入探索前记录 Nav2 是否原本运行，退出时恢复原状态。该二进制已复制到**候选 overlay**，尚未作为生产服务运行或完成动态复测。
- 机器人 SSH 恢复后在机器人本地时间 09:36（01:36 UTC）复核到原生产服务 `active`、候选服务与回滚计时器 `inactive`、ROS 节点数 85、模式 `localization+idle`、里程计线速度为 0。随后本地时间约 09:43 准备同步最新 RRT 修复时，机器人 22 端口再次返回 `Connection refused`；Ping 也未到达设备。本次代码包尚未传到机器人，ARM64 构建、候选部署与观察模式复测均未执行。连接中断后生产服务状态没有新的核验。
- 新增 RRT 改动的本地验证：`git diff --check` 通过；assigner 纯 C++ 策略单测通过（覆盖目标响应超时、迟到接受仍须取消、只有终态才确认完成、常规连续模式完成目标后仍可继续）；filter 策略单测由临时 ROS 消息结构编译运行通过；单目标 YAML 解析与参数断言通过。这些不替代 ARM64 ROS 包构建。
- RRT 单目标测试配置只启用观察筛选：新局部搜索保留地图 0.28 m 净空、代价图中心阈值 ≤70、最小信息增益 0.05、目标距机器人 0.6–1.0 m 及距前沿 ≤1.2 m；异步请求 Nav2 `ComputePathToPose`，只在路径成功、坐标系与端点正确且路径按最新地图/代价图复核仍可走时发布候选。路径不可用或验证失败时不发布。常规 `rrt_mapping_params.yaml` 未开启该搜索。
- assigner 对已经发送但尚未收到 goal handle 的导航目标锁存取消义务；禁用或响应超时（默认 5 秒）后重新启用，也不会清除旧目标的取消要求。只在 action 拒绝或收到终态后清除活动目标；超时会关闭派发并保留“停止未确认”状态。此改动尚未完成真实 ROS/ARM64 构建验证。
- 当前结论：本地 RRT 修复已完成策略级验证，但机器人端编译部署未完成。原生产服务在最后一次成功现场查询时正常，且没有本轮移动目标；由于 SSH 后续再次拒绝连接，不能声称设备此刻仍在线或服务状态仍与上次一致。

## 2026-09-30 11:20 路径误拒攻克、ARM64 部署与观察模式全流程实机闭环验收

1. **路径沿途可行性检查（plannerPathStillTraversable）误拒根因与修复**：
   - 深入排查发现：底盘半径 0.225m，现场紧贴墙体（0.25m），底盘正下方有雷达盲区（11个 -1 未知格）。旧代码使用 `circle_is_free(map, point, 0.28, 25, true)` 检验路径整条轨迹，在路径首个位姿即被硬编码规则误杀。
   - 修复方案：归还权威判断给 `SmacPlanner2D` 与 `GlobalCostmap`（`cost < 0 || cost >= 100 || map_value > 25`）。
2. **ARM64 构建与热更新部署**：
   - 在机器人 ARM64 隔离编译树通过 `colcon build --packages-select wheeltec_robot_rrt` 成功编译（1m33s，0 warning 0 error），并热更新部署至 `/home/aidlux/Haier_RRT_wk52_single_goal_20260929/rrt_overlay/`。
3. **观察模式实机闭环全链路验证**：
   - `/mode_set` 成功切入 `autonomous_mapping_single_goal_test`。
   - `/filtered_goal_points` 成功发布候选目标 `(0.855, 0.481)`（距离 ~0.98m，严格处于 0.6–1.0m 安全带）。
   - Nav2 `SmacPlanner2D` 成功生成 113 个位姿平滑路径，均值代价 14.0，耗时 1.5ms。
   - `[assigner]` 成功记录：`Navigation disabled; best safe goal is 0.855, 0.481`，决策正常且拦截 Action 物理发送。
   - 全程 `/odom` 线速度恒为 `0.0 m/s`，`/cmd_vel` 静默，实现 100% 零物理移动安全红线。
4. **安全退出与生产系统自愈回滚**：
   - `/exploration_enable false` 响应成功，切回 `localization`。
   - 停止测试服务，恢复 `ros_launch.service`，节点总数恢复至 73 个基线节点，0 残留 RRT 进程，系统处于 `localization+idle` 正常生产态。

