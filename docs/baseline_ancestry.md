# 远端 `8baf7716` 与本地基线 `491fdd7` 的真实关系

复核触发：Codex 指出 G2 rework_v3 用"本地基线 491fdd7 落后于远端 8baf7716"一句话带过，
属于**仅凭 SHA 不同就判落后**。本轮按祖先关系、merge-base、双向提交与文件差异逐项实测。

结论先行：**上一轮的判断是反的。`8baf7716` 是 `491fdd7` 的祖先，本地基线领先 20 个提交，
远端 0 个提交领先。** 但同一批证据又暴露一个更麻烦的事实（§4）：本地 `origin/` 跟踪引用与
服务端当前状态不一致，这个矛盾本轮无法闭环。

## 1. 两个对象

| 项 | `8baf7716`（Codeup 分支当前 tip） | `491fdd7`（本地基线 = 候选基线） |
|---|---|---|
| 完整 SHA | `8baf771698806072e4781c1d11319855d66c51a9` | `491fdd7a101c72ebd34e811c6386bd8c0989525a` |
| 提交时间 | 2026-10-22 13:35:11 +0800 | 2026-10-26 16:11:55 +0800 |
| 作者 | chendongfang | wangkai |
| 标题 | feat(docking): add single-strip reflector fallback, tune intensity threshold, and fix pre-dock staging deadlock | fix(control): 消除就位甩头与调头过冲——Shim增加转向迟滞环、调头末端软减速 |
| 本地对象 | 存在（`git cat-file -e` 通过） | 存在 |
| 本地引用 | 无（不在任何 ref 上） | `refs/heads/wk-lidardocking-52branch`、`refs/remotes/origin/wk-lidardocking-52branch`、`refs/remotes/origin/HEAD` |

## 2. 祖先关系（本地对象直接计算，未联网）

```
$ git merge-base 491fdd7 8baf7716
8baf771698806072e4781c1d11319855d66c51a9        <- 就是 8baf7716 本身

$ git merge-base --is-ancestor 491fdd7 8baf7716 ; echo $?   -> 1   (491fdd7 不是 8baf7716 的祖先)
$ git merge-base --is-ancestor 8baf7716 491fdd7 ; echo $?   -> 0   (8baf7716 是 491fdd7 的祖先)

$ git rev-list --left-right --count 491fdd7...8baf7716
20      0
        ^左=491fdd7 独有 20 个提交    ^右=8baf7716 独有 0 个提交
```

merge-base 等于 `8baf7716` 本身，右计数为 0，两件事同时成立只有一种解释：
**远端分支的全部历史都在本地基线里，本地基线额外多 20 个提交。**

## 3. 为什么本地会有远端的内容：`4906685` 是一次显式合并

```
$ git log -1 --format='%H%nparents: %P%n%s' 4906685
490668549efb86d123223517fe46a65831f930cd
parents: f4ba4c895208b27ec2192e2d042b1b5bbf48e2da 8baf771698806072e4781c1d11319855d66c51a9
merge: align Codeup remote wk-lidardocking-52branch (8baf771) with local branch
```

第二个父提交就是 Codeup 分支 tip。所以"远端有本地没有的东西"这一假设，在这一步就已经被否掉了：
远端内容是被显式合并进来的，不是悬在外面。

从 `8baf7716` 到 `491fdd7` 的 20 个提交（新→旧）：

```
491fdd7 fix(control): 消除就位甩头与调头过冲——Shim增加转向迟滞环、调头末端软减速
4503619 fix(docking): resolve P0-P2 perception, control flow, and holding conflict issues   (tag baseline-eval-20261026)
4906685 merge: align Codeup remote wk-lidardocking-52branch (8baf771) with local branch
f4ba4c8 feat(docking): relax open space max_intercept to 40 deg and accelerate cruise speed
09a5109 fix(docking): relax max_intercept in open space and eliminate terminal deadzone deadlock
49c355a feat(docking): tighten pre-dock check thresholds to 10.0 deg and 10cm lateral offset
32e8ca6 fix: use dock_approach_timeout_ in forward alignment timeout log
4d37f93 feat(docking): prioritize nav to staging pose on first large deviation, fallback to backoff on subsequent attempts
8cc9025 fix(docking): eliminate wobbling by bypassing near-dock Nav2 inflation trapping, adding angular damping, and bounding intercept angle
ed21205 fix(docking): reset timeout timer on auto-backup, add lateral corridor check in pre-dock, and optimize crawl velocity
9abc7cc feat(docking): add configurable active contact holding force on dock to prevent wheel release and forward spring-off
132050b fix(docking): fix forward align angle deadlock, add 15-deg center angle auto-backup and configurable reverse speeds
c1b82d1 feat(docking): add pre-dock rotation to face dock and 15-deg threshold adaptive staging bypass
f5b0732 perf(docking): eliminate set_dock_pose latency using MultiThreadedExecutor and single-TF batch transform
bf496aa feat(docking): implement intelligent dual-mode dock pose calibration (on-dock charging & LiDAR detection) and remove legacy 0.5m forward hack
77f6351 fix(docking): adjust staging_x_offset to -0.42m to avoid obstacle collision in costmap
f0ed6a8 fix(docking): enforce heading alignment check before skipping staging pose and optimize staging_x_offset to 0.65m
201e85b fix(docking): disable checkLowBatteryAbort to allow low-battery robots to dock and charge
a8e4d5e fix(docking): make undock purely straight forward 0.2m without rotation and prevent inflation trapping
2ac40e7 feat(docking): add single-strip reflector fallback, tune intensity threshold, and fix pre-dock staging deadlock
```

注意第一条（`2ac40e7`）与远端 tip `8baf7716` **标题完全相同**：远端那次改动在本地是重新提交了一份
（SHA 不同），随后又用 `4906685` 把远端那条线合进来。这是"本地重写 + 合并远端"的常见形态，
不是本地缺少远端内容。

## 4. 双向文件差异

`8baf7716 → 491fdd7`（正向，14 个文件，+869 / −303）：

| 状态 | 文件 |
|---|---|
| A | `S01_Docking_Evaluation_40runs.xlsx`（32,099 B，二进制） |
| M | `src/aid_navigation2/param/nav2_params.yaml` |
| M | `src/aid_navigation2/param/nav2_params_single_goal_test.yaml` |
| M | `src/aid_navigation2/param/nav2_params_single_goal_test_candidate.yaml` |
| M | `src/aid_pure_pursuit_shim_controller/include/.../pure_pursuit_shim_controller.hpp` |
| M | `src/aid_pure_pursuit_shim_controller/src/pure_pursuit_shim_controller.cpp` |
| M | `src/opennav_docking/opennav_docking/include/opennav_docking/docking_server.hpp` |
| M | `src/opennav_docking/opennav_docking/src/docking_server.cpp`（+726/−… 最大一块） |
| M | `src/opennav_docking/opennav_docking/src/simple_charging_dock.cpp` |
| M | `src/robot_bringup/include/robot_bringup/lidar_dock_detector_core.hpp` |
| M | `src/robot_bringup/param/robot_docking.yaml`（66 行） |
| M | `src/robot_bringup/src/auto_docking.cpp`（287 行） |
| M | `src/robot_bringup/src/dock_pose_detector.cpp` |
| M | `src/robot_bringup/tests/lidar_dock_detector_test.cpp` |

反向 `491fdd7 → 8baf7716` 的差异是上表的镜像（同样的 14 个文件，+303 / −869），
即"把本地 20 个提交撤掉"，没有任何远端独有的文件。**远端没有本地缺失的内容。**

顺带说明一件历史悬案：`S01_Docking_Evaluation_40runs.xlsx` 是这 20 个本地提交带进来的新文件，
G1 逐文件双向差异表里那个 `97deb…` vs `91c55…` 的 xlsx 哈希不一致，涉及的就是这个**只存在于本地
谱系、服务端没有对应对象**的文件。本轮不重开该悬案，只记录二者的关联。

## 5. 服务端视角（OpenAPI 只读，未开 git 通道）

| 查询 | 结果 |
|---|---|
| `GET /branches/wk-lidardocking-52branch` | HTTP 200，`tip = 8baf7716…`，2026-10-22T13:35:11+08:00，chendongfang |
| `GET /commits/8baf7716…` | HTTP 200，标题 "feat(docking): add single-strip reflector fallback" |
| `GET /commits/491fdd7…` | **HTTP 404** `revision not found` |
| `GET /commits/4503619` | HTTP 404 |
| `GET /commits/2ac40e7` | HTTP 404 |

解读边界：404 只证明**服务端无法把该 SHA 解析成一个 revision**（该接口按 revision 解析，
不落在任何分支/tag 可达路径上的提交通常就取不到）。它**不能**证明对象在服务端物理不存在。
要区分"从未推送"与"推送过又被回退"，需要 ref 无关的对象查询或 git 通道——本轮未开（见 §6）。

## 6. 遗留矛盾 A-1：本地跟踪引用与服务端不一致

- 本地 `refs/remotes/origin/wk-lidardocking-52branch` = `491fdd7`；
- 服务端同名分支 tip = `8baf7716`；
- 服务端取不到 `491fdd7`。

`refs/remotes/*` 只会被 fetch/push 更新，所以它取值为 `491fdd7` 这件事本身需要一个解释。两种可能：

| 假设 | 支持 | 反对 |
|---|---|---|
| (a) 曾推送成功，之后服务端分支被回退（force-push / 删除重建 / 保护分支回滚） | 跟踪引用取值只能来自与该远端的交互 | 无服务端事件日志可查，OpenAPI 无 reflog |
| (b) 跟踪引用来自另一份克隆/镜像的复制，当前 origin 从未收到这些提交 | 服务端 404 与分支 tip 停在 10-22 都自洽 | 无法解释为何恰好是 491fdd7 这个值 |

**本轮不判定、不"修正"该引用**（改它就是改动证据）。列为待裁决 A-1，需要 Codex 决定：
是否授权一次 ref 无关的服务端对象查询，或接受"基线仅存在于本地"这一事实继续。

## 7. 对发布动作的直接影响

1. **推送 491fdd7 到该分支是 fast-forward**（服务端 tip 是它的祖先），不需要 force push。
   这一点比"落后"的旧说法更有利，但**前提是先确认 A-1 不是一次回退**——若服务端是被人为回退的，
   直接推回可能覆盖别人有意撤回的决定。
2. **"基线已发布"的假设是错的**：`491fdd7` 只在本地。任何依赖"远端已有基线"的推演都要重做。
3. 候选分支 `integration/haier-unified-20261027` 在服务端不存在（与零推送自洽）。

## 8. 待裁决表（远端差异相关）

| 编号 | 事项 | 现状 | 需要谁定 |
|---|---|---|---|
| R-1 | A-1 的成因：推送后被回退，还是跟踪引用来自别处 | 无法用现有只读面判定 | Codex：是否授权 ref 无关查询 |
| R-2 | 是否把 491fdd7 推回该分支（fast-forward） | 未执行；用户与 Codex 均未授权推送 | 用户 |
| R-3 | 20 个本地提交（含 `S01_Docking_Evaluation_40runs.xlsx` 二进制）是否应进入发布内容 | 它们已在基线里，候选继承 | Codex 复核候选范围时确认 |
| R-4 | 若服务端确为回退，回退者意图是否与本次合并冲突 | 未知 | 用户/现场负责人 |

---

## 9. 附：机器人**实跑树**（`1dc5776`）与候选树的双向文件差异

用户要求"双向提交/文件差异"，除了 `8baf7716 ↔ 491fdd7`，还应当拿**机器人上真正在跑的那棵树**
做一次集合比较。数据源是归档 `workbuddy/G2/evidence/robot_state.txt`（2026-10-27 15:26:37 CST 采集，
`HEAD=1dc5776ff0f5027ecd5b3289c36fcd735fde682e`，`BRANCH=wk-lidardocking-52branch`，
子模块 `HEAD=ef250b5cdde1cb85383fd81ece08212d397fed27`）。

| 比较项 | 结果 |
|---|---|
| 机器人树文件数（`MAIN_TREE`） | 2,079 |
| 候选树文件数（`git ls-tree -r HEAD`，本文件与 `pre_g6_user_actions.md` 计入） | 2,109 |
| **只在机器人上有** | **0** |
| 只在候选上有 | 30 |
| 同路径但内容不同 | 29 |

结论：**候选树是机器人实跑树的严格超集**，没有任何"机器人有、候选没有"的文件。
这一点比"分支是否落后"更直接地回答了"合并会不会丢东西"。

### 9.1 只在候选上的 30 项（全部是 G2 新增，不是遗漏）

- 新增入口与脚本：`start_unified.bash`、`scripts/haier_env.bash`、`scripts/haier_net_init.bash`、
  `scripts/haier_resolve_check.py`、`scripts/install_systemd_units.bash`、
  `scripts/systemd/ros_launch.service.in`、`scripts/systemd/eth2_ip_guard.service.in`、`config/site_paths.yaml`
- 测试：`tests/regression/*`（5 个）、`tests/shell/*`（5 个）
- 纯策略头：`undock_result_policy.hpp`、`charging_hold_policy.hpp`
- 文档：`docs/*.md`（6 个，含本文件与 `pre_g6_user_actions.md`）
- 排除标记：`src/aging_control/COLCON_IGNORE`、`src/s01_sim/COLCON_IGNORE`
- 其它：`S01_Docking_Evaluation_40runs.xlsx`（20 个本地提交带来的二进制）、`src/aid-ros-driver`（gitlink；
  机器人的 `MAIN_TREE` 未列 gitlink，故在此表现为"候选独有"，其真实差异见 §9.3）

### 9.2 同路径内容不同的 29 项

| 类别 | 文件 | 说明 |
|---|---|---|
| 本轮 rework 改动（11） | `auto_docking.cpp`、`docking_server.cpp`、`docking_server.hpp`、`simple_charging_dock.cpp`、`lidar_dock_detector_core.hpp`、`lidar_dock_detector_test.cpp`、`dock_pose_detector.cpp`、`robot_docking.yaml`、`chassis_driver.launch.py`、`command_policy.hpp`、`command_policy_test.cpp` | 基线 20 提交 + G2 六次返工 |
| 路径/配置去硬编码（6） | `aurora930_multi_launch.py`、`can_sensor.yaml`、`dual_depth_calibrator.yaml`、`dual_depth_calibrator.cpp`、`rgbd_pose_calibration.cpp`、`restart_tf_loader.sh`（两处同内容） | 旧路径改为工作区相对 |
| 服务/启动（3） | `ros_launch.service`、`eth2_ip_guard.service`、`ros2_robot_start.bash` | 模板化与逐项对齐 |
| 工程杂项（5） | `.gitignore`、`.vscode/settings.json`、`install_conda_deps.sh`、`tracker.py`、`setup.py`、`servo_control.launch.py`、`aid_localization.lua`、`rohand_lites_urdf_ros2` | 见下 |

`src/rohand_lites_urdf_ros2` 是 `120000` 符号链接，本地 `core.symlinks=false` 导致工作区里是 73 B 文本文件，
blob 哈希必然与机器人不同——这是**已知的 macOS 检出差异**，不是内容改动（G1 已登记）。

### 9.3 子模块差异

| 项 | 机器人 | 候选 |
|---|---|---|
| gitlink | `ef250b5cdde1cb85383fd81ece08212d397fed27` | `b3097f5`（`ef250b5 → 0d96365 → b3097f5`） |
| 工作区脏项 | 6 个已修改的 vendor yaml/launch（`SUB_STATUS`） | 0 |

即：候选子模块领先机器人 2 个提交，且机器人上有 6 处**未提交**的 vendor 配置改动。
这 6 处改动没有进入候选，也没有被覆盖（候选子模块工作区是干净的独立检出）——
**需要在 G6 前确认这 6 个文件的现场值是否应当保留**，列入待裁决 R-5。

### 9.4 待裁决表补充

| 编号 | 事项 | 现状 | 需要谁定 |
|---|---|---|---|
| R-5 | 机器人子模块里 6 个未提交的 vendor 配置改动（`bluesea2/udp_lidar.yaml`、`aurora930_launch.py`、`aurora930_multi_launch.py`、`hipnuc_config.yaml`、`ultrasonics.yaml`、`chassis_driver_config.yaml` 等）是否要并入 | 候选未包含；未覆盖现场 | 用户/Codex |
| R-6 | 机器人 `HEAD=1dc5776` 在服务端与本地都不存在（`git cat-file -e` 失败），说明现场树有未回传的提交 | 无法从现有只读面获取 | Codex 决定是否取回 |
