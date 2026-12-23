# 手动触发旋转重定位（方案 A）详细实施计划

> **状态**：待确认执行（尚未修改任何业务代码）  
> **目标分支**：`wk-ladardocking-global-initialpose-1208`（worktree：`/Users/wk/Sflare/6-gemini/Haier_robot_ws_global_relocalization`）  
> **涉及包**：`aid_cartographer`

---

## 1. 背景与目标

当前 `global_relocalization.py` 默认开启 `enable_stop_and_rotate = True`，存在以下问题：
1. 机器人静止失配时会自动发 `/cmd_vel` 原地旋转，运动中失配时会自动取消导航并刹停。
2. 存在两个会破坏“只转一圈”约束的缺陷：
   - **缺陷 1（L607-629）**：候选位姿验证失败或超时时，`reset_search()` 会把 `rotate_steps_done` 清零且不加锁、不设冷却，导致 `2s` 后重新开始第二圈 `360°` 旋转。
   - **缺陷 2（L650-683）**：在 `STOPPING` / `STATIC_SEARCH` / `ROTATING` 期间，若连续 3 帧出现 `quality >= recover_score (0.45)` 阈值抖动，也会触发 `reset_search()` 清零 `rotate_steps_done`，随后分数跌回后又会重转一圈。

### 改造目标
- **默认零运动**：彻底关闭自主转动和自主刹停，平时仅做**静态自身匹配**（先查 `s01_last_docked_pose.json` 优先备选点位，再跑全图单帧 `GridMatcher`）。
- **Topic 手动触发**：释放 `std_msgs/Bool` 触发话题，仅在人为发布 `data: true` 时授予**单次**旋转重定位权限（最多 `6 × 60° = 360°`）；发布 `data: false` 可随时中止。
- **导航中智能门控**：若 `nav_active == True` 时收到 `data: true`，**先判断是否已丢定位**：
  - 未丢（`quality >= lost_score`）→ **不理会**，不取消导航、不转车；
  - 已丢（`quality < lost_score`）→ 取消当前导航、暂存目标点、进入 `STOPPING -> STATIC_SEARCH -> ROTATING`。
- **严格只转一圈**：修复上述两个缺陷，确保单次手动触发最多旋转一圈（360°），结束后自动撤权回到被动监听态。

---

## 2. 对外接口设计

### 2.1 新增 Topic

| 方向 | 默认 Topic 名称 | 消息类型 | QoS | 说明 |
| :--- | :--- | :--- | :--- | :--- |
| 订阅 | `/global_relocalization/rotate_trigger` | `std_msgs/msg/Bool` | depth=1 | `true`：请求触发一次旋转重定位；`false`：立即取消当前旋转并停车 |
| 发布 | `/global_relocalization/rotate_status` | `std_msgs/msg/String` | depth=1 | 实时输出触发与执行状态，便于前端 / rosbridge / CLI 观测 |

> Topic 名称均通过 ROS 参数开放，可通过 `rotate_trigger_topic` 与 `rotate_status_topic` 覆盖。

### 2.2 状态字符串枚举（`/global_relocalization/rotate_status`）

| 状态值 | 触发时机 |
| :--- | :--- |
| `idle` | 初始状态或手动取消/结束后复位 |
| `pending` | 已收到 `true` 请求，等待下一拍 `tick()` 获取最新激光质量判定（最长 `0.2s`） |
| `searching` | 正在执行手动授权的静态搜索（`STATIC_SEARCH`） |
| `stopping` | 正在刹停并等待静止（`STOPPING`） |
| `rotating_k_n` | 正在执行第 `k/n` 步旋转（例如 `rotating_1_6` ~ `rotating_6_6`） |
| `succeeded` | 匹配并验证通过（或质量恢复），本次会话结束 |
| `failed_no_match` | 转满 `rotate_max_steps` 仍无唯一解，或候选校验失败/超时，已停转撤权 |
| `ignored_localized` | 导航中收到 `true`，但实测 `quality >= lost_score`（未丢定位），不理会 |
| `rejected_docked` | 处于在桩、充电或 `pause_dock_states` 状态 |
| `rejected_estop` | 急停生效中 |
| `rejected_no_map` | 全局搜索地图尚未就绪（`matcher is None`） |
| `rejected_no_obs` | 当前无有效新鲜激光/TF 观测帧，无法评估定位质量 |
| `rejected_busy` | 当前已有手动旋转重定位会话在运行中 |
| `canceled` | 收到 `data: false`、人工 `/initialpose`、急停/上桩等外部中断 |

### 2.3 CLI 调用示例

```bash
# 触发一次旋转重定位（最大 6 × 60° = 360°）
ros2 topic pub --once /global_relocalization/rotate_trigger std_msgs/msg/Bool "{data: true}"

# 中途手动取消并立即停车
ros2 topic pub --once /global_relocalization/rotate_trigger std_msgs/msg/Bool "{data: false}"

# 观察状态反馈
ros2 topic echo /global_relocalization/rotate_status
```

---

## 3. 参数变更

修改位置：`src/aid_cartographer/scripts/global_relocalization.py`（`__init__`）

| 参数名 | 原默认值 | 新默认值 | 说明 |
| :--- | :--- | :--- | :--- |
| `enable_stop_and_rotate` | `True` | **`False`** | 默认彻底关闭自主旋转与运动中自动刹停（紧急回退可改回 `True`） |
| `rotate_trigger_topic` | 无 | `'/global_relocalization/rotate_trigger'` | 手动触发订阅话题 |
| `rotate_status_topic` | 无 | `'/global_relocalization/rotate_status'` | 状态反馈发布话题 |
| `rotate_angular_speed` | `0.25` | `0.25`（不变） | 手动触发旋转角速度（rad/s） |
| `rotate_step_deg` | `60.0` | `60.0`（不变） | 每步旋转角度（°） |
| `rotate_max_steps` | `6` | `6`（不变） | 最大步数（`6 × 60° = 360°`，单圈） |
| `startup_grace_sec` | `120.0` | `120.0`（不变） | 仅约束自动模式；**手动明确触发时忽略开机保护期** |

---

## 4. 状态机与核心逻辑改动

### 4.1 新增成员状态

```python
self.manual_rotate_pending = False   # 等待下一拍 tick() 用最新 scan/TF 质量判决
self.manual_rotate_armed = False     # 当前会话是否持有单次手动旋转授权
self.last_rotate_status = 'idle'
```

辅助方法：
- `publish_rotate_status(status: str)`：变化时发布到 `rotate_status_pub`（避免重复刷屏）。
- `disarm_manual_rotate(status: str = None)`：统一清除 `manual_rotate_pending` 和 `manual_rotate_armed`，按需发布状态。

### 4.2 `on_rotate_trigger(message: Bool)` 回调

1. **`data == False`（取消）**：
   - 若 `manual_rotate_pending`、`manual_rotate_armed` 或 `controlling_motion` 为真：
     - 调用 `disarm_manual_rotate('canceled')`
     - 调用 `reset_search(clear_resume=True)`（立即发 `cmd_vel=0` 并停止控制）
   - 否则保持静默（或发布 `idle`）。
2. **`data == True`（请求触发）**：
   - **硬拦截**（任一命中直接拒绝，不改当前状态、不发 `/cmd_vel`）：
     - `estop_active` → `rejected_estop`
     - `is_docked or battery_charging or (dock_state in pause_dock_states)` → `rejected_docked`
     - `matcher is None` → `rejected_no_map`
     - `manual_rotate_armed or manual_rotate_pending` → `rejected_busy`
   - **挂起待判**：
     - 置 `self.manual_rotate_pending = True`
     - 发布 `pending`
     - *设计理由*：不直接在订阅回调里读可能过期的缓存分数，交由下一拍 `tick()`（<= `0.20s`）结合最新激光与 TF 计算实时 `quality`，确保“导航中是否丢定位”判断准确。

### 4.3 `tick()` 中的处理链路

#### (A) 安全门控优先（L524-531）
在桩、充电、`pause_dock_states`、急停任一激活时：
- 若 `manual_rotate_pending` 或 `manual_rotate_armed` 为真，立即 `disarm_manual_rotate('canceled')`（或对应 `rejected_*`）。
- 确保零运动、不残留挂起请求。

#### (B) 消化 `manual_rotate_pending`（在拿到新鲜 `obs` 和实时 `quality` 后）
```text
obs 为空 且 manual_rotate_pending == True:
  -> 若超时（或无有效帧），建议仅在连续无效超过 1.0s 时才 disarm('rejected_no_obs')，避免单帧偶发丢 TF 误拒。

obs 有效 且 manual_rotate_pending == True:
  -> 清零 manual_rotate_pending = False
  -> 如果 nav_active == True 且 quality >= lost_score:
       # 用户明确要求：导航中未丢定位，直接不理会
       publish_rotate_status('ignored_localized')
       return (不中断后续正常 IDLE 监控，但绝不取消导航、不进 STOPPING)
  -> 否则（非导航状态，或导航中 quality < lost_score 已确认丢定位）：
       if nav_active:
           if last_goal_pose is not None:
               resume_goal_pose = last_goal_pose
           cancel_navigation()
       manual_rotate_armed = True
       rotate_steps_done = 0
       accumulated_scans = []
       recover_confirmations = 0
       retry_after = 0
       # 若当前已静止，直接发起静态搜索；若还在运动（如刚取消导航），进 STOPPING 刹停
       if stationary and future is None:
           submit_static_search(points, odom, now, quality)
           publish_rotate_status('searching')
       else:
           recovery_state = 'STOPPING'
           controlling_motion = True
           publish_cmd_vel(0.0)
           publish_rotate_status('stopping')
       return
```

> **边界说明**：若机器人在 `IDLE` 且已存在一个**被动静态搜索** `self.future` 正在后台跑，手动触发时可以直接置 `manual_rotate_armed = True` 并等待该次结果或通过 `generation += 1` 抢占重开一轮干净的手动会话（推荐先 `reset_search(clear_resume=False)` 再 `manual_rotate_armed = True`，逻辑最纯粹）。

#### (C) 静态搜索完成无解时（L578-604）
```python
boot_ready = (now - self.boot_time_ns) >= int(self.startup_grace_sec * 1e9)
allow_rotate = (
    self.manual_rotate_armed
    or (self.enable_stop_and_rotate and boot_ready and self.rotation_exhausted_odom is None)
)
can_rotate = allow_rotate and (self.rotate_steps_done < self.rotate_max_steps)
```
- 若 `can_rotate`：进入 `ROTATING`，发布 `rotating_{step+1}_{max_steps}`。
- 否则：
  - 若 `self.manual_rotate_armed`：调用 `disarm_manual_rotate('failed_no_match')`，设置 `retry_after = now + rotate_cooldown_sec * 1e9`，`reset_search(clear_resume=True)`。
  - 若自动模式达到上限：保留原 `rotation_exhausted_odom = odom` 锁定逻辑。

#### (D) 修复两个会打破“只转一圈”的 Bug
1. **候选校验失败/超时（L607-629）**：
   - 当 `now > self.deadline` 或 `quality >= self.recover_score or self.matcher.score(points, predicted) < self.confirm_score` 时：
     - 若处于 `self.manual_rotate_armed`：
       - `status = 'succeeded' if quality >= self.recover_score else 'failed_no_match'`
       - 调用 `disarm_manual_rotate(status)`，设置 `retry_after = now + rotate_cooldown_sec * 1e9`，并 `reset_search(clear_resume=True)`。
       - 彻底杜绝校验失败后把 `rotate_steps_done` 清零引发第二圈旋转。
     - 若处于自动模式且 `self.rotate_steps_done > 0`：锁定 `rotation_exhausted_odom = odom` 并进入冷却。
2. **恢复阈值抖动（L650-683）**：
   - `STOPPING` / `STATIC_SEARCH` / `ROTATING` 期间触发 `check_recovered(quality)` 时：
     - 调用 `disarm_manual_rotate('succeeded')`，确保一旦判定恢复并停转，手动授权立即作废，不会在随后分数波动时继续转。
   - **仅在 `manual_rotate_armed` 结束（成功/失败/取消）时清零 `rotate_steps_done`**；正常验证通过（`L618-625`）时同样调用 `disarm_manual_rotate('succeeded')`。

#### (E) `IDLE` 监控分支（L701-738）
- `stationary == True`：保留原有被动静态匹配逻辑（`score < lost_score` 持续 `static_lost_sec` → `submit_static_search`），因 `enable_stop_and_rotate=False` 且 `manual_rotate_armed=False`，无解时只冷却、**绝不发 `/cmd_vel`**。
- `stationary == False`：`enable_stop_and_rotate=False` 直接 `return`，**绝不取消导航、绝不刹停、绝不跑全局匹配**。

#### (F) `on_manual_pose` / `on_estop` / `on_battery_state` / `on_is_docked`
- 所有这些中断回调在调用 `reset_search(clear_resume=True)` 前，同步调用 `disarm_manual_rotate('canceled')`（在桩/充电用 `rejected_docked`，急停用 `rejected_estop`）。

---

## 5. 改动文件清单

1. **核心节点**：[global_relocalization.py](file:///Users/wk/Sflare/6-gemini/Haier_robot_ws_global_relocalization/src/aid_cartographer/scripts/global_relocalization.py)
   - 修改参数默认值 `enable_stop_and_rotate: False`，新增 `rotate_trigger_topic`、`rotate_status_topic` 参数及发布/订阅。
   - 新增 `manual_rotate_pending`、`manual_rotate_armed`、`publish_rotate_status()`、`disarm_manual_rotate()`、`on_rotate_trigger()`。
   - 更新 `tick()` 分支与两个“只转一圈” Bug 修复。
2. **单元测试**：[test_global_relocalization_node.py](file:///Users/wk/Sflare/6-gemini/Haier_robot_ws_global_relocalization/tests/test_global_relocalization_node.py)
   - 更新 `make_node()` 初始化新增属性。
   - 新增/补充以下测试场景（见第 6 节）。
3. **说明文档**：[global_relocalization.md](file:///Users/wk/Sflare/6-gemini/Haier_robot_ws_global_relocalization/src/aid_cartographer/docs/global_relocalization.md)
   - 追加“手动触发旋转重定位接口”小节与 CLI 调用示例。

> 不需要修改 `localization_2d.launch.py`、`CMakeLists.txt` 或任何 C++ 包，也不新增自定义 `.msg`/`.srv` 类型。

---

## 6. 测试与验收计划

### 6.1 离线单元测试（本地 `python3 -m unittest`）
执行命令：
```bash
cd /Users/wk/Sflare/6-gemini/Haier_robot_ws_global_relocalization/tests
python3 -m unittest discover -v -p 'test_global_*.py'
```

覆盖用例清单：
1. **默认静止失配零运动**：`enable_stop_and_rotate=False` 且未触发 topic，静态搜索无解 → `/cmd_vel` 发布次数为 `0`。
2. **默认运动失配不刹停**：`enable_stop_and_rotate=False` 且运动中 `score < moving_lost_score` 持续 > `4s` → 不取消导航、`/cmd_vel` 为 `0`。
3. **默认静态匹配正常生效**：静止失配且能匹配到唯一解 → 仍正常发布 `/initialpose` 并完成验证。
4. **导航中未丢定位触发被忽略**：`nav_active=True`、`quality >= lost_score`、发 `rotate_trigger(true)` → 状态 `ignored_localized`，`cancel_client.calls == 0`，`/cmd_vel` 为 `0`。
5. **导航中丢定位触发接管**：`nav_active=True`、`quality < lost_score`、发 `rotate_trigger(true)` → 取消导航、保存 `resume_goal_pose`、进 `STOPPING -> STATIC_SEARCH -> ROTATING`；恢复/验证后自动续发目标点。
6. **手动触发严格只转一圈**：静止无解时发 `rotate_trigger(true)` → 执行完 `6 × 60°` 后停转、状态 `failed_no_match`、`manual_rotate_armed == False`，后续 `tick` 绝不再转。
7. **候选验证失败不触发第二圈（Bug 1 回归）**：第 4 步返回候选后校验分数不足或超时 → 立即停转并置 `manual_rotate_armed=False`，不重启第二圈。
8. **阈值抖动恢复后自动撤权（Bug 2 回归）**：旋转中连续 3 帧 `quality >= recover_score` → 停转、状态 `succeeded`、`manual_rotate_armed=False`，后续再次掉分不自主旋转。
9. **中途取消与安全硬拦截**：
   - 旋转中发 `rotate_trigger(false)` → 立即发 `0` 速、状态 `canceled`；
   - 在桩 / 充电 / 急停时发 `rotate_trigger(true)` → 立即拒绝且零运动；
   - 运行中重复发 `rotate_trigger(true)` → 状态 `rejected_busy`，不影响当前步数。
10. **开机保护期不阻塞手动触发**：`now - boot_time_ns < startup_grace_sec` 时发 `rotate_trigger(true)` → 允许正常旋转重定位。

### 6.2 实机验收（部署前先确认目标机：`146` 或 `134`）
1. 同步 `global_relocalization.py` 到目标机 `install/lib/aid_cartographer/global_relocalization.py`（注意先确认脚本权限及 `146` SSH 可达性，备份原文件 `*.bak_YYYYMMDD`）。
2. 重启 `ros_launch.service` 或仅重启 `global_relocalization` 节点。
3. 验收项：
   - 确认参数：`ros2 param get /global_relocalization enable_stop_and_rotate` → `False`；
   - 确认订阅/发布：`ros2 topic info /global_relocalization/rotate_trigger`、`ros2 topic info /global_relocalization/rotate_status`；
   - 正常定位下发 `true` → 看到 `ignored_localized` 且无任何动作（如在导航中）；
   - 人工给错位姿后观察 30s → 静止只做静态匹配，无 `/cmd_vel`；
   - 手动发 `true` → 执行一次受控旋转搜索并收敛或转满一圈停下；
   - 旋转途中发 `false` → 立即停转。

---

## 7. 风险与回滚

- **风险 1**：若前端尚未接入 `rotate_trigger` 按钮，默认关闭自主转动后，机器人大角度失配且单帧无解时需要人为发 CLI 或后续接入前端按钮触发。
- **风险 2**：`nav_active == True` 时若 `last_quality` 恰巧在 `lost_score`（`0.32`）上下波动，可能一次触发被判 `ignored_localized`；此时重新再发一次 `true` 即可。
- **一键回滚**：
  - 无需改代码即可临时恢复自动模式：`ros2 param set /global_relocalization enable_stop_and_rotate true`（或重启时传入参数）；
  - 文件级回滚：用 `global_relocalization.py.bak_YYYYMMDD` 覆盖并重启服务。
