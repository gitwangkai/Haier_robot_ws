# 海尔 S01 机器人回充前定位门控、旋转重定位与前端 rosbridge 接口规范（策略 B）

> **版本状态**：设计定稿（待确认后实施后端代码）  
> **适用架构**：`auto_docking` + `global_relocalization` + `docking_server` + `rosbridge_websocket`（端口 `9090`）  
> **策略选型**：**策略 B（地图优先 + 见桩保命兜底 + 全链路匹配分与状态透明透出）**

---

## 一、 业务场景矩阵与策略 B 核心逻辑

### 1.1 前置硬约束（维持原状）
- **无地图**（`getCurrentMapId` 失败）或 **未设置充电桩位置**（`getDockPose` 失败）：无论激光是否看到充电桩、定位是否漂移，均在 `/cmd_dock` 入口直接拒绝并返回错误，**零运动**。
- **低电量不拦截**：`docking_server` 的 `checkLowBatteryAbort()` 关闭，允许低电量完整执行回充。
- **默认零自主旋转**：`global_relocalization.py` 默认 `enable_stop_and_rotate = False`，平时仅做静止静态匹配，只有人为调用 `/global_relocalization/rotate_trigger` 或由 `auto_docking` 在回充前自动触发时才允许旋转（单次最多 `6 × 60° = 360°`）。

### 1.2 回充全流程判定逻辑

```text
收到 /cmd_dock ("dock" / "home_dock" / "auto_dock")
  │
  ├─ [1] 入口硬校验
  │     • 无地图 / 未设桩位 / 已有回充或重定位在进行中
  │     ──► 同步返回 success=false（NO_MAP / NO_DOCK_POSE / DOCK_BUSY），零运动
  │
  ├─ [2] 读取实时输入
  │     • 实时地图匹配分 quality（/global_relocalization/quality，0.00 ~ 1.00，阈值 0.32）
  │     • 近场激光见桩状态 lidar_dock_visible（2s 内新鲜双反光条且 dist <= 2.40m）
  │
  └─ [3] 分支判决
        ├─ 分支 A：定位正常（quality >= 0.32）
        │     ──► 同步返回 success=true (DOCK_INITIATED)
        │     ──► 进入 docking_server 正常回充（见桩走纯激光，不见桩走 Nav2）
        │
        ├─ 分支 B：地图失配（quality < 0.32）且 眼前已见桩（lidar_dock_visible == true）
        │     ──► 【策略 B 保命兜底】不耗电转圈，跳过 Nav2 直接纯激光对桩充电
        │     ──► 同步返回 success=true (DOCK_FALLBACK_LIDAR_ONLY)
        │     ──► /dock_feedback 推送告警 JSON（含实时匹配分与桩距）
        │
        └─ 分支 C：地图失配（quality < 0.32）且 看不见桩（lidar_dock_visible == false）
              ──► 绝不调用 Nav2！进入前置态 /dock_state = "relocalizing_before_dock"
              ──► 同步返回 success=true (RELOCALIZING_BEFORE_DOCK)
              ──► 触发 /global_relocalization/rotate_trigger = true（最长 90s）：
                  1) 先执行零运动自身静态匹配（优先上次在桩备选位 + 全图单帧）
                  2) 无解再原地转 1 圈（6 × 60° = 360°）多视角拼接匹配
                  ├─ 结局 ① rotate_status == "succeeded"（定位拉回且 3 帧验证通过）
                  │     ──► 自动衔接 docking_server 正常回充（RELOC_OK_START_DOCK）
                  ├─ 结局 ② 重定位失败，但转圈结束时激光锁住近场桩（<= 2.40m）
                  │     ──► 触发策略 B 兜底：降级纯激光保命回充（DOCK_FALLBACK_LIDAR_ONLY）
                  └─ 结局 ③ 重定位失败（failed_no_match / rejected_* / 超时）且未见桩
                        ──► 彻底终止，绝不发 Nav2，原地安全停车！
                        ──► /dock_state = "undock"
                        ──► /dock_result = "dock_failed_localization"
                        ──► /dock_feedback 抛出 LOCALIZATION_FAILED：
                            "定位错误(匹配分 xx.x% < 32%)，需要手动移动到充电桩附近或者创建地图"
```

### 1.3 全排列组合速查表

| 地图状态 | 充电桩配置 | 定位与环境 | 激光见桩（`<=2.4m`） | 系统动作 | 返回给前端的状态码 (`code`) |
| :--- | :--- | :--- | :--- | :--- | :--- |
| 无地图 | 有 / 无 | 任意 | 见 / 不见 | 入口直接拒绝，零运动 | `NO_MAP` |
| 有地图 | 未设桩位 | 任意 | 见 / 不见 | 入口直接拒绝，零运动 | `NO_DOCK_POSE` |
| 有地图 | 已设桩位 | 在当前地图・未漂移 (`>=0.32`) | 见 / 不见 | 正常回充（见桩纯激光 / 不见桩 Nav2） | `DOCK_INITIATED` |
| 有地图 | 已设桩位 | 漂移 / 陌生环境 (`<0.32`) | **可见** | 跳过 Nav2，直接纯激光保命充电 + 告警 | `DOCK_FALLBACK_LIDAR_ONLY` |
| 有地图 | 已设桩位 | 在当前地图・漂移 (`<0.32`) | 不可见 | 静态匹配 → 旋转 1 圈重定位 → 拉回后正常回充 | `RELOCALIZING_BEFORE_DOCK` → `RELOC_OK_START_DOCK` |
| 有地图 | 已设桩位 | 陌生环境 / 重度漂移 (`<0.32`) | 不可见（转圈后仍不可见） | 静态匹配 → 旋转 1 圈失败 → **拒绝 Nav2，安全停车报错** | `RELOCALIZING_BEFORE_DOCK` → `LOCALIZATION_FAILED` |
| 有地图 | 已设桩位 | 陌生环境 (`<0.32`) | 转圈后恰好扫到近场桩 | 旋转结束虽未匹配旧图，但已见桩 → 纯激光保命充电 + 告警 | `RELOCALIZING_BEFORE_DOCK` → `DOCK_FALLBACK_LIDAR_ONLY` |

---

## 二、 前端 rosbridge WebSocket 接口规范

所有接口均通过机器人 `ws://<ROBOT_IP>:9090`（`rosbridge_websocket`）通信，全部使用 ROS 2 标准消息或已有服务，无需新增自定义 `.msg`/`.srv` 文件。

---

#### 2.1 触发 / 取消手动旋转重定位

说明：手动授予机器人**单次**旋转重定位权限（内部先零运动静态匹配，无解再最多旋转 `6 × 60° = 360°`）。若机器人正在导航且当前未丢定位（`quality >= 0.32`），节点将忽略本次触发；若已丢定位，则自动取消当前导航、刹停并执行重定位。发布 `false` 可随时中止并停车。

**Topic**: `/global_relocalization/rotate_trigger`

**Message Type**: `std_msgs/msg/Bool`

调用（触发一次旋转重定位）：

```json
{
  "op": "publish",
  "topic": "/global_relocalization/rotate_trigger",
  "msg": {
    "data": true
  },
  "id": "rotate_reloc_start_001"
}
```

调用（中途取消并立即停车）：

```json
{
  "op": "publish",
  "topic": "/global_relocalization/rotate_trigger",
  "msg": {
    "data": false
  },
  "id": "rotate_reloc_cancel_001"
}
```

---

#### 2.2 订阅旋转重定位执行状态

说明：实时反馈 `/global_relocalization/rotate_trigger` 的执行进度与结果，仅在状态变化时推送。

**Topic**: `/global_relocalization/rotate_status`

**Message Type**: `std_msgs/msg/String`

订阅请求：

```json
{
  "op": "subscribe",
  "topic": "/global_relocalization/rotate_status",
  "type": "std_msgs/msg/String",
  "id": "sub_rotate_status"
}
```

服务端推送返回示例：

```json
{
  "op": "publish",
  "topic": "/global_relocalization/rotate_status",
  "msg": {
    "data": "rotating_2_6"
  }
}
```

`data` 枚举值说明：

| 状态值 | 含义 |
| :--- | :--- |
| `idle` | 空闲 |
| `pending` | 已收到触发请求，等待下一拍新鲜激光评估（≤ 0.2s） |
| `stopping` | 正在刹停并等待静止 |
| `searching` | 正在执行静态环境匹配 |
| `rotating_1_6` ~ `rotating_6_6` | 正在执行第 `k/6` 步原地旋转采样 |
| `succeeded` | 匹配成功并通过连续 3 帧验证 |
| `failed_no_match` | 转满一圈仍无唯一解，或候选验证失败，已停转撤权 |
| `ignored_localized` | 导航中触发但实测未丢定位（`score >= 0.32`），已忽略 |
| `rejected_docked` | 处于在桩、充电或回充中，拒绝旋转 |
| `rejected_estop` | 急停激活中，拒绝旋转 |
| `rejected_no_map` | 全局搜索地图尚未就绪 |
| `rejected_no_obs` | 连续无有效激光/TF 观测帧 |
| `rejected_busy` | 已有旋转重定位会话正在执行 |
| `canceled` | 被手动取消（`false`）或外部 `/initialpose` 打断 |

---

#### 2.3 订阅实时地图匹配分数（前端常驻显示）

说明：由 `global_relocalization` 以 `2 Hz` 持续发布的当前激光点云与当前加载地图的实时匹配分数，范围 `[0.0, 1.0]`（`-1.0` 表示地图或激光尚未就绪）。推荐前端状态栏显示为百分比（如 `78%`），当 `< 0.32`（`32%`）时标红提示“定位失配/可能偏离地图”。

**Topic**: `/global_relocalization/quality`

**Message Type**: `std_msgs/msg/Float32`

订阅请求：

```json
{
  "op": "subscribe",
  "topic": "/global_relocalization/quality",
  "type": "std_msgs/msg/Float32",
  "throttle_rate": 500,
  "id": "sub_map_match_quality"
}
```

服务端推送返回示例：

```json
{
  "op": "publish",
  "topic": "/global_relocalization/quality",
  "msg": {
    "data": 0.812
  }
}
```

---

#### 2.4 发起 / 取消回充（含定位门控与策略 B 同步返回值）

说明：调用回充主控服务 `/cmd_dock`。后端会在服务回调内完成前置校验（地图、桩位、实时匹配分、近场激光见桩状态）并立即返回同步响应，绝不阻塞超时；若进入回充前重定位，后续进度和最终结果通过 `2.5` 与 `2.6` 推送。

**Service**: `/cmd_dock`

**Service Type**: `aid_robot_msgs/srv/SetString`

调用（发起回充，支持 `"dock"` / `"home_dock"` / `"auto_dock"`）：

```json
{
  "op": "call_service",
  "service": "/cmd_dock",
  "type": "aid_robot_msgs/srv/SetString",
  "args": {
    "data": "dock"
  },
  "id": "call_cmd_dock_001"
}
```

调用（取消回充 / 同时中止回充前重定位）：

```json
{
  "op": "call_service",
  "service": "/cmd_dock",
  "type": "aid_robot_msgs/srv/SetString",
  "args": {
    "data": "cancel_dock"
  },
  "id": "call_cmd_cancel_dock_001"
}
```

**服务同步返回示例（按实际场景区分）**：

1. **正常发起回充（定位正常 `quality >= 0.32`）**：
```json
{
  "op": "service_response",
  "service": "/cmd_dock",
  "id": "call_cmd_dock_001",
  "result": true,
  "values": {
    "success": true,
    "message": "DOCK_INITIATED: 定位正常(匹配分 0.81)，已发起回充"
  }
}
```

2. **策略 B 见桩保命兜底（地图不匹配 `quality < 0.32`，但眼前 `<= 2.40m` 激光已锁住充电桩）**：
```json
{
  "op": "service_response",
  "service": "/cmd_dock",
  "id": "call_cmd_dock_001",
  "result": true,
  "values": {
    "success": true,
    "message": "DOCK_FALLBACK_LIDAR_ONLY: 地图不匹配(匹配分 0.08 < 0.32)，视野内已检测到充电桩(1.12m)，降级纯激光保命回充"
  }
}
```

3. **进入回充前重定位（地图失配 `quality < 0.32` 且看不见桩，先不发 Nav2）**：
```json
{
  "op": "service_response",
  "service": "/cmd_dock",
  "id": "call_cmd_dock_001",
  "result": true,
  "values": {
    "success": true,
    "message": "RELOCALIZING_BEFORE_DOCK: 当前地图匹配分过低(0.11 < 0.32)，正在先执行环境匹配与旋转重定位"
  }
}
```

4. **无地图或未设置充电桩（入口直接拒绝，零运动）**：
```json
{
  "op": "service_response",
  "service": "/cmd_dock",
  "id": "call_cmd_dock_001",
  "result": true,
  "values": {
    "success": false,
    "message": "NO_DOCK_POSE: 当前地图未设置充电桩位置，无法执行回充"
  }
}
```

---

#### 2.5 订阅回充实时状态与最终结果事件

说明：兼容现有业务端，持续订阅 `/dock_state` 与 `/dock_result`。

**Topic 1**: `/dock_state`（`std_msgs/msg/String`）

订阅请求：

```json
{
  "op": "subscribe",
  "topic": "/dock_state",
  "type": "std_msgs/msg/String",
  "id": "sub_dock_state"
}
```

服务端推送值：`"undock"` | `"relocalizing_before_dock"`（新增前置态） | `"goto_dock_pose"` | `"charging"`。

**Topic 2**: `/dock_result`（`std_msgs/msg/String`）

订阅请求：

```json
{
  "op": "subscribe",
  "topic": "/dock_result",
  "type": "std_msgs/msg/String",
  "id": "sub_dock_result"
}
```

服务端推送值：`"dock_succeeded"` | `"dock_failed"` | `"detect_dock_failed"` | `"dock_failed_localization"`（新增：重定位失败且无桩） | `"dock_canceled"`。

---

#### 2.6 订阅回充结构化状态反馈（新增，推荐前端弹窗/告警绑定）

说明：统一向前端推送带结构化字段的 JSON 字符串，涵盖**当前状态码、实时地图匹配分、阈值、是否见桩、以及可直接展示给用户的中文提示**。状态跃迁或触发告警/失败时立即推送。

**Topic**: `/dock_feedback`

**Message Type**: `std_msgs/msg/String`（`msg.data` 为 JSON 字符串）

订阅请求：

```json
{
  "op": "subscribe",
  "topic": "/dock_feedback",
  "type": "std_msgs/msg/String",
  "id": "sub_dock_feedback"
}
```

服务端推送返回示例 1（定位失败终止回充，绝不调 Nav2）：

```json
{
  "op": "publish",
  "topic": "/dock_feedback",
  "msg": {
    "data": "{\"code\":\"LOCALIZATION_FAILED\",\"state\":\"undock\",\"map_match_score\":0.09,\"threshold\":0.32,\"lidar_dock_visible\":false,\"lidar_dock_dist\":-1.0,\"message\":\"定位错误(当前地图匹配分 0.09 < 0.32)，需要手动移动到充电桩附近或者创建地图\"}"
  }
}
```

服务端推送返回示例 2（策略 B 见桩保命兜底告警）：

```json
{
  "op": "publish",
  "topic": "/dock_feedback",
  "msg": {
    "data": "{\"code\":\"DOCK_FALLBACK_LIDAR_ONLY\",\"state\":\"goto_dock_pose\",\"map_match_score\":0.08,\"threshold\":0.32,\"lidar_dock_visible\":true,\"lidar_dock_dist\":1.12,\"message\":\"地图不匹配(匹配分 0.08 < 0.32)，视野内已检测到充电桩(1.12m)，已降级为纯激光保命回充\"}"
  }
}
```

服务端推送返回示例 3（重定位成功，自动转入正常回充）：

```json
{
  "op": "publish",
  "topic": "/dock_feedback",
  "msg": {
    "data": "{\"code\":\"RELOC_OK_START_DOCK\",\"state\":\"goto_dock_pose\",\"map_match_score\":0.79,\"threshold\":0.32,\"lidar_dock_visible\":false,\"lidar_dock_dist\":-1.0,\"message\":\"重定位成功(匹配分 0.79)，已自动转入正常导航回充\"}"
  }
}
```

`code` 完整枚举表：

| `code` | 级别 | 触发场景 | 前端建议交互 |
| :--- | :--- | :--- | :--- |
| `DOCK_INITIATED` | info | 定位正常，直接发起回充 | 提示“正在回充” |
| `RELOCALIZING_BEFORE_DOCK` | info | 定位失配且不见桩，进入前置静态/旋转重定位 | 提示“定位偏移，正在自动重定位...” + 显示取消按钮 |
| `RELOC_OK_START_DOCK` | success | 前置重定位成功，已自动续接正常回充 | 提示“重定位成功，正在前往充电桩” |
| `DOCK_FALLBACK_LIDAR_ONLY` | warning | 地图不匹配但眼前 `<= 2.40m` 见桩，降级纯激光保命充 | 黄色告警条：显示当前匹配分并提示“地图不匹配，已纯激光兜底充电” |
| `LOCALIZATION_FAILED` | error | 静态 + 旋转 1 圈仍失败且未见桩，已安全停车 | 红色弹窗：`定位错误，需要手动移动到充电桩附近或者创建地图` |
| `NO_MAP` | error | 当前无激活地图 | 红色提示：`未加载地图，无法执行回充` |
| `NO_DOCK_POSE` | error | 当前地图未配置充电桩坐标 | 红色提示：`当前地图未设置充电桩位置` |
| `DOCK_BUSY` | warning | 已有回充或前置重定位进行中 | 轻提示：`回充任务正在进行中` |
| `CANCELED` | info | 用户取消或急停打断 | 提示：`已取消回充` |

---

## 三、 后端改动范围清单（确认后实施）

1. `src/aid_cartographer/scripts/global_relocalization.py`
   - 新增 `/global_relocalization/quality`（`std_msgs/msg/Float32`）发布，2 Hz 节流输出当前 `matcher.score(points, current)`（无观测或无地图发 `-1.0`）。
2. `src/robot_bringup/src/auto_docking.cpp`
   - 新增订阅 `/global_relocalization/quality`、`/global_relocalization/rotate_status`；
   - 新增发布 `/global_relocalization/rotate_trigger`、`/dock_feedback`；
   - 在 `handleDockService()` 中落地策略 B 的 3 分支判定（正常 / 见桩保命兜底 / `relocalizing_before_dock` 异步前置状态机 + 90s 超时保护 + `cancel_dock` 联动停转）。
3. 单元测试与回归
   - 更新 `tests/test_global_relocalization_node.py` 验证 `/global_relocalization/quality` 输出；
   - 新增 `auto_docking` 策略 B 状态机单测覆盖全排列组合与取消打断。
4. `docking_server.cpp` **零改动**（直接复用现有 `skip_staging_on_live_detection_dist = 2.40m` 纯激光回充通道）。
