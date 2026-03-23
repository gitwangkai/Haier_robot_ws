# charge_pile_control

基于 **openfsm 状态机** 的 ROS2 充电桩 CAN 控制节点。

---

## 1. 概述

`pile_control_node` 通过 CAN 总线向充电桩发送开启/关闭指令，并接收充电桩反馈。  
整个流程由 [openfsm](../openfsm/) 状态机驱动——**所有分支逻辑通过「状态转移」完成，Action 内部不使用 switch-case 或嵌套 if-else。**

---

## 2. 状态机流转

```
                   pending_cmd_ ≠ kNone
        ┌──────┐ ───────────────────────► ┌──────────┐
        │ Idle │                          │ SendCmd  │
        └──┬───┘ ◄──────────────────────  └────┬─────┘
           ▲       enter: 通知结果, 回 Idle       │ enter: 发送 CAN 帧
           │                                     │ update: → WaitResp
           │                                     ▼
      ┌────┴─────┐                         ┌──────────┐
      │ Success  │ ◄───── kSuccess ─────── │ WaitResp │
      └──────────┘                         └──┬──┬────┘
                                              │  │
           ┌──────────┐   kFailed             │  │ kNoResponse / 超时
           │  Failed  │ ◄─────────────────────┘  │
           └──┬───────┘                          ▼
              │         retry ≥ max         ┌─────────┐
              │ ◄───────────────────────────│  Retry  │
              │                             └────┬────┘
              │                                  │ retry < max
              │                                  │ enter: retry++, 重发 CAN
              ▼                                  ▼
           → Idle                            → WaitResp
```

### 状态说明

| 状态 | ID | 职责 |
|------|----|------|
| **Idle** | 100 | 等待 `pending_cmd_` 被设置（来自 service 或 dock_state 话题） |
| **SendCmd** | 101 | `enter()`: 重置计数器，发送 CAN 帧；`update()`: 无条件转 WaitResp |
| **WaitResp** | 102 | 等待 CAN 回复。超时 → Retry；收到回复 → 按映射表跳转 |
| **Retry** | 103 | `enter()`: retry++，重发 CAN 帧；`update()`: 未超限 → WaitResp，超限 → Failed |
| **Success** | 104 | `enter()`: 设置结果，`notify` service 端；`update()`: → Idle |
| **Failed** | 105 | `enter()`: 按映射表设置失败原因，`notify` service 端；`update()`: → Idle |

### 关键设计：用映射表替代条件分支

```cpp
// WaitResp 中：CAN 回复 → 下一个状态
const std::map<CanRespStatus, int> kRespTransitionTable = {
    {kSuccess,    EStateSuccess},
    {kFailed,     EStateFailed},
    {kNoResponse, EStateRetry},
};
fsm.nextState(kRespTransitionTable.at(resp));

// Retry 中：是否超限 → 下一个状态
static constexpr int kRetryRoute[] = {EStateWaitResp, EStateFailed};
fsm.nextState(kRetryRoute[exceeded]);

// canFrameCallback 中：CAN data[0] → 枚举
static const std::map<uint8_t, CanRespStatus> kStatusMap = {
    {0, kFailed}, {1, kSuccess}, {2, kNoResponse},
};

// ActionFailed 中：状态 → 失败原因
static const std::map<CanRespStatus, std::string> kReasonTable = { ... };
```

---

## 3. ROS2 接口

### 3.1 Service（同步接口 — 推荐由 opennav_docking 调用）

| Service | 类型 | 说明 |
|---------|------|------|
| `open_pile` | `std_srvs/srv/Trigger` | 开启充电桩，阻塞直到 FSM 执行完毕 |
| `close_pile` | `std_srvs/srv/Trigger` | 关闭充电桩，阻塞直到 FSM 执行完毕 |

**调用示例：**
```bash
ros2 service call /open_pile std_srvs/srv/Trigger
ros2 service call /close_pile std_srvs/srv/Trigger
```

### 3.2 Topic 订阅

| Topic | 类型 | 说明 |
|-------|------|------|
| `dock_state` | `std_msgs/msg/String` | 监听对接状态变化，fire-and-forget 触发 FSM |
| `CAN/can0/receive` | `can_msgs/msg/Frame` | 接收 CAN 总线回复帧 |

**dock_state 值 → 动作映射：**

| dock_state 值 | 触发动作 |
|---------------|----------|
| `dock` | 开启充电桩 |
| `set_dock_pose` | 开启充电桩 |
| `cancel_dock` | 关闭充电桩 |
| `undock` | 关闭充电桩 |

### 3.3 Topic 发布

| Topic | 类型 | 说明 |
|-------|------|------|
| `CAN/can0/transmit` | `can_msgs/msg/Frame` | 向 CAN 总线发送控制帧 |

---

## 4. CAN 通信协议

### 4.1 下发帧（控制指令）

| 字段 | 值 |
|------|----|
| ID | `0x312` |
| DLC | 6 |
| data[0] | `1` = 开启充电桩, `0` = 关闭充电桩 |
| data[1-5] | 保留（填 0） |

### 4.2 回复帧（充电桩状态）

| 字段 | 值 |
|------|----|
| ID | `0x112` |
| data[0] | `0` = 失败, `1` = 成功, `2` = 充电桩未响应 |

### 4.3 重试策略

- 收到 `data[0] = 2`（未响应）或等待超时 → 进入 Retry 状态
- Retry 状态自增计数器并重发 CAN 帧，回到 WaitResp
- 最大重试次数：**1000 次**
- 等待超时：**2.0 秒**（无任何 CAN 回复时触发重试）
- FSM tick 周期：**20ms**

---

## 5. 配置参数

当前参数为编译期常量，可按需改为 ROS2 参数：

| 常量 | 值 | 说明 |
|------|----|------|
| `kMaxRetries` | 1000 | 充电桩未响应时的最大重试次数 |
| `kFsmTickMs` | 20 | FSM 状态机更新周期 (ms) |
| `kWaitRespTimeoutSec` | 2.0 | WaitResp 等待 CAN 回复的超时时间 (s) |
| `kCanIdSendCmd` | 0x312 | 下发控制指令的 CAN 帧 ID |
| `kCanIdRespStatus` | 0x112 | 充电桩回复帧的 CAN 帧 ID |

---

## 6. 依赖

| 依赖 | 说明 |
|------|------|
| `rclcpp` | ROS2 C++ 客户端库 |
| `std_msgs` | 标准消息（String） |
| `std_srvs` | 标准服务（Trigger） |
| `can_msgs` | CAN 帧消息（Frame） |
| `openfsm` | 有限状态机库（workspace 内同级目录） |
| `ros2_socketcan` | CAN 总线驱动（运行时依赖） |

---

## 7. 构建与运行

```bash
# 构建
cd ~/bbb
colcon build --packages-select openfsm charge_pile_control

# 运行
ros2 run charge_pile_control pile_control_node
```

---

## 8. 架构图

```
┌────────────────────┐         ┌──────────────────────┐
│  opennav_docking   │ ──srv── │   pile_control_node  │
│  (docking_server)  │         │                      │
└────────────────────┘         │  ┌──────────────┐    │
                               │  │   openfsm    │    │
┌────────────────────┐         │  │  状态机引擎   │    │
│   auto_docking     │ ──pub── │  └──────┬───────┘    │
│  (dock_state)      │ topic   │         │ update()   │
└────────────────────┘         │         ▼            │
                               │  ┌──────────────┐    │
                               │  │ CAN TX/RX    │    │
                               │  └──────┬───────┘    │
                               └─────────┼────────────┘
                                         │
                               ┌─────────▼──────────┐
                               │  ros2_socketcan     │
                               │  (CAN/can0/*)       │
                               └─────────┬──────────┘
                                         │
                               ┌─────────▼──────────┐
                               │     充电桩 (CAN)     │
                               └────────────────────┘
```

---

## 9. 文件结构

```
charge_pile_control/
├── CMakeLists.txt
├── package.xml
├── README.md
├── include/
│   └── pile_control.hpp      # 状态枚举、Action 声明、Node 类
└── src/
    └── pile_control.cpp       # FSM 注册、Action 实现、Node 实现、main
```


/**
 * @file pile_control.cpp
 * @brief 充电桩控制节点 - 通过 CAN 帧控制充电桩开关
 *
 * 使用 openfsm 状态机驱动，所有分支通过「状态转移」完成，
 * 不在任何 Action 中使用 switch-case 或嵌套 if-else。
 *
 * 状态流转:
 *   Idle ──→ SendCmd ──→ WaitResp ──→ Success ──→ Idle
 *                             │
 *                             ├──→ Failed  ──→ Idle
 *                             │
 *                             └──→ Retry ──→ WaitResp  (循环)
 *                                   └──→ Failed  (重试耗尽)
 *
 * 对外提供 open_pile / close_pile 两个 Trigger 服务；
 * 同时监听 dock_state 话题以 fire-and-forget 方式触发。
 */
