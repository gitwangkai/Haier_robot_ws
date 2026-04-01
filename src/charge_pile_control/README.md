# charge_pile_control

ROS 2 充电桩 CAN 控制节点。

---

## 1. 职责

`pile_control_node` 是一个纯粹的 **CAN 适配层**：

- 对外暴露 ROS 2 服务（`Trigger`），供 `opennav_docking` 在对接/离开流程中调用。
- 对内通过 CAN 总线与充电桩硬件通信，处理重试与超时。

节点本身**不感知**对接状态，不订阅任何导航话题，职责边界极为清晰。

---

## 2. 对外接口

| 服务名               | 类型                    | 说明                  |
| -------------------- | ----------------------- | --------------------- |
| `/open_pile`         | `std_srvs/srv/Trigger`  | 开启充电桩（接通电源）|
| `/close_pile`        | `std_srvs/srv/Trigger`  | 关闭充电桩（断开电源）|
| `/query_pile_status` | `std_srvs/srv/Trigger`  | 查询当前充电状态      |

- `success=true` 表示充电桩确认操作完成。
- `message` 字段携带人可读的结果描述。

---

## 3. CAN 协议

### 3.1 控制命令（开启/关闭）

```
发送  ID=0x312  dlc=6  data[0]=1(开启) / 0(关闭)
接收  ID=0x112  dlc=?  data[0]=1(成功) / 0(失败) / 2(充电桩未响应)
```

### 3.2 状态查询

```
发送  ID=0x311  dlc=0
接收  ID=0x111  dlc=?  data[0]=0(未充电) / 1(充电中) / 2(充电桩未响应)
```

---

## 4. 内部执行逻辑

### 4.1 控制命令（open / close）

```
service 调用进入
    │
    ├─ 加 cmd_mutex_（串行化，同一时刻只允许一条命令在执行）
    │
    ├─ for retry in [0, kMaxRetries]:
    │       ├─ 发 CAN 帧 (0x312)
    │       ├─ 等待 CAN 回复 (0x112)，最长 kWaitRespTimeoutSec 秒
    │       │       ├─ 收到 kSuccess  → 返回 success=true  ✓
    │       │       ├─ 收到 kFailed   → 返回 success=false ✗（不重试）
    │       │       └─ 超时/kNoResponse → 继续下一轮重试
    │       └─ 超过重试次数 → 返回 success=false ✗
```

**关键点**：
- `cmd_mutex_` 保证两个服务端（open / close）不会并发执行，避免 CAN 帧交错。
- `result_cv_` 是 service handler 线程阻塞的条件变量，由 `canFrameCallback` 在收到 0x112 帧时 notify。
- `kFailed`（充电桩明确回复失败）不重试；`kNoResponse`（充电桩无应答）或超时才重试。

### 4.2 状态查询（query）

```
service 调用进入
    │
    ├─ 发 CAN 帧 (0x311)
    ├─ 等待 CAN 回复 (0x111)，最长 kWaitRespTimeoutSec 秒
    │       ├─ 收到回复 → 按 data[0] 填充 response
    │       └─ 超时     → success=false, message="查询超时"
```

查询功能独立于控制命令，使用单独的 `query_mutex_` / `query_cv_`，互不干扰。

---

## 5. 线程模型与回调组

```
MultiThreadedExecutor
    ├─ sub_cb_group_  (MutuallyExclusive)
    │       └─ canFrameCallback   ← 接收 CAN 回复，notify cv
    │
    └─ srv_cb_group_  (MutuallyExclusive)
            ├─ openPile           ← 阻塞等待，直到 cv 被 notify
            ├─ closePile
            └─ queryPileStatus
```

两个组完全隔离：service handler 在阻塞等待时，CAN 订阅回调仍可正常执行并唤醒 service handler。
若不分组，`MutuallyExclusive` 下 service handler 持锁期间 CAN 回调无法执行，造成死锁。

---

## 6. 与 opennav_docking 的集成

`opennav_docking` 的 `DockingServer` 在两个时机调用 CAN 服务：

| 时机                          | 调用                  | 说明                         |
| ----------------------------- | --------------------- | ---------------------------- |
| `forwdApproachDock()` 完成后  | `callPileService("open_pile")`  | 机器人已到达预对接位，开启充电桩 |
| `undockRobot()` 控制循环前    | `callPileService("close_pile")` | 机器人开始后退前，先断开充电   |

`callPileService` 内部创建临时 client 节点，同步等待最多 30 秒（充电桩重试最长 `10 × 2s = 20s`）。

---

## 7. 目录结构

```
charge_pile_control/
├── include/
│   └── pile_control.hpp    # 节点类声明（所有成员均为 private）
├── src/
│   └── pile_control.cpp    # 实现
├── launch/
│   └── pile_control.launch.py
├── CMakeLists.txt
├── package.xml
└── README.md
```

---

## 8. 参数（常量，编译期确定）

| 常量                  | 值   | 说明                             |
| --------------------- | ---- | -------------------------------- |
| `kMaxRetries`         | 10   | 最大重试次数                     |
| `kWaitRespTimeoutSec` | 2.0  | 每次等待 CAN 回复的超时时间（秒）|
| `kCanIdSendCmd`       | 0x312| 控制命令发送帧 ID                |
| `kCanIdRespStatus`    | 0x112| 控制回复接收帧 ID                |
| `kCanIdQueryStatus`   | 0x311| 查询发送帧 ID                    |
| `kCanIdQueryResp`     | 0x111| 查询回复接收帧 ID                |

