# /e_stop 发布订阅链路验证（rework_v6 item2）

> 更新（Codex，2026-10-27）：下文为 rework_v6 历史快照，初始 0、底盘 volatile、忽略未知值、
> docking 无消费者等描述已被后续候选源码修复取代，不再是当前候选状态。
> 当前实现与本地测试边界见 [LOCAL_SAFETY_20261027.md](LOCAL_SAFETY_20261027.md)。
> 这些修复尚未进行 ROS 完整构建或物理验收。

状态：**源码级验证完成；实机行为验证 UNTESTED（机器人本轮不可达，172.168.100.172 认证未放行、
192.168.144.240 用户指示本轮不连）**。本文件回答 rework_v6 指令第 2 项：
急停未知/按下/释放三种状态到实际底盘与保压的发布订阅链路。

静态链路契约由 `tests/shell/test_estop_chain.py`（20 断言）固定，任何 QoS/门控/话题名漂移会使
该测试失败。行为级已测部分：shim 未知状态阻塞策略（`tests/regression/test_estop_unknown.cpp`）。

## 1. 链路总览

```
MCU (CAN s_stop 帧, data[3])
  └─ can_sensor_node (robot_bringup)
       发布 /e_stop  std_msgs/Int32
       QoS: KeepLast(1) + transient_local + reliable   ← 锁存（latched）
       构造时发布一次 0；之后每收到 MCU CAN 帧发布 data[3]
       ├─> [D] differential_drive_node（底盘，zlac_diff_drive_controller）
       │      订阅 QoS: depth 10 默认（volatile + reliable）
       └─> [N] aid_pure_pursuit_shim_controller（nav2 controller_server 插件）
              订阅 QoS: depth 1 + reliable + transient_local（参数 estop_transient_local=true）
              参数 estop_topic 默认 "e_stop"（controller_server 无命名空间 → /e_stop）

  [H] opennav_docking（充电保压）—— **无任何 /e_stop 消费者（G-6，仍未闭合）**
       保压 tick 直接向 cmd_vel 发布 dock_charging_holding_velocity（默认 -0.015 m/s）
```

## 2. 三种状态 × 三个消费者

| 状态 | [D] 底盘 differential_drive_node | [N] shim（nav2 速度输出） | [H] docking/保压 |
|---|---|---|---|
| **按下**（data==1） | 锁存 `estop_active_`；保存急停前电机模式；速度模式 + 零速刹车（`estop_brake_duration_` 参数，控制环持续发零速）；到时 `motor_controller_->disable()` = **chassis_stop（电机下使能，轴自由）**；`setSpeed` 及所有 cmd_vel 路径被 `estop_active_ \|\| motor_released_` 门控 | `policy_.event(1)` 原子锁存 → `blocked()==true`，下一个计算周期重置速度种子；输出前二次检查锁存 | **无消费者**。保压 tick 照常发布 cmd_vel，只有底盘侧门控兜底（G-6） |
| **释放**（data==0） | 未激活则忽略；否则重置命令状态、恢复急停前电机模式并重新使能（velocity 模式补 enable） | `event(0)` 解除阻塞 | 无消费者 |
| **未知** | 两种含义：(a) **未知值**（非 0/1）：`Ignoring unsupported /e_stop value: %d` WARN，状态不变（源码已证，行为实机 UNTESTED）；(b) **未知初始态**（启动后未收到消息）：`estop_active_` 默认 false = **当作已释放** —— 见 E-1 | (a) 未知值：非 0 即阻塞（`!= 0`）；(b) 未知初始态：`estop_state_{-1}`，**阻塞输出**，直到显式收到 0（行为已测） | 无消费者 |

## 3. QoS 兼容性矩阵（对软急停功能是硬约束）

| 发布方 | 底盘 [D]（volatile） | shim [N]（transient_local） |
|---|---|---|
| can_sensor_node（transient_local） | ✅ | ✅（含启动回放） |
| `ros2 topic pub` 默认（volatile） | ✅ | ❌ **不兼容，消息到不了 nav2** |
| `ros2 topic pub --qos-durability transient_local --qos-reliability reliable` | ✅ | ✅ |

**E-4（对 e_stop 软急停开发直接生效）**：通过 SSH 手工发布软急停时，默认 QoS 只能刹住底盘
（[D] 兜底，电机最终 disable），但 nav2 控制器（[N]）**收不到**。正确命令：

```bash
ros2 topic pub --once --qos-durability transient_local --qos-reliability reliable \
  /e_stop std_msgs/msg/Int32 "{data: 1}"
```

（或持续发布 + `-w 0`；释放用 data 0 同样 QoS。）

## 4. 发现与未闭合项

| 编号 | 内容 | 等级 | 处置 |
|---|---|---|---|
| E-1 | 底盘初始态竞态：[D] 订阅 volatile，不参与锁存回放；若 MCU 在底盘节点启动前已报按下且 s_stop 帧非周期性，底盘启动后按"已释放"运行 | 中 | 离线无法判定 MCU 帧周期；G6 实机验证项：按住急停上电，观察底盘是否处于释放态。可选修复（后续轮）：[D] 订阅改 transient_local 并把初始未知态视为阻塞（对齐 [N] 语义） |
| E-2 | G-6 维持开放：保压/停靠链无 /e_stop 消费者，仅靠底盘门控兜底 | 中 | 结构上"最终 common path 在底盘"能刹住车；但 docking server 无感知：急停期间 hold tick 继续跑、计时器照走，释放后继续推充电桩。是否可接受由 Codex 裁定；修复方向：docking_server 订阅 /e_stop，按下即取消 hold tick 并让权 |
| E-3 | 未知值（非 0/1）各消费者行为不一致：[D] 忽略，[N] 阻塞（非 0 即堵） | 低 | 语义差异登记；建议约定"非 0 一律视为按下"，属后续轮 |
| E-4 | 软急停手工发布 QoS 约束（§3 矩阵） | 高 | 已给出正确命令；`docs/pre_g6_user_actions.md` 的 A 系列若含 e_stop 演练项需引用本节 |
| E-5 | 实机验证缺口（全部 UNTESTED）：按下→journal 出现 "Emergency stop activated" → 刹车 → "braking complete, motor released"；释放→模式恢复；未知值 WARN；按下态上电的 E-1 竞态；保压中按下急停的车体静止 | — | G6 前实机清单，见 §5 |

## 5. G6 实机验证清单（需现场，逐条对应 §4）

1. 按下急停 → `journalctl -u ros_launch` 出现 "Emergency stop activated, braking"，约 `estop_brake_duration_` 秒后 "Emergency stop braking complete, motor released"；期间推车确认轮自由。
2. 释放急停 → "restored previous motor mode"；遥控/导航恢复。
3. `ros2 topic pub /e_stop std_msgs/msg/Int32 "{data: 5}"` → 底盘 WARN "Ignoring unsupported"，车不动。
4. E-1 竞态：按住物理急停上电 → 观察底盘节点启动后 `estop_active_` 状态（日志/推车）。
5. 软急停（transient_local QoS，§3 命令）→ nav2 停止输出速度 + 底盘释放；再用默认 QoS 发一次 → 仅底盘停、nav2 照跑（复现 E-4，作为对照取证）。
6. 充电保压中按下急停 → 车体必须静止（底盘兜底验证 E-2 的实际效果）。

## 6. 证据边界

- 本文件全部结论来自源码静态核对（`tests/shell/test_estop_chain.py` 20 断言 + 人工复核），
  未连接机器人，未构建，未启动任何节点。
- `can_sensor_node` 的 MCU s_stop 帧周期（决定 E-1 竞态窗口）离线不可知，标注为实机取证项。
- PallasSDK/`Robot.h` 内的 e_stop 引用属臂驱动内部，未纳入底盘链路；如 Codex 要求可下轮补充。
