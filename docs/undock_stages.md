# 脱桩阶段、超时与速度所有权（rework_v6 item3）

> 更新（Codex，2026-10-27）：下文保留的是 rework_v6 历史契约，关桩失败继续、禁充超时继续、
> BMS 未停止仍成功等行为已改为失败；取消覆盖新增等待阶段，期限改用单调时钟。
> 新实现与方法夹具证据见 [LOCAL_SAFETY_20261027.md](LOCAL_SAFETY_20261027.md)。
> 不得按历史表格判断当前候选已通过或仍保留旧成功判据。

状态：客户端决策**行为已测**（`tests/regression/test_dock_outcome_policy.cpp`，45 断言驱动
`ClassifyUndockCall` 取消矩阵与保压定时器）；服务端阶段/所有权为**源码级契约已固定**
（`tests/shell/test_undock_stages.py`，26 断言），ROS 图上的实际执行 UNTESTED，见 §5。

## 1. 服务端阶段（docking_server.cpp `undockRobot`）

| # | 阶段 | 语义 | 超时/上限 | 退出方式 |
|---|---|---|---|---|
| 0 | 入口 | `stopChargingHolding()`：保压 tick 先停并补发零速——**cmd_vel 所有权先归还，然后才开始动** | — | — |
| 1 | 关桩电源（可选） | `closePile()` 失败仅 WARN，继续离开 | — | 继续 |
| 2 | 禁充 | `dock->disableCharging()` 重试 | **5.0 s** | 超时 WARN "proceeding with undock anyway"，**继续** |
| 3 | 直线退出 | 严格零旋转，`vx=clamp(0.25*remaining, 0.035, 0.060)` m/s | `goal->max_undocking_time`（action 默认 **30.0 s**） | 超时 → **先发零速** → `FailedToControl` |
| 3a | 取消/抢占 | `checkAndWarnIfCancelled/Preempted` 每圈检查 | — | **发零速** → `terminate_all` → return |
| 3b | 到位 | 行距 ≥ `undock_distance_`（0.20 m） | BMS 停充确认 **2.0 s** | 未确认降级 WARN "assuming detached"；成功 → 发零速 → `succeeded_current` |
| 4 | 异常收尾 | TF/DockNotValid/FailedToControl/通用异常 | — | catch 后统一 **发零速** → `terminate_current` |

**零速冲刷不变量**：除"入口服务器不可用/入口已取消"（尚未发布任何速度）外，每条退出路径
在释放 action 之前都先 `publishZeroVelocity()`——docking 不会把运动命令的尾巴留给 nav2。

## 2. 客户端应答预算（auto_docking.cpp `Undock()`）

| 阶段 | 等待 | 应答后行为 |
|---|---|---|
| 服务器可用 | 5 s | 不可用 → `kServerUnavailable`，失败（无 goal 可取消） |
| send_goal 应答 | 5 s | 未应答 → `kGoalSendUnanswered`（goal 可能已被服务器接受，但句柄未回——**不取消**，无句柄可取消） |
| goal 句柄 | — | 拒绝（null）→ `kGoalRejected` |
| result 应答 | 35 s | 未应答 → `kResultUnanswered` → **`async_cancel_goal`（2 s 应答窗）** 再报失败（D-9） |
| result 到达 | — | `UndockResultIsSuccess`：code SUCCEEDED ∧ result 非空 ∧ result->success 三者与 |

已知边界（登记，非缺陷）：send-goal 应答超时时 goal 可能在服务端仍活着，客户端拿不到句柄、
无法取消；缓解是服务器端每圈检查取消/抢占（§1 3a）+ 30 s 硬超时（§1 3）。

## 3. 速度所有权（cmd_vel ownership）

cmd_vel 的发布者共三个：docking_server（`vel_publisher_`，QoS 1）、nav2 controller_server、
sensor_diagnostics（诊断脚本用）。互斥靠约定，不变量如下（均已入静态契约测试）：

1. 保压 tick 只在 `charging_holding_active_ ∧ vel_publisher_->is_activated()` 时发布（行为已测）。
2. 保压超时先发零速再退出 tick。
3. undock 入口先停保压（含零速冲刷）。
4. undock 所有运动退出路径先发零速（§1）。
5. undock 期间 controller_server 无活动任务不发布；undock 结束后 nav2 的下一个
   `computeVelocityCommands` 自然接管——无需显式"交接"命令。

## 4. 结果错误码

`UndockRobot.action`：NONE=0、DOCK_NOT_VALID=902、FAILED_TO_CONTROL=905、UNKNOWN=999。
映射：DockNotValid→902；FailedToControl→905；DockingException 与 std::exception→999。

## 5. UNTESTED（需实机，G6 清单）

- 30 s 硬超时实际触发（人为阻塞退出路径）→ 观察零速冲刷 + error_code=905。
- send-goal 应答超时（停掉 docking server 但保留 action 服务名占用）→ 客户端 5 s 失败路径。
- result 应答超时（挂起服务器执行）→ 客户端 35 s 后取消 live goal，journal 出现
  "cancel requested (answered/no answer)"，服务端收到取消并 `terminate_all`。
- BMS 未停充 2 s 降级 WARN 的实机复现（拔 BMS 反馈）。
- nav2 接管平滑性：undock 成功后立即下发导航目标，观察速度从零启动、无跳变。
