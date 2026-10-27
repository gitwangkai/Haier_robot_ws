# syntorn_motor：设备分支、包依赖、可选化与阻塞

Codex 在 G2 rework_v1 复核中的第 4 项要求：**「`syntorn_motor` 未提供实现，按设备分支和
package 依赖分析是否可选化及不影响现网，缺真实实现保持阻塞，不伪称构建通过。」**

结论先行：

- **缺实现是既成事实，且是阻塞项**：0 个 `CMakeLists.txt`、0 个 `.cpp`、0 个可执行文件。
  合并版**不宣称**具备 Syntron DS/RS 伺服能力，**不宣称**该包构建通过。
- **它却是一个硬依赖**：`chassis_driver.launch.py` 在 `generate_launch_description()` 里无条件
  `get_package_share_directory('syntorn_motor')`。G3 干净构建不会产出 `install/syntorn_motor`
  （`COLCON_IGNORE`），因此**整个 bringup 会在该 launch 文件抛 `PackageNotFoundError` 而失败**——
  与"底盘用的是 zlac/dmmotor"无关。rework_v1 的"COLCON_IGNORE 保留，不影响 G3 构建"是错的，
  它只保证"构建不报错"，不保证"启动不失败"。
- 修法：把查找改为**惰性**（只在真的选到 syntorn 时解析），选不到就**明确报错、不启动任何驱动**，
  绝不静默换成另一个厂商的驱动。这样 syntorn 变为可选，且现网行为不变。

---

## 1. 依赖图（都是可核对的调用点）

```
robot_timer.launch.py:16            -> sensor_driver.launch.py      （无条件 include）
sensor_driver.launch.py:74-76       -> chassis_driver.launch.py     （无条件 include）
chassis_driver.launch.py:189-191    -> get_package_share_directory('syntorn_motor')   ← 原实现
chassis_driver.launch.py:170        -> Node(package='syntorn_motor', executable='differential_drive_node')
robot_bringup/package.xml:39        -> <exec_depend>syntorn_motor</exec_depend>
```

`exec_depend` 只影响 rosdep/运行期声明，不阻塞构建；真正致命的是 `generate_launch_description()`
里的那次无条件查找——它在**加载 launch 时**执行，早于任何设备探测。

## 2. 设备分支（`chassis_driver.launch.py`）

| 取值 | 行为 | 合并版是否可用 |
|---|---|---|
| `chassis_motor_type=zlac` | 用 `zlac8015d_ros2/differential_drive_node` + zlac 配置 | 可用（源码在子模块 `zlac_diff_drive_controller`） |
| `chassis_motor_type=syntorn` | 用 `syntorn_motor/differential_drive_node` + syntorn 配置 | **不可用：包与可执行文件都不存在** |
| `chassis_motor_type=auto`（默认） | 通过 `ros2socketcan_bridge` 的 `/CAN/<if>/receive|transmit` 发 SDO 读，按响应判厂商：节点 2 有响应 / 节点 1 的 `0x4506` 命中 `0x43/0x4B/0x4F` → syntorn；`0x80` 或 `0x1000` 命中 → zlac；都无 → 用 `chassis_probe_fallback`（默认 `zlac`） | 可用，但若真的探测成 syntorn，则落入"包缺失"分支——现在会**明确报错不启动** |

判厂商靠的是 CANopen SDO（CiA 301/402）应答差异，这是"设备分支"的实际含义：
syntorn 与本项目实际的 dm_motor 底盘**不是同一套协议路径**，不能因为"都叫电机驱动"就互相替代。

## 3. 运行期事实（来自既有取证，不是推断）

| 证据 | 内容 |
|---|---|
| `workbuddy/G2/rework_v1/evidence.md` §3.3 | 生产上 `pgrep -af 'syntorn\|dm_motor\|motor_control'` 无 syntorn 进程；systemd CGroup 树内亦无 |
| 同上 | 底盘 CAN 链在跑的是 `install/dm_motor/lib/dm_motor/motor_control_node` 与 `install/ros2socketcan_bridge/lib/ros2socketcan_bridge/ros2can_bridge` |
| `src/robot_bringup/launch/sensor_driver.launch.py:103-105` | `dm_motor.launch.py` 与 `chassis_driver.launch.py` **同时**被 include |
| G1 execution_v6（201 文件厂商实体保全） | 0 命中 syntorn_motor 实现 |

**未验证**：生产上 `chassis_driver.launch.py` 的 zlac 节点是否真的起来了（既有进程取证没有覆盖
`differential_drive_node`）。这属于 G7 观测项，不在 G2 结论里冒充。

## 4. 改动（最小、可回滚）

`src/robot_bringup/launch/chassis_driver.launch.py`

- 删除 `generate_launch_description()` 里预构造的 `config_files` 字典（它同时要求两个包都存在）。
- 新增 `_driver_config_path(motor_type)`：只在选中驱动时解析对应包的 share 路径。
- `_launch_selected_driver()` 里用 `try/except (PackageNotFoundError, LookupError)` 包住解析：
  包缺失 → 记录 `Chassis driver package for <type> is not installed (...); no driver started`，
  **不构造 Node**，也**不回退**到另一厂商。
- `OpaqueFunction` 不再传 `kwargs`（`config_files` 已不存在）。

没有改动：探测逻辑、SDO 常量、`chassis_probe_fallback` 默认值、`/e_stop → /chassis_stop` 重映射、
`ros2socketcan_bridge` 节点的参数与 `taskset -c 7` 前缀。

## 5. 验证（隔离，无 ROS、无硬件）

`tests/shell/test_syntorn_optional.py`：用桩模块（`ament_index_python`、`launch`、`launch_ros`、
`rclpy`、`can_msgs`）直接 import **真实的** launch 文件并调用 `generate_launch_description()`
与 `OpaqueFunction`。9 项断言全部通过：

| 编号 | 断言 | 结果 |
|---|---|---|
| S0 | 以 `a3f86ae` 里的**修复前**文件作对照，在只有 zlac 的环境下抛 `PackageNotFoundError` | PASS（证明确实是原来那条路会炸） |
| S1 | 修复后，只有 `zlac8015d_ros2` 时 `generate_launch_description()` 正常返回 | PASS |
| S2 | 生成阶段**不再查找** `syntorn_motor`（查找记录为空），zlac 也改为惰性 | PASS |
| S3 | 请求 syntorn 但包不存在：0 个 Node，日志明确写 "not installed ... no driver started" | PASS |
| S4 | 请求 zlac 且包存在：1 个 Node，参数里是 zlac 的配置文件路径 | PASS |
| S5 | auto + 探测失败：按 `chassis_probe_fallback` 回退并打日志；`fallback=none` 时 0 个 Node | PASS |

复现：

```
python3 tests/shell/test_syntorn_optional.py \
  --control <a3f86ae 版本导出的 chassis_driver.launch.py>
```

## 6. 仍然是阻塞 / 仍未测

| 项 | 状态 | 说明 |
|---|---|---|
| Syntron DS/RS 真实驱动实现 | **阻塞** | 工作区、工厂树、`vendor_1_0_52`、v1.0.52 实体保全均无。需从厂商或 v1.0.46 OTA underlay 取回源码并补 `CMakeLists.txt` |
| 该包的构建 | **未测** | 无构建配方，G3 无法构建它；本文不声称"构建通过" |
| syntorn 硬件上的运行 | **未测** | 无硬件、无实现 |
| 真机 auto 探测结果 | **未测** | 需要 ROS 图与 CAN 硬件；G7 观测项 |
| 包清单一致性（`COLCON_IGNORE` 是否会漏装其它包） | **已覆盖** | 同目录另有 2 个 `COLCON_IGNORE`（G1 记录），G3 需按清单核对 |

处置建议：`COLCON_IGNORE` 保留（不改厂商来源），合并版在 syntorn 分支上"可用但不启动"；
G3 构建后由 G4 用 `ros2 pkg list` 核对 `syntorn_motor` 确实缺失且 bringup 仍能加载
（本轮的 S1/S2 已在不依赖 ROS 的前提下先证这一步）。
