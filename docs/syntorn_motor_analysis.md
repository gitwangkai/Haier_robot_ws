# syntorn_motor：设备分支、包依赖、可选化与阻塞

> 更新（Codex，2026-10-27）：在原本地工作区 `install/lib/syntorn_motor/` 找到 ARM64 实体，
> 因而下文“本地所有位置没有可执行文件”的结论不再成立。候选仍未包含此实体；来源、依赖和安全
> 行为没有验收，不能据此放行。路径/哈希及边界见 [LOCAL_SAFETY_20261027.md](LOCAL_SAFETY_20261027.md)。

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
| 溯源链闭合（v1.0.46 OTA 原件比对） | **待用户材料** | rework_v6：`ef250b5` 导入的 35 文件已做逐文件 sha256 指纹（见子模块 `src/syntorn_motor/PROVENANCE.md`），且导入至今零漂移；取得 v1.0.46 OTA 包或现机 `install/syntorn_motor` tar 后可逐字节闭合 |
| 该包的构建 | **未测** | 无构建配方，G3 无法构建它；本文不声称"构建通过" |
| syntorn 硬件上的运行 | **未测** | 无硬件、无实现 |
| 真机 auto 探测结果 | **未测** | 需要 ROS 图与 CAN 硬件；G7 观测项 |
| 包清单一致性（`COLCON_IGNORE` 是否会漏装其它包） | **已覆盖** | 同目录另有 2 个 `COLCON_IGNORE`（G1 记录），G3 需按清单核对 |

处置建议：`COLCON_IGNORE` 保留（不改厂商来源），合并版在 syntorn 分支上"可用但不启动"；
G3 构建后由 G4 用 `ros2 pkg list` 核对 `syntorn_motor` 确实缺失且 bringup 仍能加载
（本轮的 S1/S2 已在不依赖 ROS 的前提下先证这一步）。

---

## 7. 设备适用边界（不越界声明）

包描述原文：**"ROS2 driver for Syntron DS/RS series dual-axis servo drive (CANopen CiA 301 and 402)"**。
厂商归属与硬件手册本轮未取证，只按描述引用，不做扩写。判断"能不能用"必须按硬件分支，不能按"都是电机驱动"类推：

| 硬件 | 协议/判据 | 本合并版的驱动 | 可用性 |
|---|---|---|---|
| **Syntron DS/RS 伺服** | CANopen CiA 301/402（SDO 读 `0x1000`/`0x4506` 有响应） | `syntorn_motor/differential_drive_node` | **不可用（阻塞）**：包无实现 |
| **ZLAC8015D** | 出厂 `0x1000` 返回 `0x43/0x4B/0x4F` 或 `0x80` | `zlac8015d_ros2/differential_drive_node` | 可用（源码在本工作区，未构建） |
| **DM 电机（当前底盘实跑）** | `dm_motor/motor_control_node` + `ros2socketcan_bridge` | 与 `chassis_driver.launch.py` **并行**被 include | 可用（生产在用） |

三条边界必须写清楚，否则会被误读：

1. **不能用 zlac 或 dm_motor 冒充 Syntron**：SDO 判据、报文布局、状态机都不同。合并版在
   `motor_type == syntorn` 且包缺失时**拒绝启动任何驱动**，而不是挑一个"最像的"。
2. **不能因为"包缺失但不影响当前底盘"就说没问题**：`chassis_driver.launch.py` 曾经因为
   无条件查找该包，会让**整个 bringup** 在 zlac 底盘上也起不来（§4.1）。修的是这个，不是实现。
3. **`auto` 探测仍可能选中 syntorn**：`_identify_motor()` 在节点 2 有任何响应时返回 `syntorn`
   （`chassis_driver.launch.py` 原逻辑，本轮未改）。若某台机器的 CAN 上恰有节点 2，
   合并版会走到"包缺失→不启动"，而不是退回 zlac。这是**有意的**（宁可不动，也不上错驱动），
   但需要在现场首启时用日志确认，不能假设它会 fallback。

## 8. 失败行为矩阵（缺实现时到底发生什么）

| 阶段 | 触发条件 | 行为 | 证据 |
|---|---|---|---|
| 构建 | `colcon build` | 该包被 `COLCON_IGNORE` 跳过，**不产生** `install/syntorn_motor`；构建本身不报错 | 仓库内 `COLCON_IGNORE`（子模块 `ef250b5` 引入） |
| launch 生成 | `generate_launch_description()` | **不再**查找该包 → 正常返回 | `test_syntorn_optional.py` S1/S2 |
| 设备选择 | `chassis_motor_type=syntorn` 或 `auto` 判为 syntorn | 记录 `Chassis driver package for syntorn is not installed (...); no driver started`，**0 个 Node** | S3 |
| 设备选择 | `chassis_motor_type=zlac` | 正常启动 1 个 Node，参数指向 zlac 配置 | S4 |
| 设备选择 | `auto` 探测失败 → `chassis_probe_fallback`（默认 zlac） | 按参数回退并打日志；`fallback=none` 时 0 个 Node | S5 |
| 运行期 | 若强行指定 syntorn 且包缺失 | 车体不会有差速驱动节点；`/e_stop → /chassis_stop` 重映射也就没有消费者 | 同上（没有 Node 就没有 remap 消费者） |
| 硬件 | 真 Syntron 伺服 | **无驱动可用** | 实现缺失（阻塞） |

**结论一句话**：合并版对 syntorn 的处理是"可选、可缺、缺了明确不启动"，而不是"可选、缺了偷偷换一个"。
真实实现仍然是发布阻塞项；本轮没有、也不会用桩代码或厂商二进制去冒充它。

---

## 9. 需要用户提供的材料（不伪造，缺什么写什么）

本轮把"追查实现"能做的都做完后，剩下的部分**只能在用户/供应商侧闭环**。逐项列出，
每项都写清"没有它会怎样"，以免被当成可选。

| 编号 | 需要的东西 | 为什么必须要 | 没有它的后果 | 谁能给 |
|---|---|---|---|---|
| S-1 | **现场是否存在 Syntron DS/RS 伺服的机器**：机型、出厂编号、数量 | 决定这个包是不是发布阻断项。若全现场都是 ZLAC/DM，缺实现只是"死代码"，不阻断 | 无法判定 B3 是"阻断"还是"可接受缺失" | 用户/现场 |
| S-2 | 该机型 CANopen 侧的**节点 ID 与 SDO 索引**（`0x1000` 返回什么、`0x4506` 是否为厂商自定义） | `chassis_driver.launch.py` 的 `auto` 探测靠"节点 2 有响应"判定 syntorn（原逻辑，本轮未改）；判据真伪只能靠手册 | `auto` 可能把非 Syntron 底盘误判成 syntorn，然后按设计"不启动任何驱动" | 供应商手册 |
| S-3 | **驱动源码或二进制**：谁写的、在哪、（若有）哪个 commit/分支 | 没有实现就不能声明支持该硬件 | 该机型在 G6 后无驱动可用 | 供应商/原开发者 |
| S-4 | 该驱动**报文与状态机说明**：PDO 布局、使能顺序、故障码 | 即使拿到二进制，也需要它做 G7 验收判据 | 只能"能转就行"，无法判定安全行为 | 供应商 |
| S-5 | 是否接受**"包缺失时明确拒绝启动"**作为发布状态（当前实现） | 这是有意的失败姿态，需要产品确认 | 若产品要求"缺了就退回别的驱动"，代码要改，且与"不换错驱动"原则冲突 | 产品/Codex |
| S-6 | `syntorn_motor` 的**许可证与再分发条件** | 若将来把二进制放进仓库需合规 | 不能入库，只能现场安装 | 供应商 |

### 9.1 当前实现的确切边界（再说一次，避免误解）

- 包在仓库内存在（`src/aid-ros-driver/src/syntorn_motor/`），但**没有 `CMakeLists.txt`、没有 `.cpp`**，
  只有 `package.xml` 与说明；构建时被 `COLCON_IGNORE` 跳过（子模块 `ef250b5` 引入）。
- `chassis_driver.launch.py` 已改为**惰性解析**：缺包时只在该设备分支报错并**不启动任何驱动**（不换厂商）。
- 生产上跑的底盘是 `dm_motor/motor_control_node`（`install/dm_motor/lib/dm_motor/`），
  与 syntorn 无关；`pgrep -af 'syntorn'` 无进程（`workbuddy/G2/rework_v1/evidence.md` §3.3）。
