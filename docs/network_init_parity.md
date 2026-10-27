# 冷启网络初始化：工厂原脚本与合并版逐项对照

Codex 在 G2 rework_v1 复核中的第 2 项要求：**「网络初始化原脚本的 Android 原始广播、机型分支、
等待及失败语义逐项对照，不得以 `ip addr add` 声称等价；保留经确认的初始化逻辑，用隔离桩测试，
不在实机执行。必需网络/守护失败必须阻止节点启动并记录原因；未验证的网络语义标阻塞，实机冷启留 G7。」**

本文就是那张对照表。被测对象：`scripts/haier_net_init.bash`（合并版）。
参照对象：`src/robot_bringup/script/ros2_robot_start.bash`（工厂受控脚本，行号按该文件当前版本）。

> **rework_v1 的错误**：旧版用 `ip addr add <cidr> dev <iface>` 复刻 eth1/eth0，并在文档里
> 声称"复刻工厂冷启"。这是错的：`ip addr add` 只加地址，不带网关/DNS，不走 Android 网络服务，
> 也没有原脚本的 15×3 s 重试与"任一 inet 即成功"的判定。旧版已被整体替换，不是修补。

---

## 1. 逐项对照

| # | 工厂原行为（行号） | 合并版实现 | 判定 |
|---|---|---|---|
| P1 | `sleep 15`（L3）开机即等待 Android 网络服务与 USB 网卡就绪 | `SETTLE`，apply 默认 15，report 默认 0（`HAIER_NET_SETTLE_SECONDS` 可覆盖） | 等价（apply）／刻意不等价（report，见 D-1） |
| P2 | `detect_dvt2_hardware()`：`lsusb \| grep -q 'eba4:1303'`（L176-178） | 同一条命令、同一个 ID | 等价 |
| P3 | 非 DVT2 分支：先 `remove eth3`、`remove eth4`，再 `ensure eth1`、`ensure eth0`（L189-197） | 顺序、接口、字符串完全一致 | 等价 |
| P4 | DVT2 分支：先 `remove eth0`、`remove eth1`，再 `ensure eth4`、`ensure eth3`（L180-188） | 顺序、接口、字符串完全一致 | 等价 |
| P5 | 广播字符串原文：`ia:s,ip:192.168.3.120,sm:24,gw:192.168.3.1,dns1:114.114.114.114,dns2:8.8.8.8`（L186/188/194/196） | 逐字符相同（含 `ia:s`、字段顺序、DNS 值） | 等价 |
| P6 | 现场网段原文：`10.251.251.120/24`、网关 `10.251.251.1` | 逐字符相同 | 等价 |
| P7 | 发送方式：`and am broadcast -a a.e.c --es "${iface}" "${raw}"`（L136、L167） | `_send_broadcast()` 用 `${BROADCAST_PREFIX}`，默认值就是字面 `and`；未改成 `am broadcast` | 形式等价，**语义未验证**（D-2、U1） |
| P8 | `ensure` 循环：最多 15 次，每次发送后 `sleep 3`（L88-141） | `ENSURE_ATTEMPTS=15`、`RETRY_SLEEP=3`，顺序相同 | 等价 |
| P9 | `ensure` 成功判定：**只要出现任意 `inet`** 即成功，不校验目标地址（L126-130） | `iface_has_ipv4()` 判 `inet `，不校验目标地址 | 等价（刻意保留原判定，虽然比"地址正确"宽松） |
| P10 | `remove` 循环：最多 10 次，网卡不存在→成功；已无 IPv4→成功；否则发 `ia:d` + `sleep 3`（L147-173） | 三个前置判定与循环次数一致 | 等价 |
| P11 | `remove` 超时只 `WARN`，返回 1 但调用方忽略（L171-172） | 返回 1、记 `WARN`，不阻塞（与原一致） | 等价 |
| P12 | `ensure_iface_ip()`（L82-115）定义了但**从未被调用**（eth2 的 `ifconfig` 在 L204-210 被注释掉） | 未移植该死代码；合并版**不设置 eth2 地址** | 等价（都不设） |
| P13 | eth2 由 `eth2_ip_guard.service` 负责，`ensure_systemd_service_running` 安装/启用/重启（L28-80、L200） | `ensure_guard_service()` 复刻同序：缺则 `cp`→`daemon-reload`→`enable`→`restart`；已同则跳过 | 等价（步骤一致），差异见 D-4 |
| P14 | 单元文件路径取自脚本同目录（`SCRIPT_DIR/${SERVICE}`） | 取 `HAIER_GUARD_SCRIPT` 同目录的单元；找不到 → 阻塞并给原因 | 等价 + 更严格 |
| P15 | `/dev/shm` 三个段 `rm -f`，无判断、无输出（L202-203） | 同名三条，apply 下无条件 `rm -f`（report 只打印） | 等价 |
| P16 | `eth1-static-ip.service` 只查看不接管（原脚本里没有该逻辑，现场由运维单元负责） | report-only 打印 enabled/active，不写 | 不冲突 |
| P17 | 失败语义：`ensure`/`remove` 返回 1 **被忽略**，脚本继续往下启动（L180-200 无 `set -e`，返回值未检查） | 必需项失败/漂移/缺失 → `_rc=1` → **`start_unified` 拒绝启动**并记录原因；**rework_v6 起该阻断适用于一切非 dry-run 模式（report 含内）** | **刻意不等价**（D-5） |

---

## 2. 刻意偏离（每条都要 Codex 裁定）

### D-1 report 模式不 sleep 15
工厂脚本没有"只读模式"，每次启动都等 15 s。合并版把等待放在 apply 分支：report 是计划模式，
无人值守的 `--dry-run` 不应阻塞 15 s。apply 与工厂一致。

### D-2 保留字面 `and` 前缀，不做"修正"
原脚本执行的是名为 `and` 的程序，参数是 `am broadcast -a a.e.c ...`。`and` 是否是机器人上
真实存在的命令**从未被验证**（G2 无实机权限）。两种可能都会改变结论：

- 若 `and` 存在：广播真的发出，原逻辑成立；
- 若不存在：shell 报 command not found，脚本无 `set -e`，仍继续 → 每接口空转 15×3 s，
  地址由别的机制提供（`device_init.sh` 的 `ifconfig` 或运维手工）。

合并版因此**原样保留** `and`，并把前缀做成单点开关 `HAIER_NET_BROADCAST_PREFIX`，
不擅自"修好"。见 §5 U1/U5。

### D-3 网卡不存在时不再空转 15 次
工厂对不存在的接口也发 15 次广播，然后返回 1（被忽略）。合并版的规则是：
**接口存在 → 必须配置成功（按必需/可选项判定，必需项失败即阻塞）；接口不存在 → 记录 ABSENT，
**可选**接口不阻塞，**必需**接口阻塞（rework_v6 起：必需网段没有任何可配置的载体，照常启动
等于盲启；可选接口缺失维持不阻塞，否则现场 eth0/eth3 缺失会阻断每一次冷启）。**
这与工厂"最终继续"的结果不同（工厂连必需网段缺失也继续），属于**刻意不等价**，见 D-5。

必需/可选的划分：

| 接口 | 网段 | 分类 | 依据 |
|---|---|---|---|
| eth2 | 192.168.158.15/24 | 必需（由 guard 单元负责） | 雷达 + aurora930 视觉网段；`eth2_ip_guard.service` 的 `ExecStart` 参数写死该地址 |
| eth1 / eth4 | 192.168.3.120/24 | 必需 | 工厂广播字符串与 `device_init.sh` 的 `ifconfig eth1` 都是这个地址；服务/调试网段 |
| eth0 / eth3 | 10.251.251.120/24 | 可选 | 字段网段，现场使用与否未确认 |

> **证据强度说明（不要过度引用）**：rework_v1 `evidence.md` §1.4 有一行
> "实测站点状态（2026-10-27 15:53，boot 81a5178b）：eth1 UP 192.168.3.120/24、eth2 UP …、wlan0 UP …"，
> 但**该行没有附原始命令输出**，G1 execution_v3–v6 的日志里也检索不到这些地址。
> 本轮无实机权限，无法复核，因此上述分类**不以该行成立为前提**：分类只影响
> "接口存在但拿不到地址"时的处置，而"接口不存在"一律不阻塞（见上）。
> 现场真实的接口清单与地址，需在 G7 冷启时用 `ip -brief addr` 一次性取证并回填本节。

### D-4 guard 单元失败从"只打印"改为"阻塞"
工厂 `ensure_systemd_service_running` 在 cp/enable/restart 失败时 `return 1`，但调用方不看返回值，
于是 eth2 没起来也照样启动节点。合并版把"systemd 可用但操作失败"和"systemd 不可用"都记为阻塞原因。
另外新增两条更严格的前置：单元源缺失、单元仍是未渲染模板（含 `@HAIER_WS@`）→ 阻塞，
避免把 `ExecStart=/bin/bash @HAIER_WS@/...` 这种必然失败的单元装上去。

### D-5 必需失败阻止启动（Codex 明确要求；rework_v4 收窄到 apply；**rework_v6 恢复全域阻断**）

**rework_v6 撤回说明（覆盖以下收窄段）**：rework_v6 指令明确"启动脚本必要网络初始化和守护检查
失败必须阻断"。据此撤回 rework_v4 的收窄：**阻断适用于一切非 dry-run 模式（report 含内）**。
理由：report 模式下的必需项发现不是"与本次启动无关的漂移"——生产冷启本就依赖工厂广播把必需
网段配好，report 发现缺失即说明该网段在本次启动中确实不可用，继续启动等于盲启。报告类发现
（可选网段缺失、eth1-static-ip 运营单元状态）仍只记录，不阻断。dry-run 永不阻断：它输出
`PLAN-WOULD-BLOCK` 并退出 0（只读计划，不是启动）。

~~**收窄说明**（rework_v4，已被上文撤回）~~：阻断只发生在 `apply` 模式……

- 工厂：网络没配好也启动节点（底盘/雷达可能起不来，但节点照跑）。
- 合并版：必需项失败 → `start_unified` 打印 `BLOCKED: network init failed (rc=..)` 并退出 1，
  不启动任何节点。

代价：若现场某台机器的 eth1 真的坏了，合并版会"不启动"而不是"带病启动"。按 G2 的安全标准
这是期望行为；但它与工厂的可观测行为不同，必须在 G6 前由 Codex 与现场确认。

### D-6 apply 需要显式确认未验证语义
`HAIER_NET_INIT=apply` 在没有 `HAIER_NET_ACK_UNVERIFIED=1` 时直接拒绝（退出码 3），并列出 U1–U4。
这是为了防止在 G6 部署时"顺手 apply"一段从未被验证过的广播逻辑。G7 现场冷启时由操作者显式确认。

---

## 3. 只读闸门（Codex 第 1 项）

三层，任一层都能独立拦住写入：

1. `start_unified.bash`：`--dry-run` 时把 `NET_MODE` 强制改成 `report`，并传 `HAIER_NET_READONLY=1`；
   `HAIER_NET_INIT` 只接受 `report|apply|off`，其它值（含 `APPLY`、`" apply"`、空串以外的一切）
   在**任何动作之前**以退出码 2 拒绝。
2. `haier_net_init.bash`：`READONLY=1` 时把 `apply` 降级为 report；所有写入点都过 `_write_allowed()`。
3. `haier_net_init.bash`：非法模式退出 2；未确认 apply 退出 3。这两种情况都在任何读取/写入之前返回。

隔离桩测试见 `tests/shell/test_net_init_stub.sh`：7 种参数组合 × 8 种 `HAIER_NET_INIT` 取值
（含 `apply`、`APPLY`、`" apply"`、`garbage`、空串），共 40 次运行，每次断言
`ip addr add / ip link set / systemctl(写) / 广播(and/am) / rm / cp / ros2 launch` 全部为 0 次。

---

## 4. 原脚本里被判定为"死代码/未生效"的部分

| 行 | 内容 | 判定 |
|---|---|---|
| L82-115 | `ensure_iface_ip()` | 定义但无调用点（唯一调用方是 `eth2_ip_guard.bash` 自己的副本） |
| L204-210 | `while ip addr show eth2 ...` 等待循环、`ifconfig eth2 ...` | 已注释 |
| L217-219（原版） | 硬编码 `/home/aidlux/Haier_robot_ws` | 已由工作区解析替换（G2 上一轮） |

---

## 5. 未验证项（阻塞，不是"已通过"）

| 编号 | 未验证内容 | 为什么阻塞 | 谁来关 |
|---|---|---|---|
| U1 | `and am broadcast` 中 `and` 是否是机器人上的可执行命令 | 决定广播到底发没发出，直接决定原逻辑是否成立 | G7 冷启 + journal |
| U2 | Android 侧 `a.e.c` 广播的处理时延（`sleep 3` 是经验值） | 太快会"轰炸"网络服务，原注释说会导致卡死 | G7 |
| U3 | 广播是否真的把 `gw`/`dns1`/`dns2` 落进内核 | 只知道 `ip addr add` 不等价，不知道广播等价于什么 | G7（`ip route`、`resolvectl`/`getprop`） |
| U4 | DVT2 分支（eth4/eth3）从未被观测执行 | 现场机器不是 DVT2 | G7 或 DVT2 机器 |
| U5 | **已关闭（rework_v4）**：原表述为“生产入口正文未取证”。`start_codeup.bash` 全文已从归档 `antigravity/G1/robot_backups/untracked/` 取到（sha256 `b2105c43…`，14 行），其中没有任何网络命令 | 结论：**生产冷启不做任何网络初始化**，本脚本的广播不是“保留”，是新增 | 归档副本 + `docs/cold_boot_service_audit.md` §6 |
| U6 | `eth0/eth3` 在本机不存在，该网段在合并版里从未被实际配置过 | 与 U4 同类，属"代码存在、路径未跑" | G7 |

结论：合并版**携带**了工厂网络逻辑的逐项移植，**不宣称**它与现场冷启行为等价。
等价性只能在 G7 用一次受控冷启证明。这与 Codex"未验证的网络语义标阻塞，实机冷启留 G7"一致。

**rework_v6 补充（离线可证的部分）**：`tests/shell/test_broadcast_parity.py`（26 断言）从工厂脚本与
移植脚本**双向解析**并证明——(1) 4 条广播字符串逐字节一致（eth0/1/3/4）；(2) 调用模板
`and am broadcast -a a.e.c --es` 逐字节一致，前缀保留字面 `and`；(3) 双方广播路径函数内零
`ip addr add`/`ip link set`，工厂里的 `ensure_iface_ip`（含 `ip addr add`）确认为**零调用点死代码**，
一旦被接回本测试即失败；(4) 双方读侧同样只用 `ip -4 addr show`/`ip link show`（读法相同，无假设）；
(5) 重试预算 15/10/3 一致。**范围界定**：`src/robot_bringup/script/eth2_ip_guard.bash` 对 eth2
（192.168.158.15/24）合法使用 `ip addr add`，工厂冷启经 systemd 单元依赖它——该路径原样安装、
未被移植改写，不属于"广播 vs ip"等价性问题的范围。U1–U4 仍须 G7 现场取证。

---

## 6. 隔离测试覆盖了什么

`tests/shell/test_net_init_stub.sh`（20 组断言，全部通过）：

- report 模式：读出漂移、打印"将要发送的命令"、零写入
- apply 未确认：退出 3、零写入
- apply + READONLY：降级为 report、零写入
- apply + 确认：真的走 15 次循环；桩模拟"广播后地址生效"，断言 eth1 用的是工厂广播字符串，
  且全程**没有出现 `ip addr add`**
- apply + 广播永不生效：2 次后超时 → `BLOCK eth1 broadcast timed out`
- DVT2 分支：先 `ia:d` 移除 eth0/eth1，再配 eth4（工厂字符串）；不断言 eth1 被配置
- `/dev/shm`：report 不打印 APPLY；apply 走到三个段的清理
- guard 单元 inactive：report 下即为阻塞原因

未覆盖（明确未测）：真实内核是否接受广播（U1–U3）、DVT2 实机（U4）、
真机 `rm` 的真实效果（本机沙箱拦截 `rm`，断言落在脚本自身的 APPLY 日志行上）。

---

## 7. rework_v4 的定位更正：这是**新增能力**，不是“保真移植”

U5 关闭（见上表）之后，本文件的定位必须跟着改，否则读者会以为合并版在“恢复”生产行为：

| 说法（rework_v2/v3） | 更正（rework_v4） |
|---|---|
| “冷启网络初始化逐项移植自工厂脚本” | 逐项对齐的对象是工厂树 `ros2_robot_start.bash`，它**不在**生产冷启链上 |
| “合并版保留了冷启网络语义” | 生产冷启**没有**网络语义可保；本脚本是**新增**的可选步骤 |
| “`--systemd` 时默认 apply” | 默认 **report**；`apply` 必须在 unit 里显式声明 |
| “必需失败阻断启动” | 仅 `apply` 模式阻断；`report` 只记录 |

保留这套代码的理由不是“等价”，而是它把一段**分散在工厂树里、当前没有任何调用者**的配置逻辑
收敛成可测、可关、可审计的一处。将来若现场确认需要它（U1–U6 在 G7 关闭），打开一个环境变量即可，
不必再改代码；默认关闭保证 G6 首启不比现状多任何一个副作用。

### 7.1 打开它的前提（写死在这里，避免“顺手开”）

1. G7 已用一次受控冷启证明 `and` 是机器人上的可执行命令、广播真的改地址（U1/U3）；
2. 已确认 eth1/eth0 当前**由谁**配置（G-2），否则两套机制会互相覆盖；
3. `HAIER_NET_ACK_UNVERIFIED=1` 只在上述两项完成后才允许出现在 unit 中；
4. 该改动本身要重新走一次复核，不能夹带在其它变更里。
