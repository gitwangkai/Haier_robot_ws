# 冷启链与生效服务：只读取证复核（rework_v3）

Codex 在 rework_v2 复核中要求：**「只读审查现网完整有效服务/drop-in 及冷启链，不做断电/广播/服务变更」**。

## 0. 方法与边界（先说明能做到什么）

本轮**没有连接机器人**。原因两条，都在用户本轮限制内：

1. 无新增实机读取授权，且明确禁止"操作服务网络"；
2. 用户要求"不读取输出或更改任何凭据"——现有实机取证的通道是带口令的 SSH 封装，读取它会触碰凭据。

因此本文是对**既有归档取证**的只读复核：每条结论都给出处，凡出处在归档里找不到原文的，一律标为缺口，
不做推测性补全。**本轮没有新增任何实机事实。**

出处简称：

| 简称 | 归档文件 |
|---|---|
| E-v3 | `workbuddy/G1/execution_v3/evidence.md` §5.2、§199 |
| L-01 | `workbuddy/G1/execution_v3/logs/01_robot_collect1.log`（2026-10-27 14:43:25，boot `81a5178b`） |
| EV3 | `workbuddy/G1/evidence_v3.md` §ros_launch 定义 |
| RW1 | `workbuddy/G2/rework_v1/evidence.md` §1.1（`haier_rrt_env.bash` 全文） |

采集时刻：2026-10-27 14:43–14:54，宿主 `aidlux`，boot id `81a5178b-a578-4f30-b67c-8dc65309c2f6`。

---

## 1. 生效服务清单（L-01 §B，逐条原文）

| unit | enabled | active | 与冷启链的关系 |
|---|---|---|---|
| `ros_launch` | enabled | **active**（MainPID 461，NRestarts 0，ActiveEnter 10:46:02） | 唯一的 ROS 入口（经 drop-in） |
| `haier-rrt` | enabled | active | 视觉/RRT 侧服务，非 ROS 图入口 |
| `robot-model` | enabled | active | 机型/模型相关，未纳入合并版 |
| `eth2_ip_guard` | enabled | **active** | **eth2 地址与守护**（合并版保留该单元） |
| `camera-relay` | enabled | active | 相机转发 |
| `ota_agent` | enabled | active | OTA 代理（本阶段不触碰） |
| `s01_relocalizer` | enabled | active | 自动重定位 |
| `zsl1-relay` | enabled | active | 中继 |
| `openclaw-gateway` | disabled | inactive | 未启用 |
| `vr-arm-control` | disabled | inactive | 未启用 |
| `aid_map_manager` | disabled | inactive | 地图管理，系统层禁用（合并版改由 map_manager 容错逻辑覆盖） |

`ss -tn state established '( sport = :22 )'` = 1（L-01 §A），即取证时仅一条 SSH，无并发审计进程。

---

## 2. 真正生效的 ExecStart 链（关键：unit 文件不是入口）

```
/etc/systemd/system/ros_launch.service            ← 厂商通用 unit
  └─ /etc/systemd/system/ros_launch.service.d/90-codeup.conf   ← drop-in，覆盖 ExecStart
       ExecStart=                                            （先清空）
       ExecStart=/bin/bash /home/aidlux/Haier_robot_ws_codeup/start_codeup.bash
       WorkingDirectory=/home/aidlux/Haier_robot_ws_codeup
            └─ start_codeup.bash（**未入库**，555 B，0755）
                 └─ source /home/aidlux/haier_rrt_env.bash（未入库）
                      ├─ /opt/ros/humble/setup.bash
                      ├─ /home/aidlux/Haier_robot_ws/install/local_setup.bash        （工厂树）
                      ├─ /home/aidlux/Haier_robot_ws_codeup/install/local_setup.bash  （旧生产树）
                      └─ /home/aidlux/RRT_ws/install/local_setup.bash
                 └─ ros2 launch robot_bringup robot_timer.launch.py
```

- drop-in 全文见 E-v3 §199；`ExecStart` 先置空再赋值是 systemd 覆盖语义的必需写法。
- `haier_rrt_env.bash` 全文见 RW1 §1.1（四层 underlay + `CYCLONEDDS_URI` 指向工厂树 + `HAIER_WS=_codeup`）。
- unit 本体另有 `StartLimitIntervalSec=0`、`Restart=on-failure`（EV3 §ros_launch 定义）。
- CGroup 进程树取证时 40+ 子进程（EV3），说明所有 ROS 节点都由该 unit 派生，没有第二个入口。

**结论（对 G6 的硬要求）**：合并版换 unit 时，必须**在同一次操作里删除 `90-codeup.conf`**。
只替换 `/etc/systemd/system/ros_launch.service` 而留下 drop-in，`ExecStart` 仍会被 drop-in 覆盖，
新入口永远不会执行——而且它们互不报错，只会"看起来换过了"。

---

## 3. 各网卡 / 设备在冷启时由谁负责

| 对象 | 负责者 | 出处 | 证据强度 |
|---|---|---|---|
| eth2 `192.168.158.15/24` | `eth2_ip_guard.service` → `eth2_ip_guard.bash eth2 192.168.158.15/24 2` | EV3 + 合并版保留的同源脚本 | **强**（unit 与脚本都在候选树内，`ExecStart` 参数写明） |
| eth1 `192.168.3.120/24` | **未知**（候选者见下） | — | **缺口 G-2** |
| eth0 `10.251.251.120/24` | **未知** | — | 缺口 |
| eth1-static `192.168.110.55/19` | `eth1-static-ip.service`（运维单元） | RW1 §1.4 提及 | 弱：unit 内容未取证 |
| CAN `can2`/`can3`（1 Mbit/250 kbit） | **未知** | `device_init.sh` 里有 `ip link set can2 up type can bitrate 1000000`，但该脚本需 `sudo` 手工执行 | **缺口 G-3** |

### G-2：eth1 到底谁配的

候选机制有三个，归档里都无法闭合成"生效"：

1. `ros2_robot_start.bash` 里的 `and am broadcast -a a.e.c --es eth1 ia:s,ip:192.168.3.120,...`；
2. `device_init.sh` 的 `sudo ifconfig eth1 192.168.3.120/24`（需人工）；
3. `eth1-static-ip.service`（地址是 `192.168.110.55/19`，**与 eth1 观测地址不一致**，可排除为该地址的来源）。

三者的地址都是 `192.168.3.120/24`（第 3 个不是），但**没有任何一条归档证据显示冷启时哪个真的执行了**。
这正是 rework_v2 §5 U1–U5 说的"广播语义未验证"，此处从"服务侧"再一次得到同样的结论。

### G-3：CAN 的 bitrate 由谁设

`device_init.sh` 是唯一写明 `can2=1000000`、`can3=250000` 的地方，但它是**需 sudo 的手工脚本**，
且不在 `ros_launch.service` 的 ExecStart 链上。取证时 `can2/can3` 都是 `ERROR-ACTIVE`（L-01 §F），
说明它们确实被配置过、且在工作——但**由谁在什么时候配的，归档没有记录**。
合并版**不接管 CAN 初始化**（保持原样），因此 G6/G7 必须确认 CAN 的配置者，否则一次冷启后
底盘可能起不来，而合并版没有任何代码会去配它。

---

## 4. 合并版与现网的差异（已消除风险 / 仍存风险）

| 项 | 现网 | 合并版（候选） | 状态 |
|---|---|---|---|
| 入口 | `start_codeup.bash`（未跟踪）+ drop-in | `start_unified.bash`（已跟踪）+ 模板 unit | 需在 G6 **同时删除 drop-in**，否则无效 |
| 环境 | 四层 underlay（ROS + 工厂 + 旧生产 + RRT） | ROS → 本工作区 install → RRT → vendor 兜底 | 已改，隔离测试覆盖 |
| vendor | 首位注入 `AMENT_PREFIX_PATH` | **末位兜底** | 已改，解析检查器可执行 |
| eth2 | `eth2_ip_guard.service` | 保留同一单元（模板化路径） | 等价（未实机） |
| eth1/eth0 | 广播（未证实执行） | 逐项移植的同一广播（未证实） | **阻塞**（U1–U6） |
| `/dev/shm` | 无条件 `rm -f` | 同 | 等价（抑制在沙箱内验证） |
| 其它 8 个 unit | 各自独立运行 | **不接管** | 明确：合并版只替换 `ros_launch`，其余保持现状 |

---

## 5. 未解决项（本轮新增登记，不删除）

| 编号 | 内容 | 影响 | 谁关 |
|---|---|---|---|
| G-1 | `ros2_robot_start.bash` 是否在生效链上：`start_codeup.bash` 只有 555 B，归档正文里**没有**网络初始化 | 合并版移植的广播可能对应一段"生产上根本不跑"的代码 | 需一次受控只读实机取证（`systemctl cat`/`ps`/journal），本轮未授权 |
| G-2 | eth1/eth0 的真实配置者 | 冷启后服务网段是否可用 | 同上 |
| G-3 | CAN bitrate 的配置者 | 底盘可用性 | 同上 |
| G-4 | `eth1-static-ip.service` 内容、`ros_launch.service.d/` 下是否只有 90-codeup.conf | 换 unit 时是否还有别的覆盖 | 同上 |
| G-5 | G6 换 unit 必须与删除 drop-in 同一操作 | 只换 unit 会静默失效 | G6 检查单 |

这些都不影响"候选代码本身是否自洽"的判定，但**决定 G6 能否一次成功**，因此不能从报告里删掉。

---

## 6. 归档副本补齐：`start_codeup.bash` 全文（rework_v4）

上一版把入口脚本列为"未入库、555 B"，正文只有摘要，因此 G-1 只能登记为"未取证"。
本轮在**归档里**找到了完整副本，无需连机器人：

```
来源：antigravity/G1/robot_backups/untracked/start_codeup.bash
大小：555 B     权限：0755     修改时间：2026-10-09 09:29
sha256：b2105c438431bf5a609cc628882c5cbaf9625853cae76f54f716c79d7351156b
（与 antigravity/G1/robot_backups/sha256sum.txt 第 11 行一致，恢复校验日志为 OK）
```

全文：

```bash
#!/usr/bin/env bash
set -e
cd /home/aidlux/Haier_robot_ws_codeup
source /home/aidlux/haier_rrt_env.bash
export AMENT_PREFIX_PATH="${HAIER_WS}/vendor_1_0_52:${AMENT_PREFIX_PATH}"
export PYTHONPATH="${HAIER_WS}/vendor_1_0_52/lib/python3.10/site-packages${PYTHONPATH:+:$PYTHONPATH}"
export COLCON_PREFIX_PATH="${HAIER_WS}/install${COLCON_PREFIX_PATH:+:$COLCON_PREFIX_PATH}"
export PYTHONNOUSERSITE=1
export PYTHONPATH="/usr/local/lib${PYTHONPATH:+:$PYTHONPATH}"
exec /usr/bin/python3 /opt/ros/humble/bin/ros2 launch robot_bringup robot_timer.launch.py
```

### 6.1 由这段正文直接得出的四条事实

| 事实 | 依据 | 影响 |
|---|---|---|
| **冷启链里没有任何网络初始化**：无 `ip`、无 `ifconfig`、无 `am broadcast`、无 `sleep`、无 `systemctl` | 上述全文（14 行，除 `cd`/`source`/`export`/`exec` 外无命令） | **G-1 关闭**：`ros2_robot_start.bash` 的广播逻辑**不在**生产冷启链上 |
| vendor **确实**被放到 `AMENT_PREFIX_PATH` 首位 | 第 6 行 | 生产顺序 = vendor 优先；候选改成末位是**对生产的有意偏离**，见 §6.3 |
| `COLCON_PREFIX_PATH` 只指向 `codeup/install` | 第 8 行 | 与 `AMENT_PREFIX_PATH` 的四层不同，ament 与 colcon 前缀不同源 |
| `PYTHONNOUSERSITE=1` + `PYTHONPATH=/usr/local/lib` | 第 9-10 行 | 屏蔽 `~/.local`；`/usr/local/lib` 被塞进 PYTHONPATH（非标准写法，保留原样） |

`exec` 的目标与存档一致：PID 461 的命令行就是
`/usr/bin/python3 /opt/ros/humble/bin/ros2 launch robot_bringup robot_timer.launch.py`
（PPID 1，2026-10-27 10:46:01 启动，见 execution_v3 `logs/01_robot_collect1.log:83`）。

### 6.2 由此推翻的一个说法

rework_v2/v3 把 `haier_net_init.bash` 描述为"工厂冷启逻辑的逐项移植"，据此主张合并版"保留"了冷启网络语义。
**这个措辞不准确，本轮更正**：广播逻辑出自工厂树的 `ros2_robot_start.bash`，而生产冷启走的是
codeup 树的 `start_codeup.bash`，后者一次都没调用它。两者是两个工作区的两套入口：

| 脚本 | 所在树 | 是否在冷启链上 | 是否含网络初始化 |
|---|---|---|---|
| `start_codeup.bash` | `Haier_robot_ws_codeup` | **是**（drop-in 指定） | **否** |
| `haier_rrt_env.bash` | `/home/aidlux`（未入库） | 是（被 source） | 否 |
| `ros2_robot_start.bash` | 工厂树 `robot_bringup/script/` | **否** | 是（`am broadcast -a a.e.c`） |
| `device_init.sh` | 工厂树 `robot_bringup/script/` | **否** | 是（`ifconfig` 等） |

在候选树里对这两个脚本做调用点检索，结果为空：

```
$ grep -rn "device_init"  --include=*.py --include=*.bash --include=*.sh --include=*.service --include=*.xml src/   -> 0 命中
$ grep -rn "ros2_robot_start" --include=*.py --include=*.bash --include=*.service src/                              -> 0 命中
```

即它们在候选树内是**孤儿脚本**。因此 `haier_net_init.bash` 的正确定位是**新增的可选能力**，
不是"保真移植"；它的默认值必须是不写（见 §6.3 与 `network_init_parity.md`）。

### 6.3 对候选入口的三处相应修改（rework_v4）

1. `HAIER_NET_INIT` 默认值统一为 `report`，**包括 `--systemd`**；`apply` 必须在 unit 里显式写
   `Environment=HAIER_NET_INIT=apply`。理由：生产冷启既然什么都不配，合并版在冷启时"顺手配网"
   就是新增副作用，不能默认开启。
2. `report` 模式发现漂移**不再阻断启动**（它什么都没改，不可能是启动失败的原因）；只有
   `apply` 模式的失败才阻断。`apply` 未确认广播语义时仍以 rc=3 拒绝（原有闸门保留）。
3. vendor 仍在 `AMENT_PREFIX_PATH` 末位，但**不是**因为"生产把它放首位会遮蔽安全节点"——
   见 §6.4 的实测更正。

### 6.4 关于 vendor 遮蔽的实测更正

`vendor_1_0_52` 是**链接层**，没有 `share/ament_index/resource_index`（本轮复核 `release/layout` 与
`layout_v2` 均为 0 命中）。而 `ament_index_python` 的包解析依赖该标记，所以：

- **索引层不会遮蔽**：把 vendor 放首位，`get_package_share_directory('rgbd_calibration')` 仍然落到
  候选 install（`test_resolve_priority.py` D2/D7 实测 count=0）；
- **只有带标记的 vendor 才会接管**：同一测试用 colcon 风格（带标记）的合成 vendor 复现，
  6 个包全部改为解析到 vendor（D3–D6，count=6）。

因此候选把 vendor 放到末位是**防御性排序**（防止将来 vendor 重新构建后开始带标记），
而不是"修掉了一个当前存在的遮蔽"。rework_v2 里"v1.0.52 压过合并构建"的表述属于**推断过度**，
本轮据实测降级。真正需要担心的仍是 share 文件内容差异（两个 rgbd 文件已在 `layout_v2` 同步）。

### 6.5 关闭与新增

| 编号 | 状态 | 说明 |
|---|---|---|
| G-1 | **关闭** | 广播逻辑不在冷启链上；`start_codeup.bash` 全文已归档（§6） |
| G-2 | 仍开 | eth1/eth0 的配置者：既不在两个入口脚本里，也不在 `eth2_ip_guard.service` 里，只能来自其它 unit/NetworkManager/人工。**需要一次只读的 `systemctl list-units` + `NetworkManager` 连接清单** |
| G-3 | 仍开 | CAN bitrate 配置者（同上） |
| G-4 | 仍开 | `ros_launch.service.d/` 下是否只有 `90-codeup.conf`；`eth1-static-ip.service` 内容 |
| G-5 | 仍开 | G6 换 unit 必须与删除 drop-in 同一操作 |
| G-6 | **新增** | `docking_server` 与 `dm_motor`（本机实跑底盘驱动，`src/aid-ros-driver/src/dm_motor/`）**都没有任何急停输入**（`grep -niE "estop|e_stop|chassis_stop"` = 0 命中）；只有 zlac 驱动与 `aid_pure_pursuit_shim_controller` 消费 `/e_stop`。见 `pre_g6_user_actions.md` A-4 |
| G-7 | **新增** | 保压 180 s 若真为现场值，`dock_charging_holding_timeout` 只存在于候选 `robot_docking.yaml`；生产 yaml 的实际值本轮未取证（需 G7 只读 `ros2 param get`） |
