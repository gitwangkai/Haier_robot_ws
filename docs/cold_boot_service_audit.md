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
