# G6 之前需要用户/现场协助的动作清单（rework_v4）

本文件只列**动作**，不执行任何一项。每条都写明：要关掉哪个缺口、前置条件、具体命令或操作、
风险、回滚、谁有权做。凡标"只读"的，理论风险为 0，但仍需用户给窗口与授权，因为它们在
**生产机器人**上执行，且部分命令需要凭据。

状态标记：`BLOCK` = 不做就不能进 G6；`DECIDE` = 需要人拍板，不需要动手；`FIELD` = 需要现场物理条件。

---

## A-1 `BLOCK`｜一次只读实机取证（关闭 G-2 / G-3 / G-4 / G-7 + 复核 G-6）

**目的**：本轮所有"谁配了 eth1/eth0""CAN 谁设的 bitrate""还有没有别的 drop-in""保压实参到底是多少"
都只能靠推断。这几项决定 G6 换 unit 后底盘和网络是否还能起来。

**前置条件**
1. 用户给出维护窗口与机器人可达地址（历史值 `192.168.144.240`，本轮未验证可达性）；
2. 授权一次只读 SSH（不重启、不改配置、不启停服务）；
3. 凭据由用户提供且**不进入任何交付物**（本轮已按此处理云效令牌）。

**建议命令（全部只读，逐条记录返回码）**

```bash
# 1. 单元与 drop-in 全貌（G-4）
systemctl cat ros_launch.service
systemctl show ros_launch.service -p ExecStart -p Environment -p WorkingDirectory
ls -la /etc/systemd/system/ros_launch.service.d/
systemctl cat eth2_ip_guard.service eth1-static-ip.service 2>&1

# 2. 谁在配网（G-2）
nmcli -t -f NAME,DEVICE,TYPE connection show
ip -brief addr
ip route
systemctl list-units --type=service --state=running | grep -Ei 'net|dhcp|ip|network'

# 3. CAN 谁配的（G-3）
ip -details link show can2
ip -details link show can3
systemctl list-units --all | grep -Ei 'can|socketcan'

# 4. 保压实参（G-7）
ros2 param get /docking_server dock_charging_holding_timeout
ros2 param get /docking_server dock_charging_holding_velocity
ros2 param get /docking_server dock_charging_holding_enable

# 5. 启动链与日志（复核 G-1 的运行时一致性）
ps -o pid,ppid,lstart,cmd -p $(systemctl show -p MainPID --value ros_launch.service)
journalctl -u ros_launch.service -b --no-pager | head -60
```

**风险**：只读命令本身无副作用。唯一需要注意的是 `ros2 param get` 会创建一个短命节点加入 DDS，
在 `ROS_DOMAIN_ID=15` 上与生产节点共存——不会改参数，但会出现在图里。若现场不接受任何图变化，
把第 4 组留到 G7。

**回滚**：不需要（无写入）。若误触了 `ros2 param set`（**禁止**），回滚方式是重启该节点并核对
`robot_docking.yaml`，但这属于事故，必须记录。

**谁做**：现场/用户授权的执行者。WorkBuddy 在拿到明确授权与凭据后可执行，但**不得把凭据写入日志**。

---

## A-2 `DECIDE`｜子模块 `aid-ros-driver` 的发布路径（B1）

子模块远端 `http://192.168.110.22:8880/aidrobo/aid-ros-driver.git` 直连不可达（TCP 超时，
见 `docs/remote_502_attribution.md`），Cloud Codeup 组织内**没有**该仓库。因此候选 gitlink 指向的
`b3097f5` 无处发布，主库候选也就不能推。

| 方案 | 前置条件 | 风险 | 回滚 |
|---|---|---|---|
| (1) 等 LAN 恢复后推原远端 | 该主机可达 + 推送权限 | 最低，保持原拓扑 | 不需要 |
| (2) 在 Codeup 新建 `aid-ros-driver` 仓库并推候选分支 | 用户明确授权"改远端结构"；组织内命名与权限 | 改变既有远端拓扑，后续所有人要换 URL；OTG/OTA 流程若写死旧 URL 会断 | 删除新仓库、恢复 `.gitmodules`；但已推送的对象无法收回 |
| (3) bundle 人工转交 | 有一个可达的中转介质 | 需要人工核对 bundle 与 SHA，慢 | 丢弃 bundle |

**当前状态**：三项都未执行。**没有**建镜像、没有强推、没有改 `.gitmodules`、没有推主库。

**需要用户回答**：选哪条；若选 (2)，新仓库的路径/可见性/权限由谁定。

---

## A-3 `DECIDE` + `FIELD`｜vendor 排序与 6 个包的实现替换（最高风险项）

**事实链**（本轮实测）：

1. 生产入口 `start_codeup.bash` 把 `vendor_1_0_52` 放在 `AMENT_PREFIX_PATH` **首位**；
2. `vendor_1_0_52` 没有 `share/ament_index/resource_index`，所以**索引解析不会被它遮蔽**
   （`test_resolve_priority.py` D2/D7，count=0）；
3. 但它是**链接层**，`lib/*` 指向 `/home/aidlux/Haier_robot_ws/install/lib/*`（工厂树），
   且 `PYTHONPATH` 被前置注入；
4. 合并版把 vendor 放末位，并**从源码构建**这 6 个包（`bluesea2`、`deptrum-ros-driver-aurora930`、
   `haier_opt_driver`、`hair_arm_control`、`hipnuc_imu`、`rgbd_calibration`）。

**这意味着**：G6 之后这 6 个包的实际实现会从"工厂树 v1.0.52 编译产物"换成"合并版新构建产物"。
即使索引解析路径不变，**运行的可执行文件变了**。这是发布内容层面的实质变更，不是排序问题。

**需要用户/Codex 决定**
- 是否接受这 6 个包换实现？若接受，需要 G7 对这 6 个包逐个做功能确认
  （雷达、深度相机、IMU、底盘 CAN、机械臂、RGBD 标定各一次）。
- 若不接受，可选：把这 6 个包从合并版的构建清单里排除，继续走 vendor（并接受 vendor 的悬空链接风险）。

**风险**：这 6 个包任一行为差异都可能导致现场故障，且故障现象与"网络/定位"高度相似，容易误判。

**回滚**：保留 `vendor_1_0_52` 与工厂树不动即可回退 —— 这正是本轮**没有删除** vendor 的原因。
G6 的回滚动作 = 恢复 `ros_launch.service` + 恢复 `90-codeup.conf` + 不删任何旧目录。

---

## A-4 `DECIDE` + 代码改动｜急停链在保压路径上没有任何互锁（G-6，新发现，已修正描述）

本轮把“谁消费 `/e_stop`”查清了，结论比上一版更严重，也更准确：

| 组件 | 位置 | 是否消费 `/e_stop` | 证据 |
|---|---|---|---|
| `can_sensor_node` | `src/robot_bringup/src/can_sensor_node.cpp:134-138,462-465` | **发布**（从 CAN 帧 `data[3]` 取值） | `/e_stop` 是硬件急停状态的**观测**，不是命令 |
| `zlac8015d` 差速驱动 | `src/aid-ros-driver/src/zlac_diff_drive_controller/src/differential_drive_node.cpp:86,365` | **订阅**（`setSpeed` 里 `if (estop_active_ ...) return;`） | 唯一在运动路径上真正挡输出的驱动 |
| `dm_motor`（**本机实际在跑的底盘驱动**） | `src/aid-ros-driver/src/dm_motor/` | **完全没有**（`grep -niE "estop|e_stop|chassis_stop"` = 0 命中） | 源码在工作区内，结论确定，不是“看不见源码” |
| `aid_pure_pursuit_shim_controller` | `include/.../command_policy.hpp` | 订阅并 `blocked()` | 已有行为测试（`test_estop_unknown.cpp`） |
| `opennav_docking` | `docking_server.cpp` | **完全没有**（`grep -niE "estop|e_stop"` = 0 命中） | 保压期间急停不停保压 |

`chassis_driver.launch.py:210` 的 `remappings=[('/e_stop', '/chassis_stop')]` 只作用于
zlac/syntorn 的 `differential_drive_node`；而本机底盘来自 `dm_motor`，那条 remap 没有消费者。
也就是说：**在本机这套硬件上，往 `/e_stop` 发消息不会让底盘停车**——`/e_stop` 的现有语义是
“报出硬件急停状态”，不是“触发软急停”。

**因此两件事要分开决定**

1. **保压与急停互锁（G-6）**：急停按下时 `chargingHoldingLoop()` 仍按配置速度发布 `cmd_vel`；
   急停解除后定时器仍在跑，会继续压。要不要“急停终止保压并清 latch”？
2. **软急停到底有没有执行侧（新问题，比 G-6 更基础）**：如果产品定义里 `/e_stop` 是命令，
   那么本机底盘缺一个执行者——这是**功能缺失**，不是合并引入的；如果 `/e_stop` 只是观测，
   那么现有 UI“发布 /e_stop 触发软急停”的做法在 dm_motor 底盘上是**无效动作**，必须更正预期。

**风险**：若把它当命令用，操作者以为按了急停，实际底盘没有响应。
**回滚**：本轮无代码改动。修复方案（给 dm_motor 加 `/e_stop` 门 / 给 docking 加互锁）都需要先定语义，
再走一次复核，不能夹带进候选。

## A-5 `FIELD`｜保压 180 s 的物理验收（B2）

`dock_charging_holding_timeout: 180.0` 只是**候选配置值**，没有任何实机证据。工厂原值是 `0.0`（无限）。

**需要现场做的**：机器人在桩上，记录 0/60/120/180 s 各时刻的轮子状态、桩体接触、`cmd_vel` 实际值、
以及 180 s 到期后的行为（是否如代码所述发零速并清 latch）。至少 3 次重复。

**风险**：无限保压的原始语义是"防止轮子脱离"，缩短到 180 s 可能在长时间充电场景下让轮子脱开。
这不是软件能判定的，必须物理观测。

**回滚**：把 `dock_charging_holding_timeout` 改回 `0.0` 即恢复原语义（配置项，不需改代码）。
**注意**：`0.0` 在代码里明确表示"无超时"，`HoldingTick` 与 `HoldingHasExpired` 都有单测锁定这一点
（T5/T6/H7/H8）。

---

## A-6 `DECIDE`｜syntorn_motor 的真实实现来源（B3）

见 `docs/syntorn_motor_analysis.md` §9 的"需要用户提供的材料"表。核心三问：

1. 现场是否存在 Syntron DS/RS 伺服的机器？型号与数量？
2. 该驱动的源码/二进制在谁手里（供应商、原开发者、还是只有机器人上的 install）？
3. 是否接受"该包保持缺失且明确不启动"作为发布状态？

**风险**：若某台机器是 Syntron 底盘，G6 后**没有可用驱动**（当前实现就是拒绝启动，不会换错驱动）。
**回滚**：不需要——缺失状态本身就是当前状态。

---

## A-7 `BLOCK`（G6 当天）｜换 unit 必须同时删 drop-in（G-5）

`90-codeup.conf` 覆盖 `ExecStart`。只换 `/etc/systemd/system/ros_launch.service` 而保留 drop-in，
新入口**永远不会执行**，且两者都不报错。

**G6 当天的最小动作序列（需用户批准后执行，本轮不执行）**

```bash
# 1. 备份（不可省）
cp -a /etc/systemd/system/ros_launch.service      /root/g6_backup/
cp -a /etc/systemd/system/ros_launch.service.d/   /root/g6_backup/
# 2. 换 unit 与删 drop-in 必须在同一批
install -m 0644 ros_launch.service /etc/systemd/system/ros_launch.service
rm -f /etc/systemd/system/ros_launch.service.d/90-codeup.conf
systemctl daemon-reload
# 3. 校验（关键：确认 ExecStart 已指向新入口，且没有残留 drop-in）
systemctl show ros_launch.service -p ExecStart
systemctl cat ros_launch.service | grep -c codeup   # 必须为 0
```

**风险**：第 2 步若只做一半，机器人重启后仍跑旧入口，而所有人以为已经切换。
**回滚**：把备份的两个路径原样拷回 + `daemon-reload` + 重启服务。旧目录一律不删。

---

## A-8 `DECIDE`｜基线 `491fdd7` 与远端 `8baf7716` 的关系（A-1 / R-1 / R-2）

`8baf7716` 是 `491fdd7` 的祖先（本地对象实测），本地领先 20 个提交；服务端解析不到 `491fdd7`。
详见 `docs/baseline_ancestry.md`。

**需要决定**
- 是否授权一次 ref 无关的服务端对象查询（判断"从未推送"还是"推送后被回退"）；
- 若确认是 fast-forward 可推，是否推 `491fdd7` 到 `wk-lidardocking-52branch`。

**风险**：若是他人有意回退，直接推回等于覆盖别人的决定。
**回滚**：推送本身可用 `git revert`/再次推回旧 tip 处理，但**不要**用 force-push（会二次破坏历史）。

---

## A-9 `FIELD`｜驱动/标定配置的现场只读 diff（rework_v6 item5）

**目的**：证明候选里的 23 个驱动/标定文件与现机正在使用的值到底是"相同"还是"现场后来又调过"。
本轮只做了离线归档（`docs/driver_config_inventory.md` + `docs/driver_config_manifest.tsv`，
每个文件带 sha256），**没有**连机器人比对。

**前置条件**：A-1 的只读 SSH 授权（同一次窗口即可，不额外开口子）。

**命令**（全部只读，不覆盖任何文件）：`docs/driver_config_inventory.md` §2 的三步清单 + diff。

**判读**：机上与候选哈希不同的文件 = 现场值，**以机上为准**；登记差异交用户决定是否回灌候选。
任何情况下不得用仓库值覆盖机上 `config/odom_laser_calibration.yaml`。

**风险**：无（只读）。回滚：不需要。谁做：现场 + 用户授权。

---

## 汇总

| 编号 | 类型 | 关闭哪个缺口 | 谁做 | 可否由 WorkBuddy 独立完成 |
|---|---|---|---|---|
| A-1 | BLOCK | G-2/G-3/G-4/G-7 | 现场 + 用户授权 | 授权后可（只读） |
| A-2 | DECIDE | B1 子模块发布 | 用户 | 否（涉及改远端结构） |
| A-3 | DECIDE+FIELD | 6 个包换实现 | 用户 + Codex | 否（需裁定 + 现场确认） |
| A-4 | DECIDE | G-6 急停互锁 | 用户 + Codex | 代码可做，但需先批准 |
| A-5 | FIELD | B2 保压 180 | 现场 | 否 |
| A-6 | DECIDE | B3 syntorn | 用户 | 否（材料在用户/供应商手里） |
| A-7 | BLOCK（G6 当天） | G-5 drop-in | 用户批准的执行者 | 否（生产操作未放行） |
| A-8 | DECIDE | A-1/R-1/R-2 | 用户 + Codex | 否（不擅开 git 通道） |
| A-9 | FIELD | 现场驱动配置差异（item5） | 现场 + 用户授权 | 授权后可（只读） |
