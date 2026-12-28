# EMI 动作服务：自动 ready · 新路径一键部署包

打包日期：2026-12-11。动作代码为已修复的 20261210_EMI_急停松开自动ready；本包新增新路径一键部署文件，不修改动作代码和坐标。

这是模块化 EMI 修复版本，不是旧版单文件 move_j 服务。入口为
`dual_arm_fist_stretch.py`；部署时须保留本目录下运行模块及 `actions/`，
不能只复制入口。使用本包同目录的 deploy.sh，不要混用旧单文件版本或旧 IP 门禁包的部署脚本。

入口 SHA-256：`5a1832099ecfc5c91bb1fb4129d177c37dfa7661cd63b5aafcd2d3388552961c`。

## 本次修复

- 空闲时真实 /e_stop 从 1 切换到 0，自动清除本次急停锁定并发布 ready，不依赖上位 recover。
- 若旧会话尚在清理，发布 busy 并登记自动恢复；仍阻止普通动作/回零，安全下电断连且诊断完成后才 ready。
- 不续做被中断动作、不自动回零、不连接控制器、不清警、不上电。
- 独立控制器物理故障不因松开急停而清除；清理失败、诊断未完成、再次急停或服务退出均阻止自动 ready。
- 保留手动 recover 的 busy → ready 握手，兼容已有上位调用；急停仍按下或未知时拒绝 recover。
- recover 不连接控制器、不清警、不上电、不运动；普通动作不绕过急停门禁。
- 保留既有 EMI 轨迹、灵巧手处理、动作结束下电与断连逻辑。

接口仍为 `/dual_arm_xcdl_action`、`/dual_arm_xcdl_action_status`；订阅真实 `/e_stop`。
机型须显式配置 `PALLAS_ARM_MODE=single` 或 `dual`，不按主机 IP 推断。
机械臂、底盘实机测试须由现场确认安全后单独进行，启动验收不等于动作验收。

## 一键部署与路径

将 ZIP 完整解压后上传机器；或上传 ZIP 后在机器上解压。以 aidlux 用户进入包含 deploy.sh 的目录执行，按机型只选择一条：

```bash
bash deploy.sh single  # 单臂
bash deploy.sh dual    # 双臂，不要与上一条连续执行
```

不要使用 sudo bash deploy.sh；脚本会在需要时请求 sudo 密码。部署前确认机械臂和底盘静止。

本包固定安装到 `/home/aidlux/Haier_robot_ws/emi_action_service/`，不是 RobotGK 旧路径。
入口：`/home/aidlux/Haier_robot_ws/emi_action_service/dual_arm_fist_stretch.py`；动作文件在 actions/；诊断输出在 traces/；ROS 日志在 ros_logs/。
启动脚本仍是 `/home/aidlux/start_dual_arm_motion.sh`，服务配置仍是 `/etc/systemd/system/pallas_dual_arm_motion.service`。
旧 RobotGK 目录不删除，但同名服务改为启动新路径，不要再手动运行旧目录入口。
本包不含启动 IP 门禁；急停松开自动 ready 的逻辑不变。

脚本会检查源码哈希、Python 语法、JSON、ROS 和 SDK 导入；保存旧服务日志、配置及已存在的新路径项目到 `/home/aidlux/action_service_backups/before_emi_path.*`。
然后停止旧服务、安装文件、配置 single/dual、启用开机自启并检查本机进程及状态话题。
验收直接订阅状态，不依赖可能报空节点名错误的 ros2 CLI daemon；不会发送动作或 recover。
部署/验收失败则尝试停止动作服务，保留备份和暂存目录，不自动回滚或恢复运动。

需预装 ROS Humble、完整 Haier_robot_ws/install 环境、aid_robot_msgs、CycloneDDS 配置及已验证的 PallasSDK。不需要 colcon 编译本项目；SDK 不在压缩包内，不覆盖机器 SDK。
工作空间和项目目录须允许 aidlux 写入；不要把项目放入 install/ 后由编译清理删除。

检查服务：

```bash
systemctl show pallas_dual_arm_motion.service -p ActiveState -p SubState -p NRestarts --no-pager
sudo journalctl -u pallas_dual_arm_motion.service --since '5 minutes ago' --no-pager -n 60
sha256sum /home/aidlux/Haier_robot_ws/emi_action_service/dual_arm_fist_stretch.py
```

ready 仅表示服务状态，不保证机械臂存在、限位正确或动作已验收。本包只做本地打包验证，未向机器执行本包 deploy.sh。
底层自动 ready 动作代码曾完成单臂部署，用户确认其中一台恢复问题修复，不代表全部动作/机型均已验收。
部署保留同一个 `/home/aidlux/.pallas_arm_sdk.lock`；使用 `flock -n --no-fork`，使 Python 成为 systemd 主进程；服务用 `KillSignal=SIGINT`、`KillMode=mixed`、`TimeoutStopSec=30`，让既有退出清理路径有机会完成。
不能将本版入口误替换到旧单文件 move_j 服务，也不要混用旧模块。SDK 不包含在仓库内，升级不覆盖机器 SDK。

## 离线验证

在本目录执行（无需连接机械臂）：

```bash
python3 -m py_compile *.py
python3 -m unittest test_offline test_single_actions test_action_session test_recovery test_hand_clearance -q
```

验证结果见 VALIDATION.json。部分原版源码 AST 对照测试依赖本地历史参考文件，独立检出后可能跳过；以实际输出为准。

`HANDOVER.md` 和 `FULL_ACCEPTANCE.md` 含历史迁移及验收记录，历史日期段落不代表当前机器状态。
SDK、实机日志、CSV 轨迹诊断、缓存和历史诊断工具不随本发布目录上传。
