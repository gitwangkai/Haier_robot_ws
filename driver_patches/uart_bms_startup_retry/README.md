# BMS 启动时序修复（2026-10-10）

`aid-ros-driver` 是厂商内网子模块。本目录将本次完整 launcher、回归测试与补丁保存在云效主仓库，不变更子模块指针，也不将未发布的子模块提交伪装成可获取版本。

## 原因与修复
启动时 `/dev/tty_bms` 尚未枚举，旧 launcher 探测失败后不重试。新增 TimerAction 设备等待与重试，默认30秒启动预算、2秒间隔；参数必须有限，截止时间不重置，探测晚成功不启动节点。Timer 仅让等待/重试间隔非阻塞，串口探测仍同步。

## 应用到源码
先确认目标子模块初始化完成，并保留已有修改。在 Haier_robot_ws 根目录执行：

```bash
git -C src/aid-ros-driver apply --check ../../driver_patches/uart_bms_startup_retry/startup_retry.patch
git -C src/aid-ros-driver apply ../../driver_patches/uart_bms_startup_retry/startup_retry.patch
mkdir -p src/aid-ros-driver/src/uart_bms/test
cp driver_patches/uart_bms_startup_retry/test/test_startup_retry.py src/aid-ros-driver/src/uart_bms/test/
python3 -m unittest discover -s src/aid-ros-driver/src/uart_bms/test -v
```

已应用时 `apply --check` 会拒绝重复应用，不要强行覆盖。可比较修复 launcher 的 SHA256：`973b5aa99a8bb3a018887bbdbcf7ec5f6b0ca24eb341efae86157c5a1ba5a065`。原文件 SHA256：`58c4b33b438a1b3d3426848c4332636c85d9bf710a0a24aa16421ab1c6677ae0`。`launch/uart_bms.launch.py` 是完整修复源码，用于审查及与子模块副本对账。

普通安装需要重新构建 uart_bms 并加载工作区；本次机器人 install launch 是源码符号链接，更新即时生效。本次仅恢复 BMS 采集，没有重启整套导航服务。

## 验证与边界
7项离线回归测试通过，Python代码复审APPROVE。192.168.144.240 实机识别 legacy，`/battery_state` 恢复1个发布者，约0.95Hz，电量89%、26.40V、35.8°C。不存在设备的真实 Humble 启动测试确认按间隔重试并超时，不启动驱动。整机重启验证未执行，网页网关当时断开，不能据此声明网页显示恢复。

原远端备份：`/home/aidlux/bms_startup_fix_20261010/uart_bms.launch.py.original`。临时恢复单元 `haier-bms-recovery-20261010.service` 随原 ROS 服务停止，未开机启用。后续启动由修复后的原 launcher 负责。
