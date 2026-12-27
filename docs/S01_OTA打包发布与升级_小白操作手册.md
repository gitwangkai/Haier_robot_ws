# 海尔 S01 机器人 OTA 打包、发布与升级（小白手把手手册）

> 适用版本：已启用 **`xcdl` 独立渠道** + **`wk-lidar` 防覆盖区分** + **加固版 OTA 脚本** 的最新版本。  
> **阅读原则**：你不需要懂脚本内部原理，只需要看清**“在哪台机器敲”**，然后直接复制对应场景的命令，把版本号（例如 `1.0.66`）换成你自己的即可。

---

## 一、 30 秒搞懂：3 台机器各自干什么

| 机器 | 负责干什么 | **绝对不要干什么** |
| :--- | :--- | :--- |
| **你的 Mac 电脑** | 看代码、改代码、提交推送 Git、`scp` 传包、SSH 登录机器人 | **不要在 Mac 上编译或打包上传**（机器人是 ARM64 Linux，Mac 跑不了上传器，编出来的程序也不能给车用） |
| **开发/打包机器人**（如 `146`） | 编译代码、打 OTA 包、上传到云端、或者导出免编译 `install` 包 | 编译时**严禁加 `--symlink-install`** |
| **目标/生产机器人** | 接收升级（云端一键升 或 局域网拷贝替换） | 升级前务必确认已留备份；**不要删 `.git`** |

### 新版脚本已经帮你默认配好的 4 件事（不用每次手打）
1. **默认渠道自动是 `xcdl`**（不会误推到官方 `dev`/`prod` 渠道，真想推官方会被安全锁拦住）。
2. **默认包名自动带 `wk-lidar`**（例如 `update_package_wk-lidar_1.0.66.tar.xz`，绝对不会覆盖阿里云上的原厂包）。
3. **车端版本显示自动带身份标识**：`/get_release_info` 保持纯版本号（如 `v1.0.65`），描述栏自动带 `[WK-S01-LiDAR | commit | base:v1.0.65]`，同时车内自动写入溯源档案 `ota_build_manifest.json`。
4. **装包过程离线安全**：升级前不再联网跑 `apt`，自动保留最近 3 份旧备份（防撑爆磁盘），且自动回滚不会把开机服务写坏。

---

## 二、 场景 1（最常用）：改完代码后，打 OTA 包并发布到云端 `xcdl` 渠道

假设你刚改完代码，准备发布 **`1.0.66`** 版本：

### 第 1 步：`[在 Mac 本机]` 改好版本号并推到 GitHub
1. 打开 [src/robot_bringup/param/release_info.yaml](../src/robot_bringup/param/release_info.yaml)，把 `version` 改成 `"v1.0.66"`，把 `description` 改成这次改了什么（**`version` 和 `description` 都不能留空**，保留前面的 `[WK-S01-LiDAR | ...]` 前缀）。
2. 提交并推送代码（验证期先推开发分支，验证通过后再同步 `master`）：
   ```bash
   cd /Users/wk/Sflare/6-gemini/Haier_robot_ws_global_relocalization
   git status
   git add <你改的文件> src/robot_bringup/param/release_info.yaml
   git commit -m "feat: 更新说明 (v1.0.66)"
   git push github HEAD:wk-ladardocking-global-initialpose-1208
   # 实机验证没问题后，再同步到 master：
   # git push github HEAD:master
   ```

### 第 2 步：`[SSH 登录开发机，如 146]` 拉代码 + 2 分钟极速编译
```bash
ssh aidlux@172.168.100.146
cd /home/aidlux/Haier_robot_ws
# 验证期拉开发分支；合入 master 后也可拉 master
git pull github wk-ladardocking-global-initialpose-1208

# 1) 屏蔽重型驱动与 Cartographer（前提：install/ 里已有 v1.0.65 黄金底座，否则别放前两个）
touch src/aid-ros-driver/COLCON_IGNORE src/cartographer_ros/COLCON_IGNORE urdf_viewer/COLCON_IGNORE

# 2) 加载 ROS2 环境并物理编译业务层（约 1~2 分钟）
source /opt/ros/humble/setup.bash
export PYTHONNOUSERSITE=1
colcon build --base-paths src --merge-install --cmake-args -DCMAKE_BUILD_TYPE=Release

# 如果你这次改了下面 4 个轻量驱动之一，再多跑这一条；没改就跳过：
# colcon build --merge-install --paths \
#   src/aid-ros-driver/src/uart_bms \
#   src/aid-ros-driver/src/uart_ultrasonics \
#   src/aid-ros-driver/src/bluesea-ros2/bluesea-ros2 \
#   src/aid-ros-driver/src/zlac_diff_drive_controller \
#   --cmake-args -DCMAKE_BUILD_TYPE=Release
```

### 第 3 步：`[仍在开发机]` 先安全试跑一次（不会上传、不会动云端）
因为第 2 步已经编好了，**务必加上 `--skip-build`**（直接打刚编好的 `install/`，省时又稳）：
```bash
cd /home/aidlux/Haier_robot_ws
./ota/tools/publish_ros_ota.sh /home/aidlux/Haier_robot_ws \
  --version 1.0.66 \
  --min-version 1.0.0 \
  --compressor xz \
  --skip-build \
  --sync-release-info \
  --release-desc "这里写本次升级一句话说明" \
  --dry-run
```
跑完后看两眼输出，确认 4 件事没错就行：
- `channel` 是 **`xcdl`**
- `ver` 是 **`1.0.66`**（纯数字，没有多余前缀）
- 包名是 **`update_package_wk-lidar_1.0.66.tar.xz`**
- 查看生成的预览文件：`cat ota/dist/ros_add_wk-lidar_1.0.66.json`

### 第 4 步：`[仍在开发机]` 去掉 `--dry-run`，正式上传并登记到云端
```bash
./ota/tools/publish_ros_ota.sh /home/aidlux/Haier_robot_ws \
  --version 1.0.66 \
  --min-version 1.0.0 \
  --compressor xz \
  --skip-build \
  --sync-release-info \
  --release-desc "这里写本次升级一句话说明"
```
看到 `[publish_ros_ota] completed` 和 `api_response` 就成功发上去了！

### 第 5 步：用上位机给机器人一键升级
打开 **Robot Upgrade Studio → ROS OTA（云端升级）**：
1. 渠道选择 **`xcdl`**（需先完成「软件功能更新」对话里的上位机 `xcdl` 渠道适配）；
2. 首次切到 `xcdl` 的车先点一次备案；
3. 点「检测最新版」确认看到 `update_package_wk-lidar_1.0.66.tar.xz` → 点「升级」。

---

## 三、 场景 2：我只想打一个本地 OTA 安装包（不上传云端）

适合想把标准 OTA 包存到硬盘留档，或发给别人手动装。

**`[在 ARM64 开发机执行]`**：
```bash
cd /home/aidlux/Haier_robot_ws

# 情况 A（推荐）：已经编译好了，直接把 install/ 打包（秒级/几十秒）
./ota/examples/build_update_package.sh /home/aidlux/Haier_robot_ws \
  --version 1.0.66 \
  --min-version 1.0.0 \
  --compressor xz \
  --skip-build \
  --sync-release-info \
  --release-desc "本地留档说明" \
  --output-dir ./dist

# 情况 B：还没编译，想让脚本顺手帮你编完再打包（会自动用 --base-paths src + Release）
# （先确保 3 个 COLCON_IGNORE 已放好）
./ota/examples/build_update_package.sh /home/aidlux/Haier_robot_ws \
  --version 1.0.66 \
  --min-version 1.0.0 \
  --compressor xz \
  --output-dir ./dist
```
打出来的包在：`./dist/update_package_wk-lidar_1.0.66.tar.xz`（终端还会顺便打印出文件大小和 `sha256`）。

---

## 四、 场景 3：没外网 / 现场调车，怎么局域网 1 分钟直接升级另一台车？

不想走云端，直接把开发机（`146`）编好的 `install/` 搬给目标车：

### 1. `[在 Mac 本机]` 从开发机打包拉回 + 传给目标车
```bash
DEV_IP=172.168.100.146
TARGET_IP=<目标机器人IP>
VER=1.0.66
EXPORT_DIR=/Users/wk/Sflare/6-gemini/exports
OUT="${EXPORT_DIR}/Haier_robot_ws_install_146_v${VER}_$(date +%Y%m%d).tar.gz"

# 从开发机流式打包到 Mac 并算校验和
ssh aidlux@${DEV_IP} 'tar -C /home/aidlux/Haier_robot_ws -czf - install' > "${OUT}.tmp" \
  && mv "${OUT}.tmp" "$OUT" \
  && gzip -t "$OUT" \
  && (cd "$EXPORT_DIR" && shasum -a 256 "$(basename "$OUT")" > "$(basename "$OUT").sha256")

# 传到目标机器人 /tmp/
scp "$OUT" "${OUT}.sha256" aidlux@${TARGET_IP}:/tmp/
```

### 2. `[SSH 登录目标机器人]` 校验 + 原子替换（停机只有几秒，不丢地图/点位）
```bash
ssh aidlux@<目标机器人IP>

# 1) 校验文件没传坏（必须输出 OK）
cd /tmp && sha256sum -c Haier_robot_ws_install_146_v*.tar.gz.sha256

# 2) 先解压到临时目录 install.new（此时车还在正常运行）
sudo rm -rf /home/aidlux/Haier_robot_ws/install.new
mkdir -p /home/aidlux/Haier_robot_ws/install.new
tar -xzf /tmp/Haier_robot_ws_install_146_v*.tar.gz \
  -C /home/aidlux/Haier_robot_ws/install.new --strip-components=1

# 3) 停服务 → 备份旧 install → 秒切新 install → 重启
sudo systemctl stop ros_launch.service
TS=$(date +%Y%m%d_%H%M%S)
sudo mv /home/aidlux/Haier_robot_ws/install /home/aidlux/Haier_robot_ws/install.bak_${TS}
sudo mv /home/aidlux/Haier_robot_ws/install.new /home/aidlux/Haier_robot_ws/install
sudo chown -R aidlux:aidlux /home/aidlux/Haier_robot_ws/install
chmod +x /home/aidlux/Haier_robot_ws/install/bin/* /home/aidlux/Haier_robot_ws/install/share/robot_bringup/script/* 2>/dev/null || true
sudo systemctl start ros_launch.service

# 4) 清理 /tmp 临时压缩包
rm -f /tmp/Haier_robot_ws_install_146_v*.tar.gz*
```

---

## 五、 场景 4：升级完了怎么检查成没成功？

> **先等 55 秒再查！** 机器人开机脚本里自带 `sleep 45`，刚重启完前 45 秒还没拉起 ROS 节点，不是卡死了。

**`[在目标机器人上执行]`**：
```bash
# 1) 看系统服务是不是绿的（期望输出: active）
systemctl is-active ros_launch.service

# 2) 加载环境查版本和核心节点
source /opt/ros/humble/setup.bash
source /home/aidlux/Haier_robot_ws/install/setup.bash
export ROS_DOMAIN_ID=15
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI=file:///home/aidlux/Haier_robot_ws/install/share/robot_bringup/param/cyclonedds.xml

# 看版本号和 [WK-S01-LiDAR] 标识
ros2 service call /get_release_info std_srvs/srv/Trigger {}

# 看溯源档案（如果是标准 OTA 装的，会看到 git_commit、flavor 等信息）
cat /home/aidlux/Haier_robot_ws/install/share/robot_bringup/param/ota_build_manifest.json 2>/dev/null || true

# 看导航与回充是不是都起来了（期望 active [3] 和 success=True）
ros2 lifecycle get /docking_server
ros2 service call /lifecycle_manager_navigation/is_active std_srvs/srv/Trigger {}

# 扫一眼最近 2 分钟有没有致命报错（期望输出 NO_FATAL_ERROR）
sudo journalctl -u ros_launch.service --since "2 min ago" \
  | grep -E "XML_SetHashSalt16Bytes|process has died|faulted" || echo "NO_FATAL_ERROR"
```

---

## 六、 场景 5：升级翻车了怎么 10 秒救回旧版本？

**`[SSH 登录出问题的机器人]`**，看你是哪种方式升的，二选一复制：

- **如果是走云端 OTA 升坏的**（旧备份自动存在 `.ota-backups/install_*`）：
  ```bash
  LATEST=$(ls -dt /home/aidlux/Haier_robot_ws/.ota-backups/install_* | head -1)
  echo "准备回滚到: $LATEST"
  sudo systemctl stop ros_launch.service
  sudo mv /home/aidlux/Haier_robot_ws/install /home/aidlux/Haier_robot_ws/install.failed_$(date +%s)
  sudo cp -a "$LATEST" /home/aidlux/Haier_robot_ws/install
  sudo chown -R aidlux:aidlux /home/aidlux/Haier_robot_ws/install
  sudo systemctl start ros_launch.service
  ```

- **如果是走局域网拷贝升坏的**（旧备份在 `install.bak_<时间戳>`）：
  ```bash
  ls -ld /home/aidlux/Haier_robot_ws/install.bak_*   # 先看时间戳
  sudo systemctl stop ros_launch.service
  sudo mv /home/aidlux/Haier_robot_ws/install /home/aidlux/Haier_robot_ws/install.failed_$(date +%s)
  sudo mv /home/aidlux/Haier_robot_ws/install.bak_<填入上面的时间戳> /home/aidlux/Haier_robot_ws/install
  sudo chown -R aidlux:aidlux /home/aidlux/Haier_robot_ws/install
  sudo systemctl start ros_launch.service
  ```

---

## 七、 常用参数速查表（忘了随时翻）

| 参数 | 干什么用的 | 小白建议 |
| :--- | :--- | :--- |
| `--version 1.0.66` | 这次发布的新版本号（**只写纯数字**，别带 `v` 或字母） | 每次发布必填，递增 |
| `--min-version 1.0.0` | 允许从哪个最低版本升级上来 | 日常固定写 `1.0.0` |
| `--skip-build` | 跳过编译，直接打包现有的 `install/` | **强烈建议每次都加**（配合黄金底座） |
| `--compressor xz` | 用 `xz` 压缩（包最小，传输快）；默认 `gzip`（打包快） | 发云端推荐 `xz`，本地快测用默认 `gzip` |
| `--sync-release-info` | 自动把本次版本号、Git commit 和说明写进**包内** `release_info.yaml`（不弄脏源码） | 推荐加上，防忘记改版本号 |
| `--release-desc "..."` | 配合 `--sync-release-info` 写这次升级的中文说明 | 简短写明改了啥 |
| `--plan-only` | **纯嘴炮模式**：什么文件都不写，只在屏幕打印即将执行的命令和 JSON | 不确定参数对不对时先跑它 |
| `--dry-run` | **安全试跑模式**：打好包、算好 SHA-256、写出 JSON，但**不上传、不写云端** | 正式发布前必跑一次 |
| `--is-force` | 强制升级（可绕过版本大小检查，用来同版本覆盖或降级） | 平时不加，需要强刷/降级再加 |
| `--channel <名>` | 发布渠道，**默认已是 `xcdl`** | 日常不用写；官方 `dev/prod` 已被安全锁保护 |
| `--flavor <名>` | 包名标识，**默认已是 `wk-lidar`** | 日常不用写；传 `--flavor ""` 才会变回原厂包名 |
| `--allow-official-publish` / `--allow-official-filename` | 解锁安全锁，允许推官方渠道 / 原厂文件名 | **小白平时绝对不要加**，避免覆盖原厂包 |

---

## 八、 小白避坑 FAQ（报错别慌，先看这里）

1. **Q：我改完代码直接跑发布命令，为什么报安全锁拦截（`refusing to publish`）？**  
   A：说明你不小心指定了官方渠道（`dev`/`prod`）或原厂无标识包名（`--flavor ""`）。去掉这些参数，用默认 `xcdl` 和 `wk-lidar` 就不会拦截。
2. **Q：为什么打包时间突然变成 1～2 小时？**  
   A：忘了放 `COLCON_IGNORE` 且没加 `--skip-build`，脚本把底层重型驱动和 Cartographer 全量重编了。按「场景 1 第 2 步」放好 3 个 `COLCON_IGNORE` 并加上 `--skip-build` 即可。
3. **Q：升级完点位、地图、充电桩位置会丢吗？**  
   A：**不会。** 地图和数据库都在 `/home/aidlux/.ros/` 里，不在 `install/` 目录中，怎么升级和回滚都不会动它们。
4. **Q：升级前我改了 `src/robot_bringup/param/release_info.yaml`，为什么车上 `/get_release_info` 还是旧版本？**  
   A：因为机器人读的是 `install/` 里的那份，不是 `src/` 里的。改完后要重编一次 `robot_bringup`，或者打包时加上 `--sync-release-info` 自动同步进包里。
5. **Q：在上位机选 `xcdl` 渠道检测到了新包，为什么点升级下载失败或提示 404？**  
   A：先确认「软件功能更新」对话里已经完成了上位机的 `xcdl` 适配（原版上位机有个 Bug 会把 `update_package_wk-lidar_*` 覆盖成官方文件名）。
