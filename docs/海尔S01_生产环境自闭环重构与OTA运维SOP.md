# 海尔 S01 机器人生产环境自闭环重构与全生命周期 OTA 运维 SOP 手册

---

### 一眼看懂怎么选

| 你的机器现状 | 用哪一套 | 核心差异 | 耗时 |
| :--- | :--- | :--- | :--- |
| **原空间已有旧 `Haier_robot_ws`**（老机升级 / 改造） | **套路一** | 先**停服务 + 备份旧目录**，绝不在旧目录里混着覆盖 | 约 3 分钟 |
| **全新环境**（刚刷机 / 没有任何旧代码） | **套路二** | 直接浅克隆 GitHub 源码 + 330MB 黄金底座极速编译，无需备份、无需拉子模块 | 约 3 分钟 |

> **统一原则**：
> - 复用 **330MB 黄金底座**提供底层重型驱动与 SLAM，避免 1~2 小时全量重编；
> - `src/aid-ros-driver` 已直接合并进主仓，无需子模块命令；屏蔽重型驱动后，只需额外编译 `uart_bms`、`uart_ultrasonics`、`bluesea2` 三个轻量驱动包（约 25 秒）；
> - 编译时**绝对不要加 `--symlink-install`**。

---

## 套路一：原空间中已有旧代码（老机改造 / 原地升级）

> 适用：机器人 `/home/aidlux/Haier_robot_ws` 里已经有原厂或旧版代码，需要安全切换为 `wk-ladardocking-global-initialpose-1208`，且随时能 5 秒回退原厂。

### 第 1 步：停止服务 + 完整备份旧工作区（关键防污染）
```bash
# 1. 停止当前运行的机器人服务
sudo systemctl stop ros_launch.service

# 2. 把原厂/旧工作区带时间戳改名备份（随时可 5 秒切回）
cd /home/aidlux
mv Haier_robot_ws "Haier_robot_ws_bak_$(date +%Y%m%d_%H%M%S)"
ls -ld Haier_robot_ws_bak_*
```

### 第 2 步：准备新的 `Haier_robot_ws` 源码
```bash
cd /home/aidlux
git clone --depth=1 --single-branch -b wk-ladardocking-global-initialpose-1208 \
  https://ghfast.top/https://github.com/gitwangkai/Haier_robot_ws.git
# 若 ghfast.top 慢，换成备用镜像：
# git clone --depth=1 --single-branch -b wk-ladardocking-global-initialpose-1208 \
#   https://gh-proxy.com/https://github.com/gitwangkai/Haier_robot_ws.git
cd /home/aidlux/Haier_robot_ws
```

### 第 3 步：置入 330MB 黄金底座 + 极速物理编译（2~3 分钟）
```bash
cd /home/aidlux/Haier_robot_ws
rm -rf build install log

# 1. 下载并解压 330MB 黄金底座（若在局域网也可从 Mac 直接 scp 传过来）
curl -fSL "https://ghfast.top/https://github.com/gitwangkai/Haier_robot_ws/releases/download/v1.0.62-seed-arm64/s01_base_install_v1.0.62_arm64.tar.gz" \
  -o s01_base_install.tar.gz
tar -zxf s01_base_install.tar.gz && rm -f s01_base_install.tar.gz

# 2. 屏蔽重型底层驱动与 SLAM，物理编译业务层（切记不能加 --symlink-install）
touch src/aid-ros-driver/COLCON_IGNORE src/cartographer_ros/COLCON_IGNORE urdf_viewer/COLCON_IGNORE
source /opt/ros/humble/setup.bash
export PYTHONNOUSERSITE=1
colcon build --base-paths src --merge-install --cmake-args -DCMAKE_BUILD_TYPE=Release

# 3. 单独补编 3 个已更新的轻量驱动包（约 25 秒，覆盖旧底座）
colcon build --merge-install --paths \
  src/aid-ros-driver/src/uart_bms \
  src/aid-ros-driver/src/uart_ultrasonics \
  src/aid-ros-driver/src/bluesea-ros2/bluesea-ros2 \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
```

### 第 4 步：按机器用途收尾（二选一）
- **实车生产机 / 交付机**（脱敏瘦身，只留 `install/`）：
  ```bash
  cd /home/aidlux/Haier_robot_ws
  chmod +x install/bin/* install/share/robot_bringup/script/* 2>/dev/null || true
  rm -rf src build log urdf_viewer .git
  ls -la /home/aidlux/Haier_robot_ws   # 确认只剩 install/
  ```
- **开发机 / 调车机**：**跳过删除**，保留 `src/` 方便继续改代码和打 OTA 包。

### 第 5 步：拉起服务验证（及 5 秒回滚命令）
```bash
sudo systemctl start ros_launch.service
systemctl status ros_launch.service
sudo journalctl -u ros_launch.service -n 100 -f
```
- **若新环境异常，5 秒切回旧目录**：
  ```bash
  sudo systemctl stop ros_launch.service
  cd /home/aidlux
  mv Haier_robot_ws Haier_robot_ws_failed
  mv Haier_robot_ws_bak_<刚才的时间戳> Haier_robot_ws
  sudo systemctl start ros_launch.service
  ```

---

## 套路二：全新环境（刚刷机 / 无旧 `Haier_robot_ws`）

> 适用：全新机器，`/home/aidlux` 下没有旧工作区，直接 4 步跑通。

### 第 1 步：国内镜像浅克隆源码
```bash
cd /home/aidlux
git clone --depth=1 --single-branch -b wk-ladardocking-global-initialpose-1208 \
  https://ghfast.top/https://github.com/gitwangkai/Haier_robot_ws.git
cd /home/aidlux/Haier_robot_ws
```

### 第 2 步：下载并解压 330MB 黄金底座
```bash
# 方式 A：板端走国内镜像直接下载
curl -fSL "https://ghfast.top/https://github.com/gitwangkai/Haier_robot_ws/releases/download/v1.0.62-seed-arm64/s01_base_install_v1.0.62_arm64.tar.gz" \
  -o s01_base_install.tar.gz

# 方式 B：若仓库为 Private 或网络慢，从 Mac 局域网秒传：
# scp "/Users/wk/Sflare/导航相关/Haier_Seeds/s01_base_install_v1.0.62_arm64.tar.gz" aidlux@<机器人IP>:/home/aidlux/Haier_robot_ws/s01_base_install.tar.gz

tar -zxf s01_base_install.tar.gz && rm -f s01_base_install.tar.gz
```

### 第 3 步：跳过重型驱动，物理编译业务层 + 3 个轻量更新驱动包
```bash
cd /home/aidlux/Haier_robot_ws
touch src/aid-ros-driver/COLCON_IGNORE src/cartographer_ros/COLCON_IGNORE urdf_viewer/COLCON_IGNORE
source /opt/ros/humble/setup.bash
export PYTHONNOUSERSITE=1
colcon build --base-paths src --merge-install --cmake-args -DCMAKE_BUILD_TYPE=Release
colcon build --merge-install --paths \
  src/aid-ros-driver/src/uart_bms \
  src/aid-ros-driver/src/uart_ultrasonics \
  src/aid-ros-driver/src/bluesea-ros2/bluesea-ros2 \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
```

### 第 4 步：生产瘦身 + 启动整车服务
```bash
cd /home/aidlux/Haier_robot_ws
chmod +x install/bin/* install/share/robot_bringup/script/* 2>/dev/null || true

# 生产机执行下面这行（开发机跳过）
rm -rf src build log urdf_viewer .git

sudo systemctl restart ros_launch.service
systemctl status ros_launch.service
```

---

## 后续日常维护（两套环境完全共用）

一旦生产机跑起来变成“纯 `install/`”后，**以后改代码都不用再碰生产机的源码**：

1. **在开发机改代码 & 打 OTA 包**：
   ```bash
   cd /home/aidlux/Haier_robot_ws
   # 1) 改完代码并递增 src/robot_bringup/param/release_info.yaml 版本号
   # 2) 重新物理编译
   source /opt/ros/humble/setup.bash && export PYTHONNOUSERSITE=1
   colcon build --base-paths src --merge-install --cmake-args -DCMAKE_BUILD_TYPE=Release
   # 3) 打标准 OTA 包（输出到 ./dist/update_package_<版本号>.tar.gz）
   ./ota/examples/build_update_package.sh . --version <版本号> --min-version 1.0.0 --arch arm64 --output-dir ./dist
   ```
2. **推送到生产机原子替换 `install/`**（或直接走上位机 **ROS OTA** 页签 / `./ota/tools/publish_ros_ota.sh` 云端推送）：
   - 局域网手工升级时，`pre_install.sh` 会自动停服并将旧 `install/` 备份到 `.ota-backups/install_<时间戳>`；替换后 `post_install.sh` 自动修权限并拉起 `ros_launch.service`。
   - 异常时只需把 `.ota-backups/install_<最近时间戳>` 拷回 `install/` 再重启服务即可 10 秒回滚。
