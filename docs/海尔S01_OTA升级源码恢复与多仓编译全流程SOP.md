# 海尔 S01 机器人 OTA 升级源码恢复与多仓编译全流程操作手册 (SOP)

> **适用范围**：海尔 S01 智能服务机器人 (Qualcomm Snapdragon 8-core ARM64 / AidLux ROS2 Humble)  
> **核心目标**：从 OTA 升级完成后的制品包中提取并比对差异，全量恢复为干净源码，合并到 Codeup 业务分支，完成依赖与驱动 Submodule 管理、分层编译验证、防回退保护及最终实机部署。

---

## 目录
- [一、 系统架构与工作空间拓扑](#一-系统架构与工作空间拓扑)
- [二、 阶段一：OTA 升级取证与差异提取比对](#二-阶段一ota-升级取证与差异提取比对)
- [三、 阶段二：源码形式恢复与逆向重构规范](#三-阶段二源码形式恢复与逆向重构规范)
- [四、 阶段三：关键定制特性的防回退审查](#四-阶段三关键定制特性的防回退审查)
- [五、 阶段四：Git 分支与 Submodule 驱动仓管理](#五-阶段四git-分支与-submodule-驱动仓管理)
- [六、 阶段五：分层编译构建全流程 (Colcon Build)](#六-阶段五分层编译构建全流程-colcon-build)
- [七、 阶段六：单元测试与离线语法自检](#七-阶段六单元测试与离线语法自检)
- [八、 阶段七：代码提交、远程推送与生产部署](#八-阶段七代码提交远程推送与生产部署)
- [九、 高频疑难排错与避坑指南 (Troubleshooting)](#九-高频疑难排错与避坑指南-troubleshooting)

---

## 一、 系统架构与工作空间拓扑

在进行任何代码修改或编译前，必须清晰理解机器人的目录拓扑分工：

```
/home/aidlux/
├── Haier_robot_ws/                     # [生产环境] 开机自启服务加载的安装目录
│   ├── install/                        # 包含系统底包与预编译驱动（Cartographer、底层硬件驱动等）
│   └── .ota-backups/                   # 历史升级备份快照目录
├── Haier_robot_ws_codeup/              # [开发环境] 绑定阿里云 Codeup 的主 Git 仓库
│   └── src/
│       ├── aid-ros-driver/             # [Git Submodule] 通用硬件驱动子模块独立仓库
│       ├── aid_robot_msgs/             # 自定义消息/服务接口包
│       ├── aid_robot_py/               # 机器人业务逻辑、导航辅助、状态机管理
│       ├── aid_person_follow/          # 视觉人体跟踪与底盘跟随系统
│       ├── hair_arm_control/           # 机械臂 Web 控制与规划节点
│       └── robot_bringup/              # 核心启动 Launch、参数 YAML、URDF、标定外参
└── /tmp/ota-agent/
    ├── downloads/                      # OTA 升级原始归档包 (如 1.0.62.tar.gz)
    └── extracted/                      # OTA 升级解压目录 (extracted/1.0.62/app/install/)
```

---

## 二、 阶段一：OTA 升级取证与差异提取比对

当机器人通过系统后台完成 OTA 升级后，车端 `/tmp/ota-agent/extracted/` 下会保留解压后的完整新版本产物。

### 1. 确认当前版本与提交信息
```bash
# 查看新版本号与 commit 说明（以 1.0.62 为例）
cat /tmp/ota-agent/extracted/1.0.62/app/install/share/robot_bringup/param/release_info.yaml
```

### 2. 跨版本全量过滤比对（定位具体改动了哪些包）
使用 `diff` 对比上一版本（如 1.0.61）与新版本（1.0.62），过滤编译噪音（`.pyc`, `__pycache__`, checksum）：
```bash
diff -rq /tmp/ota-agent/extracted/1.0.61 /tmp/ota-agent/extracted/1.0.62 \
  | grep -v '\.pyc' \
  | grep -v '__pycache__' \
  | grep -v 'checksum.txt' \
  | grep -v 'info.json'
```

### 3. 将新版本与当前代码仓对比
```bash
# 比对特定功能包（如 aid_robot_py）
diff -rq /home/aidlux/Haier_robot_ws_codeup/src/aid_robot_py/aid_robot_py \
  /tmp/ota-agent/extracted/1.0.62/app/install/lib/python3.10/site-packages/aid_robot_py \
  | grep -v '__pycache__'

# 比对 Launch 启动文件
diff -u /home/aidlux/Haier_robot_ws_codeup/src/robot_bringup/launch/robot_timer.launch.py \
  /tmp/ota-agent/extracted/1.0.62/app/install/share/robot_bringup/launch/robot_timer.launch.py
```

---

## 三、 阶段二：源码形式恢复与逆向重构规范

OTA 制品包中既包含纯 Python/C++ 文本，也可能包含经过 Cython 编译的 `.so` 二进制。恢复时遵循以下规范：

### 1. 纯文本节点与脚本的直接提取
对于 `.py` 脚本、Launch 文件、配置文件：
```bash
# 复制新增加的独立节点
cp /tmp/ota-agent/extracted/1.0.62/app/install/lib/python3.10/site-packages/aid_robot_py/block_monitor_node.py \
   /home/aidlux/Haier_robot_ws_codeup/src/aid_robot_py/aid_robot_py/

# 复制启动探测脚本并赋可执行权限
cp /tmp/ota-agent/extracted/1.0.62/app/install/share/robot_bringup/script/detect_arm_type.py \
   /home/aidlux/Haier_robot_ws_codeup/src/robot_bringup/script/
chmod +x /home/aidlux/Haier_robot_ws_codeup/src/robot_bringup/script/detect_arm_type.py
```

### 2. ROS2 接口消息 (.msg / .srv) 恢复与注册
```bash
# 1. 复制消息文件
cp /tmp/ota-agent/extracted/1.0.62/app/install/share/aid_robot_msgs/msg/BlockStatus.msg \
   /home/aidlux/Haier_robot_ws_codeup/src/aid_robot_msgs/msg/

# 2. 在 CMakeLists.txt 中注册新增的消息
# 编辑 src/aid_robot_msgs/CMakeLists.txt，在 set(msg_files ...) 列表中追加 "msg/BlockStatus.msg"
```

### 3. Python EntryPoint 注册
若新增了 Python 节点，必须同步更新其功能包的 `setup.py`：
```python
# src/aid_robot_py/setup.py 中 console_scripts 添加：
'block_monitor_node = aid_robot_py.block_monitor_node:main',
```

### 4. Cython / .so 二进制模块的标准 ctypes 源码逆向恢复
若厂商下发的模块是编译后的 `xxx.cpython-310-aarch64-linux-gnu.so`（如 `aidlux_arm_shm.so`）：
1. **探测内部导出函数与接口**：
   ```bash
   python3 -c "import sys; sys.path.insert(0, '/tmp/ota-agent/extracted/1.0.62/app/install/lib/python3.10/site-packages'); import hair_arm_control.fisheye.aidlux_arm_shm as m; print(dir(m)); help(m)"
   ```
2. **重构为清晰易维护的标准 Python 类**：
   使用 Python 原生 `ctypes` 加载底层 `.so`（如 `libaidlux_arm_shm.so`），严格封装参数类型（`argtypes`）、返回类型（`restype`）与异常保护，摆脱对临时 Cython 编译环境的强依赖。

---

## 四、 阶段三：关键定制特性的防回退审查

> [!WARNING]
> 厂商的 OTA 部署包通常是以其官方默认硬件（如 AprilTag 标靶、无差速保护）为基准打包的。**直接暴力覆盖会导致团队此前的所有定向改进全面倒退！** 每次合并前必须重点核验以下三项：

### 1. 纯激光雷达充电桩回充保全
- **审查文件**：`src/robot_bringup/launch/robot_timer.launch.py`
- **防回退准则**：严禁回退为 `robot_docking_with_apriltag_real.launch.py`！必须坚决保留：
  ```python
  IncludeLaunchDescription(
      PythonLaunchDescriptionSource([
          robot_bringup_launch_dir,
          "/robot_docking_with_lidar.launch.py"
      ]),
      launch_arguments={
          'use_sim_time': use_sim_time,
          'docking_params_file': os.path.join(
              get_package_share_directory('robot_bringup'),
              'param',
              'robot_docking.yaml'
          )
      }.items()
  )
  ```

### 2. 地图服务空路径崩溃防护
- **审查文件**：`src/aid_robot_py/aid_robot_py/map_manager_server.py`
- **防回退准则**：厂商旧代码在无航点时直接赋值 `response.message = None`，会导致 ROS2 IDL 强类型序列化抛出致命异常。必须确保保留防护逻辑：
  ```python
  empty_path = Path()
  empty_path.header.frame_id = "map"
  empty_path.header.stamp = self.get_clock().now().to_msg()
  response.message = empty_path
  ```

### 3. 轻量化关节状态聚合节点保全
- **审查文件**：`src/robot_bringup/launch/robot_state_publisher.launch.py`
- **防回退准则**：在引入 1.0.62 双臂型 `wrist_model` 动态切换 URDF 的同时，必须保留 `/moveit_joint_states` 重映射与 C++ 编写的 `joint_state_aggregator` 聚合节点。

---

## 五、 阶段四：Git 分支与 Submodule 驱动仓管理

### 1. 检出与创建工作分支
```bash
cd /home/aidlux/Haier_robot_ws_codeup

# 查看远程分支
git fetch origin

# 基于上一个验证完备的分支检出新分支
git checkout -b wk-ladardocking origin/wk-ladardocking-follow-56branch
```

### 2. 理解并操作 `aid-ros-driver` 子模块 (Submodule)

#### Q: 为什么界面上显示 `aid-ros-driver @ 7676bb0e`？
- 这是一个 **Git Submodule（子模块）** 指针。
- 主仓库与底层驱动解耦：上层应用算法（导航、回充、视觉）与底层电机/传感器驱动独立迭代。
- 主仓库通过记录一个经过严格实机测试通过的 Commit 哈希（如 `7676bb0e`，对应底盘急停重使能 e-stop re-arm 修复），防止硬件驱动意外更新导致整车失效。

#### 子模块克隆避坑（免密 SSH 配置）：
主仓库中的 `.gitmodules` 默认若配置了 HTTPS 地址，直接执行拉取会报终端无 tty 无法输入账号密码。按如下步骤无损切为 SSH：

```bash
# 1. 修改子模块配置为 SSH 地址
git config submodule.src/aid-ros-driver.url git@codeup.aliyun.com:68199f0ce5b44f78b1c0012f/lab-ai/aid-ros-driver.git

# 2. 拉取/同步子模块源码
git submodule update --init --recursive

# 3. 查看当前子模块所处的提交
git submodule status
```

#### 如果更新了底层驱动，如何提交子模块更新？
```bash
# 进入子模块目录进行常规 git 提交
cd src/aid-ros-driver
git checkout fix/estop-rearm-into-unified-20261110
# ... 修改并 commit ...
git push origin fix/estop-rearm-into-unified-20261110

# 返回主仓库锁定新 Commit
cd /home/aidlux/Haier_robot_ws_codeup
git add src/aid-ros-driver
git commit -m "chore(zlac): update aid-ros-driver to <new-commit-hash>"
```

---

## 六、 阶段五：分层编译构建全流程 (Colcon Build)

因为海尔机器人的系统底层包含了非常多的驱动和算法依赖，如果盲目全量编译整个工作空间，可能耗时数十分钟甚至遭遇系统依赖冲突。必须掌握**分层编译机制**。

### 1. 环境变量准备（核心基石）
```bash
# 1. 引入 ROS2 系统环境
source /opt/ros/humble/setup.bash

# 2. 引入机器人已构建的底包环境（极为关键：提供 cartographer, aid_filter 等预编译包）
source /home/aidlux/Haier_robot_ws/install/setup.bash

# 3. 隔离用户目录 Python 包，防止版本污染
export PYTHONNOUSERSITE=1
```

### 2. 分层按需构建（增量高频开发）

#### 步骤 A：优先编译消息定义包（若新增了 .msg / .srv）
```bash
cd /home/aidlux/Haier_robot_ws_codeup
colcon build --packages-select aid_robot_msgs
```

#### 步骤 B：编译上层 Python 与 C++ 业务包
```bash
colcon build --packages-select aid_robot_py aid_person_follow arm_action_test robot_bringup
```

#### 步骤 C：编译含 Cython 扩展的机械臂控制包
```bash
colcon build --packages-select hair_arm_control
```

### 3. 全量构建命令（如需连同底层驱动一并全量重新编译）
```bash
cd /home/aidlux/Haier_robot_ws_codeup
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
```

---

## 七、 阶段六：单元测试与离线语法自检

在推送与部署前，必须进行回归测试，确保没有语法破坏与接口违约。

### 1. 运行 C++ 单元测试与安全状态机断言
```bash
source /opt/ros/humble/setup.bash
source /home/aidlux/Haier_robot_ws/install/setup.bash
cd /home/aidlux/Haier_robot_ws_codeup

# 运行 robot_bringup 测试集（包含急停状态机、地图保存事务测试等）
colcon test --packages-select robot_bringup
colcon test-result --verbose
# 预期输出：Summary: 3 tests, 0 errors, 0 failures, 1 skipped (PASS)
```

### 2. Python 模块快速离线编译校验（检查语法是否有语法错误/Tab缩进错误）
```bash
python3 -m py_compile src/aid_robot_py/aid_robot_py/block_monitor_node.py
python3 -m py_compile src/aid_robot_py/aid_robot_py/waypoint_manage.py
python3 -m py_compile src/aid_person_follow/aid_person_follow/person_tracker_node.py
python3 -m py_compile src/hair_arm_control/hair_arm_control/fisheye/aidlux_arm_shm.py
```

---

## 八、 阶段七：代码提交、远程推送与生产部署

### 1. Git 状态审查与规范提交
```bash
cd /home/aidlux/Haier_robot_ws_codeup

# 检查当前改动文件树
git status

# 检查差异统计
git diff --stat

# 暂存受影响目录
git add src/aid_aging_test src/aid_person_follow src/aid_robot_msgs src/aid_robot_py src/hair_arm_control src/robot_bringup

# 提交（遵循 Conventional Commits 规范）
git commit -m "feat(ota): restore and merge v1.0.62 changes into wk-ladardocking

- aid_robot_msgs: add BlockStatus.msg for navigation obstacle/person blocking detection
- aid_robot_py: add block_monitor_node and entry point; add open-path roundtrip progress tracking in waypoint_manage.py
- aid_person_follow: support disarmed camera preview (debug_when_disabled), persistent camera offset storage (camera_offset_file)
- hair_arm_control: add aidlux_arm_shm.py ctypes wrapper; support decoupled/differential wrist models and signs in servo_control.launch.py
- robot_bringup: bump release_info to v1.0.62, increase startup sleep to 45s, add network routes, add detect_arm_type.py, integrate block_monitor_node into launch files, and support dynamic wrist_model URDF switching while preserving joint_state_aggregator and lidar docking
- arm_action_test: isolate logging into dedicated node directory"
```

### 2. 推送到 Codeup 远程分支
```bash
git push -u origin wk-ladardocking
```

### 3. 生产环境部署与热重启生效
如果需要将新编译的代码部署到整机自启服务中运行：
```bash
# 1. 确认当前自启服务正在运行
systemctl status ros_launch.service

# 2. 将编译出来的安装产物同步覆盖至生产目录（保持备份）
# 注意：若使用符号链接构建，也可以直接在 start 脚本中切换源指向

# 3. 重启机器人主启动服务
sudo systemctl restart ros_launch.service

# 4. 实时追踪机器人自启启动日志
journalctl -u ros_launch.service -f -n 200
```

---

## 九、 高频疑难排错与避坑指南 (Troubleshooting)

### 1. 编译报 `Failed to find package.sh: check that the following packages have been built: aid_filter, cartographer...`
- **根本原因**：直接在 `Haier_robot_ws_codeup` 编译时，系统找不到底层 Cartographer 和滤波库。
- **解决方案**：在运行 `colcon build` 之前，必须先 `source /home/aidlux/Haier_robot_ws/install/setup.bash`，利用已有的安装制品提供依赖。

### 2. 子模块拉取报 `fatal: could not read Username for 'https://codeup.aliyun.com': No such device or address`
- **根本原因**：`.gitmodules` 默认配置为 HTTPS 协议，机器人自动化终端无交互式密码输入通道。
- **解决方案**：执行命令将该子模块在本地 Git 配置中替换为 SSH 协议：
  ```bash
  git config submodule.src/aid-ros-driver.url git@codeup.aliyun.com:68199f0ce5b44f78b1c0012f/lab-ai/aid-ros-driver.git
  git submodule update --init --recursive
  ```

### 3. 开机自启机械臂连接偶现报错 `ERR_BUSY_CONTROLLER`
- **根本原因**：`detect_arm_type.py` 在启动前通过 PallasSDK 短暂探测产品型号。由于机械臂控制器同一时刻只允许一个上位机登录，若探测脚本断开异常，会霸占控制器连接。
- **解决方案**：`detect_arm_type.py` 必须在 `finally` 块中严格显式调用 `ctrl.disconnect()` 与 `ctrl.destroy()`，释放独占锁后再交由 `servo_control_node` 正式连接。

### 4. 为什么导航时激光雷达回充没有触发，依然是二维码视觉回充？
- **根本原因**：OTA 升级重置了 `robot_timer.launch.py`，把 `robot_docking_with_lidar.launch.py` 覆盖成了 `robot_docking_with_apriltag_real.launch.py`。
- **解决方案**：检查 `src/robot_bringup/launch/robot_timer.launch.py` 第 40-55 行，恢复为引用 `robot_docking_with_lidar.launch.py` 并传入 `robot_docking.yaml` 参数文件。
