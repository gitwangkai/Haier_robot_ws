# 海尔 S01 仿真系统 AI 交接与服务器运行手册

**更新时间**：2026-09-09  
**本地工作区**：`/Users/wk/Sflare/gemini/Haier_robot_ws`  
**GPU 服务器工作区**：`/home/user/Haier_robot_ws`  
**目标镜像**：`s01-sim:humble`  
**目标容器**：`s01-sim`  
**ROS 域**：`ROS_DOMAIN_ID=15`  

> 本文可直接交给后续 AI。任何“已验证”结论均限定在文中记录的阶段和证据；服务器运行状态、网络、容器和 ROS 图在继续操作前必须重新检查。本文不包含服务器密码或其他凭证。

## 1. 当前交接状态

### 1.1 已完成

1. 建立 `src/s01_sim` 独立 ROS 2 Humble / Gazebo Fortress 仿真包，保留底盘、头部、双臂控制链。
2. 仿真传感器链已经扩充到七个实体相机、八路图像流：
   - 头部 RGB：`/camera/head/image_raw`
   - 左腕 RGB：`/camera/left_wrist/image_raw`
   - 右腕 RGB：`/camera/wrist/image_raw`
   - 下视 RGB-D：`/camera/depth_down/image_raw`、`/camera/depth_down/depth/image_raw`
   - 上视 RGB-D：`/camera/depth_up/image_raw`、`/camera/depth_up/depth/image_raw`
   - 后置回充 RGB：`/rear_camera/image_raw`
3. 已接入 `/scan`、`/ultrasonic/range`、`/odom`、双深度点云、Dashboard 和 Foxglove Bridge。
4. Nav2 参数已改为 ROS 2 Humble 原生插件，先前服务器运行证据显示 `amcl`、`planner_server`、`controller_server`、`bt_navigator` 均为 `active [3]`。这是五指模型替换前的运行证据，重建后必须复验。
5. 已修复 Dashboard 的双腕相机区分、深度图显示、超声波状态和 Nav2 生命周期状态逻辑。
6. 已将旧三指手模型替换为已有 ROHand LiteS 左右五指模型：
   - 新增 `src/s01_sim/urdf/hands.xacro`。
   - `arms.xacro` 删除旧三指分支并接入 `s01_hands` 宏。
   - 左右手各 26 个 link，共 52 个 link；共 52 个 joint（含两个腕部安装 joint）。
   - 104 个 visual/collision mesh 引用均指向 `rohand_lites_urdf_ros2`。
   - 50 个手指内部 joint 当前均设为 `fixed`，用于稳定零姿态显示；当前不代表五指可驱动。
   - 左、右腕相机及 optical frame 保留。
7. 本地结构审查已确认：旧三指命名清除、五指拓扑和供体模型一致、安装位姿一致、104 个网格文件存在。
8. 2026-09-09 21:35，四个文件已由用户上传并替换到服务器源码树，且源/目标 `cmp` 成功。

### 1.2 服务器已替换文件的可信哈希

```text
bace008b55467deda3acd3e0f5c0dba84af090d7f76a3b5a985c23de9a66eef7  src/s01_sim/urdf/hands.xacro
9acf01a0196517b78f7f94ba5714662e7a526eff6ce45775d1814e614c161535  src/s01_sim/urdf/arms.xacro
9f9d6c558ebde453bb582b35ff1b1f668b7666dcb3def8bb7ba51d88021ff974  src/s01_sim/package.xml
2ba4b3c01d4f5a81acf6cd7c5372feb9fe4c2294f1a8a453bfa13392b54aed49  src/s01_sim/tests/test_offline.py
```

> 2026-09-09 更新（两轮）：
> ① 修复离线测试在 Humble 容器内的 ROS 初始化问题（6 个 `NotInitializedException`：新增模块级
>   `setUpModule/tearDownModule` 做 `rclpy.init/shutdown`，RangeAdapter 测试改用录制型 mock publisher
>   与 `get_parameter` 注入异常，并统一 `addCleanup` 安全销毁节点）。
> ② 修复真实 rclpy 环境下暴露的两个测试断言/打桩不兼容：`test_transition_subscription_references_retained`
>   由写死 `len==2` 改为相对 `initial_count+2`（构造器会创建 4 个真实 lifecycle transition 订阅）；
>   `test_unfinished_futures_cancelled_on_destroy_node` 的 `mock_destroy_client` 增加对真实 rclpy client
>   （无 `.name`）的委派回原始方法，避免 `super().destroy_node()` 触发 `AttributeError`。
> 哈希已由 `8faf5ed6…` → `7ba1d769…` → `2ba4b3c0…`。其余三个文件哈希不变。

服务器旧文件备份目录：

```text
/home/user/s01-five-finger-backup-20260909-213532
```

### 1.3 尚未完成，必须继续

1. **尚未用五指源码重新构建 `s01-sim:humble` 镜像。**
2. **尚未在新镜像中运行完整离线测试、Xacro 展开和 `check_urdf`。**
3. **尚未用新镜像重启 GPU/Fortress/Nav2 完整容器。**
4. **尚未在线复验 ROS 2、Gazebo、五个控制器、Nav2、超声波、七个实体相机/八路图像、两路点云。**
5. **尚未在 Gazebo GUI 与 Foxglove 目视确认五指模型不散架、左右安装方向正确、网格无缺失。**
6. `scripts/run.sh gpu` 当前只传递 `backend:=fortress` 与 `enable_rgbd_smoke`，**没有传递 `enable_nav2:=true`**。完整导航模式应使用本文的直接 `docker run` 命令；后续可单独修复 runner 并回归测试。
7. 五指当前仅为固定零姿态模型。若需要手指动作，还需设计驱动接口、关节约束、mimic/传动和 ros2_control 控制器，不能把当前状态描述为“可控五指”。
8. Mac 到服务器的 SSH 连接此前出现“22 端口可达但认证前断开”，所以 SSH 隧道方式需要重新验证；ToDesk 中在服务器本机打开界面不依赖该隧道。

## 2. 关键文件

- `src/s01_sim/urdf/hands.xacro`：左右 ROHand 五指模型与腕部固定安装。
- `src/s01_sim/urdf/arms.xacro`：双臂、双腕相机和五指宏入口。
- `src/s01_sim/urdf/s01.urdf.xacro`：整机 Xacro 入口。
- `src/s01_sim/config/sensors.yaml`：Gazebo 到 ROS 2 的传感器话题映射。
- `src/s01_sim/config/nav2_sim.yaml`：Nav2 仿真参数。
- `src/s01_sim/launch/dashboard.launch.py`：仿真、Nav2 和 Dashboard 组合入口。
- `src/s01_sim/launch/nav_sim.launch.py`：仿真与 Nav2 bringup。
- `src/s01_sim/launch/sim.launch.py`：Gazebo/ROS 2 Control/bridge/点云入口。
- `src/s01_sim/scripts/dashboard.py`：8080 Dashboard。
- `src/s01_sim/scripts/verify_container.sh`：离线、mock、Fortress 验证入口。
- `src/s01_sim/docker/build_context.sh`：白名单构建上下文与镜像构建。
- `src/s01_sim/docker/Dockerfile`：Humble/Fortress 镜像。

## 3. 服务器一次性环境检查

在 **GPU 服务器终端** 执行：

```bash
cd /home/user/Haier_robot_ws

printf '%s\n' '=== OS / GPU / Docker ==='
uname -a
cat /etc/os-release | sed -n '1,8p'
nvidia-smi
sudo docker version
sudo docker info | grep -E 'Runtimes|Default Runtime'

printf '%s\n' '=== NVIDIA container smoke test ==='
sudo docker run --rm --gpus all ubuntu:24.04 nvidia-smi

printf '%s\n' '=== Current S01 containers and ports ==='
sudo docker ps -a --filter name=s01-sim
sudo ss -lntp | grep -E ':8080|:8765' || true
```

只有 `docker run --gpus all ... nvidia-smi` 成功，才继续 GPU 仿真。

### NVIDIA Container Toolkit 尚未配置时（仅执行一次）

这些命令会修改 Docker runtime 并重启 Docker，会中断正在运行的容器：

```bash
sudo nvidia-ctk runtime configure --runtime=docker
sudo systemctl restart docker
sudo docker info | grep -E 'Runtimes|Default Runtime'
sudo docker run --rm --gpus all ubuntu:24.04 nvidia-smi
```

## 4. 构建五指版镜像

### 4.1 为当前镜像建立回滚标签

在停止旧容器前执行：

```bash
cd /home/user/Haier_robot_ws
ROLLBACK_TAG="s01-sim:rollback-$(date +%Y%m%d-%H%M%S)"
sudo docker image inspect s01-sim:humble >/dev/null
sudo docker tag s01-sim:humble "$ROLLBACK_TAG"
echo "回滚镜像：$ROLLBACK_TAG"
```

记录终端输出的回滚标签。

### 4.2 构建

`build_context.sh` 会重新生成唯一允许的隔离目录，并把 `rohand_lites_urdf_ros2` 符号链接实体化：

```bash
cd /home/user/Haier_robot_ws
sudo env IMAGE_TAG=s01-sim:humble \
  ./src/s01_sim/docker/build_context.sh \
  /home/user/Haier_robot_ws/build/docker_context \
  2>&1 | tee /home/user/s01-build-five-finger.log
test "${PIPESTATUS[0]}" -eq 0
sudo docker image inspect s01-sim:humble --format 'IMAGE={{.Id}} CREATED={{.Created}} SIZE={{.Size}}'
```

如果构建失败，不停止旧 `s01-sim` 容器；保存 `/home/user/s01-build-five-finger.log` 供诊断。

## 5. 新镜像离线验收

```bash
sudo docker run --rm --name s01-sim-verify \
  s01-sim:humble \
  /ws/src/s01_sim/scripts/verify_container.sh offline \
  2>&1 | tee /home/user/s01-offline-five-finger.log
test "${PIPESTATUS[0]}" -eq 0
```

再核对容器内文件哈希：

```bash
sudo docker run --rm s01-sim:humble bash -lc '
sha256sum \
  /ws/src/s01_sim/urdf/hands.xacro \
  /ws/src/s01_sim/urdf/arms.xacro \
  /ws/src/s01_sim/package.xml \
  /ws/src/s01_sim/tests/test_offline.py
'
```

哈希必须与第 1.2 节完全一致。测试或哈希不一致时，不切换线上容器。

## 6. 启动完整 GPU / Fortress / Nav2 / Dashboard / Foxglove

### 6.1 ToDesk 或服务器本机访问：仅绑定回环地址

先停止旧容器，再启动新容器：

```bash
sudo docker rm -f s01-gazebo-gui 2>/dev/null || true
sudo docker rm -f s01-sim 2>/dev/null || true

sudo docker run -d \
  --name s01-sim \
  --restart unless-stopped \
  --gpus all \
  -e NVIDIA_DRIVER_CAPABILITIES=all \
  -e IGN_GAZEBO_SYSTEM_PLUGIN_PATH=/opt/ros/humble/lib \
  -e IGN_PARTITION=s01_sim \
  -e ROS_DOMAIN_ID=15 \
  -e ROS_LOCALHOST_ONLY=1 \
  -e RMW_IMPLEMENTATION=rmw_cyclonedds_cpp \
  -e CYCLONEDDS_URI=file:///ws/src/s01_sim/config/cyclonedds.xml \
  -p 127.0.0.1:8080:8080 \
  -p 127.0.0.1:8765:8765 \
  s01-sim:humble \
  ros2 launch s01_sim dashboard.launch.py \
    backend:=fortress \
    enable_nav2:=true \
    headless_rendering:=true \
    full_resolution:=false \
    enable_rgbd_smoke:=false \
    host:=0.0.0.0 \
    port:=8080

sudo docker logs --tail 200 -f s01-sim
```

按 `Ctrl+C` 只退出日志跟踪，不会停止容器。

服务器桌面浏览器打开：

- Dashboard：`http://127.0.0.1:8080`
- Foxglove WebSocket：`ws://127.0.0.1:8765`

`enable_rgbd_smoke:=false` 会关闭世界固定诊断相机；七个实体相机仍输出八路图像。

### 6.2 同一局域网或可信 VPN 直接访问

将上面两个端口映射改为：

```bash
  -p 0.0.0.0:8080:8080 \
  -p 0.0.0.0:8765:8765 \
```

服务器已知局域网地址曾为 `172.168.101.64`，但应在每次启动前重新执行：

```bash
hostname -I
sudo ss -lntp | grep -E ':8080|:8765'
```

客户端打开：

- Dashboard：`http://<服务器当前可达IP>:8080`
- Foxglove：`ws://<服务器当前可达IP>:8765`

`172.168.x.x` 属于私网地址。客户端不在同一局域网时，必须通过可信 VPN、SSH 隧道或 ToDesk；不能把私网地址当成公网地址使用。

## 7. 远端电脑安全访问

### 7.1 SSH 隧道（在远端 Mac/PC 终端执行）

服务器容器按 6.1 节绑定 `127.0.0.1` 后，在远端电脑执行：

```bash
ssh -N \
  -L 8080:127.0.0.1:8080 \
  -L 8765:127.0.0.1:8765 \
  user@<服务器可达IP或VPN地址>
```

隧道保持运行，然后在远端电脑打开：

- Dashboard：`http://127.0.0.1:8080`
- Foxglove：`ws://127.0.0.1:8765`

此前从 Mac 到服务器 SSH 曾在认证前断开；若问题重现，应先修复 SSH/VPN 路径，不能把隧道启动命令无输出视为成功。

### 7.2 ToDesk

ToDesk 只负责远程操作服务器桌面。在 ToDesk 中打开服务器 Firefox，使用 `http://127.0.0.1:8080`；打开服务器上的 Foxglove，连接 `ws://127.0.0.1:8765`。Gazebo 原生 GUI 也应在 ToDesk 所显示的服务器桌面启动。

## 8. 启动 Gazebo 原生 GUI（服务器桌面）

主容器运行的是 `ign gazebo -s --headless-rendering` 服务端。Gazebo GUI 需要单独连接同一个 Ignition Transport 网络。

在 **ToDesk 内的服务器桌面终端** 执行：

```bash
printf 'DISPLAY=%s\nXAUTHORITY=%s\nSESSION=%s\n' \
  "$DISPLAY" "$XAUTHORITY" "$XDG_SESSION_TYPE"
test -n "${DISPLAY:-}"
test -r "${XAUTHORITY:-}"
test -S "/tmp/.X11-unix/X${DISPLAY#:}"

xhost +SI:localuser:root
sudo docker rm -f s01-gazebo-gui 2>/dev/null || true

sudo docker run -d \
  --name s01-gazebo-gui \
  --gpus all \
  --network container:s01-sim \
  -e DISPLAY="$DISPLAY" \
  -e XAUTHORITY=/tmp/.Xauthority \
  -e QT_X11_NO_MITSHM=1 \
  -e NVIDIA_DRIVER_CAPABILITIES=all \
  -e IGN_PARTITION=s01_sim \
  -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
  -v "$XAUTHORITY:/tmp/.Xauthority:ro" \
  s01-sim:humble \
  ign gazebo -g

sudo docker logs --tail 100 s01-gazebo-gui
```

停止 GUI 并撤销 X11 root 授权：

```bash
sudo docker rm -f s01-gazebo-gui
xhost -SI:localuser:root
```

Gazebo GUI 显示完整 `showroom.sdf` 展厅和物理机器人；Dashboard 主要显示传感器画面与状态；Foxglove 显示 ROS 地图、TF、RobotModel、点云和导航数据。三者用途不同。

## 9. Foxglove 推荐配置

连接 URL：服务器本机/SSH 隧道用 `ws://127.0.0.1:8765`；可信局域网/VPN 用 `ws://<服务器IP>:8765`。

3D 面板配置：

- Fixed Frame：`map`
- Robot Model：`/robot_description`
- TF：`/tf` 与 `/tf_static`
- 地图：`/map`
- 激光雷达：`/scan`
- 下深度点云：`/camera/depth_down/points`
- 上深度点云：`/camera/depth_up/points`
- 定位：`/amcl_pose`
- 机器人状态：`/joint_states`、`/odom`
- 导航环境：`/global_costmap/costmap`、`/local_costmap/costmap`

五指版重新构建并启动后，必须刷新 Foxglove 页面或重新连接数据源，避免继续使用旧 `/robot_description`。若模型仍散架，先检查 `/tf_static` 和运行时 `robot_description` 是否包含 `rohand_l_base_link`、`rohand_r_base_link` 及两侧 distal links，再检查浏览器缓存和 mesh 资源错误。

## 10. 在线验收命令

### 10.1 容器、GPU、进程与错误日志

```bash
sudo docker ps --filter name=s01-sim
sudo docker exec s01-sim nvidia-smi
sudo docker exec s01-sim bash -lc 'ps -eo pid,args | grep "[i]gn gazebo"'
sudo docker logs --tail 500 s01-sim | grep -Ei 'error|fatal|exception|mesh|resource|failed' || true
curl -fsS http://127.0.0.1:8080/api/telemetry | python3 -m json.tool | head -120
```

### 10.2 ROS 2、控制器、Nav2、五指 TF

```bash
sudo docker exec s01-sim bash -lc '
set -e
source /opt/ros/humble/setup.bash
source /ws/install/setup.bash

echo "=== ROS nodes ==="
ros2 node list | sort

echo "=== Controllers ==="
ros2 control list_controllers --controller-manager /controller_manager

echo "=== Nav2 lifecycle ==="
for n in amcl planner_server controller_server bt_navigator; do
  printf "%s: " "$n"
  timeout 10 ros2 lifecycle get "/$n"
done

echo "=== Runtime robot_description contains both ROHands ==="
ros2 param get /robot_state_publisher robot_description > /tmp/runtime_robot_description.txt
for link in \
  rohand_l_base_link rohand_r_base_link \
  rohand_l_if_distal_link rohand_l_mf_distal_link rohand_l_rf_distal_link rohand_l_lf_distal_link rohand_l_th_distal_link \
  rohand_r_if_distal_link rohand_r_mf_distal_link rohand_r_rf_distal_link rohand_r_lf_distal_link rohand_r_th_distal_link; do
  grep -q "$link" /tmp/runtime_robot_description.txt && echo "PASS $link" || { echo "FAIL $link"; exit 1; }
done

echo "=== Five-finger TF connectivity ==="
timeout 15 ros2 run tf2_ros tf2_echo base_footprint rohand_l_th_distal_link --once
timeout 15 ros2 run tf2_ros tf2_echo base_footprint rohand_r_th_distal_link --once
'
```

控制器期望至少看到以下五个 `active`：`joint_state_broadcaster`、`base_controller`、`head_controller`、`left_arm_controller`、`right_arm_controller`。

### 10.3 超声波、激光、点云和八路图像

```bash
sudo docker exec s01-sim bash -lc '
set -e
source /opt/ros/humble/setup.bash
source /ws/install/setup.bash

topics=(
  /scan
  /ultrasonic/range
  /camera/depth_down/points
  /camera/depth_up/points
  /camera/head/image_raw
  /camera/left_wrist/image_raw
  /camera/wrist/image_raw
  /camera/depth_down/image_raw
  /camera/depth_down/depth/image_raw
  /camera/depth_up/image_raw
  /camera/depth_up/depth/image_raw
  /rear_camera/image_raw
)

for topic in "${topics[@]}"; do
  printf "%-48s" "$topic"
  if timeout 20 ros2 topic echo "$topic" --once >/dev/null 2>&1; then
    echo " PASS"
  else
    echo " FAIL"
  fi
done
'
```

该循环中相机部分应有八个 `PASS`；`/scan`、`/ultrasonic/range` 和两路点云也必须各自 `PASS`。

### 10.4 Dashboard 端点

```bash
curl -fsS -o /dev/null -w 'dashboard HTTP=%{http_code}\n' http://127.0.0.1:8080/
curl -fsS -o /dev/null -w 'telemetry HTTP=%{http_code}\n' http://127.0.0.1:8080/api/telemetry

for camera in head left_wrist wrist depth_down_rgb depth_down_depth depth_up_rgb depth_up_depth rear; do
  curl -fsS -o "/tmp/${camera}.img" -w "$camera HTTP=%{http_code} TYPE=%{content_type} SIZE=%{size_download}\n" \
    "http://127.0.0.1:8080/image/${camera}"
done
```

### 10.5 Nav2 导航目标

先在 Foxglove 查看地图、机器人定位与障碍物，再发送安全的小范围目标：

```bash
sudo docker exec -it s01-sim bash -lc '
source /opt/ros/humble/setup.bash
source /ws/install/setup.bash
ros2 action send_goal --feedback \
  /navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: map}, pose: {position: {x: 1.0, y: 0.0, z: 0.0}, orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}}}}"
'
```

航点脚本：

```bash
sudo docker exec -it s01-sim bash -lc '
source /opt/ros/humble/setup.bash
source /ws/install/setup.bash
ros2 run s01_sim guide_waypoints.py
'
```

## 11. 日常控制与日志

```bash
# 查看状态
sudo docker ps --filter name=s01-sim

# 跟踪日志
sudo docker logs -f --tail 200 s01-sim

# 重启
sudo docker restart s01-sim

# 停止
sudo docker stop s01-sim

# 再次启动
sudo docker start s01-sim

# 删除主容器
sudo docker rm -f s01-sim

# 删除 Gazebo GUI 容器
sudo docker rm -f s01-gazebo-gui
```

## 12. 回滚

如果新镜像构建成功但在线验收失败：

```bash
sudo docker rm -f s01-gazebo-gui 2>/dev/null || true
sudo docker rm -f s01-sim 2>/dev/null || true
sudo docker images --format '{{.Repository}}:{{.Tag}} {{.ID}}' | grep 's01-sim:rollback-'
```

用第 4.1 节记录的真实回滚标签替换 `<回滚标签>`：

```bash
sudo docker tag <回滚标签> s01-sim:humble
```

然后按第 6 节启动。若需要回滚源码，可从以下目录恢复：

```text
/home/user/s01-five-finger-backup-20260909-213532
```

恢复前必须先比较文件并再次备份当前五指版源码，避免覆盖唯一副本。

## 13. 后续 AI 的建议执行顺序

1. 重新读取实际文件与本手册，不根据旧 Walkthrough 宣称完成。
2. 在服务器执行第 3 节只读检查。
3. 建立回滚镜像标签。
4. 构建五指版镜像并保存完整日志。
5. 新镜像离线测试与哈希全部通过后，才停止旧容器。
6. 启动完整 GPU/Fortress/Nav2 模式。
7. 执行第 10 节全部在线验收，记录命令、时间、退出码和关键输出。
8. 在 ToDesk 中启动 Gazebo GUI，目视检查展厅、双腕安装、左右五指、碰撞穿插与散架。
9. 在 Foxglove 刷新连接，检查 RobotModel、TF、地图、两路点云、激光和代价地图。
10. 用户确认画面后，更新 `EXECUTION_REPORT.md`，将“静态通过”“在线通过”“目视通过”分开记录。

## 14. 验收标准

只有同时满足以下条件，才能声明五指版服务器部署完成：

- 新镜像构建退出码 0。
- `verify_container.sh offline` 退出码 0。
- 新镜像内四个文件哈希匹配。
- Gazebo `/clock` 有数据，进程无 fatal/mesh/resource 错误。
- 五个控制器均 active。
- 四个 Nav2 lifecycle 节点均 active。
- `/scan`、`/ultrasonic/range`、两路点云有真实消息。
- 七个实体相机对应的八路图像全部收到消息。
- 运行时 `robot_description` 与 TF 包含左右 ROHand 完整五指链。
- Gazebo GUI 中完整展厅和机器人存在，双手方向正确且不散架。
- Foxglove RobotModel 不散架，地图、激光、点云和代价地图可见。
- Dashboard 八路画面及 ROS/Nav2/超声波状态与 ROS 2 实际数据一致。

