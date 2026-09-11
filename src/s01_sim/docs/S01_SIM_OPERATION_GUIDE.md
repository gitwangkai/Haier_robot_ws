# S01 GPU/Fortress 仿真操作手册

本文档说明如何在 GPU 服务器启动、查看、验证和停止 S01 仿真。它覆盖的是 **ROS 2 Humble + Ignition Gazebo Fortress 的仿真环境**，不会连接或控制实机。

## 1. 当前部署信息与已验收范围

| 项目 | 当前值 |
| --- | --- |
| 服务器系统 | Ubuntu 24.04 |
| GPU | NVIDIA GeForce RTX 4090 D |
| NVIDIA 驱动 | 580.173.02 |
| Docker | 29.1.3 |
| 工作空间 | `/home/user/Haier_robot_ws` |
| 容器名 | `s01-sim` |
| Dashboard | `http://172.168.101.64:8080/` |
| Foxglove WebSocket | `ws://172.168.101.64:8765` |

已在该服务器的 GPU/Fortress 运行时验收：

- 下视 RGB-D 深度：`230400 / 230400` 有效像素，量程约 `0.117–0.597 m`。
- 上视 RGB-D 深度：`230400 / 230400` 有效像素，量程约 `0.569–3.633 m`。
- 两路 RGB-D RGB 图像均为真实非均匀场景画面。

这些结果证明仿真中的相机、渲染、桥接与 Dashboard 数据链工作正常；它们不等同于实机传感器验收。

## 2. 首次登录后的权限检查

```bash
ssh user@172.168.101.64
cd /home/user/Haier_robot_ws

id
getent group docker
docker ps
```

若出现以下错误：

```text
permission denied while trying to connect to the docker API at unix:///var/run/docker.sock
```

说明当前终端是在账号加入 `docker` 组之前打开的。不要重复执行 Docker 启动命令；在当前终端运行：

```bash
newgrp docker
docker ps
```

或关闭该 SSH/远程桌面终端，重新登录后再执行 `docker ps`。当 Docker 正常时，`docker ps` 不应再显示 socket permission denied。

## 3. 启动前检查

```bash
cd /home/user/Haier_robot_ws

nvidia-smi
docker info --format '{{.ServerVersion}}'
docker run --rm --gpus all nvidia/cuda:12.8.0-base-ubuntu24.04 \
  nvidia-smi --query-gpu=name,driver_version --format=csv,noheader
```

预期最后一条命令输出 RTX 4090 D 与驱动版本。若失败，先处理 NVIDIA Container Toolkit 或 Docker runtime，不要启动 Fortress。

检查现有仿真：

```bash
docker ps --filter name=s01-sim
curl -fsS http://127.0.0.1:8080/api/telemetry | head
```

## 4. 最常用启动方式：GPU Fortress + Dashboard

### 4.1 前台启动

适合首轮调试和直接查看启动日志：

```bash
cd /home/user/Haier_robot_ws

BIND_ADDR=0.0.0.0 \
ENABLE_RGBD_SMOKE=true \
bash src/s01_sim/scripts/run.sh gpu
```

参数说明：

- `gpu`：构建受控 Docker 上下文，启动 GPU Fortress、ROS 2、传感器桥接、控制器与 Dashboard。
- `BIND_ADDR=0.0.0.0`：把服务器的 8080 和 8765 暴露给受控局域网。
- `ENABLE_RGBD_SMOKE=true`：启动世界固定 RGB-D 诊断相机，帮助区分渲染故障和机器人模型遮挡。日常运行可设为 `false`。
- `SIM_PROFILE=balanced`（默认）：性能档位，可选 `balanced`（10Hz传感器、关闭动态阴影，大幅提升RTF）或 `quality`（30Hz传感器、保留阴影）。
- `SIM_WRIST_CAMERA_MOUNT=false`（默认）：使用原始实机标定挂载，保证网页腕部画面与实机坐标一致；仅在明确需要无遮挡仿真实验时设为 `true`。
- 脚本默认 `BIND_ADDR=127.0.0.1`、Dashboard 端口 `8080`、Foxglove 端口 `8765`。详细操作参见 [OPERATION_AND_INTERACTION_GUIDE.md](file:///Users/wk/Sflare/gemini/Haier_robot_ws/src/s01_sim/docs/OPERATION_AND_INTERACTION_GUIDE.md)。

### 4.2 后台启动

```bash
cd /home/user/Haier_robot_ws
docker rm -f s01-sim 2>/dev/null || true

nohup env \
  BIND_ADDR=0.0.0.0 \
  ENABLE_RGBD_SMOKE=true \
  bash src/s01_sim/scripts/run.sh gpu \
  > /home/user/s01-sim-fortress.log 2>&1 < /dev/null &
```

查看启动日志：

```bash
tail -f /home/user/s01-sim-fortress.log
```

成功启动后应看到控制器 `joint_state_broadcaster`、`base_controller`、`head_controller`、`left_arm_controller` 与 `right_arm_controller` 激活。

## 5. 在局域网查看仿真显示

同一局域网中的电脑直接在浏览器打开：

```text
http://172.168.101.64:8080/
```

Dashboard 显示真实 ROS 2 消息生成的内容：

| 区域 | ROS 2 话题 |
| --- | --- |
| 头部 RGB | `/camera/head/image_raw` |
| 腕部 RGB | `/camera/wrist/image_raw` |
| 下视 RGB | `/camera/depth_down/image_raw` |
| 下视灰度深度图 | `/camera/depth_down/depth/image_raw` |
| 上视 RGB | `/camera/depth_up/image_raw` |
| 上视灰度深度图 | `/camera/depth_up/depth/image_raw` |
| 激光雷达摘要 | `/scan` |
| 下视/上视点云统计 | `/camera/depth_down/points`、`/camera/depth_up/points` |
| 超声波 | `/ultrasonic/range` |
| 底盘位姿与速度 | `/odom` |
| 导航状态 | Nav2 action status |

页面显示 `UNAVAILABLE` 表示从未收到该话题；`STALE` 表示数据超时。页面不会用假图像或虚构数值填充。

后置回充摄像头当前没有进入仿真模型、传感器配置和 ROS 2 bridge，因此没有对应话题，也不会在 Dashboard 中显示。

### 5.1 Dashboard HTTP 接口

```text
http://172.168.101.64:8080/api/telemetry
http://172.168.101.64:8080/image/head
http://172.168.101.64:8080/image/wrist
http://172.168.101.64:8080/image/depth_down_rgb
http://172.168.101.64:8080/image/depth_down_depth
http://172.168.101.64:8080/image/depth_up_rgb
http://172.168.101.64:8080/image/depth_up_depth
```

## 6. Foxglove 三维可视化

`run.sh gpu` 会映射 8765 端口，但 Foxglove Bridge 需要在容器内单独启动。另开一个服务器终端：

```bash
docker exec -it s01-sim \
  /ws/src/s01_sim/scripts/entrypoint.sh \
  ros2 launch foxglove_bridge foxglove_bridge_launch.xml port:=8765
```

在 Foxglove Studio 中连接：

```text
ws://172.168.101.64:8765
```

建议添加 Image、3D、Plot 或 Raw Messages 面板，并订阅：

```text
/tf
/tf_static
/scan
/odom
/camera/head/image_raw
/camera/wrist/image_raw
/camera/depth_down/image_raw
/camera/depth_down/depth/image_raw
/camera/depth_down/points
/camera/depth_up/image_raw
/camera/depth_up/depth/image_raw
/camera/depth_up/points
```

## 7. 启动 Nav2 导航模式

`run.sh gpu` 默认只启动仿真与 Dashboard。需要 Nav2 时，先停止原容器，再使用以下完整命令：

```bash
docker rm -f s01-sim 2>/dev/null || true

docker run --rm --name s01-sim --gpus all \
  -e NVIDIA_DRIVER_CAPABILITIES=all \
  -e IGN_GAZEBO_SYSTEM_PLUGIN_PATH=/opt/ros/humble/lib \
  -e ROS_DOMAIN_ID=15 \
  -e ROS_LOCALHOST_ONLY=1 \
  -e CYCLONEDDS_URI=file:///ws/src/s01_sim/config/cyclonedds.xml \
  -p 0.0.0.0:8080:8080 \
  -p 0.0.0.0:8765:8765 \
  s01-sim:humble \
  ros2 launch s01_sim dashboard.launch.py \
    backend:=fortress \
    enable_nav2:=true \
    enable_rgbd_smoke:=true
```

该命令采用当前 `dashboard.launch.py` 的真实参数。不要同时另起旧版独立 `nav2_bringup` 命令，避免重复发布导航相关 TF 或 action 服务。

## 8. 可用脚本与用途

```bash
cd /home/user/Haier_robot_ws
```

| 命令 | 用途 |
| --- | --- |
| `bash src/s01_sim/scripts/run.sh mock` | 无 GPU 的 Mock 仿真与 Dashboard |
| `bash src/s01_sim/scripts/run.sh gpu` | GPU Fortress、传感器、控制器与 Dashboard |
| `bash src/s01_sim/scripts/run.sh verify offline` | 镜像内离线测试和 Xacro 校验 |
| `bash src/s01_sim/scripts/run.sh verify all` | 镜像内完整验证流程 |
| `bash src/s01_sim/scripts/run.sh bash` | 进入镜像内 Bash |
| `ros2 run s01_sim teleop_keyboard.py` | 安全低速键盘遥控（带松键停机与看门狗） |
| `ros2 launch s01_sim moveit.launch.py` | 启动 MoveIt 2（无重复控制器与TF，直接对接Fortress） |
| `bash src/s01_sim/docker/build_context.sh` | 生成受控、实体化的 Docker 构建上下文 |
| `bash src/s01_sim/scripts/verify_container.sh offline` | 对当前源码运行离线验证 |
| `bash src/s01_sim/scripts/install_nvidia_container_toolkit.sh --check` | 仅检查 NVIDIA Toolkit 安装脚本语法与边界 |

`run.sh` 每次都会调用 `build_context.sh` 并构建/复用 `s01-sim:humble` 镜像。构建上下文位于 `/home/user/Haier_robot_ws/build/docker_context`，不要手动替换为任意临时目录。

## 9. 常用运行时检查

所有容器内 ROS 2 命令都通过 `entrypoint.sh` 调用，以保证加载同一套 Humble 与 DDS 环境。

```bash
docker exec s01-sim /ws/src/s01_sim/scripts/entrypoint.sh \
  ros2 control list_controllers

docker exec s01-sim /ws/src/s01_sim/scripts/entrypoint.sh \
  ros2 topic hz /clock

docker exec s01-sim /ws/src/s01_sim/scripts/entrypoint.sh \
  ros2 topic hz /scan

docker exec s01-sim /ws/src/s01_sim/scripts/entrypoint.sh \
  ros2 topic hz /camera/depth_down/depth/image_raw

docker exec s01-sim /ws/src/s01_sim/scripts/entrypoint.sh \
  ros2 topic hz /camera/depth_up/depth/image_raw

docker exec s01-sim /ws/src/s01_sim/scripts/entrypoint.sh \
  ros2 topic hz /camera/depth_down/points

docker exec s01-sim /ws/src/s01_sim/scripts/entrypoint.sh \
  ros2 topic hz /camera/depth_up/points

docker exec s01-sim /ws/src/s01_sim/scripts/entrypoint.sh \
  ros2 run tf2_ros tf2_echo base_footprint depth_camera_link
```

## 10. 停止、重启与故障分流

停止容器：

```bash
docker rm -f s01-sim
```

重启并保留日志：

```bash
docker rm -f s01-sim 2>/dev/null || true
cd /home/user/Haier_robot_ws
nohup env BIND_ADDR=0.0.0.0 ENABLE_RGBD_SMOKE=true \
  bash src/s01_sim/scripts/run.sh gpu \
  > /home/user/s01-sim-fortress.log 2>&1 < /dev/null &
tail -f /home/user/s01-sim-fortress.log
```

| 现象 | 先执行的检查 | 常见处理 |
| --- | --- | --- |
| Docker permission denied | `id; docker ps` | `newgrp docker` 或重新登录 |
| 浏览器打不开 8080 | `docker ps; curl http://127.0.0.1:8080/api/telemetry` | 用 `BIND_ADDR=0.0.0.0` 重启；确认服务器防火墙和局域网路由 |
| 容器退出 | `tail -n 120 /home/user/s01-sim-fortress.log` | 先查看首个 ERROR；不要只看最后一行 warning |
| GPU 不可见 | `nvidia-smi` 与 CUDA `docker run --gpus all ... nvidia-smi` | 检查 NVIDIA 驱动、Container Toolkit 和 Docker runtime |
| Dashboard 显示 UNAVAILABLE | `ros2 topic hz <话题>` | 先确认发布器、bridge 和容器日志；不要用占位假图掩盖问题 |
| 深度图全黑或无有效像素 | `ros2 topic hz`、`ros2 topic echo --once` | 先检查话题频率和编码，再检查相机安装位、near clip 与自遮挡 |
| Foxglove 连不上 | 确认 bridge 终端未退出、`ss -lnt | grep 8765` | 启动 bridge，检查 8765 映射和局域网防火墙 |

## 11. 日常启动顺序

1. 登录服务器，执行 `newgrp docker` 或确认 `docker ps` 正常。
2. `cd /home/user/Haier_robot_ws`。
3. 运行 `nvidia-smi`，确认 GPU 正常。
4. 停止旧实例：`docker rm -f s01-sim 2>/dev/null || true`。
5. 后台启动：`nohup env BIND_ADDR=0.0.0.0 ENABLE_RGBD_SMOKE=true bash src/s01_sim/scripts/run.sh gpu > /home/user/s01-sim-fortress.log 2>&1 < /dev/null &`。
6. 用 `docker ps --filter name=s01-sim` 和 `curl http://127.0.0.1:8080/api/telemetry` 确认服务在线。
7. 在局域网电脑打开 `http://172.168.101.64:8080/`。
8. 需要三维点云/TF 时，另开终端启动 Foxglove Bridge，并在 Foxglove 连接 `ws://172.168.101.64:8765`。

## 12. 网络与安全边界

- `BIND_ADDR=0.0.0.0` 仅用于受控局域网；默认脚本会绑定 `127.0.0.1`。
- Dashboard 和 Foxglove 当前是调试接口，应避免直接暴露到公网。
- 本环境只运行仿真，不会接入底盘、机械臂、CAN、USB 或实机执行器。
- 导航、避障、抓取与 VLA 后续仍需在仿真验收后进入独立的实机安全验证流程。
