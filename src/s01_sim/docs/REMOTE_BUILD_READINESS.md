# S01 仿真系统远程服务器构建就绪报告 (Remote Build Readiness)

**文档标识**: `REMOTE_BUILD_READINESS.md`  
**更新时间**: 2026-09-07  
**受检范围**: `src/s01_sim` (Dockerfile, package.xml, nav2_sim.yaml, run.sh, verify_container.sh, install_nvidia_container_toolkit.sh)  
**目标环境**:
- **宿主系统**: Ubuntu 24.04 LTS (Noble Numbat)
- **Docker 引擎**: 29.1.3
- **NVIDIA 驱动**: 580.173.02
- **GPU 算力**: NVIDIA GeForce RTX 4090 D (24GB VRAM)
- **目标镜像**: `s01-sim:humble` (基于 `ros:humble-ros-base-jammy` / Ubuntu 22.04 LTS)

---

## 1. 核心结论与构建状态勘误 (Critical Status & Correction)

> [!CAUTION]
> **重要勘误与边界声明 (CORRECTION)**:  
> 此前本地执行的 38 项单元测试、Xacro 宏展开与脚本自检**仅代表静态代码、配置与上下文准备度 (Static-Only Readiness)**，**绝不代表实际 Docker 镜像已构建成功 (NOT an Actual Image Build Success)**。  
> 实际 Docker 镜像 `s01-sim:humble` 当前处于 **未构建 / 远端连接受阻 (UNBUILT / BLOCKED)** 状态。

---

## 2. 远程 SSH 连通性预检凭据 (Remote SSH Precheck Evidence)

依据指令，在 IDE 终端执行非交互式免密安全探测（无系统变更、无交互密码、超时 10 秒）：

```bash
ssh -o BatchMode=yes -o ConnectTimeout=10 user@172.168.101.64 true
```

### 预检执行结果凭据
- **执行命令**: `ssh -o BatchMode=yes -o ConnectTimeout=10 user@172.168.101.64 true`
- **实际退出码 (Exit Code)**: `255`
- **终端实际输出 (Evidence / Stderr)**:
  ```text
  ssh: connect to host 172.168.101.64 port 22: No route to host
  ```
- **判定状态**: **`SSH AUTH BLOCKED`** (网络路由不可达 / 免密会话未建立)
- **凭据与执行安全守则确认**:
  - **未索要或保存任何账号密码或密钥** (No credentials requested or stored)。
  - 远端连通性未就绪，因此**未在远端服务器上执行 `docker build`**。
  - **未调用 GPU**、**未执行 `nvidia-ctk runtime configure`**、**未重启 Docker**、**未修改 `daemon.json`**。

---

## 3. IDE 终端与宿主系统网络差异深度诊断 (Network Discrepancy Diagnostics)

针对宿主机外部可 Ping 通目标机、但 IDE 子进程终端报错 `No route to host` 的差异，执行了网络链路诊断：

### 3.1 诊断命令原始输出与退出码 (Raw Output & Exit Codes)

#### 1) ICMP 链路探测: `ping -c 3 172.168.101.64`
- **执行命令**: `ping -c 3 172.168.101.64`
- **实际退出码**: **`2`**
- **原始终端输出**:
  ```text
  ping: sendto: No route to host
  ping: sendto: No route to host
  PING 172.168.101.64 (172.168.101.64): 56 data bytes
  Request timeout for icmp_seq 0
  ping: sendto: No route to host
  Request timeout for icmp_seq 1

  --- 172.168.101.64 ping statistics ---
  3 packets transmitted, 0 packets received, 100.0% packet loss
  ```

#### 2) 指定源 IP 的 ICMP 链路探测: `ping -S 172.168.101.145 -c 3 172.168.101.64`
- **执行命令**: `ping -S 172.168.101.145 -c 3 172.168.101.64`
- **实际退出码**: **`2`**
- **原始终端输出**:
  ```text
  ping: sendto: No route to host
  ping: sendto: No route to host
  PING 172.168.101.64 (172.168.101.64) from 172.168.101.145: 56 data bytes
  Request timeout for icmp_seq 0
  ping: sendto: No route to host
  Request timeout for icmp_seq 1

  --- 172.168.101.64 ping statistics ---
  3 packets transmitted, 0 packets received, 100.0% packet loss
  ```

#### 3) 路由表查询: `route -n get 172.168.101.64`
- **执行命令**: `route -n get 172.168.101.64`
- **实际退出码**: **`0`**
- **原始终端输出**:
  ```text
     route to: 172.168.101.64
  destination: 172.168.101.64
    interface: en0
        flags: <UP,HOST,DONE,LLINFO,WASCLONED,IFSCOPE,IFREF>
   recvpipe  sendpipe  ssthresh  rtt,msec    rttvar  hopcount      mtu     expire
         0         0         0         0         0         0      1500      1087 
  ```

#### 4) SSH 端口探测: `nc -vz -w 5 172.168.101.64 22`
- **执行命令**: `nc -vz -w 5 172.168.101.64 22`
- **实际退出码**: **`1`**
- **原始终端输出**:
  ```text
  nc: connectx to 172.168.101.64 port 22 (tcp) failed: No route to host
  ```

---

### 3.2 链路诊断分析与监督勘误 (Analysis & Supervision Correction)

依据监督意见对网络异常原因进行勘误纠偏，保留客观实测数据，并明确假说边界：

1. **二层链路 (ARP) 物理可达且已被学习**：
   - 经 `arp -n 172.168.101.64` 查询，本地物理接口 `en0`（宿主机 IP: `172.168.101.145/22`）已正常学习并缓存了目标机物理 MAC 地址 `30:56:f:7a:79:8d`。
2. **内核路由解析已明确指向物理接口 `en0`**：
   - `route -n get 172.168.101.64` 查询结果确认，目标地址的路由**已明确选择 `interface: en0`**（直连子网路由），而非虚拟隧道。
3. **“VPN / utun 默认路由劫持”定性为【未验证假说】(Unverified Hypothesis)**：
   - 此前认为“由于 `utun6` 默认路由劫持导致流量未走 `en0`”的推论**未经验证**。
   - 理由：路由表已明确将 `172.168.101.64` 指向 `en0`；且进一步使用 `ping -S 172.168.101.145 -c 3 172.168.101.64` 强制绑定物理网卡 IP 发送，底层套接字仍然报错 `sendto: No route to host`（退出码 `2`）。
   - 因此，不能简单断言是 VPN 路由接管所致。实际原因可能是：
     - macOS IDE 终端子进程的沙箱隔离或套接字权限限制；
     - 宿主机系统级数据包过滤（Packet Filter / PF）或网络扩展（Network Extension）策略阻断；
     - macOS 接口作用域（`IFSCOPE` / `IFREF`）标记导致的套接字绑定冲突。
4. **构建状态铁律**：
   - 无论网络诊断结果如何，在建立经认证的 IDE 到服务器连接前，Docker 镜像 `s01-sim:humble` 严格保持 **UNBUILT (未构建)** 状态。
   - 禁止在未连通或未授权状态下生成或声称镜像构建成功。

---

## 4. 核心组件静态审计结果 (Static Audit Results)

| 组件 / 文件 | 审计重点 | 静态就绪判定 | 关键依据与处理 |
| :--- | :--- | :---: | :--- |
| **Dockerfile**<br>[`docker/Dockerfile`](file:///Users/wk/Sflare/gemini/Haier_robot_ws/src/s01_sim/docker/Dockerfile) | 基础镜像、EGL 库、ROS 依赖、构建上下文 | **STATIC READY** | 采用官方 `ros:humble-ros-base-jammy`；已包含 `libglvnd0 libegl1 libgl1`（支撑无头 Fortress GPU 渲染）与 `python3-pil`（看板 JPEG 流转码）；`colcon build` 选包精准。 |
| **package.xml**<br>[`package.xml`](file:///Users/wk/Sflare/gemini/Haier_robot_ws/src/s01_sim/package.xml) | 依赖声明与 ROS 2 构件元数据 | **STATIC READY** | 完整声明 23 项核心运行依赖（MoveIt, ros2_control, ros_gz, Nav2, CycloneDDS, nav_msgs 等）；与 Dockerfile 中安装的 APT 包 100% 对齐。 |
| **Nav2 规划配置**<br>[`config/nav2_sim.yaml`](file:///Users/wk/Sflare/gemini/Haier_robot_ws/src/s01_sim/config/nav2_sim.yaml) | 插件兼容性与实机私有包解耦 | **STATIC READY** | 已彻底清除未安装的私有包引用（`aid_navigation2`、`teb_local_planner`、`aid_costmap_plugin` 等）；采用 100% 官方 Humble 原生插件（DWBLocalPlanner, VoxelLayer 融合激光雷达与双深度点云）；离线合约测试 100% 通过。 |
| **一键运行脚本**<br>[`scripts/run.sh`](file:///Users/wk/Sflare/gemini/Haier_robot_ws/src/s01_sim/scripts/run.sh) | 构建上下文隔离、端口映射、安全边界 | **STATIC READY** | 严格通过 `build_context.sh` 受控上下文构建，不直传工作区根；已映射看板（8080）与 Foxglove（8765）；默认绑定 `127.0.0.1`，支持环境变量 `BIND_ADDR` 动态切换。 |
| **验证套件**<br>[`scripts/verify_container.sh`](file:///Users/wk/Sflare/gemini/Haier_robot_ws/src/s01_sim/scripts/verify_container.sh) | 自动化验收流水线、多环境适配 | **STATIC READY** | 具备 `offline`, `mock`, `fortress`, `all` 四种模式；支持源码目录与 colcon 安装目录双向 fallback；退出码协议（0/1/2）清晰；具备后台进程自清理机制。 |
| **Toolkit 安装器**<br>[`scripts/install_nvidia_container_toolkit.sh`](file:///Users/wk/Sflare/gemini/Haier_robot_ws/src/s01_sim/scripts/install_nvidia_container_toolkit.sh) | 官方 APT 流程、无副作用守则 | **STATIC READY** | 遵循 NVIDIA 官方 APT 流程；内置 `--check` 静态自检；严格不主动配置 runtime、不重启 Docker、不修改 daemon.json，以明确通知收尾。 |

---

## 5. 本地非 Docker 环境离线验证结果 (Host Offline Verification)

在本地 IDE 环境（非 Docker、非 GPU）下执行离线套件，全部检查项真实通过：

### 5.1 离线完整验证套件 (`verify_container.sh offline`)
执行指令：
```bash
./src/s01_sim/scripts/verify_container.sh offline
```
输出摘要与退出码：
```text
--- [CHECK] Python Offline & Behavioral Tests ---
38 tests ran in 3.586s ... OK (Exit code: 0)
>>> [PASS] Python Offline & Behavioral Tests

--- [CHECK] Xacro Expand (backend:=mock) ---
>>> [PASS] Xacro Expand (backend:=mock)

--- [CHECK] Xacro Expand (backend:=fortress) ---
>>> [PASS] Xacro Expand (backend:=fortress)

--- [CHECK] Xacro Expand (sim_down_rgbd_mount:=false raw calib) ---
>>> [PASS] Xacro Expand (sim_down_rgbd_mount:=false raw calib)

==================================================================
VERIFICATION SUMMARY (Mode: offline):
TOTAL: PASSED: 4, FAILED: 0, BLOCKED: 0
OVERALL RESULT: PASSED (exit code: 0, all checks completed successfully)
==================================================================
```

### 5.2 安装脚本静态合规性自检 (`install_nvidia_container_toolkit.sh --check`)
执行指令：
```bash
./src/s01_sim/scripts/install_nvidia_container_toolkit.sh --check
```
输出摘要与退出码：
```text
==================================================================
  NVIDIA Container Toolkit Installer: Static Self-Check & Audit
==================================================================
  [OK] Bash syntax validation (bash -n) passed.
  [OK] Guardrail audit: No 'nvidia-ctk runtime configure', Docker restart, or daemon.json edits.
  [OK] Required packages declared: ca-certificates, curl, gnupg2, nvidia-container-toolkit.
  [OK] Official NVIDIA APT repository URLs verified.
  [OK] Mandatory user confirmation notice confirmed.
==================================================================
>>> [PASS] All static self-check guardrails and requirements verified.
==================================================================
```
- **实际退出码**: `0`

---

## 6. 镜像 `s01-sim:humble` 状态对照表 (Image Status Matrix)

| 维度 | 当前状态 | 判定与执行说明 |
| :--- | :---: | :--- |
| **代码与配置就绪度** | **STATIC READY** | 全部代码、URDF、ros2_control、传感器配置与 Nav2 原生插件均已就绪且经离线单元测试覆盖。 |
| **构建上下文安全度** | **STATIC READY** | `build_context.sh` 确保仅打包授权包，通过 `cp -rL` 解引用实体化 `rohand_lites_urdf_ros2`，上下文包含 **0 符号链接**，排他文件锁完备。 |
| **远端 SSH 会话状态** | **SSH AUTH BLOCKED** | `ssh -o BatchMode=yes -o ConnectTimeout=10 user@172.168.101.64 true` 返回退出码 `255`（No route to host）。 |
| **实际镜像构建状态** | **UNBUILT (未构建)** | **严格未在本地或远端直接执行 `docker build`**；静态就绪不等于实际镜像构建成功。 |
| **后续执行触发条件** | **待网络 / SSH 连通** | 待远端服务器网络路由与已认证 SSH 会话就绪后，方可触发实际镜像构建与容器离线验收。 |

---

## 7. 远程构建与运行标准作业流程 (SOP - 待远端会话就绪后执行)

### 阶段一：宿主机环境就绪（前置依赖）
1. **NVIDIA Container Toolkit 安装**（宿主机执行）：
   ```bash
   sudo ./src/s01_sim/scripts/install_nvidia_container_toolkit.sh
   ```
2. **用户确认后配置与重启 Docker**：
   ```bash
   sudo nvidia-ctk runtime configure --runtime=docker
   sudo systemctl restart docker
   ```
3. **GPU 容器连通性自测**：
   ```bash
   docker run --rm --gpus all nvidia/cuda:12.4.1-base-ubuntu22.04 nvidia-smi
   ```

---

### 阶段二：镜像构建流程 (Build Flow)
在工作区根目录执行，利用实体化脚本打包安全无软链接的专用构建上下文：
```bash
export IMAGE_TAG="s01-sim:humble"
./src/s01_sim/docker/build_context.sh
```

---

### 阶段三：运行启动流程 (Run Flow)
#### 1. GPU 加速无头仿真（生产推荐，RTX 4090 D）
```bash
BIND_ADDR=0.0.0.0 ./src/s01_sim/scripts/run.sh gpu
```
- 本地/远程 Web 监控看板: `http://<服务器IP>:8080/`
- Foxglove Studio 实时可视化: `ws://<服务器IP>:8765`

#### 2. Mock 纯软件逻辑测试
```bash
./src/s01_sim/scripts/run.sh mock
```

---

### 阶段四：验证验收流程 (Verify Flow)
```bash
# 容器内全量自动化验收
./src/s01_sim/scripts/run.sh verify all

# 仅离线验证
./src/s01_sim/scripts/run.sh verify offline
```

---

## 8. 潜在风险与应对规避方案

| 潜在风险点 | 影响面与征兆 | 预防与规避措施 |
| :--- | :--- | :--- |
| **风险 1：远端服务器网络/SSH 不可达** | 非交互 SSH 退出码 255 (`No route to host` / `Permission denied`) | 检查本地代理分流规则是否误拦 `172.168.0.0/16`；保持凭证隔离，不盲目尝试构建。 |
| **风险 2：NVIDIA Toolkit 未重启 Docker** | 启动 `gpu` 模式提示 `could not select device driver "" with capabilities: [[gpu]]` | 严格在宿主机执行 `sudo nvidia-ctk runtime configure --runtime=docker && sudo systemctl restart docker`，并用 CUDA 镜像测试验证后再启动仿真。 |
| **风险 3：无实体显示器导致的 EGL 上下文崩溃** | Gazebo Fortress 日志报 `Failed to initialize EGL` 或 Ogre2 fallback 到 llvmpipe 导致帧率极低 | `Dockerfile` 已补充 `libglvnd0 libegl1 libgl1`；`sim.launch.py` 默认开启 `--headless-rendering`，直通 GPU 硬件渲染管线。 |
| **风险 4：控制器管理器超时** | 初次启动着色器编译或世界加载耗时较长，导致控制器 spawner 退出 | `sim.launch.py` 中 `controller_manager/spawner` 的超时参数设置为 `--controller-manager-timeout 180`，预留充足加载冗余。 |
| **风险 5：未授权的网络端口暴露** | 若 `BIND_ADDR` 设置为 `0.0.0.0`，导致公网暴露看板与 Foxglove 调试接口 | `run.sh` 默认安全绑定为 `127.0.0.1`；如需远程连接，推荐使用 SSH 端口隧道转发：`ssh -L 8080:127.0.0.1:8080 -L 8765:127.0.0.1:8765 user@remote_server`。 |
| **风险 6：构建上下文竞争删除** | 多任务或并发命令同时执行构建造成临时目录冲突 | `build_context.sh` 实现了目录排他锁机制，并发执行将安全拦截（退出码 3），杜绝文件损坏。 |
