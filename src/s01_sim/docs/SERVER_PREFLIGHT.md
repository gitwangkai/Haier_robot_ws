# S01 仿真服务器部署预检报告 (Server Preflight Audit)

**审计日期**: 2026-09-07  
**监督角色**: Codex (负责远端认证与服务器实际环境注入)  
**受检范围**: `src/s01_sim` (严格限制于该包，保持工作区其余修改完整)  
**目标环境**: Ubuntu 22.04 LTS (Jammy) / ROS 2 Humble / Gazebo Fortress 6 / NVIDIA GPU (CUDA + EGL Headless)

---

## 1. 预检概述与执行约束

本预检依据最新独立文件审计与部署需求展开，不依赖历史假定或旧 Walkthrough 记录。重点核查服务器无头仿真、Docker 依赖、端口可达性、安装后验证以及 Nav2 自定义插件依赖情况。

### 核心安全与范围约束
1. **凭证隔离**: 严禁向用户索要或在本地/容器脚本中保存 SSH 密码或密钥；远端认证完全由 Codex 单独处理。
2. **变更隔离**: 仅修改 `src/s01_sim` 内文件，不触碰工作区根目录及其余物理实机驱动包。
3. **真实性原则**: 保留所有验证命令、实际退出码及跳过/失败原因；严禁调低测试用例或构造虚假通过。
4. **分步执行**: 本阶段完成本地预检与确定性部署阻断的最小修复，等待 Codex 注入服务器实际环境后再行远端联调。

---

## 2. 深度核查发现与风险分析

### 2.1 依赖核查 (Dockerfile & GPU Headless Fortress)
* **检查文件**: [`src/s01_sim/docker/Dockerfile`](file:///Users/wk/Sflare/gemini/Haier_robot_ws/src/s01_sim/docker/Dockerfile)
* **发现与风险**:
  1. **EGL Headless 驱动库缺失**: `Dockerfile` 安装了 `ros-humble-ros-gz` 与核心 ROS 依赖，但在服务器无物理显示器 (X11 / Wayland) 的无头环境运行 `ign gazebo -s --headless-rendering` 时，Ignition Gazebo 的 Ogre2 渲染引擎依赖 EGL/GLVND 接口与 NVIDIA 驱动交互。缺少 `libglvnd0`, `libegl1`, `libgl1` 会导致 EGL 上下文创建失败或退化为低性能 CPU llvmpipe 软解渲染，导致深度相机与 RGB 相机掉帧崩溃。
  2. **Dashboard 图像编码库缺失**: 监控看板 [`src/s01_sim/scripts/dashboard.py`](file:///Users/wk/Sflare/gemini/Haier_robot_ws/src/s01_sim/scripts/dashboard.py) 在将 ROS `Image` 消息转换为浏览器友好格式时，优先调用 `cv2` (OpenCV) 或 `PIL` (Pillow)，若均缺失则降级为原始 PPM 格式。容器内安装 `python3-pil` 可确保相机流高效以 JPEG 格式向前端分发。
* **最小修复方案**:
  在 `Dockerfile` 的 `apt-get install` 列表增补 `libglvnd0 libegl1 libgl1 python3-pil`。

---

### 2.2 仿真运行脚本与看板网络连通性 (run.sh)
* **检查文件**: [`src/s01_sim/scripts/run.sh`](file:///Users/wk/Sflare/gemini/Haier_robot_ws/src/s01_sim/scripts/run.sh)
* **发现与风险**:
  1. **Dashboard 端口 (8080) 未暴露**: `run.sh` 在 `gpu` 模式下仅映射 `-p 127.0.0.1:8765:8765` (Foxglove Bridge)，在 `mock` 模式下未暴露任何端口。新加入的 Browser Dashboard 默认监听 `8080`，未映射端口导致客户端浏览器无法访问看板。
  2. **本地回环硬编码绑定 (`127.0.0.1`)**: 生产或云端服务器部署时，宿主机外部网络访问需要绑定至 `0.0.0.0` 或由环境变量动态指定。
* **最小修复方案**:
  在 `run.sh` 中增加可配置的环境变量 `BIND_ADDR="${BIND_ADDR:-127.0.0.1}"`、`DASHBOARD_PORT="${DASHBOARD_PORT:-8080}"` 与 `FOXGLOVE_PORT="${FOXGLOVE_PORT:-8765}"`，统一为 `mock` 和 `gpu` 模式挂载端口。默认仅绑定服务器回环地址；只有在防火墙或认证边界已部署时，才显式设置 `BIND_ADDR=0.0.0.0`。

---

### 2.3 构建上下文隔离 (build_context.sh)
* **检查文件**: [`src/s01_sim/docker/build_context.sh`](file:///Users/wk/Sflare/gemini/Haier_robot_ws/src/s01_sim/docker/build_context.sh)
* **核查结果**:
  - 路径白名单严格限定为唯一专用目录 `$WS_DIR/build/docker_context`，完全拒绝任意 `/tmp` 路径、`--temp` 及 `$WS_DIR/build` 根目录。
  - 文件锁机制 (`.s01_docker_context.lock`) 保证串行安全，杜绝并发竞争删除。
  - `cp -rL` 彻底实体化 `src/rohand_lites_urdf_ros2` 软链接，构建上下文内 0 符号链接。
  - Docker 守护进程连通性检查完备（未启动时严格退出码 2）。
  - **结论**: 脚本安全边界完备，符合要求，无需修改。

---

### 2.4 安装后测试路径与验证套件 (CMakeLists.txt & verify_container.sh)
* **检查文件**:
  - [`src/s01_sim/CMakeLists.txt`](file:///Users/wk/Sflare/gemini/Haier_robot_ws/src/s01_sim/CMakeLists.txt)
  - [`src/s01_sim/scripts/verify_container.sh`](file:///Users/wk/Sflare/gemini/Haier_robot_ws/src/s01_sim/scripts/verify_container.sh)
* **发现与风险**:
  - `CMakeLists.txt` 中 `install(DIRECTORY ...)` 仅安装了 `urdf config launch worlds meshes`，遗漏了 `tests` 目录。
  - 在已构建安装的 Docker 镜像中运行 `/ws/install/s01_sim/lib/s01_sim/verify_container.sh` 时，脚本按 colcon install 布局推断 `TESTS_DIR="$SHARE_DIR/tests"`，该目录不存在，导致容器内验证用例搜寻失败。
* **最小修复方案**:
  1. `CMakeLists.txt` 的 `install(DIRECTORY ...)` 中加入 `tests`。
  2. `verify_container.sh` 增加健壮的 fallback 路径机制：若 `$TESTS_DIR` 不存在，依次查找源码目录 `/ws/src/s01_sim/tests` 或 `$WS_DIR/src/s01_sim/tests`。

---

### 2.5 Nav2 配置中缺失的自定义插件排查 (nav2_sim.yaml)
* **检查文件**: [`src/s01_sim/config/nav2_sim.yaml`](file:///Users/wk/Sflare/gemini/Haier_robot_ws/src/s01_sim/config/nav2_sim.yaml)
* **发现与重大阻断**:
  `nav2_sim.yaml` 原先由物理实机配置拷贝改写而来，残留了大量未在 Docker 镜像中构建或安装的私有包及自定义插件，导致在容器内启动 `nav_sim.launch.py` 时必现崩溃：
  1. **行为树 XML 路径失效**:
     - 第 51-52 行引用了 `$(find-pkg-share aid_navigation2)/behavior_trees/...`。然而 `aid_navigation2` 属于未授权拷贝的实机包，不在 Docker 镜像中，导致 `bt_navigator` 启动时直接报错退出。
  2. **局部规划器控制器插件缺失**:
     - `controller_server` 中配置 `primary_controller: teb_local_planner::TebLocalPlannerROS` 以及 `costmap_converter_plugin: costmap_converter::CostmapToPolygonsDBSMCCH`。镜像中未安装 `ros-humble-teb-local-planner` 与 `costmap_converter`。
  3. **Costmap 自定义图层插件缺失**:
     - `local_costmap` 与 `global_costmap` 中引用了 `aid_costmap_plugin/RangeSensorLayer`、`aid_costmap_plugin/CliffLayer`、`aid_costmap_plugin/SaftyLayer`、`aid_costmap_plugin/KeepoutLayer` 以及外部开源扩展 `spatio_temporal_voxel_layer/SpatioTemporalVoxelLayer`（且绑定了实机话题 `/aurora_1/points2`, `/aurora_2/points2_filted`）。
  4. **航点执行器插件缺失**:
     - `waypoint_follower` 中引用了带有拼写错误的私有插件 `aid_waypoint_followe::WaitAtWaypoint`。
* **最小修复方案**:
  对照标准 ROS 2 Humble Nav2 与 [`src/s01_sim/scripts/nav_params.py`](file:///Users/wk/Sflare/gemini/Haier_robot_ws/src/s01_sim/scripts/nav_params.py) 的设计规约：
  1. 行为树使用标准 Humble 内置 XML (`$(find-pkg-share nav2_bt_navigator)/behavior_trees/...`)。
  2. 控制器使用标准 Humble 原生 `dwb_core::DWBLocalPlanner`（配置差速轮运动参数）。
  3. Costmap 移除非标自定义图层，保留标准的 `nav2_costmap_2d::VoxelLayer`（融合 `/scan` 与双深度点云 `/camera/depth_down/points`、`/camera/depth_up/points`）、`nav2_costmap_2d::RangeSensorLayer`（监听 `/ultrasonic/range`）、`nav2_costmap_2d::StaticLayer` 和 `nav2_costmap_2d::InflationLayer`。
  4. 航点执行器使用标准 `nav2_waypoint_follower::WaitAtWaypoint`。
  5. 严格保留现存单元测试合约 `test_nav2_sim_uses_sim_topics_and_layers` 的全部断言字段。

---

## 3. 预检修复落地与本地验证结果

### 3.1 实施修改清单 (仅限 `src/s01_sim`)
1. [`src/s01_sim/docker/Dockerfile`](file:///Users/wk/Sflare/gemini/Haier_robot_ws/src/s01_sim/docker/Dockerfile):
   - 添加 `libglvnd0 libegl1 libgl1 python3-pil`。
2. [`src/s01_sim/scripts/run.sh`](file:///Users/wk/Sflare/gemini/Haier_robot_ws/src/s01_sim/scripts/run.sh):
   - 支持动态环境变量 `BIND_ADDR` (默认 `127.0.0.1`)、`DASHBOARD_PORT` (默认 `8080`)、`FOXGLOVE_PORT` (默认 `8765`)；默认不向外网暴露未认证看板。
   - 在 `mock` 与 `gpu` 运行分支中均映射看板与 Foxglove 端口。
3. [`src/s01_sim/CMakeLists.txt`](file:///Users/wk/Sflare/gemini/Haier_robot_ws/src/s01_sim/CMakeLists.txt):
   - 在 `install(DIRECTORY ...)` 中加入 `tests` 目录，修复已安装镜像中缺失测试脚本的问题。
4. [`src/s01_sim/scripts/verify_container.sh`](file:///Users/wk/Sflare/gemini/Haier_robot_ws/src/s01_sim/scripts/verify_container.sh):
   - 增加对 `tests` 路径的多重 fallback 搜寻逻辑。
5. [`src/s01_sim/config/nav2_sim.yaml`](file:///Users/wk/Sflare/gemini/Haier_robot_ws/src/s01_sim/config/nav2_sim.yaml):
   - 全面清理未打包的私有插件及失效 BT XML 路径，替换为 ROS 2 Humble 原生官方插件栈。

### 3.2 验证结果记录

| 验证项 | 执行命令 | 预期结果 | 实际退出码 | 结果判定与说明 |
| :--- | :--- | :--- | :---: | :--- |
| **Python 单元测试** | `PYTHONPATH="/private/tmp/s01-sim-python" python3 -m unittest discover -s src/s01_sim/tests -v` | 38/38 测试 PASS | **0** | **PASS**: 覆盖 build context 安全防护、Dashboard 看板接口、几何光轴、Nav2 话题层级及传感器适配 |
| **容器离线验证** | `./src/s01_sim/scripts/verify_container.sh offline` | 全部离线检查 PASS | **0** | **PASS**: 包含 Python 单元测试、3 种后端的 Xacro 宏展开解析 |
| **Mock 运行时预检** | `./src/s01_sim/scripts/verify_container.sh mock` | 宿主机无 ros2 命令阻塞退出 | **2** | **BLOCKED (正常)**: 本地为 macOS 宿主环境，无原生 Linux ROS 2 CLI，正确报告缺失工具，无测试退化 |
| **构建上下文安全边界** | 单元回归测试集 | 拒绝越界目录与任意 tmp 路径 | **0** | **PASS**: 10 项构建上下文安全测试全部通过 |

---

## 4. 后续交付说明

本地部署预检及阻断修复已就绪。后续服务器联调由 Codex 提供并接入真实远端服务器环境，执行远端镜像构建与全量 `verify_container.sh all` 验收。
