# Codex 独立审查与修复跟踪记录 (Supervisor Review & Tracking)

---

## 第一轮独立审查

日期：2026-09-05。当前结论：REQUEST_CHANGES；仅离线部分通过，不进入导航/抓取验收。

### 已核实
- 独立执行现有 unittest，13/13 通过（Python 3.12，PYTHONPATH=/private/tmp/s01-sim-python）。
- Xacro 模块拆分后 link/joint 树、17 个控制关节及来源参数仍在。
- EXECUTION_REPORT 如实保留 Docker/ROS/Gazebo 缺环境；但“第一轮全部完成”“容器全面验证/端到端验证”与实际脚本不符。

### 必须修复后再审查
1. [P1] 下 RGB-D 朝向与近地避障目标相反。sensors_frames.xacro:89 的 rpy=(0.0189924,-0.931384,0.0331741)，sensors.xacro 把 x-forward Gazebo camera 直接挂在该帧。Codex 用旋转矩阵算得光轴在 base_footprint 为 (0.59639564,0.01979215,+0.80244658)，向上约53.4度。请独立设置有明确来源/待标定标记的仿真安装配置，同时保持传感器 pose、光学 TF、深度点云一致，不能只改图像 frame_id 或原始实机外参。加入中心光轴/地面交点的几何测试。当前整幅低分辨率视锥向上，不能验收近地障碍。
2. [P1] verify_container.sh:151-154 在 BLOCKED>0 时仍 exit 0。拆分 offline、mock、fortress 验收模式：0=本模式全部通过，1=实际失败，2=缺条件/受阻。显式输出总体状态和每项退出码。只运行 mock 不得声称 Fortress、传感器或端到端已验证。
3. [P2] verify_container.sh:115/123 的 ROS CLI 调用无超时，可能无限挂起；list_controllers 成功退出不代表控制器 active。为全部等待/ROS调用加总时限，断言五个控制器全部 active、消息真正到达、TF/clock可用。用 trap 清理本脚本创建的进程，避免异常留下节点；禁止误杀别的节点。
4. [P2] 安装后 verify 路径不成立。CMake 安装到 lib/s01_sim 后，脚本按父目录找 tests/urdf 会定位到 lib/tests。明确源码/安装入口并分别验证；需要安装测试数据/用 ament share 定位时在 s01_sim 内完成。每次验证使用唯一临时目录，避免读取旧 /tmp/s01_*.urdf。当前 run_check 的 stdout 重定向使生成 SDF 混入日志，SDF 输出应保持纯 XML。
5. [P2] Range 参数未校验。实测 evaluate_cliff(inf,nan)、evaluate_cliff(0.5,inf)、evaluate_cliff(-0.1,0.15) 均返回 NOT_TRIGGERED。拒绝非有限/非正 threshold，负有限距离返回 UNKNOWN；补边界测试。纯函数常量注释声称与 BoolSensor 匹配但用了0/1/2，源消息是-1/0/1；现有ROS映射暂避开线协议错误，仍应消除歧义并验证映射。
6. [P2] Docker 可移植性待修补/证明。src/rohand_lites_urdf_ros2 实际是指向 /Users/wk/.../urdf_viewer/rohand_lites_urdf_ros2 的绝对符号链接。单改 COPY 路径并不构成无外部链接的证据；请在只包含授权包的临时 build context 中将该来源实体化，或使用上下文内真实目录。不要修改原始符号链接。构建日志要证实镜像内资产路径可用。

---

## 第二轮独立复测与审查结论

日期：2026-09-05。结论：REQUEST_CHANGES；已接受本轮变更的离线部分，但仍有可移植性与运行时验证缺口，不能进入 Nav2/抓取/VLA 阶段。

### 已核实
- 独立执行 unittest，20/20 全部 PASS。
- verify_container.sh 退出码机制生效：offline=0，mock=2，fortress=2，all=2。
- Docker 构建上下文在 /private/tmp 下成功实体化为 296 个常规文件，0 个外联符号链接，宿主机原始 ROHand 绝对符号链接保持完好。

### 第三轮必须修复项
1. **关键可移植性缺口**：
   - `scripts/run.sh` 仍直接执行 `docker build -f "$workspace/src/s01_sim/docker/Dockerfile" "$workspace"`，绕过了 `build_context.sh`，正常入口仍可能携带绝对符号链接；
   - 要求 `run.sh` 统一调用受控实体化上下文再 build/run，统一镜像 tag 为 `s01-sim:humble`；
   - 为 `build_context.sh` 增加严格安全边界：拒绝空、`/`、工作区根及非受控目录的 `rm -rf`，默认/允许目标限定在 `workspace/build` 下或唯一临时目录；
   - 补齐自动化测试断言，证明 `run.sh` 不再以 `workspace` 根目录作为构建上下文。
2. **验证缺口与真实 Fortress Runtime 路径**：
   - 明确 TF 与 `/clock` 验证边界：mock 分支不产生物理仿真时钟，必须显式说明 mock 不验证 `/clock`，不得将 mock 称为 Fortress；
   - 控制器状态检查须指定明确服务目标（`--controller-manager /controller_manager`）；
   - Fortress 分支环境一旦齐全不得硬编码“Manual pending”，必须提供真实运行时路径：启动自有 launch（`headless_rendering:=true`）、总超时、trap 清理、断言 `/clock` 至少一条消息、`base_footprint -> depth_camera_link` TF 可查询、`/scan` 与深度图像话题实际有消息到达；缺依赖时严格退出 2 (BLOCKED)。
3. **真实环境与报告严谨性**：
   - 将第二/三轮审查结论与剩余运行时 BLOCKED 写入报告与本文件。严禁在没有真实执行的情况下将 Docker 或 Fortress 标记为 PASS。

---

## 第三轮修复执行与当前状态 (Stage 3 Completed)

日期：2026-09-05。执行状态：第三轮独立修复全部落实，等待复核。

### 修复落实项
1. `docker/build_context.sh`：
   - 增加 `validate_target_dir` 函数，严格防范危险路径（拒绝空、`/`、`/root`、`/Users`、`/home`、工作区根 `$WS_DIR`、`$WS_DIR/src` 等）；
   - 目标路径严格限定在 `$WS_DIR/build/` 或系统临时目录（`/tmp/`、`/private/tmp/`、`$TMPDIR`）；
   - 统一镜像 tag 为 `s01-sim:humble`；
   - 探测 Docker daemon，未运行真实退出 2 (BLOCKED)。
2. `scripts/run.sh`：
   - 彻底废除直接以 `$workspace` 为上下文的 `docker build`；
   - 改为统一调用 `$workspace/src/s01_sim/docker/build_context.sh "$workspace/build/docker_context"`；
   - 统一使用 `s01-sim:humble` 镜像标签。
3. `tests/test_offline.py`：
   - 增补 `test_run_sh_uses_materialized_context_not_workspace` 与 `test_build_context_safety_guardrails`；
   - 测试用例由 20 项扩充至 **22 项**，全部 PASS。
4. `scripts/verify_container.sh`：
   - mock 模式：明确注明不包含物理仿真时钟；控制器列表显式指定 `--controller-manager /controller_manager`；增加 TF 树查询校验；
   - fortress 模式：实现完整自动化运行时启动与验证流水线（自有 launch、45s 时钟超时等待、`/clock` 消息验证、`base_footprint -> depth_camera_link` TF 查询、`/scan` 话题活跃性验证、深度图像话题活跃性验证、`/controller_manager` 控制器 active 断言、trap 进程安全退出）；
   - 依赖缺失时（宿主机缺 `ign`/`ros2`）如实输出退出码 2 (BLOCKED)。
5. 文档与日志：
   - [docs/EXECUTION_REPORT.md](file:///Users/wk/Sflare/gemini/Haier_robot_ws/src/s01_sim/docs/EXECUTION_REPORT.md) 同步更新；
   - 保持实事求是：离线测试 22 项 PASS (0)；mock/fortress/all 退出码 2 (BLOCKED)；Docker build 上下文准备完成但 daemon 未运行退出码 2 (BLOCKED)。

---

## 第四轮独立审查与紧急修复 (Stage 4 Urgent Fix: build_context 安全边界与哨兵保护)

日期：2026-09-05。执行状态：紧急第四轮修复已落实，包含哨兵防删与安全白名单回归测试，等待复测。

### 问题复现与根因 (Root Cause & Reproduction)
- **缺陷表现**：第三轮中 `docker/build_context.sh` 的 `validate_target_dir` 虽拦截了工作区根目录和 `src`，但在白名单判定中错误允许了 `$WS_DIR/build` 根目录本身（`[ "$abs_target" = "$WS_DIR/build" ]`）；
- **灾难性后果**：随后脚本第 98 行的 `rm -rf "$CONTEXT_DIR"` 会直接删除整个工作区编译目录 `$WS_DIR/build` 及其全部 CMake/Colcon 产物，并在其下重建 `src` 与 `Dockerfile`；
- **Codex 独立复测触发**：Codex 传入 `$WS_DIR/build` 复测时，由于 Docker daemon 未运行，脚本最终返回退出码 2，但在此之前整个 `$WS_DIR/build` 已被清空重建；
- **定性**：不能声称“严格位于 build/ 下”，允许 `$WS_DIR/build` 根目录本身属于严重安全漏洞。

### 第四轮修复方案 (Stage 4 Fix Implementation)
1. **严格收紧 `validate_target_dir` 目标白名单**：
   - 显式拒绝 `$WS_DIR/build` 根目录自身（包含无斜杠、带尾部斜杠、相对路径 `./build`、`build/.` 等各种解析形式）；
   - 显式拒绝任意未经授权的 `build` 子目录（如 `$WS_DIR/build/foo`、`$WS_DIR/build/test`）；
   - **工作区内唯一允许的构建上下文路径固定为精确路径**：`$WS_DIR/build/docker_context`；
   - 除该精确目录外，仅允许系统临时目录下的独立临时子目录（`/tmp/*`、`/private/tmp/*`、`$TMPDIR/*`，且排除 `/tmp`、`/private/tmp` 自身）；
   - 修复参数默认值与显式空字符串区分逻辑：无参数默认安全采用 `$WS_DIR/build/docker_context`；显式传入空字符串 `""` 立即报错退出码 1；
   - **执行时机**：路径白名单校验在执行任何 `rm` 或 `mkdir` 之前强制退出 1，绝不触碰文件系统。
2. **`scripts/run.sh` 绑定唯一专用路径**：
   - 固定使用 `context_dir="${workspace}/build/docker_context"`；
   - 确保一键运行脚本绝对不触发危险路径。
3. **新增自动化回归测试与哨兵防删断言 (`tests/test_offline.py`)**：
   - `test_build_context_safety_guardrails`：
     - 测试拦截目标包含：`""`, `/`, `/Users`, `/tmp`, `/private/tmp`, `$WS_DIR`, `$WS_DIR/`, `$WS_DIR/src`, `$WS_DIR/config`, `$WS_DIR/install`, `$WS_DIR/log`, `$WS_DIR/build`, `$WS_DIR/build/`, `$WS_DIR/build/arbitrary_subdir`, `$WS_DIR/build/test_dummy`；
     - 断言全部返回退出码 1 且 stderr 包含 `ERROR`。
   - `test_build_context_sentinel_preservation_on_forbidden_paths`：
     - 在 `$WS_DIR/build` 目录下创建哨兵文件 `sentinel_canary_round4.txt`；
     - 依次传入 `$WS_DIR/build`、`$WS_DIR/build/`、`$WS_DIR`、`$WS_DIR/build/arbitrary_subdir`、`/` 等非法目标探测；
     - 断言每次调用均以退出码 1 拒绝，且哨兵文件始终存在、内容字节未发生任何变化（证明在任何 `rm` 执行前已完全中止）；
     - 测试结束后安全清理哨兵文件。
   - `test_build_context_allows_temp_staging_and_preserves_purity`：
     - 验证合法临时目录可正常生成构建上下文，ROHand 实体化为真实目录，无外联符号链接。
   - 测试用例由 22 项扩充至 **24 项**，全部 PASS。

### 当前真实验证矩阵 (Stage 4 Verified Evidence)
- **Python 离线与行为测试**：24/24 PASS (退出码 0，运行用时 0.9s)
- **容器验证脚本 offline 模式**：4/4 PASS (退出码 0)
- **容器验证脚本 mock 模式**：4 PASS, 6 BLOCKED (退出码 2，宿主机缺 ros2)
- **容器验证脚本 fortress 模式**：4 PASS, 9 BLOCKED (退出码 2，宿主机缺 ign/ros2)
- **容器验证脚本 all 模式**：4 PASS, 13 BLOCKED (退出码 2)
- **Docker 上下文准备**：实体化 297 个文件，无符号链接；因 Docker daemon 离线真实退出码 2 (BLOCKED)
- **run.sh 入口试跑**：调用专用 `build/docker_context`，因 daemon 离线真实退出码 2 (BLOCKED)

---

## 第五轮审查结论与修复 (Stage 5: 消除调用者预建临时目录漏洞，彻底废止临时目标与 --temp)

- **Codex 审查结论**：`REQUEST_CHANGES` (Round 5)
- **审查意见明确指出**：
  > "A caller can pre-create /tmp/s01dockercontextX so prefix checks do not prove the script created it. Remove all caller-supplied temporary targets and remove --temp. buildcontext.sh must accept only the exact WSDIR/build/dockercontext or no argument. Reject every other argument including all /tmp paths even with an s01 prefix before rm. Replace temp-success tests with rejection/sentinel tests. Update both review docs. Scope src/s01sim only."

### 问题根因与安全隐患 (Root Cause & Safety Vulnerability)
1. **调用者预建目录注入隐患 (Pre-creation Race/Hijack Hazard)**：
   - 外部调用者或非特权进程可在 `/tmp` 或 `$TMPDIR` 下预先创建名称形如 `s01_docker_context_XXXXXX` 的目录（甚至包含符号链接或敏感数据）；
   - 单纯的前缀检查（`startswith("s01_")`）**无法证明**该目录是由 `build_context.sh` 自身创建；
   - 脚本在前缀通过后直接调用 `rm -rf "$CONTEXT_DIR"`，可能误删预建目录内容或落入预建目录竞争陷阱；
2. **彻底消灭攻击面**：
   - 移除所有调用者可控的临时目标路径支持；
   - 彻底废除 `--temp`、`temp`、`mktemp` 参数支持；
   - 脚本有且仅接受唯一合法路径：`$WS_DIR/build/docker_context`，或不传任何参数（默认严格指向该路径）。

### 第五轮修复实现 (Stage 5 Fix Implementation)
1. **`docker/build_context.sh` 严格收紧为唯一确定目标**：
   - 完全移除 `--temp` / `temp` / `mktemp` 参数解析与逻辑；
   - 参数校验强制要求：
     - 若无参数（`$# -eq 0`），默认且唯一使用绝对路径 `${WS_DIR}/build/docker_context`；
     - 若传参（`$# -eq 1`），参数规范化路径必须精确等于 `${WS_DIR}/build/docker_context`；
     - 若参数个数大于 1，立即报错并退出码 1；
     - **拒绝所有其他参数**：包括所有 `/tmp`、`/private/tmp`、`$TMPDIR` 路径（哪怕带有 `s01`、`s01_docker_context_` 前缀）、根路径 `/`、工作区根目录、`$WS_DIR/build` 根目录、`$WS_DIR/build/arbitrary_subdir`、`--temp` 等；
     - 所有非法参数在触碰任何文件系统修改（`rm -rf` 或 `mkdir`）之前，直接输出 `ERROR: ...` 并以退出码 1 退出。
2. **`tests/test_offline.py` 废除临时目录成功测试，替换为拒绝与哨兵防护测试**：
   - **移除**旧的 `test_build_context_allows_temp_staging_and_preserves_purity` 与 `test_build_context_supports_temp_flag`（不再视临时目录传入为成功用例）；
   - **新增预建临时目录拒绝与金丝雀哨兵防护测试 (`test_build_context_rejects_precreated_temp_targets_and_preserves_sentinels`)**：
     - 模拟外部调用者在临时目录下预建 `s01_docker_context_XXXXXX` 目录并写入金丝雀文件 `precreated_victim_payload.txt`；
     - 传入 `build_context.sh` 调用，断言立即以退出码 1 拒绝并输出 `ERROR`；
     - 断言金丝雀文件依然存在、内容字节未被篡改，预建目录未被删除且未向其写入任何构建文件；
   - **新增临时标志位全面拒绝测试 (`test_build_context_rejects_temp_flags`)**：
     - 断言 `--temp`、`temp`、`mktemp` 均被强制拒绝且退出码为 1；
   - **扩充越界路径防删与多端哨兵防护测试 (`test_build_context_sentinel_preservation_on_forbidden_paths`)**：
     - 在工作区 `$WS_DIR/build`、普通临时目录、以及 `s01_` 前缀临时目录下分别写入专属金丝雀哨兵文件；
     - 遍历所有非法目标探针（包括 `/tmp/s01_docker_context_canary`、`--temp` 等），断言所有探针均在 `rm` 执行前中止退出 1，三处哨兵均完好未损；
   - **测试越界白名单断言 (`test_build_context_safety_guardrails`)**：
     - 覆盖 22+ 种越界参数（包含空字符串、系统根、工作区根、构建根目录、临时路径 `/tmp/s01_docker_context_test` 等），断言全部退出码 1；
   - **新增唯一受控目标实体化与纯洁度测试 (`test_build_context_dedicated_workspace_target_and_purity`)**：
     - 验证不带参数调用与显式传入专用路径 `$WS_DIR/build/docker_context` 两种形式；
     - 验证均能正确生成包含 297 个文件的实体化构建上下文，ROHand 解引用为真实目录（`is_symlink() is False`），因 Docker daemon 未启动真实返回退出码 2 (BLOCKED)；
   - 离线测试总数更新为 **26 项**，全部 PASS。

### 真实独立验证矩阵 (Stage 5 Verified Evidence)
- **Python 离线与行为测试**：26/26 PASS (退出码 0，运行用时 2.0s)
- **容器验证脚本 offline 模式**：4/4 PASS (退出码 0)
- **容器验证脚本 mock 模式**：4 PASS, 6 BLOCKED (退出码 2，宿主机缺 ros2)
- **容器验证脚本 fortress 模式**：4 PASS, 9 BLOCKED (退出码 2，宿主机缺 ign/ros2)
- **容器验证脚本 all 模式**：4 PASS, 13 BLOCKED (退出码 2)
- **Docker 上下文准备**：实体化 297 个文件，0 个外部符号链接，因 Docker daemon 离线真实退出码 2 (BLOCKED)
- **run.sh 入口试跑**：调用专用 `build/docker_context`，因 daemon 离线真实退出码 2 (BLOCKED)
- **所有证据原始日志**：均已刷新归档于 `src/s01_sim/docs/evidence/`。

---

## 第六轮审查结论与修复（Stage 6：固定构建上下文并发互斥）

- **Codex 审查结论**：第五轮路径白名单满足要求，但独立复测发现两个同一时刻运行的 `build_context.sh` 会同时清理唯一的 `build/docker_context`，造成 `cp: ... File exists` 的非确定性失败。
- **修复**：脚本在任何清理操作前，以原子 `mkdir` 获取 `$WS_DIR/build/.s01_docker_context.lock`；锁已存在时以退出码 `3` 明确失败，不触碰上下文内容，并通过 `trap` 释放已获取的锁。
- **路径边界**：移除了 `realpath` 别名例外。仅规范化后的字面路径 `$WS_DIR/build/docker_context` 或无参数可通过；指向该目录的符号链接仍被拒绝。
- **可移植性**：移除了 GNU 专有的 `readlink -f` 与 `cp --remove-destination` 修复逻辑；`cp -rL` 后若仍检测到符号链接则失败退出，避免构建上下文引用宿主机文件。
- **新增回归测试**：`test_build_context_refuses_busy_context_without_cleanup` 验证忙锁时哨兵不被清理；`test_build_context_rejects_symlink_alias_and_uses_portable_fail_closed_audit` 验证别名拒绝与无 GNU 专有命令。
- **独立离线验证**：28 项 Python 测试通过。ROS 2、Gazebo 与 Docker 守护进程运行时验证仍受本机环境限制，未宣称通过。

---

## 导航阶段起始审查（Stage C）

- 增加 `config/nav2_sim.yaml`，从现有导航参数基线派生，仅供仿真使用；AMCL 使用 `/scan`，局部/全局代价地图使用 `/camera/depth_down/points` 和 `/camera/depth_up/points` 的 VoxelLayer，局部地图增加 `/ultrasonic/range` 的 RangeSensorLayer。
- 增加 `launch/nav_sim.launch.py`，启动 `s01_sim` 与标准 `nav2_bringup`，引用 `worlds/showroom.yaml`，不包含实机驱动或硬编码 CPU 绑核。
- 增加 `scripts/guide_waypoints.py`，通过 `NavigateThroughPoses` 发送 FrontDesk、ExhibitA、ExhibitB、Dock 航点；未伪造语音、导航成功或避障成功。
- 静态契约测试总数为 30 项，全部通过；Nav2、Gazebo 与传感器融合的运行时验收仍待 Humble 环境执行。

---

## 本地浏览器监控看板审查

- 看板保留最新相机快照、规范传感器话题摘要和一个 `enable_nav2` 启动开关；ROS/Gazebo 运行时验收待 Humble 环境执行。
