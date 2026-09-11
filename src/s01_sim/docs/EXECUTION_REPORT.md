# S01 Simulation 第五轮独立修复执行报告 (Stage 5 Fix Execution Report)

- **执行日期**: 2026-09-05
- **工作区**: `/Users/wk/Sflare/gemini/Haier_robot_ws`
- **目标包**: `src/s01_sim`
- **执行角色**: Code Implementer (响应 Codex 第五轮 `REQUEST_CHANGES`，彻底消除调用者预建临时目录与 `--temp` 攻击面，收紧为唯一受控目标)
- **审查记录**: `src/s01_sim/docs/SUPERVISOR_REVIEW.md`

---

## 1. 审查演进与第五轮指令 (Review Evolution & Stage 5 Mandate)

- **第一轮审查 (Codex: REQUEST_CHANGES)**：指出下 RGB-D 朝向相反（朝天 53.4°）、`verify_container.sh` 退出码混淆（BLOCKED 时 exit 0）、ROS 调用无超时、安装后资源路径漂移、`evaluate_cliff` 边界未校验、ROHand 绝对符号链接等 6 项缺陷。
- **第二轮复测 (Codex: REQUEST_CHANGES)**：确认 20/20 离线单元测试通过、下 RGB-D 地面视线几何通过、退出码区分生效（offline=0, mock/fortress/all=2）、构建上下文实体化通过。提出 `run.sh` 需接入实体化上下文。
- **第三轮修复 (Codex 复测发现关键漏洞)**：修复了 `run.sh` 直建与断言流水线，但在白名单中错误允许了 `$WS_DIR/build` 根目录自身。
- **第四轮修复 (Stage 4)**：修复了 `$WS_DIR/build` 根目录拦截，工作区内限定精确路径 `$WS_DIR/build/docker_context`，加入哨兵防删回归测试。
- **第五轮指令 (Codex: REQUEST_CHANGES round 5)**：
  > "A caller can pre-create /tmp/s01dockercontextX so prefix checks do not prove the script created it. Remove all caller-supplied temporary targets and remove --temp. buildcontext.sh must accept only the exact WSDIR/build/dockercontext or no argument. Reject every other argument including all /tmp paths even with an s01 prefix before rm. Replace temp-success tests with rejection/sentinel tests. Update both review docs. Scope src/s01sim only."

---

## 2. 第五轮重点修复与设计实现 (Stage 5 Detailed Fixes)

### 1) 彻底废止调用者传入临时目录与 `--temp`，锁定唯一受控目标
- **安全隐患分析**：
  外部调用者或非特权进程可在 `/tmp` 或 `$TMPDIR` 下预先创建名为 `s01_docker_context_XXXXXX` 的目录，甚至在其中存放受害载荷或建立符号链接；单纯依赖 `s01_` 前缀检查无法证明目录系脚本所创。脚本在校验前缀后执行 `rm -rf "$CONTEXT_DIR"` 会误删外部预建文件，存在竞态与误删隐患。
- **修复措施**（[docker/build_context.sh](file:///Users/wk/Sflare/gemini/Haier_robot_ws/src/s01_sim/docker/build_context.sh)）：
  - **完全移除 `--temp` / `temp` / `mktemp` 支持**：脚本不再解析或接受临时标志位，不再由命令行触发 `mktemp`；
  - **有且仅接受唯一合法路径**：`build_context.sh` 仅接受规范化后精确等于 `$WS_DIR/build/docker_context` 的路径，或者不传任何参数（`$# -eq 0`，默认且严格指向 `$WS_DIR/build/docker_context`）；
  - **绝不放行任何其他参数**：
    - 所有 `/tmp`、`/private/tmp`、`$TMPDIR` 路径（哪怕带有 `s01`、`s01_docker_context_` 前缀）全部被严厉拒绝；
    - 根路径 `/`、系统目录、工作区根目录、`$WS_DIR/build` 根目录、`$WS_DIR/build/arbitrary_subdir`、多参数等全部被拒绝；
  - **Fail-Fast 安全机制**：所有非法参数在触碰任何文件系统动作（`rm -rf` 或 `mkdir`）之前，直接输出 `ERROR: Target directory validation failed...` 并以退出码 1 退出，杜绝任何误删可能。

### 2) 替换临时目录成功测试为拒绝与多端哨兵防护测试
- **测试实现**（[tests/test_offline.py](file:///Users/wk/Sflare/gemini/Haier_robot_ws/src/s01_sim/tests/test_offline.py)）：
  - **废止旧的临时目录成功测试**：移除 `test_build_context_allows_temp_staging_and_preserves_purity` 与 `test_build_context_supports_temp_flag`；
  - **新增预建临时目录拒绝与金丝雀哨兵防护测试 (`test_build_context_rejects_precreated_temp_targets_and_preserves_sentinels`)**：
    - 模拟调用者在临时根目录下预先创建 `s01_docker_context_XXXXXX` 目录并写入专属金丝雀文件 `precreated_victim_payload.txt`；
    - 传入 `build_context.sh` 调用，断言立即以退出码 1 拒绝并输出 `ERROR`；
    - 断言金丝雀文件完整保留、内容字节未被改动，预建目录未被删除，且未向其中写入任何构建文件；
  - **新增临时标志位全面拒绝测试 (`test_build_context_rejects_temp_flags`)**：
    - 断言 `--temp`、`temp`、`mktemp` 调用均在 `rm` 前立即中止并返回退出码 1；
  - **扩充越界路径防删与三端哨兵防护测试 (`test_build_context_sentinel_preservation_on_forbidden_paths`)**：
    - 在 `$WS_DIR/build`、普通临时目录、以及带有 `s01_` 前缀的临时目录下分别写入金丝雀哨兵文件；
    - 遍历 12 种非法目标探针（包括 `/tmp/s01_docker_context_canary`、`--temp` 等），断言探针均在 `rm` 执行前中止退出 1，三处哨兵均完好未损；
  - **越界白名单防御断言 (`test_build_context_safety_guardrails`)**：
    - 覆盖 22+ 种越界参数（包含空字符串、系统根、工作区根、构建根目录、`/tmp/s01_docker_context_test` 等），断言全部退出码 1；
  - **专用工作区目标实体化与纯洁度测试 (`test_build_context_dedicated_workspace_target_and_purity`)**：
    - 验证无参数调用与显式传入专用路径两种方式均可正确在 `$WS_DIR/build/docker_context` 实体化 297 个文件，ROHand 符号链接解引用为真实目录（`is_symlink() is False`），因 Docker daemon 未启动真实退出码 2 (BLOCKED)；
  - **测试总数扩充至 26 项**，全部 PASS。

---

## 3. 代码变更清单 (Full Change Summary)

所有改动均严格局限在 `src/s01_sim` 内：

| 文件路径 | 变更类型 | 说明 |
|---|---|---|
| `docker/build_context.sh` | 严格收紧 | 彻底移除 `--temp` 与临时目标解析；仅接受精确路径 `$WS_DIR/build/docker_context` 或无参数；所有 `/tmp`（含 `s01_` 前缀）、`--temp` 等参数在任何 `rm` 前以退出码 1 拒绝 |
| `scripts/run.sh` | 保持锁定 | 固定调用专用精确目录 `${workspace}/build/docker_context` |
| `tests/test_offline.py` | 替换与扩充 | 移除 temp-success 测试，替换为预建 `s01_` 临时目标拒绝与哨兵防删、`--temp` 拒绝、及专用目标实体化纯洁度测试；测试总数更新为 **26 项** |
| `docs/SUPERVISOR_REVIEW.md` | 更新 | 详细记录第五轮审查结论、调用者预建临时目录隐患根因、唯一受控目标方案与 26 项验证结果 |
| `docs/EXECUTION_REPORT.md` | 更新 | 本报告，详实记录第五轮安全设计演进与真实退出码矩阵 |
| `docs/evidence/*.log` | 重新生成 | 刷新归档 26 项离线单元测试、offline/mock/fortress/all 模式及 build_context 真实日志 |

---

## 4. 自动化测试与验证退出码矩阵

所有验证均经由实际命令行执行并留存原始日志于 `src/s01_sim/docs/evidence/`：

| 验证项 | 执行命令 | 退出码 | 结果 | 原始日志索引 |
|---|---|:---:|:---:|---|
| **Python 离线与行为测试 (26 项)** | `python3 -m unittest discover -s src/s01_sim/tests -v` | **0** | **ALL PASS** | [python_behavioral_tests.log](file:///Users/wk/Sflare/gemini/Haier_robot_ws/src/s01_sim/docs/evidence/python_behavioral_tests.log) |
| **预建临时目标拒绝与哨兵防删** | 单元测试自动创建 `s01_` 预建临时目录与哨兵 | **0** | **PASS** | 预建目录与金丝雀文件完好无损，调用退出码 1 |
| **临时标志位 `--temp` 拒绝测试** | 单元测试验证 `--temp`, `temp`, `mktemp` | **0** | **PASS** | 全部立即返回退出码 1 |
| **三端哨兵防删回归测试** | 单元测试自动创建工作区+普通临时+s01临时哨兵并验证 | **0** | **PASS** | 12 种非法路径探测均未删除任何哨兵 |
| **验证套件 - 离线模式** | `./src/s01_sim/scripts/verify_container.sh offline` | **0** | **PASS** | [verify_offline_mode.log](file:///Users/wk/Sflare/gemini/Haier_robot_ws/src/s01_sim/docs/evidence/verify_offline_mode.log) |
| **验证套件 - Mock 模式** | `./src/s01_sim/scripts/verify_container.sh mock` | **2** | **BLOCKED** | [verify_mock_mode.log](file:///Users/wk/Sflare/gemini/Haier_robot_ws/src/s01_sim/docs/evidence/verify_mock_mode.log) (宿主机缺 ros2) |
| **验证套件 - Fortress 模式** | `./src/s01_sim/scripts/verify_container.sh fortress` | **2** | **BLOCKED** | [verify_fortress_mode.log](file:///Users/wk/Sflare/gemini/Haier_robot_ws/src/s01_sim/docs/evidence/verify_fortress_mode.log) (宿主机缺 ign/ros2) |
| **验证套件 - 全量模式** | `./src/s01_sim/scripts/verify_container.sh all` | **2** | **BLOCKED** | [verify_all_mode.log](file:///Users/wk/Sflare/gemini/Haier_robot_ws/src/s01_sim/docs/evidence/verify_all_mode.log) |
| **Docker 上下文生成与检查** | `./src/s01_sim/docker/build_context.sh` | **2** | **BLOCKED** | [docker_build_context.log](file:///Users/wk/Sflare/gemini/Haier_robot_ws/src/s01_sim/docs/evidence/docker_build_context.log) (Docker daemon 停止) |
| **run.sh 入口试跑** | `./src/s01_sim/scripts/run.sh mock` | **2** | **BLOCKED** | 调用专用 `build/docker_context`，因 daemon 离线真实退出 2 |

### 单元测试明细 (全部 26 项通过)：
- `test_build_context_rejects_precreated_temp_targets_and_preserves_sentinels`: 验证调用者预建 `s01_docker_context_X` 临时目录被拒绝并退出 1，哨兵完好保留未被删除（**NEW in R5**）。
- `test_build_context_rejects_temp_flags`: 验证 `--temp`、`temp`、`mktemp` 标志位被严格拒绝并退出 1（**NEW in R5**）。
- `test_build_context_dedicated_workspace_target_and_purity`: 验证无参数与显式专用路径均能成功实体化 297 个文件，解引用 ROHand 符号链接（**NEW in R5**）。
- `test_build_context_sentinel_preservation_on_forbidden_paths`: 验证工作区、普通临时与 s01 临时目录下非法探针均在 `rm` 前返回 1，哨兵完好未损（**UPDATED in R5**）。
- `test_build_context_safety_guardrails`: 验证拒绝空字串、`/`、`/Users`、`/tmp/s01_docker_context_test`、`$WS_DIR`、`$WS_DIR/build` 根目录及任意未授权子目录（**UPDATED in R5**）。
- `test_run_sh_uses_materialized_context_not_workspace`: 验证 `run.sh` 统一调用 `build_context.sh` 并使用专用 `build/docker_context`。
- `test_build_context_script_exists_and_executable`: 验证构建上下文脚本存在且有执行权限。
- `test_rohand_symlink_resolves_and_source_intact`: 验证宿主机原始符号链接完好且指向有效包。
- `test_down_rgbd_sim_mount_line_of_sight`: 验证仿真配置下视光轴 -30°，交点位于底盘前方地面 0.16m 处。
- `test_down_rgbd_raw_calibration_rejection`: 验证实机标定仰视 +53.4°，无法前向交于地面。
- `test_down_rgbd_optical_tf_synchronization`: 验证 Gazebo +X 光轴与 ROS +Z 光学轴差范数小于 1e-6。
- `test_both_backends_and_graph`: 验证双后端拓扑结构、17 受控关节与 12 传感器。
- `test_world_and_audit`: 验证展厅世界模型与审计结果。
- `test_cliff_constants_and_wire_protocol`: 验证防跌落状态常量严格对齐 BoolSensor (-1, 0, 1)。
- `test_cliff_invalid_thresholds_rejected`: 验证拒绝非有限或非正阈值（`inf, nan`）。
- `test_cliff_threshold_and_boundary_evaluation`: 验证正常阈值与负有限距离 UNKNOWN 判定。
- `test_cliff_stale_detection`: 验证传感器未上报停发检测。
- `test_cliff_clock_reset_handling`: 验证仿真时钟回跳历史清空。
- `test_ultrasonic_filtering_and_edge_cases`: 验证超声波 NaN 过滤与有效最小值。
- `ObservationTests` (7 项): 验证 VLA 观察量规格、非有限输入拒绝与关节名次序一致性。

---

## 5. 环境真实事实与当前边界 (Environment Facts)

1. **Docker Daemon 未启动**：宿主机环境未开启 Docker Desktop 守护进程，执行 `docker info` 报错无法连接套接字。
2. **宿主机缺少 ROS 2 与 Gazebo**：宿主机为 macOS arm64，无本地 `ros2`、`ign`、`check_urdf` 等工具链。
3. **严格遵守真实原则**：所有需要容器/运行时执行的环节，在宿主机均真实返回退出码 `2 (BLOCKED)`，日志完整可追溯，绝不伪造集成通过证据。

---

## 6. 本地浏览器监控看板实现 (Local Browser Monitoring Dashboard)

浏览器看板使用规范相机与点云话题、最新图像快照和 `/api/telemetry`。`enable_nav2` 是唯一导航开关；运行时 ROS 消息仍待 Humble 环境验证。

