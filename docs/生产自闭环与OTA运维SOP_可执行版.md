# 海尔 S01 生产自闭环与全生命周期 OTA 运维 SOP（可执行版）

> 本文是原 SOP 的**可执行替代版**：每一阶段对应一条命令，命令通过/不通过都有明确判据。
> 所有脚本位于 `scripts/sop/`，全部 `set -euo pipefail`，失败即停，不吞错误。
>
> 适用环境：aarch64 Linux + ROS 2 Humble（机器人本机或同架构构建机）。
> **不能在 macOS / x86 上编译或打包**：没有 `colcon`，`stat -c` 不可用，
> `--arch arm64` 只是写进 `info.json` 的元数据，不会改变二进制架构。

---

## 0. 目录契约（与原 SOP 最大的结构差异）

| 角色 | 路径 | 内容 | 谁写 |
|---|---|---|---|
| 生产工作区 | `/home/aidlux/Haier_robot_ws` | `install/`、`.ota-backups/`、`config/`、`ota/` | 只由本 SOP 的安装/回滚脚本写 |
| 源码工作区 | `/home/aidlux/Haier_robot_ws_codeup` | `src/`、`build/`、`log/`、`.git` | 只由 `build.sh` / `package.sh` 写 |
| 备份 | `/home/aidlux/Haier_robot_ws/.ota-backups/install_*` | 每次替换前的 `install` 快照 | 安装脚本 |

**两条铁律：**

1. 生产工作区的 `.ota-backups/` **不能随工作区一起 `mv`**。备份目录在它内部，
   整体搬迁会让 `ota_agent.conf` 里的 `backup_root` 指向一个空目录。
   → 所以本版**不移动生产工作区**，只替换其中的 `install/`。
2. 编译和打包**只在源码工作区**做，生产工作区不参与 `colcon`。
   → 所以不存在「删 src 之后无法回滚/重建」的问题：源码在另一边。

所有脚本都支持环境变量覆盖，便于先在测试目录演练：

```bash
SOP_WS_ROOT=/tmp/ws SOP_INSTALL_DIR=/tmp/ws/install \
SOP_BACKUP_ROOT=/tmp/ws/.ota-backups SOP_SRC_WS=/tmp/src \
  bash scripts/sop/preflight.sh
```

---

## 1. 阶段 0：体检（只读，随时可跑）

```bash
bash scripts/sop/preflight.sh
```

判据：末行 `通过：0 个阻断项`。退出码 `1` 时**不要继续**。

它检查：架构与 GNU `stat`、磁盘余量、`install` 是否 merge-install 布局、
符号链接数量、`ros_launch` / `ota_agent` 状态、`ota_agent.conf` 的三个路径是否与本次操作一致、
备份列表与「按修改时间该选哪一份」、源码工作区分支/脏文件/子模块。

> 需要看到 root 属主与完整备份时：`sudo -E bash scripts/sop/preflight.sh`

---

## 2. 阶段 1：源码准备 + Release 编译

```bash
SOP_SRC_WS=/home/aidlux/Haier_robot_ws_codeup \
  bash scripts/sop/build.sh --test --packages robot_bringup
```

脚本做的事，以及每步的失败判据：

| 步骤 | 判据 |
|---|---|
| 架构 / `stat -c` / `colcon` | 任一缺失立即退出 |
| 子模块 `src/aid-ros-driver` | `git -C src/aid-ros-driver rev-parse HEAD` 必须等于 `git ls-tree HEAD` 的 gitlink |
| `rosdep install` | 失败只告警（常见于离线环境），继续编译 |
| `colcon build --merge-install --cmake-args -DCMAKE_BUILD_TYPE=Release` | 非 0 退出 |
| Release 校验 | `build/*/CMakeCache.txt` 必须全部为 `CMAKE_BUILD_TYPE:STRING=Release` |
| 布局校验 | `install/share/robot_bringup` 存在（merge-install），启动脚本存在 |
| 符号链接 | `find install -type l` 必须为 **0** |
| 测试 | `colcon test-result --return-code-on-test-failure` 非 0 即失败 |

子模块拉不到时（`.gitmodules` 指向内网 GitLab、机器人只配了 Codeup key）：

```bash
bash scripts/sop/build.sh --submodule-url git@codeup.aliyun.com:68199f0ce5b44f78b1c0012f/lab-ai/aid-ros-driver.git
```

> 该覆盖只写进本机 `.git/config`，不进仓库。**不要把带 token 的 URL 写进任何文件。**

`--clean` 会先删 `build/` `install/`，仅在怀疑增量缓存坏了时使用。

---

## 3. 阶段 2：打包

```bash
bash scripts/sop/package.sh --version 1.0.63 --min-version 1.0.0 --compressor xz
```

产出 `ota/dist/update_package_1.0.63.tar.xz`，脚本会打印大小与 sha256。

要点：

- 版本号必须与 `src/robot_bringup/param/release_info.yaml` 的 `version` 一致，
  否则脚本拒绝执行（确需不同请加 `--allow-version-mismatch`）。
- 内部调用 `ota/examples/build_update_package.sh`，它**会再跑一次**
  `colcon build --merge-install`。因为阶段 1 已经建好 `build/`，
  这次是增量重编并复用 Release 缓存 —— **不要删 `build/`**，否则会退化成默认构建。
- 产包结构：`app/install` + `app/scripts` + `scripts/{pre,post}_install.sh,rollback.sh`
  + `config` + `info.json` + `checksum.txt`。

---

## 4. 阶段 3：离线安装（root）

```bash
sudo -E bash scripts/sop/install-ota-package.sh \
  ota/dist/update_package_1.0.63.tar.xz \
  --yes --auto-rollback --expect-nodes 70 --set-agent-version
```

执行顺序（每一步失败都会给出下一步该做什么）：

1. 解压到独立的 `/tmp/ota_upgrade_XXXXXX`（失败时保留，便于看日志）
2. `sha256sum -c checksum.txt` 失败 → 拒绝安装
3. 校验 `info.json` 的 `version` / `arch=arm64`、`app/install` 布局、**符号链接为 0**
4. 空间预检：需要「新 install + 一份备份」的空间，不足则不进入破坏性阶段
5. `systemctl stop ota_agent.service` → `ros_launch.service`（**先停 agent**）
6. 备份 `install` → `.ota-backups/install_<epoch>`（与原 `pre_install.sh` 同命名）
7. 拷到 `install.new` → 删旧 → `mv` 上线（缩短 `install` 缺失窗口）
8. 执行**包内** `scripts/post_install.sh`：重写 `/etc/systemd/system/ros_launch.service` 并启动
9. 等 `ros_launch` 进入 `active`（180s），可选核对在线节点数
10. `--set-agent-version` 时同步 `ota_agent.conf` 的 `current_version`
11. 最后启动 `ota_agent`

**与原 `pre_install.sh` 的差异**：备份照做，但跳过它无条件执行的 `apt update` /
`apt install ros-humble-libg2o` —— 生产换装期间不应隐式更新系统软件包。
要原样执行包内脚本请加 `--run-package-preinstall`。

失败处理：

- 加 `--auto-rollback`：自动用刚创建的备份恢复，并重启服务；
- 不加：脚本停在原地并打印 `journalctl` 片段与手回滚命令，**服务保持停止**，
  请立刻执行阶段 5。

---

## 5. 阶段 4：云端发布

```bash
bash scripts/sop/publish.sh --version 1.0.63 --channel dev
```

先小范围验证再放量，建议顺序：

```bash
bash scripts/sop/publish.sh --version 1.0.63 --dry-run       # 只打印，不上传不 POST
bash scripts/sop/publish.sh --version 1.0.63 --skip-upload   # 出包 + payload
bash scripts/sop/publish.sh --version 1.0.63                 # 正式发布
```

**第一个参数是工作区路径，不是 tarball 路径**——这是原 SOP 最容易踩的坑。
`publish_ros_ota.sh` 的签名是 `publish_ros_ota.sh <workspace> --version <ver>`，
把 `.tar.gz` 传进去会被当成 workspace，打包脚本随即找不到 `src/` 而失败。

环境要求：aarch64 Linux、可访问外网、`ota/tools/ajx_upload_ros_ota_arm64` 可执行。

---

## 6. 阶段 5：回滚（root）

```bash
sudo -E bash scripts/sop/rollback.sh --list           # 只列，不动手
sudo -E bash scripts/sop/rollback.sh --yes            # 回滚到最新一份（按 mtime）
sudo -E bash scripts/sop/rollback.sh --backup <dir> --yes --set-agent-version 1.0.62
```

**本脚本与包内 `rollback.sh` 的关键差异**：按修改时间选备份。

包内实现是 `find … | sort | tail -1`，那是**字典序**。真机上两份备份：

```text
install_OQ8CZyCpzo   973M   11-17 10:57   ← 较新
install_mhcrsCYJZS   602M   11-16 14:37   ← 较旧
```

`sort | tail -1` 返回的是 `install_mhcrsCYJZS`（**较旧的 602M 那份**）。
本脚本用 `ls -1dt … | head -1`，选 `install_OQ8CZyCpzo`。已在测试 fixture 上验证过两种结果。

执行顺序：停 `ota_agent` → 停 `ros_launch` → 恢复 `install` → 重写 systemd 单元
→ 启动 → 等 `active`（180s）→（可选）同步 agent 版本 →（可选）`--prune` 轮转旧备份。

---

## 7. 阶段 6：生产工作区瘦身 + 备份轮转（root）

```bash
sudo -E bash scripts/sop/slim.sh --yes                  # 只删 build/ log/
sudo -E bash scripts/sop/slim.sh --yes --strip-source   # 额外删 src/ .git .gitmodules
sudo -E bash scripts/sop/slim.sh --yes --keep-backups 2
```

前置条件：`ros_launch` 必须 active（否则需 `--force`），且
`SOP_WS_ROOT` 与 `SOP_SRC_WS` 不能是同一目录。

### 关于「删 src 防代码外泄」

这个说法**不成立**，原 SOP 应当删除或改写这一表述。事实是：

- `colcon build --merge-install` 是**物理拷贝**（真机 `find install -type l` 结果为 0）；
- 真机 `install/` 里有 **274 个 `.py`**（含 `aid_robot_py`、`onnx_pipeline` 等算法源码）
  和 192 个 `.pyc`；
- 删掉 `src/` 后这些文件**原样留在 `install/` 里，可直接阅读**。

删 `src/` 的真实收益只有两个：减小体积、避免在生产机上误编译。
若目标是 IP 保护，需要另做 `.py` 清理/编译保护，并保留 launch 与配置——不在本 SOP 范围内。
`--strip-source` 执行前会打印 `install` 里实际的 `.py` 数量提醒这一点。

---

## 8. 失败处置速查

| 现象 | 原因 | 处置 |
|---|---|---|
| `preflight` 报 `stat 不支持 -c` | 在 macOS / BSD 上执行 | 换到 aarch64 Linux |
| `build.sh` 子模块 SHA 不符 | `.gitmodules` 指向内网，或 runner 用了旧缓存 | 用 `--submodule-url` 指定 Codeup SSH 地址 |
| `build.sh` 报非 Release | `build/` 被删或首次用了别的参数 | `--clean` 重编 |
| `install` 内有符号链接 | 误用 `--symlink-install` | 必须重新 `--merge-install` 编译 |
| `package.sh` 版本不一致 | `release_info.yaml` 未更新 | 改 yaml，或 `--allow-version-mismatch` |
| `install-ota-package.sh` checksum 失败 | 包传输损坏 | 重新拷贝，不要跳过 |
| 安装后 `ros_launch` 未 active | 启动脚本路径/依赖问题 | `journalctl -u ros_launch -n 100`；`rollback.sh --yes` |
| 回滚后仍是旧版本 | 用了包内 `rollback.sh` 的字典序逻辑 | 用 `scripts/sop/rollback.sh --list` 确认选中的目录 |
| `ota_agent` 反复改回旧版本 | 替换时没停 agent | 安装脚本已先停 agent；手工操作务必照做 |

---

## 9. 与原 SOP 的差异清单

| 原 SOP | 本版 | 原因 |
|---|---|---|
| `bash scripts/pre_install.sh`（当前用户） | `sudo -E bash …install-ota-package.sh` | 脚本内 `systemctl`、写 `/etc/systemd/system`、写 root 属主的 `.ota-backups` 都需要 root；真机 `sudo -n` 需要密码，无法静默提权 |
| `rollback.sh` 直接用 | `scripts/sop/rollback.sh`（mtime 选择） | 包内是字典序，真机会选到更旧的一份 |
| `publish_ros_ota.sh ./dist/x.tar.gz` | `publish.sh --version X` | 第一个参数是 workspace，不是 tarball |
| 开发机 `cd /home/aidlux/Haier_robot_ws` | 构建机执行 `build.sh` | 那是机器人路径；macOS/x86 无法编译 aarch64 |
| 只停 `ros_launch` | 先停 `ota_agent` 再停 `ros_launch` | agent 在替换期间可能上报或触发回滚 |
| 手工升级后不管版本 | `--set-agent-version` | 否则 `ota_agent.conf` 永远停在旧版本号 |
| 删 `src` 防源码外泄 | 改成「瘦身/避免误编译」，并打印 `.py` 数量 | merge-install 是物理拷贝，源码留在 install |
| 写死「3 tests / 1 skipped」 | `colcon test-result --return-code-on-test-failure` | 测试数量随配置变化，写死预期会误判 |
| 不校验包完整性 | `sha256sum -c checksum.txt` | 传输损坏应在安装前发现 |
| 备份无限增长 | `--prune` / `--keep-backups N` | 每份约 1G |
| `git pull origin <branch>` | 建议 `git pull --ff-only` | 避免产生意外 merge commit |

正确的部分保留：`--merge-install` 物理编译、先停服务再替换、替换前备份、
子模块用 SSH 地址、包结构 `app/install + scripts + config + info.json + checksum.txt`。

---

## 10. 禁止事项

1. 不要在机器人上 `mv` 整个 `Haier_robot_ws`（会把 `.ota-backups/` 一起搬走）。
2. 不要在 x86 / macOS 上打包后声称是 arm64 包。
3. 不要在生产机上执行 `colcon build`（会改写 `install/`，绕过备份流程）。
4. 不要跳过 `checksum.txt` 校验。
5. 不要把带 token 的 URL 写进 `.gitmodules`、`.gitlab-ci.yml`、脚本或日志。
6. 不要在 `ros_launch` 未验证 active 的情况下删除 `src/` 或旧备份。
7. 不要用包内 `rollback.sh` 直接回滚（字典序问题），除非先修它的排序逻辑。
