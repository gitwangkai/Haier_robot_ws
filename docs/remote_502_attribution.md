# 子模块远端 502 归因（rework_v3）

Codex 复核指出：**"502 可能是代理或目标服务返回，不能仅凭报错断言服务器可达或根因"**。
这个批评是对的——rework_v2 里我写过"8880 端口这次应答了 502，说明主机可达、上游不可达"，
那句结论**没有验证过 502 的来源**，本轮撤回并重做。

## 0. 结论（先给结论，再给证据）

| 断言 | 状态 | 依据 |
|---|---|---|
| 502 是由**本机代理** `127.0.0.1:54030` 生成的 | **已证实** | 对端 IP 是 `127.0.0.1`，响应带 `Retry-After`/`Content-Length: 46`/`text/plain`，**没有任何来自目标主机的头** |
| 直连 `192.168.110.22:8880` | **不可达**（TCP connect 超时 5.002 s，无 HTTP 响应） | 无代理探测 `curl: (28)`，`http_code=000` |
| 目标主机 192.168.110.22 上的 Git 服务是否健康 | **无法判定** | 从未建立过到该主机的连接 |
| 主仓 Codeup 远端状态 | **已证实**（另一条通道，见 §4） | Codeup OpenAPI 只读查询 |
| 子模块是否有可替代的"正规远端" | **没有** | 组织内 44 个代码库无 `aid-ros-driver` |

**因此：B1 维持阻塞。** 不建镜像、不改远端、不推未发布 gitlink。

## 1. 代理来源的只读盘点

| 项 | 值 | 出处 |
|---|---|---|
| 环境变量 | `http_proxy=http://127.0.0.1:54030`、`https_proxy=同` | `logs/10_proxy_inventory.log` |
| git 级代理 | `http.proxy`/`https.proxy` 均 **未设置** | 同上（`git config --get`） |
| macOS 系统代理 | `HTTPProxy 127.0.0.1:1082`、`HTTPSProxy 127.0.0.1:1082`，启用 | `scutil --proxy` |
| 系统代理例外表 | 含 `192.168.0.0/16`、`172.16.0.0/12`、`10.0.0.0/8` 等 | 同上 |

关键点：**系统代理的例外表把 `192.168.0.0/16` 排除了**，也就是 macOS 原生栈本会直连
`192.168.110.22`；但 `curl`/`git` 走的是**环境变量**代理，环境变量不读 macOS 例外表，
于是请求被送到 `127.0.0.1:54030`。这正是 502 的来路。

## 2. 两次带超时连接（各一次，不重试）

### A. 带代理（沿用环境变量）

```
* Uses proxy env variable http_proxy == 'http://127.0.0.1:54030'
*   Trying 127.0.0.1:54030...
* Connected to 127.0.0.1 (127.0.0.1) port 54030        ← 对端 IP 是回环，不是目标主机
> GET http://192.168.110.22:8880/.../info/refs?service=git-upload-pack HTTP/1.1
< HTTP/1.1 502 Bad Gateway
< Connection: close
< Retry-After: 1
< Content-Length: 46
< Content-Type: text/plain; charset=utf-8
METRICS http_code=502 remote_ip=127.0.0.1 remote_port=54030 time_connect=0.000251 time_total=10.002660
```

判读：`time_connect=0.25 ms` 说明"连上的"是本机代理；`time_total≈10.00 s` 说明代理自己等了约 10 s
才放弃上游并返回 502；响应体 46 B、`text/plain`，且**没有 `Server:`/`Via:` 等目标主机特征头**。
`git` 侧看到的那句 `remote: upstream connect failed: connection timed out` 就是代理返回的正文
（`git` 把服务端返回体加 `remote:` 前缀）。→ **502 来自代理，不来自 192.168.110.22。**

原始日志：`logs/11_probe_with_proxy.log`。

### B. 无代理（`--noproxy '*'`，显式绕过环境变量）

```
*   Trying 192.168.110.22:8880...
* Connection timed out after 5002 milliseconds
curl: (28) Connection timed out after 5002 milliseconds
METRICS http_code=000 remote_ip= remote_port=-1 time_connect=0.000000 time_total=5.002314
```

判读：SYN 没有收到任何应答（`time_connect=0`、`http_code=000`、无对端 IP），**TCP 层就没通**。
原始日志：`logs/12_probe_direct_noproxy.log`。

### C. 本机网络位置（只读，不产生流量）

`ifconfig` + `netstat -rn`（`logs/13_local_route_facts.log`）：

- 唯一 IPv4 局域网地址是 **`192.168.144.25/24`（en0）**——即机器人视觉网段；
- 默认路由优先走 **`utun8`**（隧道），其次 `192.168.144.1`（en0）；
- **没有** `192.168.110.0/24` 的具体路由，因此该目标只能落到默认路由上。

解释：审计机不在 `192.168.110.0/24` 内，也没有到该网段的路由，直连超时与"主机不可达/路由不存在"
都吻合；**但两者在本次证据里不可区分**，所以只能说"不可达"，不能说"服务器挂了"。

## 3. 明确不能下的结论

- ❌ "192.168.110.22 的 8880 端口是开着的"——从未连上过。
- ❌ "服务端返回了 502"——502 是本机代理产生的。
- ❌ "LAN 恢复了/没恢复"——本轮无法观测该主机的任何状态。
- ✅ 只能说：**从本审计机出发，该 Git 主机不可达；git 操作必然失败；502 是代理的错误页。**

## 4. 另一条通道：Codeup OpenAPI（用户授权，只读）

用户提供了云效访问方式，明确"可以连接云效，不连接 git"。本轮只做了 3 次只读查询
（`logs/14_codeup_openapi.log`，令牌仅存在于 `/tmp` 且已删除，不进交付物）：

| 查询 | 结果 |
|---|---|
| 组织代码库列表（`perPage=100`） | **44 个仓库**，含 `lab-ai/Haier_robot_ws`（id 7455897）；**无 `aid-ros-driver`** |
| `lab-ai/Haier_robot_ws` 分支 | 8 个：`dev-dvt`(default, 75c5dbb1)、`main`/`master`(a45e483f)、`wk-48branch`、`wk-50branch`、`wk-52branch`、`wk-lidardocking-52branch`(**8baf7716**)、`wk_rrt_52branch` |
| 候选分支是否存在 | **不存在**：`integration/haier-unified-20261027` 未上传 |

由此得出两个硬事实：

1. **主仓的"正规远端"就是 Codeup**（用户给出的 `git@codeup.aliyun.com:.../lab-ai/Haier_robot_ws.git`
   与本地 `origin` 同路径，仅传输方式不同）。候选分支尚未发布，与"零推送"一致。
2. **子模块没有 Codeup 对应仓**：44 个仓库里不存在 `aid-ros-driver`。它的唯一声明远端仍是
   `http://192.168.110.22:8880/aidrobo/aid-ros-driver.git`（本轮不可达）。
   → 想"先发布子模块"，只有三条路：等 LAN 恢复、**新建一个 Codeup 仓库**（等于改远端/建镜像，
   本轮明确禁止）、或用 bundle 落地由人工转交。三条都必须由用户/Codex 决定。

### 顺带发现（新增，需裁定）

`wk-lidardocking-52branch` 在 Codeup 上已到 **`8baf7716`（2026-10-22 13:35，作者 chendongfang）**，
而本地 `origin/wk-lidardocking-52branch` 仍是 **`491fdd7`**，即 **G2 的合并基线不是该分支的最新远端提交**。
其它分支（`dev-dvt` 75c5dbb1、`wk_rrt_52branch` b046214d、`wk-52branch` f6df2664 等）与本地一致，
说明本地只是"该分支的这一条 ref 落后"。是否把合并基线前移到 `8baf7716`，请 Codex 裁定；
本轮不动基线、不重新合并。

## 5. 若远端恢复，后续动作顺序（保持原规则，不改）

1. 确认"正规远端"：主仓 Codeup（已确认）；子模块需先裁定 §4 的三条路之一；
2. 子模块候选分支发布到其正规远端，并用一次 `ls-remote` 证明可取；
3. 主库 gitlink 指向**已可在远端取到**的子模块提交；
4. 推主库候选分支；
5. 在新目录递归检出校验（不复用旧检出）。

顺序不可跳；在当前状态下**一步都不执行**。

---

## 6. rework_v4：本轮**没有**再次探测

按用户明确要求（"502 直连不可达不重复轮询、不擅改远端/建镜像"），本轮对
`192.168.110.22:8880` **没有发起任何连接**：无 curl、无 git ls-remote、无 nc、无 ping。
上表结论维持不变，证据仍是 `workbuddy/G2/rework_v3/logs/11..13`。

本轮补充的两条**无需联网**的旁证：

1. 云效 OpenAPI 组织仓库清单共 44 个，**没有** `aid-ros-driver`（`workbuddy/G2/rework_v3/logs/14`）。
   即该子模块在 Cloud Codeup 里确实没有替代远端，因此"改推 Codeup"只能**新建仓库**——
   属于改远端结构，需用户批准（见 `pre_g6_user_actions.md` A-2）。
2. 主库自身的远端是 Codeup（`origin` 路径与用户给的 SSH 地址同 host/path 一致），
   与子模块的 `192.168.110.22` 不是同一台机器。两条推送路径不要混为一谈。

上一轮那句"8880 端口这次应答了 502，说明主机可达"已在 §1 撤回，本轮不重复声明任何可达性结论。
