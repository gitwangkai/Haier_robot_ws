# RRT 双工作区接入

本分支基于 v1.0.52 的 `wk-52branch`：
`f6df2664d2ba2c173cc54f1447dbe14cb847ae70`。
RRT 源码保持在独立的 `/home/aidlux/RRT_ws`，源代码与构建说明见本机
`/Users/wk/Sflare/导航相关/自主导航建图代码/RRT_ws/INTEGRATION.md`。
RRT 固定分支为 `rrt-wk52-integration`，最新本地提交为 `628c554`（前沿误拒修复与单目标实测验证为 `90d45dc`，语义集成为 `f0d31b5`）。

`robot_status_manager` 新增 `autonomous_mapping` 和
`autonomous_continue_mapping` 模式。它调用已有启动服务切换定位、
Cartographer 和 Nav2，RRT 只负责候选点和经显式启用后的目标发送。
探索模式使用 `/mapping_map`；原普通模式仍用 `/map`。双工作区加载顺序为
ROS → Haier → RRT，RRT 安装缺失时普通模式仍可启动。

此处没有复制 RRT 源码。v1.0.52 的厂商 C++ 源码缺口仍在，构建与验收
状态必须单独记录，不能以 RRT 编译通过代替整机编译或实机验收。

第二阶段语义采集与导航入口、模型权重部署要求、`SemanticQuery` 查询示例和
本机验证边界见 RRT 工作区 `INTEGRATION.md`。语义导航仅在新鲜状态严格为
`localization+localization` 时放行；机器人端相机话题、TF 与权重仍需现场核实。
