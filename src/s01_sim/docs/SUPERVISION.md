# S01 仿真执行交接与验收

用户安排：Antigravity IDE 承担代码实现，Codex 承担独立检查、测试证据核对和监督。工作空间 /Users/wk/Sflare/gemini/Haier_robot_ws。

先读 docs/README.md、docs/model_audit.json、docs/validation.md。已有 src/s01_sim 是 Codex 写出的第一阶段底座，不是已验证可运行成品。不要重新从提示词猜模型。

已知事实：两份 URDF 的轮距分别 0.3615 m/0.2942 m；现有 CAD 和 arm 控制程序每臂 7 个运动关节，而规格写 6 自由度；原始手指 fixed，五指备选 URDF 有零 effort/velocity；右臂基座原始质量惯量为零，仿真 1 g 参数只是数值代理。底盘已有前后两只带有效惯量的球形脚轮，不应误报无支撑。真实头部 IMU 动态外参、各传感器运行时话题/标定尚未冻结。

## 第一轮交付要求

1. 检查 s01_sim 当前实现的 launch、package 依赖、Docker、Fortress 插件、相机 topic/CameraInfo/光学坐标和 depth_image_proc remap、控制器命名/初值/仿真时钟，修补实际错误。完整范围保持在 src/s01_sim 内，其他文件只读；若确实需要改其他包，先在报告列出原因供 Codex 检查。
2. 将 CAD Xacro 的 core/arm/control/sensors 拆分得可维护，保留关节和外参来源，不随意删一个腕关节凑成 6DoF，不将数值代理改写为真实物理参数。
3. 补齐可执行的第一阶段验证脚本：当前离线检查可重跑；为 Humble 容器准备 check_urdf、ign sdf -p、控制器/话题/TF/时钟检查。可用现有 Docker 时可在隔离容器构建，不运行真实机器人驱动，不连接实机控制，不更改权限/批准策略。缺运行条件要保留原始错误，不假装通过。
4. 补关键行为测试，特别是防跌落停发/时钟重置、VLA 非有限参数和关节顺序。模型渲染、真实 ROS 发布不能用 mock 输出代替。
5. 将实际变更、执行命令、退出码、日志路径、PASS/FAIL/BLOCKED、仍缺信息写到 docs/EXECUTION_REPORT.md；原始日志放 docs/evidence/。完成第一轮后停下来等待 Codex 审查，不先宣称全部五阶段完成。

## 后续分阶段顺序

A 模型/基础启动 → B 全传感器实际数据与接口对齐 → C 场景/Nav2/导览与避障 → D MoveIt/ROHand/抓取/VLA → E GPU 无头部署和视觉验收。每次审查通过再推进。零成本实机切换、高保真和抓取成功都需要运行证据，不是配置文件存在即可证明。

现有其他修改由用户/其他任务所有，不允许 git reset/clean/revert 或覆盖。先记录 git status；无需提交推送。不要改 Obsidian/用户记忆，不索取或输出密钥。Codex 监督时以文件和测试为准，不只看聊天完成声明。
