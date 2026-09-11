# 交接前验证记录

日期：2026-09-05。范围：Codex 新增的 s01_sim 第一阶段代码；后续 Antigravity 的改动必须重新验证。

已执行：
- prepare_model.py 生成 64 links / 63 joints、45 个凸包碰撞文件。
- mock 与 fortress 两种 Xacro 展开成功。
- unittest 6 项全部通过：模型树与文件引用/轮距/控制初值/传感器数、场景审计、观测维度、陈旧与未来时间、NaN 时间阈值、动作增量限位。
- 全部 Python 文件 ast.parse 成功；run.sh、entrypoint.sh 的 bash -n 通过。
- 独立 Python 审查发现并修补了非有限时间阈值、跌落数据停发保留旧状态问题。超时逻辑尚未做 ROS 运行测试。

依赖：Codex bundled Python 3.12，临时 PYTHONPATH=/private/tmp/s01-sim-python；xacro 2.1.1、trimesh 5.1.0、scipy 1.18.1、numpy 2.5.2、PyYAML 6.0.3。这些不是 Humble Ubuntu 的已验证版本组合。

未执行：colcon build、Humble check_urdf、Gazebo SDF 转换与启动、控制器加载、相机渲染、点云/TF/QoS 现场检查、Nav2/MoveIt/ROHand/VLA 闭环任务、GPU 部署。docker info 报 Docker socket 不存在；command -v ros2 无结果。

审查者曾误报“无脚轮”，复核后已撤销：原始 CAD 和 body.xacro 有前后两只脚轮，各有质量、惯量、球形碰撞。
