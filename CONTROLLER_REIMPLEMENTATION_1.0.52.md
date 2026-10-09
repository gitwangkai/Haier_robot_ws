# v1.0.52 控制器替代源码实现记录

2026-10-01。本次范围为 `aid_pure_pursuit_shim_controller`；厂商源码仍缺失，本地现提供自行实现的可维护替代源码，不能称为原版恢复或二进制等价。

## 已实现

- 正式 src 包：CMake、package.xml、pluginlib XML、控制器头文件/实现、独立策略与测试。
- 与现有 v1.0.52 FollowPath 配置兼容的 MPPI 委托、近目标纯跟踪、到点转向与障碍减速结构。
- Int32 急停事件锁存：启动未知阻止输出，按下输出零，释放重置速度种子；不要求周期心跳。
- 切换滞回、重复规划策略保留、最近路径点之后选取前视目标。
- 所有输出分支统一正反向速度和角速度限制，速度限制接口、加速度限制；碰撞和急停优先于平滑。
- 预测碰撞的坐标统一、初始足迹检查、未知/越界阻止输出、空间采样与计算预算限制。

## 验证状态

本地 clang++ C++17 -Wall -Wextra -Werror 编译独立策略测试通过；AddressSanitizer / UndefinedBehaviorSanitizer 测试通过。测试不等于 ROS 插件全包编译或实机验收。Nav2 Humble 接口参照官方源代码，已修正旧重建代码使用的不存在于标准 Humble 的 ControllerException 头文件。

当前 macOS 无 /opt/ros，Docker daemon 不可用；ROS Linux/ARM64 编译、插件加载、TF/代价地图和实机移动验证待完成。本次没有更换机器人运行插件、重启服务或发送目标，也没有提交或推送云效。

参数由 configure 读取，没有热更新回调。后续应在隔离 overlay 编译并通过明确 params_file 重新启动候选进程，不能复制安装 YAML 后用 lifecycle configure/activate 宣称重载。命令速度限值不能证明实测速度。

详细算法、接口、编译步骤和剩余验收见 src/aid_pure_pursuit_shim_controller/README.md。zlac 速度环 PID 与 tcp_pose_publisher 不在本次实现范围。

## 代码审查处理
C++审查指出最低接近速度可能抬高制动速度包络；已修复为目标速度不得超过制动上限，并在所有近目标输出最终限幅处再次限制制动包络。新增突然缩小制动上限及零上限测试，ASan/UBSan构建再次通过。审查没有发现明显标准Humble接口阻塞，但仍不等于ROS全包编译通过。

官方接口参考：[Nav2 Humble Controller](https://github.com/ros-navigation/navigation2/blob/humble/nav2_core/include/nav2_core/controller.hpp)、[Humble ControllerServer异常处理](https://github.com/ros-navigation/navigation2/blob/humble/nav2_controller/src/controller_server.cpp)。
