# 海尔 S01 驱动轮与末段导航到点精度优化计划（代码级详细方案）

> [!NOTE]
> 本文档为**只读改造计划**（尚未修改任何源码），基于 `src` 实读源码编写。目标是把巡检/单点导航的物理停靠误差从当前的 **靠前 5~12 cm、偏角 ±10°（高速转入过冲可达 15°）** 压缩至 **位置 ≤ 3~5 cm、偏角 ≤ 3°~4°**，同时保证平滑无抖动、不引入原地反复拉扯。

---

## 1. 全链路误差来源与改造总览

```mermaid
flowchart LR
    A["SimpleGoalChecker<br/>xy=0.10m, yaw=0.18rad(10.3°)"] -->|"① 容差过宽单边早停"| B["PurePursuitShim<br/>dist-xy_tol 刹停 + 无角减速包络"]
    B -->|"② 停在圆边 + 高速转入"| C["velocity_smoother<br/>OPEN_LOOP, decel=-1.0, deadband=0.035"]
    C -->|"③ 报到达后惯性滑转 + 死区吃指令"| D["differential_drive_node<br/>static_cast&lt;int16_t&gt; 截断 + min_exec 强抬"]
    D -->|"④ 1 RPM 盲区与左右轮台阶差"| E["ZLAC8015D<br/>TPDO1 20Hz 瞬时速度"]
    E -->|"⑤ 速度欧拉积分 + 50ms 滞后"| A
```

### 分阶段改造路线与预期收益

| 阶段 | 改动范围 | 解决的核心问题 | 风险等级 | 预期精度提升 |
| :--- | :--- | :--- | :--- | :--- |
| **Phase 1（核心必改）** | `aid_pure_pursuit_shim_controller` + `nav2_params.yaml` | 外缘刹停靠前、偏航容差过宽、旋转无制动包络导致 `velocity_smoother` 滑转过冲 | 低（可逆、可热调参数） | 误差砍掉 **65%~75%**（XY `≤4cm`, Yaw `≤4°`） |
| **Phase 2（驱动精细化）** | `differential_drive_node.cpp` + `chassis_driver_config.yaml` | `static_cast<int16_t>` 向零截断、`deadband` 与 `min_executable` 冲突、欧拉积分一阶误差 | 低（纯数学与参数对齐） | 消除低速台阶画弧，精度稳在 **2~3cm / 2°~3°** |
| **Phase 3（可选进阶）** | `zlac8015d_sdk.hpp/.cpp` + `differential_drive_node.cpp` | 用 `0x6064` 编码器位置差分 $\Delta\text{pos}$ 替代 TPDO1 速度积分 | 中（需先实机测真实 CPR） | 降低启停/低速段里程计漂移，提升前端定位一致性 |

> [!TIP]
> 建议先执行 **Phase 1 + Phase 2** 上机验收；Phase 3 需先在 146 实机跑一条 30 秒只读 CAN/SDO 探针确认编码器每转脉冲数（CPR）后再开启。

---

## 2. Phase 1：末段控制器与 Nav2 容差/平滑器改造

### 2.1 解除 `PurePursuitShim`“外缘刹停”并加入迟滞与角速度制动包络

#### 现状缺陷定位
1. [pure_pursuit_shim_controller.cpp](../src/aid_pure_pursuit_shim_controller/src/pure_pursuit_shim_controller.cpp#L451-L458)：`dist_to_goal <= xy_tol`（当前 `0.10m`）即停止前进、原地旋转，导致永远停在来路边缘。
2. [pure_pursuit_shim_controller.cpp](../src/aid_pure_pursuit_shim_controller/src/pure_pursuit_shim_controller.cpp#L564-L571) 与 [L968-L973](../src/aid_pure_pursuit_shim_controller/src/pure_pursuit_shim_controller.cpp#L968-L973)：`braking_cap` 按 `dist_to_goal - xy_tolerance_` 算，速度在 `xy_tolerance_` 圆边就归零。
3. [pure_pursuit_shim_controller.cpp](../src/aid_pure_pursuit_shim_controller/src/pure_pursuit_shim_controller.cpp#L632-L657)：`computeRotateToGoalHeadingCommand` 仅做 `diff_yaw * rotate_to_goal_angular_vel_`，大角度旋转进容差前角速度仍高达 `0.5~0.8 rad/s`，触发 `Reached the goal!` 后经 `velocity_smoother` 滑转过冲。
4. [pure_pursuit_shim_controller.hpp](../src/aid_pure_pursuit_shim_controller/include/aid_pure_pursuit_shim_controller/pure_pursuit_shim_controller.hpp#L130)：`bool in_final_rotation_;` 已经声明且在 `activate/cleanup/setPlan` 复位，但从未用于迟滞切换。

#### 代码级修改 1：[pure_pursuit_shim_controller.hpp](../src/aid_pure_pursuit_shim_controller/include/aid_pure_pursuit_shim_controller/pure_pursuit_shim_controller.hpp#L144-L160)
新增 4 个末段精停参数成员：

```cpp
// 在 double rotate_to_goal_angular_vel_; 附近新增：
double xy_stop_margin_{0.03};            // 停止前进进入原地旋转的内圆半径(m)，必须 <= xy_tolerance_
double xy_rotate_exit_margin_{0.02};     // 原地旋转退回纯跟踪的迟滞余量(m)：dist > xy_tol + exit_margin 才退回
double angular_deceleration_{0.6};       // 原地对准角减速度包络(rad/s^2)，保守小于 velocity_smoother max_decel(1.0)
double min_rotate_angular_vel_{0.05};    // 原地对准最小角速度地板(rad/s)，大于 deadband 防止最后几度卡死
```

#### 代码级修改 2：[pure_pursuit_shim_controller.cpp](../src/aid_pure_pursuit_shim_controller/src/pure_pursuit_shim_controller.cpp#L96-L185)（参数声明与校验）

```cpp
// configure() 中新增声明与读取：
nav2_util::declare_parameter_if_not_declared(
  node, plugin_name_ + ".pp_xy_stop_margin", rclcpp::ParameterValue(0.03));
nav2_util::declare_parameter_if_not_declared(
  node, plugin_name_ + ".pp_xy_rotate_exit_margin", rclcpp::ParameterValue(0.02));
nav2_util::declare_parameter_if_not_declared(
  node, plugin_name_ + ".pp_angular_deceleration", rclcpp::ParameterValue(0.6));
nav2_util::declare_parameter_if_not_declared(
  node, plugin_name_ + ".pp_min_rotate_angular_vel", rclcpp::ParameterValue(0.05));

node->get_parameter(plugin_name_ + ".pp_xy_stop_margin", xy_stop_margin_);
node->get_parameter(plugin_name_ + ".pp_xy_rotate_exit_margin", xy_rotate_exit_margin_);
node->get_parameter(plugin_name_ + ".pp_angular_deceleration", angular_deceleration_);
node->get_parameter(plugin_name_ + ".pp_min_rotate_angular_vel", min_rotate_angular_vel_);

// 合法性校验：
// angular_deceleration_ > 0, xy_stop_margin_ >= 0, xy_rotate_exit_margin_ >= 0, min_rotate_angular_vel_ >= 0
```

#### 代码级修改 3：[pure_pursuit_shim_controller.cpp](../src/aid_pure_pursuit_shim_controller/src/pure_pursuit_shim_controller.cpp#L451-L458)（内圆进旋转 + 迟滞防抖）

```cpp
  double xy_tol = getGoalXYTolerance(goal_checker);
  xy_tolerance_ = xy_tol;
  // 内圆停靠点：不超过 goal_checker 的 xy_tol，默认逼近到距圆心 3cm 再停前进
  const double stop_dist = std::min(xy_stop_margin_, xy_tol);

  if (in_final_rotation_) {
    // 仅当定位跳偏或外力推离超出外缘容差 + 迟滞时，才退出旋转重新逼近
    if (dist_to_goal > xy_tol + xy_rotate_exit_margin_) {
      in_final_rotation_ = false;
      RCLCPP_INFO(
        logger_,
        "PurePursuitShim: drifted outside rotation hysteresis (dist %.2f m > %.2f m), resuming pursuit",
        dist_to_goal, xy_tol + xy_rotate_exit_margin_);
    }
  } else if (dist_to_goal <= stop_dist) {
    in_final_rotation_ = true;
  }

  if (in_final_rotation_) {
    RCLCPP_DEBUG(logger_, "PurePursuitShim: within %.2f m of goal, rotating to goal heading", dist_to_goal);
    auto cmd = computeRotateToGoalHeadingCommand(pose, velocity);
    RCLCPP_DEBUG(logger_, "PurePursuitShim: rotating to goal heading, dist %.2f m, w=%.2f", dist_to_goal, cmd.twist.angular.z);
    return boundedCommand(cmd, pose);
  }
```

#### 代码级修改 4：[pure_pursuit_shim_controller.cpp](../src/aid_pure_pursuit_shim_controller/src/pure_pursuit_shim_controller.cpp#L564-L572) 与 [L968-L973](../src/aid_pure_pursuit_shim_controller/src/pure_pursuit_shim_controller.cpp#L968-L973)（减速零点对齐内圆）

把两处 `std::max(dist - xy_tolerance_, 0.0)` 改为对齐 `stop_dist`（同时保留 1cm 软着陆余量）：

```cpp
// computePurePursuitCommand() L564-572:
  const double brake_target = std::min(xy_stop_margin_, xy_tolerance_);
  const double rem_dist = std::max(dist_to_goal - brake_target * 0.5, 0.0);
  const double braking_cap = std::sqrt(2.0 * deceleration_ * rem_dist);
  double target_linear_vel = std::min(desired_linear_vel_, braking_cap);
  // 距内圆仍有距离时维持最低蠕行速度，避免在最后 3~5cm 因速度过低被 deadband 截停
  if (dist_to_goal > brake_target) {
    target_linear_vel = std::min(desired_linear_vel_,
      std::max(target_linear_vel, min_approach_linear_vel_));
  }

// boundedCommand() L968-973:
  if (in_pursuit_ && !in_final_rotation_) {
    const double brake_target = std::min(xy_stop_margin_, xy_tolerance_);
    const double rem_dist = std::max(distanceToGoal(pose) - brake_target * 0.5, 0.0);
    const double braking_cap = std::max(
      std::sqrt(2.0 * deceleration_ * rem_dist),
      (distanceToGoal(pose) > brake_target) ? min_approach_linear_vel_ : 0.0);
    forward_cap = std::min(forward_cap, braking_cap);
    reverse_cap = std::min(reverse_cap, braking_cap);
  }
```

> [!IMPORTANT]
> 注意 `in_final_rotation_` 在 `setPlan(!same_goal)`、`activate()`、`cleanup()` 和 **e-stop 触发重置**（`L376-383`）时都必须清为 `false`。当前 `L379` 漏了 `in_final_rotation_ = false;`，需顺手补上。

#### 代码级修改 5：[pure_pursuit_shim_controller.cpp](../src/aid_pure_pursuit_shim_controller/src/pure_pursuit_shim_controller.cpp#L632-L657)（原地对准增加角速度制动包络）

```cpp
geometry_msgs::msg::TwistStamped PurePursuitShimController::computeRotateToGoalHeadingCommand(
  const geometry_msgs::msg::PoseStamped & pose,
  const geometry_msgs::msg::Twist & /*velocity*/)
{
  geometry_msgs::msg::TwistStamped cmd_vel;
  cmd_vel.header.stamp = clock_->now();
  cmd_vel.header.frame_id = costmap_ros_->getBaseFrameID();
  cmd_vel.twist.linear.x = 0.0;

  auto goal_in_pose_frame = transformToFrame(current_path_.poses.back(), pose.header.frame_id);
  double current_yaw = tf2::getYaw(pose.pose.orientation);
  double goal_yaw = tf2::getYaw(goal_in_pose_frame.pose.orientation);
  double diff_yaw = angles::shortest_angular_distance(current_yaw, goal_yaw);
  const double abs_yaw = std::abs(diff_yaw);

  // 1) 比例速度项
  double p_w = abs_yaw * rotate_to_goal_angular_vel_;
  // 2) 角制动包络 w <= sqrt(2 * a_yaw * |diff_yaw|)，保证进入 4° 窗口时角速度已降到 <= 0.25 rad/s，
  //    进入 velocity_smoother 减速滑行量 <= w^2 / (2 * 1.5) ≈ 1.2°
  double brake_w = std::sqrt(2.0 * angular_deceleration_ * abs_yaw);
  double mag_w = std::min({p_w, brake_w, max_angular_vel_});
  // 3) 极小角误差保留最低可执行角速度地板（仅当误差 > 0.015 rad ≈ 0.85°）
  if (abs_yaw > 0.015) {
    mag_w = std::max(mag_w, min_rotate_angular_vel_);
  } else {
    mag_w = 0.0;
  }
  double target_w = std::copysign(mag_w, diff_yaw);

  double max_w_step = max_angular_accel_ * control_duration_;
  // 减速方向允许直接受 brake_w 约束，避免加减速限幅拖慢刹车导致过冲
  if (std::abs(target_w) < std::abs(last_angular_vel_) && target_w * last_angular_vel_ >= 0.0) {
    cmd_vel.twist.angular.z = target_w;
  } else {
    cmd_vel.twist.angular.z = std::clamp(
      target_w, last_angular_vel_ - max_w_step, last_angular_vel_ + max_w_step);
  }

  if (!isCollisionFree(cmd_vel, pose)) {
    throw nav2_core::PlannerException("projected collision while rotating to goal heading");
  }

  last_linear_vel_ = 0.0;
  last_angular_vel_ = cmd_vel.twist.angular.z;
  return cmd_vel;
}
```

---

### 2.2 参数协同：[nav2_params.yaml](../src/aid_navigation2/param/nav2_params.yaml#L114-L175) & [L814-L828](../src/aid_navigation2/param/nav2_params.yaml#L814-L828)

| 参数路径 | 原值 | 建议新值 | 改动理由 |
| :--- | :--- | :--- | :--- |
| `controller_server.controller_frequency` | `10.0` | `15.0`（若 CPU 富余可到 `20.0`） | 控制周期从 `100ms` 降到 `66ms`，减少末段判定与响应滞后 |
| `general_goal_checker.stateful` | `false` | `false`（保持） | 防止旋转中定位跳偏误报到达 |
| `general_goal_checker.xy_goal_tolerance` | `0.10` | `0.07` | 配合 `pp_xy_stop_margin: 0.03`，保证最终稳态误差 `≤ 4~5cm` 且不受轻微抖动影响 |
| `general_goal_checker.yaw_goal_tolerance` | `0.18` (10.3°) | `0.07` (4.0°) | 收紧单边早停，且显著高于 `deadband (0.030)` 与 1 RPM 步进 (`2.1°/s`)，不会卡死 |
| `FollowPath.pp_xy_stop_margin` | *(无)* | `0.03` | 真正开到距目标 3cm 内再停前进 |
| `FollowPath.pp_xy_rotate_exit_margin` | *(无)* | `0.02` | 旋转中仅当偏出 `0.07+0.02=0.09m` 才退回纯跟踪 |
| `FollowPath.pp_angular_deceleration` | *(无)* | `0.6` | 早于 `velocity_smoother` 平滑降速 |
| `FollowPath.pp_min_rotate_angular_vel` | *(无)* | `0.05` | 略高于 `deadband_velocity[2] = 0.030`，确保微调不丢指令 |
| `velocity_smoother.feedback` | `"OPEN_LOOP"` | `"CLOSED_LOOP"` | 读取真实 `/odom` 速度做限幅，消除开环模型失配 |
| `velocity_smoother.max_decel` | `[-0.8, 0.0, -1.0]` | `[-0.8, 0.0, -1.5]` | 报到达下发 `0` 时角速度刹停更快，滑转角减半 |
| `velocity_smoother.deadband_velocity` | `[0.0065, 0.0, 0.035]` | `[0.005, 0.0, 0.030]` | 与底层 1 RPM 四舍五入边界精确衔接 |

> [!WARNING]
> 若将 `controller_frequency` 提到 `15.0 Hz`，MPPI 每周期耗时在 Snapdragon ARM64 上需实测观察 `Control loop missed its desired rate` 日志；如果 MPPI 阶段偶发超时，保持 `controller_frequency: 10.0` 或将 `batch_size` 从 `2500` 微调至 `2000` 即可，其余末段改动全部独立生效。

---

## 3. Phase 2：底盘驱动执行精度与里程计积分优化

### 3.1 修复 `static_cast<int16_t>` 向零截断与左右轮非对称台阶

#### 现状缺陷定位
[differential_drive_node.cpp](../src/aid-ros-driver/src/zlac_diff_drive_controller/src/differential_drive_node.cpp#L449-L470)：
```cpp
    linear_x = applyMinimumExecutableVelocity(linear_x, min_executable_linear_x_);
    angular_z = applyMinimumExecutableVelocity(angular_z, min_executable_angular_z_);
    ...
    motor_controller_->set_velocity(static_cast<int16_t>(left_rpm),
                                    static_cast<int16_t>(right_rpm));
```
- `0.99 RPM` 被截成 `0 RPM`，`-0.99 RPM` 也被截成 `0 RPM`；
- 左右轮半径不完全相等（如实机标定 `0.06423m` vs `0.06390m`）时，低速直行极易一边 `2.99 -> 2 RPM`、另一边 `3.01 -> 3 RPM`，平白产生 `0.018 rad/s` 偏航。

#### 代码级修改 1：改为四舍五入 + 低速非零保底（提取可单测纯函数）

在 `differential_drive_node.cpp`（或独立轻量头 `wheel_kinematics.hpp`）中改造 `setSpeed`：

```cpp
// 辅助函数：确保非零低速目标在四舍五入后不会被吞成 0 RPM
static int16_t quantizeWheelRpm(double rpm, double max_rpm) {
  const double clamped = std::clamp(rpm, -max_rpm, max_rpm);
  int64_t rounded = std::llround(clamped);
  // 若计算转速 >= 0.5 RPM，llround 已为 >= 1；若在 (0.25, 0.5) 间按方向保底 1 RPM
  if (rounded == 0 && std::abs(clamped) >= 0.25) {
    rounded = (clamped > 0.0) ? 1 : -1;
  }
  return static_cast<int16_t>(rounded);
}

// setSpeed() 中替换 L449-469：
  void setSpeed(double linear_x, double angular_z) {
    if (!gate_->motion_allowed()) {
      return;
    }
    if (current_motor_mode_ != ZLAC_MODE_VELOCITY) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                           "setSpeed blocked: motor not in velocity mode (mode=%u)",
                           current_motor_mode_);
      return;
    }

    // 仅在纯平移或纯旋转的非零微速段做最小速度对齐，避免复合运动时破坏曲率比
    if (std::abs(angular_z) < 1e-4) {
      linear_x = applyMinimumExecutableVelocity(linear_x, min_executable_linear_x_);
    } else if (std::abs(linear_x) < 1e-4) {
      angular_z = applyMinimumExecutableVelocity(angular_z, min_executable_angular_z_);
    }

    const double left_speed =
        (linear_x - angular_z * wheelbase_length_ / 2.0) / left_wheel_radius_;
    const double right_speed =
        (linear_x + angular_z * wheelbase_length_ / 2.0) / right_wheel_radius_;

    const double left_rpm = (left_speed * 60.0) / (2.0 * M_PI);
    const double right_rpm = (right_speed * 60.0) / (2.0 * M_PI);

    motor_controller_->set_velocity(
        quantizeWheelRpm(left_rpm, max_rpm_),
        quantizeWheelRpm(right_rpm, max_rpm_));
    last_set_speed_time_ = this->now().seconds();
  }
```

#### 参数对齐：[chassis_driver_config.yaml](../src/aid-ros-driver/src/zlac_diff_drive_controller/config/chassis_driver_config.yaml#L1-L26)
显式写出与 `velocity_smoother.deadband_velocity: [0.005, 0.0, 0.030]` 匹配的底盘参数：

```yaml
    min_executable_linear_x: 0.007   # 刚好对应 ~1.04 RPM -> 四舍五入为 1 RPM
    min_executable_angular_z: 0.038  # 刚好对应 ~1.03 RPM -> 四舍五入为 1 RPM (2.1 deg/s)
```

> 衔接验证：
> - `PurePursuitShim` 最低旋转输出 `0.05 rad/s` > `velocity_smoother` 死区 `0.030 rad/s` → 绝不会被误吃；
> - `0.038 rad/s` 换算后为 `1.03 RPM` → `llround` 稳定输出 `±1 RPM`，消除之前 `0.05 rad/s` 强抬跳档。

---

### 3.2 里程计积分升级为中点二阶积分（RK2）+ `dt` 异常保护

#### 现状缺陷定位
[differential_drive_node.cpp](../src/aid-ros-driver/src/zlac_diff_drive_controller/src/differential_drive_node.cpp#L781-L809)：
- 用 `delta_x = linear * cos(theta_) * dt`（一阶欧拉，在旋转+平移并存的入点圆弧段存在系统性偏航截断误差）；
- 仅判断 `if (dt <= 0.0) dt = 0.05;`，**没有上限保护**：一旦 CAN 抖动或系统卡顿 `dt = 2.0s`，就会按最后一帧速度凭空积分出几米假位移！

#### 代码级修改：[differential_drive_node.cpp](../src/aid-ros-driver/src/zlac_diff_drive_controller/src/differential_drive_node.cpp#L781-L810)

```cpp
    auto current_time = last_feedback_time;
    double dt = (current_time - last_time_).seconds();
    last_time_ = current_time;
    if (dt <= 0.0 || dt > 0.5) {
      // 首次启动或 CAN 断流恢复时跳过大步长积分，防止里程计瞬跳
      dt = 0.0;
    }

    const double prev_theta = theta_;
    double next_theta = prev_theta;
    if (use_imu_for_yaw_ && imu_data_received_) {
      std::lock_guard<std::mutex> lock(imu_mutex_);
      next_theta = imu_yaw_;
    } else {
      next_theta = prev_theta + angular * dt;
      next_theta = std::atan2(std::sin(next_theta), std::cos(next_theta));
    }

    // 中点航向二阶积分（RK2）：取 prev_theta 与 next_theta 的最短角中点
    const double dtheta = std::atan2(
        std::sin(next_theta - prev_theta), std::cos(next_theta - prev_theta));
    const double mid_theta = prev_theta + 0.5 * dtheta;

    x_ += linear * std::cos(mid_theta) * dt;
    y_ += linear * std::sin(mid_theta) * dt;
    theta_ = next_theta;
```

---

## 4. Phase 3（可选进阶）：ZLAC8015D `0x6064` 编码器位置差分 $\Delta\text{pos}$ 里程计

> [!CAUTION]
> **必须先做实机 CPR 探测，绝不盲用头文件里的 `encoder_resolution_ = 1024.0`！**
> `zlac8015d_sdk.hpp` 第 128 行的 `1024.0` 从未被使用；ZLAC8015D 不同电机批次的 `0x6064` 每转计数常见为 `4096` 或 `16384`。如果直接按 `1024` 算，`/odom` 距离会直接错 4 倍或 16 倍。

### 4.1 前置实机校验步骤（146 只读探测，30 秒）
1. 通过 `cansend can0 601#4064600100000000` / `601#4064600200000000`（SDO 读 `0x6064:01`、`0x6064:02`）记录静止时的初始 32 位脉冲值 $P_0$。
2. 遥控直行 `1.00 m`（对应轮转数 $N = \frac{1.00}{2\pi \times 0.064} \approx 2.487$ 圈），再次读出脉冲值 $P_1$。
3. 实测 $\text{CPR} = \frac{|P_1 - P_0|}{2.487}$，核实是 `4096` 还是 `16384` 并确认左右轮脉冲符号方向（左轮是否与速度一样取负号）。

### 4.2 代码级改造设计（待 CPR 确认后实施）
1. **[zlac8015d_sdk.hpp](../src/aid-ros-driver/src/zlac_diff_drive_controller/include/zlac8015d_sdk.hpp#L55-L135)**：
   - 新增 `#define ZLAC_TPD02_INDEX 0x1A02`（TPDO3，COB-ID `0x380 + node_id`）；
   - 新增 `void set_position_auto_feedback(uint16_t time_ms);`；
   - 新增成员 `bool has_encoder_position_{false};`、`int32_t last_left_ticks_{0}, last_right_ticks_{0};`、`double encoder_cpr_{4096.0};`（参数注入，不再写死）。
2. **[zlac8015d_sdk.cpp](../src/aid-ros-driver/src/zlac_diff_drive_controller/src/zlac8015d_sdk.cpp#L257-L288)**：
   - `set_position_auto_feedback(50)` 配置 `0x1A02:01 = 0x60640120`（左轮 int32）+ `0x1A02:02 = 0x60640220`（右轮 int32），`0x1802:02 = 0xFF`、`0x1802:05 = 100`（50ms）；
   - `can_frame_callback` 新增分支 `else if (msg->id == (0x380 + node_id_))`：用 `int32_t delta = curr - prev`（自动处理 32 位回绕）累加到 `left_wheel_position_` / `right_wheel_position_`（弧度：`delta * 2π / encoder_cpr_`），并将 `has_encoder_position_ = true`；
   - 仅当 `!has_encoder_position_` 时回退到原有的速度积分更新 `left_wheel_position_`。
3. **[differential_drive_node.cpp](../src/aid-ros-driver/src/zlac_diff_drive_controller/src/differential_drive_node.cpp#L762-L810)**：
   - `publishOdometry()` 维护 `prev_left_pos_`、`prev_right_pos_`；当使用编码器差分模式时，计算 $\Delta s_L = r_L \Delta \phi_L$、$\Delta s_R = r_R \Delta \phi_R$、$\Delta s = \frac{\Delta s_L + \Delta s_R}{2}$、$\Delta\theta_{\text{wheel}} = \frac{\Delta s_R - \Delta s_L}{L}$，再用 RK2 写入 `(x_, y_)`，与速度积分模式通过参数 `use_encoder_delta_odom: true/false` 一键切换。

---

## 5. 验证与验收流程（先仿真 A/B 对比 → 再实机分阶段验收）

### 5.1 为什么分“仿真验证”与“单测 + 实机验证”两层？

| 验证环节 | 可在 `s01_sim` 仿真验证 | 必须靠单测 + 146 实机验证 |
| :--- | :--- | :--- |
| **Phase 1（`PurePursuitShim` + `SimpleGoalChecker` + `velocity_smoother`）** | ✅ 完整验证：内圆逼近、迟滞防抖、角制动包络、滑转过冲、贴墙碰撞 | 补充验证：ARM64 上 `controller_frequency` 提频后的 MPPI 耗时 |
| **Phase 2（`differential_drive_node` 四舍五入 / 死区 / RK2）** | ⚠️ 仅可用可选量化代理节点模拟 `1 RPM` 步进，无法模拟真实静摩擦 | ✅ 必须实机验证：`1 RPM` 在瓷砖/地毯能否克服静摩擦、无抽搐 |
| **Phase 3（ZLAC8015D `0x6064` 编码器差分里程计）** | ❌ 仿真不走真实 CAN / ZLAC8015D 驱动 | ✅ 必须先在 146 探测真实 CPR（4096/16384）及左右轮符号 |

---

### 5.2 第一步：单元测试（先于仿真与上机）
1. **`aid_pure_pursuit_shim_controller`**（扩展 [command_policy_test.cpp](../src/aid_pure_pursuit_shim_controller/test/command_policy_test.cpp) 或新增 `pure_pursuit_arrival_test.cpp`）：
   - 验证 `dist = 0.08m`（`xy_tol=0.07` 外）继续推进，到 `dist <= 0.03m` 才置 `in_final_rotation_ = true`；
   - 验证迟滞：`dist = 0.05m` 保持旋转，`dist = 0.10m > 0.07 + 0.02` 退出旋转恢复纯跟踪；
   - 验证角制动包络：`diff_yaw` 从 `1.57 rad -> 0.20 rad -> 0.07 rad` 过程中，`w` 平滑收敛到 `<= 0.25 rad/s` 且维持 `>= 0.05 rad/s`。
2. **`zlac_diff_drive_controller`**（新增 `test_wheel_kinematics.cpp`，挂到 `CMakeLists.txt`）：
   - 验证 `quantizeWheelRpm(0.6, 300) == 1`、`quantizeWheelRpm(-0.6, 300) == -1`、`quantizeWheelRpm(0.1, 300) == 0`；
   - 验证左右微差轮径低速直行时不产生异常截断跳变；
   - 验证 RK2 里程计在 `dt = 2.0s` 异常跳变时零瞬跳。

---

### 5.3 第二步：`s01_sim` 仿真基线 vs 改动版 A/B 对比（Phase 1 必经门禁）

> [!IMPORTANT]
> **核对发现的关键坑**：当前 [nav_sim.launch.py](../src/s01_sim/launch/nav_sim.launch.py#L40) 默认加载的 [nav2_sim.yaml](../src/s01_sim/config/nav2_sim.yaml#L136-L137) 使用的是 `dwb_core::DWBLocalPlanner`（且 `src/s01_sim/` 根目录有 `COLCON_IGNORE`）。直接跑默认 `nav2_sim.yaml` **测不到 `PurePursuitShimController` + `MPPIController`**！

#### 1) 构造与实机控制器 1:1 对齐的仿真参数文件（不动原 `nav2_sim.yaml`）
新建两份只用于 A/B 压测的参数文件（或在 `nav_sim.launch.py` 支持传入 `params_file` 参数）：
- **`nav2_sim_pp_baseline.yaml`（A 组 · 现状基线）**：沿用 `nav2_sim.yaml` 的地图/代价地图传感器话题（`/scan`、`/camera/depth_down/points`、`/camera/depth_up/points`、`use_sim_time: true`），把 `controller_server` 与 `velocity_smoother` 替换为当前实机参数（`PurePursuitShimController` + `MPPIController`、`xy_goal_tolerance: 0.12`、`yaw_goal_tolerance: 0.18`、`stateful: false`、`feedback: "OPEN_LOOP"`、`estop_enabled: false`）。
- **`nav2_sim_pp_v2.yaml`（B 组 · Phase 1 改动版）**：在 A 组基础上仅切入 2.2 节的新参数（`xy_goal_tolerance: 0.07`、`yaw_goal_tolerance: 0.07`、`pp_xy_stop_margin: 0.03`、`pp_angular_deceleration: 0.6`、`pp_min_rotate_angular_vel: 0.05`、`feedback: "CLOSED_LOOP"`、`max_decel[2]: -1.5`、`deadband_velocity: [0.005, 0.0, 0.030]`）。
- **可选加压项（模拟 ZLAC `1 RPM` 量化）**：在 `cmd_vel_arbitrator` 之后串联一个临时 30 行仿真量化节点，把 `/cmd_vel` 按实机轮径 `0.064m`/轴距 `0.363m` 量化到整数 RPM 再喂给 Gazebo，提前检验 `0.05 rad/s` 地板在离散轮速下是否会左右抽搐。

#### 2) 仿真 A/B 压测矩阵与自动采集脚本（`bench_arrival_accuracy.py`）
在 `showroom.yaml` 地图中固定 **16 个目标点位**，覆盖 4 类典型工况：
- **组 1（直行逼近，4 点）**：验证是否消除“系统性靠前 `5~10cm`”；
- **组 2（大角度顺时针 `90°/180°` 收尾，4 点）**：验证顺时针提前停靠（偏左）与高速滑转过冲；
- **组 3（大角度逆时针 `90°/180°` 收尾，4 点）**：验证逆时针偏右对称性；
- **组 4（近墙/窄通道点，4 点）**：验证更靠近圆心停靠后，不误触发 `projected collision` 或 `SimpleProgressChecker` 超时。

每个点位自动采集 **6 项核心指标**，输出 `baseline.json` vs `v2.json` 对比表：
1. `along_track_err_cm`：沿来路方向的带符号靠前/过冲距离（验证“靠前”是否从 `-5~-10cm` 收敛到 `±2cm`）；
2. `xy_err_at_reached_cm` & `xy_err_after_2s_cm`：报 `SUCCEEDED` 瞬间 vs 停稳 2 秒后的真值 XY 误差；
3. `yaw_err_at_reached_deg` & `yaw_err_after_2s_deg`：报到达瞬间 vs 停稳 2 秒后的真值 Yaw 误差；
4. `coast_yaw_deg` = `|yaw_after_2s - yaw_at_reached|`：直接量化 `velocity_smoother` 惯性滑转角；
5. `rot_sign_flips`：末段旋转中 `w` 符号反转次数（检验是否抽搐震荡，`<= 1` 为合格）；
6. `nav_time_s` & `result`：是否以耗时暴涨或失败率上升为代价。

#### 3) 仿真放行门禁（全部满足才允许上 146 实机）
- **到达率**：B 组 `16/16 (100%)` 到达，0 次 `SimpleProgressChecker` 超时、0 次新增 `projected collision` 失败；
- **XY 精度**：`xy_err_after_2s` 中位数 `≤ 3.0 cm`、最大值 `≤ 5.0 cm`（相比 A 组下降 `≥ 50%`）；
- **Yaw 精度与滑转**：`yaw_err_after_2s` 中位数 `≤ 2.5°`、最大值 `≤ 4.0°`，`coast_yaw_deg` 最大值 `≤ 1.5°`；
- **平稳性**：末段无抽搐（`rot_sign_flips <= 1`），单点平均耗时增幅 `≤ 1.5 s`。

---

### 5.4 第三步：146 实机分阶段编译与回归验收（仿真过关后执行）

1. **增量编译**（仅编译改动包）：
   ```bash
   colcon build --merge-install --packages-select aid_pure_pursuit_shim_controller aid_navigation2 zlac_diff_drive_controller
   ```
2. **Phase 2 驱动底噪实测（先原地慢动 2 分钟）**：
   - 手动下发 `linear.x = 0.007 m/s` 和 `angular.z = ±0.038 rad/s`，确认 146 实车在当前地面（瓷砖/地垫）上 `1 RPM` 能否稳定起步、不啸叫不卡死；若静摩擦偏大，微调 `min_executable_angular_z` 至 `0.05 rad/s`（约 `1.35 -> 1 RPM` 或 `2 RPM` 档）。
3. **10 点定点到点精度压测（实机）**：
   - 使用与仿真相同的采集逻辑，对比 Nav2 报 `SUCCEEDED` 瞬间与停稳 2 秒后 `/base_link_pose`：
     - **验收红线 1（靠前误差）**：到达中心 XY 误差中位数 `≤ 3.5 cm`，最大值 `≤ 6.0 cm`；
     - **验收红线 2（偏航与滑转）**：停稳 2 秒后的最终 `|yaw_err|` 中位数 `≤ 3.0°`，最大值 `≤ 4.5°`，惯性滑转角 `≤ 1.5°`；
     - **验收红线 3（CPU 负载）**：核查 `controller_server` 日志，确认无高频 `Control loop missed its desired rate`；
     - **验收红线 4（回充无回归）**：在 53 号图抽测 3 轮近/中/远场固定桩回充，确保 `nav2_params.yaml` 与 `PurePursuitShim` 改动对预备点对接零副作用。

### 5.5 回滚策略
- Phase 1/2 全部新增参数均配有向后兼容默认值；若实机发现任何震荡，可直接通过 `ros2 param set /controller_server` 热调 `general_goal_checker.yaw_goal_tolerance` / `xy_goal_tolerance`，或用 `git checkout` 还原这 3 个包重编即秒回滚。

---

## 6. 配套隐患备忘（本计划外，按需决定是否合批）

本次只聚焦**驱动轮与末段到点误差**；先前日志排查中另外两处**独立根因**未混入本计划，如需同批修复可单独加阶段：
- **706 卫生间 `/odom` 永久断流**：`differential_drive_node.cpp` TPDO1 断流看门狗 + `zlac8015d_sdk.cpp` `send_sdo` 去掉回调内 `spin_some`。
- **拍床号点头下垂 `-15°`**：`dm_motor/src/motor_control_node.cpp` L551-576 到位 `21ms` 立刻 `disable_all()` 改为驻留保力矩。
