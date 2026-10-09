# Haier v1.0.52-compatible locally reimplemented controller candidate

This is a maintainable replacement implementation derived from the local v1.0.46 reconstruction and the v1.0.52 configuration contract. It is **not recovered vendor v1.0.52 source**, not binary-equivalent, and has not been deployed or hardware accepted.

## Behavior and interfaces

Retains the package name and plugin class `aid_pure_pursuit_shim_controller::PurePursuitShimController`, Nav2 Humble Controller interface and existing `FollowPath.pp_*` settings. The internal primary plugin defaults to MPPI; MPPI remains the upstream ROS package, not copied into this package.

- Long range: delegate to MPPI. Near goal: pure pursuit, curvature `2*y/L²`, lookahead selected after the nearest path point, goal-heading rotation inside goal-checker XY tolerance.
- Switching: enter at `goal_distance_threshold`, exit only beyond that distance plus `goal_distance_hysteresis` (default 0.10m). Replanning to the same position preserves policy hysteresis. A new goal resets policy.
- E-stop: `estop_enabled=true`, `estop_topic=e_stop`, `estop_transient_local=true` by default; reliable depth-1 subscription to Int32. Unknown startup state blocks output; 0 releases and nonzero stops. This is an event latch; **no periodic message expiry**. Callback atomically latches state without waiting for controller locks. On a changed event, the next compute cycle resets velocity seeds. The output checks the latch again after collision prediction.
- Every branch, including MPPI and error fallback, passes through forward/reverse `vx_max`/`vx_min`, angular caps and acceleration policy. `setSpeedLimit` reduces caps and handles Nav2's zero/no-limit sentinel. These are **command caps**, not a physical speed guarantee or a hardware brake.
- Commands are checked in the costmap global frame with expanded footprint; unknown/outside/invalid costs stop output. Prediction includes the initial pose and limits translation/rotation sample spacing. TF errors propagated from the final safety check prevent command production.
- Existing `pp_collision_margin` is retained (default 0.05m). Candidate does not change production Nav2 parameters or reduce sensor update rates.

## Parameters and lifecycle

All existing reconstructed `pp_*` parameters are read on configure. New parameter: `goal_distance_hysteresis` >= 0. Positive/finite range validation is performed at configure. There is **no hot parameter callback**; `ros2 param set` is not an assurance of adoption. Relaunch with the chosen `params_file`, inspect actual runtime limits, then test. Do not overwrite an installed YAML and claim lifecycle transitions reload it.

Activate/deactivate reset command seeds; cleanup drops the subscription and forgets the emergency state. E-stop is separate from Nav2 goal cancellation; exploration ownership still belongs to the RRT assigner.

## Local verification

```sh
clang++ -std=c++17 -Wall -Wextra -Werror -I include test/command_policy_test.cpp -o /tmp/shim_policy_test
/tmp/shim_policy_test
```

These standalone tests cover policy behavior only. They do not mock ROS or establish plugin loading, TF, footprint collision, MPPI adoption or real motion.

On a ROS 2 Humble Linux/ARM64 build host, in an isolated candidate overlay with the vendor Haier underlay:

```sh
source /opt/ros/humble/setup.bash
source /home/aidlux/Haier_robot_ws/install/setup.bash
# Run from an isolated workspace containing this package, not production install.
colcon build --packages-select aid_pure_pursuit_shim_controller --allow-overriding aid_pure_pursuit_shim_controller
colcon test --packages-select aid_pure_pursuit_shim_controller
colcon test-result --verbose
```

A plugin with the same class name overrides the vendor package when sourced later. Verify package prefix, loaded shared-library path and underlay dependencies before any launch. ROS plugin compilation remains pending: this Mac has no `/opt/ros` and the Docker daemon is unavailable. No production service restart or motion test was performed.

## Remaining acceptance

Real lifecycle/plugin tests; transient-local publisher matching and boot state; TF failures; collision/unknown/out-of-bounds maps; fresh vs stale costmap inputs; replan/goal yaw changes; cancel/stop; MPPI fallback and both speed directions. Existing hardware emergency stop and driver watchdog remain necessary. This package does not reconstruct zlac motor PID or tcp_pose_publisher.
