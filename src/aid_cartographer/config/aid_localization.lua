include "map_builder.lua"
include "trajectory_builder.lua"

options = {
  map_builder = MAP_BUILDER,
  trajectory_builder = TRAJECTORY_BUILDER,
  map_frame = "map",  -- Cartographer使用carto_map坐标系
  tracking_frame = "base_footprint",  -- 当前不使用IMU，跟踪基座坐标系
  published_frame = "odom",  -- 发布carto_map->odom变换
  odom_frame = "odom",
  provide_odom_frame = false,
  publish_frame_projected_to_2d = true,
  use_odometry = true,
  use_nav_sat = false,
  use_landmarks = false,
  num_laser_scans = 1,
  num_multi_echo_laser_scans = 0,
  num_subdivisions_per_laser_scan = 1,
  num_point_clouds = 0,
  lookup_transform_timeout_sec = 0.5,
  submap_publish_period_sec = 1.0,      -- 定位模式增大到1s
  pose_publish_period_sec = 30e-3,      -- 降到约33Hz，继续压低TF发布开销
  trajectory_publish_period_sec = 100e-3, -- 降低轨迹发布频率10Hz
  rangefinder_sampling_ratio = 1.0,     -- 10Hz本身不高，全部使用
  odometry_sampling_ratio = 1.0,        -- 高精度odom全部使用
  fixed_frame_pose_sampling_ratio = 1.,
  imu_sampling_ratio = 1.,              -- 高精度IMU全部使用
  landmarks_sampling_ratio = 1.,
}

MAP_BUILDER.use_trajectory_builder_2d = true
MAP_BUILDER.num_background_threads = 2  -- 停用双深度相机后释放了CPU，提升到2线程加快局部约束纠偏

-- 定位模式轨迹构建器配置（强化前端抓墙 + 后台小步高频纠偏）
TRAJECTORY_BUILDER_2D.submaps.num_range_data = 60  -- 进一步缩短子图，继续降低局部匹配与子图维护开销
TRAJECTORY_BUILDER_2D.min_range = 0.3
TRAJECTORY_BUILDER_2D.max_range = 12.0  -- 匹配雷达实际最大距离
TRAJECTORY_BUILDER_2D.missing_data_ray_length = 3.0  -- 增大以平滑1度抖动
TRAJECTORY_BUILDER_2D.use_imu_data = false  -- 仍以融合IMU的odom为主，避免引入未校准IMU误差
TRAJECTORY_BUILDER_2D.use_online_correlative_scan_matching = true  -- 开启小窗口前端激光相关匹配，直接抵消轮速打滑与窄廊偏移

-- 实时相关扫描匹配器参数（小窗口高效搜索，防止打滑滚雪球）
TRAJECTORY_BUILDER_2D.real_time_correlative_scan_matcher.linear_search_window = 0.12
TRAJECTORY_BUILDER_2D.real_time_correlative_scan_matcher.angular_search_window = math.rad(5.)
TRAJECTORY_BUILDER_2D.real_time_correlative_scan_matcher.translation_delta_cost_weight = 10.0  -- 不让里程计先验压制激光抓墙
TRAJECTORY_BUILDER_2D.real_time_correlative_scan_matcher.rotation_delta_cost_weight = 10.0

-- Ceres扫描匹配器参数（强化激光贴墙权重，抑制位置漂移）
TRAJECTORY_BUILDER_2D.ceres_scan_matcher.occupied_space_weight = 12.0  -- 增强墙面吸附力（原3.0过弱易漂）
TRAJECTORY_BUILDER_2D.ceres_scan_matcher.translation_weight = 6.0  -- 给激光匹配留出充分修正空间
TRAJECTORY_BUILDER_2D.ceres_scan_matcher.rotation_weight = 5.0
TRAJECTORY_BUILDER_2D.ceres_scan_matcher.ceres_solver_options.max_num_iterations = 16  -- 提高收敛精度

-- 运动滤波配置（避免静止刷帧，运动期精细插帧）
TRAJECTORY_BUILDER_2D.motion_filter.max_time_seconds = 3600.0
TRAJECTORY_BUILDER_2D.motion_filter.max_distance_meters = 0.15
TRAJECTORY_BUILDER_2D.motion_filter.max_angle_radians = math.rad(1.5)

-- 姿态图优化配置（小步高频局部纠偏 + 高门槛全局兜底重定位）
POSE_GRAPH.optimization_problem.huber_scale = 5e1
POSE_GRAPH.optimize_every_n_nodes = 16  -- 每走~2.4m纠偏一次（原50节点≈9m过慢）
POSE_GRAPH.constraint_builder.min_score = 0.65  -- 平衡局部拉回能力与防误匹配
POSE_GRAPH.constraint_builder.global_localization_min_score = 0.72  -- 拒绝长走廊60%假高分，同时保留真重定位能力
POSE_GRAPH.constraint_builder.sampling_ratio = 0.25  -- 提高局部约束密度，及时把偏差拉回墙面
POSE_GRAPH.constraint_builder.max_constraint_distance = 5.0  -- 仅在局部邻域纠偏，防跨走廊误抓
POSE_GRAPH.global_sampling_ratio = 0.003  -- 恢复低频高门槛(0.72)全局重定位兜底，兼顾走动过转角自动吸回与在桩静止零刷帧
POSE_GRAPH.global_constraint_search_after_n_seconds = 15.

-- 优化问题参数（下调odom死拽权重，让真墙面约束能轻松把偏移拉正）
POSE_GRAPH.optimization_problem.odometry_translation_weight = 5e2
POSE_GRAPH.optimization_problem.odometry_rotation_weight = 5e2
POSE_GRAPH.optimization_problem.local_slam_pose_translation_weight = 1e3
POSE_GRAPH.optimization_problem.local_slam_pose_rotation_weight = 1e3

TRAJECTORY_BUILDER.pure_localization_trimmer = { 
  max_submaps_to_keep = 12,
   }  




return options