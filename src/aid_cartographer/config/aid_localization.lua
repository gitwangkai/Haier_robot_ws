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
MAP_BUILDER.num_background_threads = 1  -- ARM架构CPU，保持低线程数

-- 定位模式轨迹构建器配置（优先把CPU压下来，同时保留基本纠偏能力）
TRAJECTORY_BUILDER_2D.submaps.num_range_data = 60  -- 进一步缩短子图，继续降低局部匹配与子图维护开销
TRAJECTORY_BUILDER_2D.min_range = 0.3
TRAJECTORY_BUILDER_2D.max_range = 12.0  -- 匹配雷达实际最大距离
TRAJECTORY_BUILDER_2D.missing_data_ray_length = 3.0  -- 增大以平滑1度抖动
TRAJECTORY_BUILDER_2D.use_imu_data = false  -- 仍以odom为主，避免引入未校准IMU误差
TRAJECTORY_BUILDER_2D.use_online_correlative_scan_matching = false  -- 关闭最吃CPU的离散搜索，主要依赖odom+ceres微调

-- 实时相关扫描匹配器参数（考虑1度抖动）
TRAJECTORY_BUILDER_2D.real_time_correlative_scan_matcher.linear_search_window = 0.1  -- 高精度odom，缩小搜索窗口
TRAJECTORY_BUILDER_2D.real_time_correlative_scan_matcher.angular_search_window = math.rad(3.)  -- 针对1度抖动设置
TRAJECTORY_BUILDER_2D.real_time_correlative_scan_matcher.translation_delta_cost_weight = 40.0  -- 信任高精度odom
TRAJECTORY_BUILDER_2D.real_time_correlative_scan_matcher.rotation_delta_cost_weight = 20.0

-- Ceres扫描匹配器参数（利用高精度odom/IMU）
TRAJECTORY_BUILDER_2D.ceres_scan_matcher.occupied_space_weight = 3.0  -- 降低权重应对抖动
TRAJECTORY_BUILDER_2D.ceres_scan_matcher.translation_weight = 8.0  -- 不让里程计先验压制地图纠偏
TRAJECTORY_BUILDER_2D.ceres_scan_matcher.rotation_weight = 6.0  -- 保留航向先验，但给激光匹配留出修正空间
TRAJECTORY_BUILDER_2D.ceres_scan_matcher.ceres_solver_options.max_num_iterations = 8  -- 再降一档每帧优化迭代次数

-- 运动滤波配置（适当少处理一些激光帧，换CPU余量）
TRAJECTORY_BUILDER_2D.motion_filter.max_time_seconds = 0.5
TRAJECTORY_BUILDER_2D.motion_filter.max_distance_meters = 0.18
TRAJECTORY_BUILDER_2D.motion_filter.max_angle_radians = math.rad(1.5)  -- 允许1.5度抖动，减少走廊中连续帧的重复处理

-- 姿态图优化配置（保留重定位能力，但降低后台约束构建频率）
POSE_GRAPH.optimization_problem.huber_scale = 5e1  -- 降低以减少异常值影响（抖动）
POSE_GRAPH.optimize_every_n_nodes = 50  -- 进一步降低姿态图优化频率
POSE_GRAPH.constraint_builder.min_score = 0.60  -- 适度放宽局部约束门槛，允许误差累计后重新拉回
POSE_GRAPH.constraint_builder.global_localization_min_score = 0.6  -- 降低全局重定位门槛，提高自动纠偏触发率
POSE_GRAPH.constraint_builder.sampling_ratio = 0.05  -- 继续降低候选约束采样，减少后台匹配开销
POSE_GRAPH.constraint_builder.max_constraint_distance = 12.0  -- 匹配雷达范围
POSE_GRAPH.global_sampling_ratio = 0.01  -- 进一步降低全局约束搜索采样
POSE_GRAPH.global_constraint_search_after_n_seconds = 30.  -- 再拉长全局搜索周期

-- 优化问题参数（保留odom先验，但避免它压制地图约束）
POSE_GRAPH.optimization_problem.odometry_translation_weight = 2e3
POSE_GRAPH.optimization_problem.odometry_rotation_weight = 2e3
POSE_GRAPH.optimization_problem.local_slam_pose_translation_weight = 1e3
POSE_GRAPH.optimization_problem.local_slam_pose_rotation_weight = 1e3

TRAJECTORY_BUILDER.pure_localization_trimmer = { 
  max_submaps_to_keep = 12,
   }  



















return options