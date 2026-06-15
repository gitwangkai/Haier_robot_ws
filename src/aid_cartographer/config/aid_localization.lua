include "map_builder.lua"
include "trajectory_builder.lua"

options = {
  map_builder = MAP_BUILDER,
  trajectory_builder = TRAJECTORY_BUILDER,
  map_frame = "map",  -- Cartographer使用carto_map坐标系
  tracking_frame = "base_footprint",  -- 改为IMU坐标系以启用IMU数据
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
  pose_publish_period_sec = 20e-3,      -- 提高map->odom发布频率到50Hz，减小Nav2查TF时的外推窗口
  trajectory_publish_period_sec = 100e-3, -- 降低轨迹发布频率10Hz
  rangefinder_sampling_ratio = 1.0,     -- 10Hz本身不高，全部使用
  odometry_sampling_ratio = 1.0,        -- 高精度odom全部使用
  fixed_frame_pose_sampling_ratio = 1.,
  imu_sampling_ratio = 1.,              -- 高精度IMU全部使用
  landmarks_sampling_ratio = 1.,
}

MAP_BUILDER.use_trajectory_builder_2d = true
MAP_BUILDER.num_background_threads = 1  -- ARM架构CPU，保持低线程数

-- 定位模式轨迹构建器配置（优先降CPU）
TRAJECTORY_BUILDER_2D.submaps.num_range_data = 20  -- 大幅降低减少计算量
TRAJECTORY_BUILDER_2D.min_range = 0.3
TRAJECTORY_BUILDER_2D.max_range = 12.0  -- 匹配雷达实际最大距离
TRAJECTORY_BUILDER_2D.missing_data_ray_length = 3.0  -- 增大以平滑1度抖动
TRAJECTORY_BUILDER_2D.use_imu_data = false  -- 启用高精度IMU提升定位质量
TRAJECTORY_BUILDER_2D.use_online_correlative_scan_matching = false  -- 关闭节省CPU

-- 实时相关扫描匹配器参数（考虑1度抖动）
TRAJECTORY_BUILDER_2D.real_time_correlative_scan_matcher.linear_search_window = 0.1  -- 高精度odom，缩小搜索窗口
TRAJECTORY_BUILDER_2D.real_time_correlative_scan_matcher.angular_search_window = math.rad(3.)  -- 针对1度抖动设置
TRAJECTORY_BUILDER_2D.real_time_correlative_scan_matcher.translation_delta_cost_weight = 40.0  -- 信任高精度odom
TRAJECTORY_BUILDER_2D.real_time_correlative_scan_matcher.rotation_delta_cost_weight = 20.0

-- Ceres扫描匹配器参数（利用高精度odom/IMU）
TRAJECTORY_BUILDER_2D.ceres_scan_matcher.occupied_space_weight = 3.0  -- 降低权重应对抖动
TRAJECTORY_BUILDER_2D.ceres_scan_matcher.translation_weight = 15.0  -- 提高，信任高精度odom
TRAJECTORY_BUILDER_2D.ceres_scan_matcher.rotation_weight = 25.0  -- 提高，信任高精度IMU
TRAJECTORY_BUILDER_2D.ceres_scan_matcher.ceres_solver_options.max_num_iterations = 5  -- 定位模式降至5次

-- 运动滤波配置（定位模式大幅增大阈值）
TRAJECTORY_BUILDER_2D.motion_filter.max_time_seconds = 0.5  -- 增大到0.5s，大幅减少处理频率
TRAJECTORY_BUILDER_2D.motion_filter.max_distance_meters = 0.2  -- 增到0.2m
TRAJECTORY_BUILDER_2D.motion_filter.max_angle_radians = math.rad(5.0)  -- 纯旋转时进一步减少scan matching频率

-- 姿态图优化配置（定位模式降CPU优先）
POSE_GRAPH.optimization_problem.huber_scale = 5e1  -- 降低以减少异常值影响（抖动）
POSE_GRAPH.optimize_every_n_nodes = 50  -- 大幅增加，减少优化频率
POSE_GRAPH.constraint_builder.min_score = 0.65  -- 适当降低以应对抖动
POSE_GRAPH.constraint_builder.global_localization_min_score = 0.78  -- 提高全局重定位通过阈值，降低相似环境误匹配
POSE_GRAPH.constraint_builder.sampling_ratio = 0.1  -- 大幅降低到10%，减少约束计算
POSE_GRAPH.constraint_builder.max_constraint_distance = 12.0  -- 匹配雷达范围
POSE_GRAPH.global_sampling_ratio = 0.001  -- 降低全局重定位采样概率，减少误触发机会
POSE_GRAPH.global_constraint_search_after_n_seconds = 20.  -- 拉长全局约束搜索间隔，避免频繁错误重定位

-- 优化问题参数（充分信任高精度传感器）
POSE_GRAPH.optimization_problem.odometry_translation_weight = 1e4  -- 大幅提高，高精度odom
POSE_GRAPH.optimization_problem.odometry_rotation_weight = 1e4  -- 大幅提高，高精度IMU
POSE_GRAPH.optimization_problem.local_slam_pose_translation_weight = 5e1  -- 降低，减少雷达抖动影响
POSE_GRAPH.optimization_problem.local_slam_pose_rotation_weight = 5e1  -- 降低，减少雷达抖动影响

TRAJECTORY_BUILDER.pure_localization_trimmer = { 
    max_submaps_to_keep = 10,
   }  




return options