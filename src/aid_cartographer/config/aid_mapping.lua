include "map_builder.lua"
include "trajectory_builder.lua"

options = {
  map_builder = MAP_BUILDER,
  trajectory_builder = TRAJECTORY_BUILDER,
  map_frame = "carto_map",  -- Cartographer使用carto_map坐标系
  tracking_frame = "imu_body_link",  -- 改为IMU坐标系以启用IMU数据
  published_frame = "odom",  -- 发布carto_map->odom变换
  odom_frame = "odom",
  provide_odom_frame = false,
  publish_frame_projected_to_2d = true,  -- 投影到2D平面，消除高度偏移
  use_odometry = true,
  use_nav_sat = false,
  use_landmarks = false,
  num_laser_scans = 1,
  num_multi_echo_laser_scans = 0,
  num_subdivisions_per_laser_scan = 1,  
  num_point_clouds = 0,
  lookup_transform_timeout_sec = 0.5,
  submap_publish_period_sec = 0.5,      -- 降低发布频率节省CPU
  pose_publish_period_sec = 5e-3,
  trajectory_publish_period_sec = 50e-3, -- 降低轨迹发布频率
  rangefinder_sampling_ratio = 1.0,     -- 10Hz本身不高，全部使用
  odometry_sampling_ratio = 1.0,        -- 高精度odom全部使用
  fixed_frame_pose_sampling_ratio = 1.,
  imu_sampling_ratio = 1.,              -- 高精度IMU全部使用
  landmarks_sampling_ratio = 1.,
}

MAP_BUILDER.use_trajectory_builder_2d = true
MAP_BUILDER.num_background_threads = 2  -- ARM架构CPU，降低线程数避免过载

-- 2D轨迹构建器配置
TRAJECTORY_BUILDER_2D.submaps.num_range_data = 50  -- 降低以减少计算量，10Hz足够
TRAJECTORY_BUILDER_2D.min_range = 0.3
TRAJECTORY_BUILDER_2D.max_range = 12.0  -- 匹配雷达实际最大距离
TRAJECTORY_BUILDER_2D.missing_data_ray_length = 3.0  -- 增大以平滑1度抖动
TRAJECTORY_BUILDER_2D.use_imu_data = true  -- 启用高精度IMU提升建图质量
TRAJECTORY_BUILDER_2D.use_online_correlative_scan_matching = false  -- 关闭节省CPU

-- 自适应体素滤波器配置，400点/帧不算高密度
TRAJECTORY_BUILDER_2D.adaptive_voxel_filter.max_length = 0.4  -- 稍小以保留更多细节
TRAJECTORY_BUILDER_2D.adaptive_voxel_filter.min_num_points = 80  -- 降低要求适应400点/帧
TRAJECTORY_BUILDER_2D.adaptive_voxel_filter.max_range = 12.0

-- 实时相关扫描匹配器参数（考虑1度抖动）
TRAJECTORY_BUILDER_2D.real_time_correlative_scan_matcher.linear_search_window = 0.1  -- 高精度odom，缩小搜索窗口
TRAJECTORY_BUILDER_2D.real_time_correlative_scan_matcher.angular_search_window = math.rad(3.)  -- 针对1度抖动设置
TRAJECTORY_BUILDER_2D.real_time_correlative_scan_matcher.translation_delta_cost_weight = 10.0  -- 信任高精度odom
TRAJECTORY_BUILDER_2D.real_time_correlative_scan_matcher.rotation_delta_cost_weight = 1.0

-- Ceres扫描匹配器参数（利用高精度odom/IMU）
TRAJECTORY_BUILDER_2D.ceres_scan_matcher.occupied_space_weight = 3.0  -- 降低权重应对抖动
TRAJECTORY_BUILDER_2D.ceres_scan_matcher.translation_weight = 15.0  -- 提高，信任高精度odom
TRAJECTORY_BUILDER_2D.ceres_scan_matcher.rotation_weight = 25.0  -- 提高，信任高精度IMU
TRAJECTORY_BUILDER_2D.ceres_scan_matcher.ceres_solver_options.max_num_iterations = 10  -- 降低迭代次数节省CPU

-- 运动滤波配置，平衡精度与计算量
TRAJECTORY_BUILDER_2D.motion_filter.max_time_seconds = 0.2  -- 10Hz对应0.1s，设0.2s合理
TRAJECTORY_BUILDER_2D.motion_filter.max_distance_meters = 0.05  -- 保留更多细节
TRAJECTORY_BUILDER_2D.motion_filter.max_angle_radians = math.rad(1.0)  -- 略大于抖动幅度

-- 子图配置
TRAJECTORY_BUILDER_2D.submaps.grid_options_2d.grid_type = "PROBABILITY_GRID"
TRAJECTORY_BUILDER_2D.submaps.grid_options_2d.resolution = 0.05

-- 姿态图优化配置（ARM CPU优化）
POSE_GRAPH.optimization_problem.huber_scale = 5e1  -- 降低以减少异常值影响（抖动）
POSE_GRAPH.optimize_every_n_nodes = 30  -- 进一步增加优化间隔节省CPU
POSE_GRAPH.constraint_builder.min_score = 0.65  -- 适当降低以应对抖动
POSE_GRAPH.constraint_builder.global_localization_min_score = 0.70

-- 约束构建器参数
POSE_GRAPH.constraint_builder.sampling_ratio = 0.2  -- 降低以减少CPU负载
POSE_GRAPH.constraint_builder.max_constraint_distance = 12.0  -- 匹配雷达范围
POSE_GRAPH.constraint_builder.min_score = 0.65  -- 与上面保持一致

-- 优化问题参数（充分信任高精度传感器）
POSE_GRAPH.optimization_problem.odometry_translation_weight = 1e4  -- 大幅提高，高精度odom
POSE_GRAPH.optimization_problem.odometry_rotation_weight = 1e4  -- 大幅提高，高精度IMU
POSE_GRAPH.optimization_problem.local_slam_pose_translation_weight = 5e1  -- 降低，减少雷达抖动影响
POSE_GRAPH.optimization_problem.local_slam_pose_rotation_weight = 5e1  -- 降低，减少雷达抖动影响

return options