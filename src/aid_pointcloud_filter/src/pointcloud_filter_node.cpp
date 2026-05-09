#include "pointcloud_filter/pointcloud_filter.hpp"

namespace {

constexpr float kSegmentMinZ = -0.1f;
constexpr float kSegmentMaxZ = 0.1f;

}  // namespace

/**
 * @brief 加载PCD文件
 *
 * 从指定的PCD文件中加载点云数据，并保存到给定的点云指针中。
 *
 * @param cloud_ptr_ 点云指针，用于存储加载的点云数据
 * @param pcd_file_name PCD文件名称
 *
 * @return 如果成功加载文件，则返回true；否则返回false
 */
bool LoadPCDFile(CloudT::Ptr cloud_ptr_, std::string pcd_file_name) {
  if (pcl::io::loadPCDFile<PointT>(pcd_file_name, *cloud_ptr_) == -1) {
    PCL_ERROR("Couldn't read file %s \n", pcd_file_name.c_str());
    return false;
  }

  PCL_INFO("Load File %s  success\n", pcd_file_name.c_str());
  return true;
}

void PointCloudFilter::removeGroundByCurvature(
    const CloudT::Ptr& input_cloud,
    CloudT::Ptr& ground_cloud,
    CloudT::Ptr& non_ground_cloud,
    float curvature_threshold)  // 曲率阈值（需调整）
{
  if (!input_cloud || input_cloud->empty()) {
    if (ground_cloud) {
      ground_cloud->clear();
    }
    if (non_ground_cloud) {
      non_ground_cloud->clear();
    }
    return;
  }

  int k_search = curvature_k_search_ > 0 ? curvature_k_search_ : 30;
  if (static_cast<size_t>(k_search) > input_cloud->size()) {
    k_search = static_cast<int>(input_cloud->size());
  }
  if (k_search < 3) {
    k_search = 3;
  }

  if (use_opencl_point_filters_) {
    if (!opencl_processor_) {
      opencl_processor_ = std::make_unique<OpenClPointCloudProcessor>(logger_);
    }
    if (opencl_processor_->RemoveGroundByCurvature(
            *input_cloud, k_search, curvature_threshold, ground_cloud,
            non_ground_cloud)) {
      return;
    }
  }

    // 1. 法线估计（同时计算曲率）
    pcl::NormalEstimation<PointT, NormalT> ne;
    pcl::search::KdTree<PointT>::Ptr tree(new pcl::search::KdTree<PointT>());
    ne.setInputCloud(input_cloud);
    ne.setSearchMethod(tree);

    // 使用最近邻点计算法线和曲率（曲率更稳定，计算更慢）
    // KSearch 不能大于点数，否则法线估计可能失败
    ne.setKSearch(k_search);

    NormalCloudT::Ptr normals(new NormalCloudT);
    ne.compute(*normals);  // 计算法线和曲率（曲率存储在normal点的curvature字段）

    if (!normals || normals->empty() || normals->size() != input_cloud->size()) {
      // 法线估计失败时，不做地面剔除，避免输出空点云
      if (ground_cloud) {
        ground_cloud->clear();
      }
      if (non_ground_cloud) {
        *non_ground_cloud = *input_cloud;
      }
      return;
    }

    // 2. 根据曲率分割点云
    pcl::PointIndices::Ptr ground_indices(new pcl::PointIndices);
    pcl::PointIndices::Ptr non_ground_indices(new pcl::PointIndices);

    for (size_t i = 0; i < normals->size(); i++) {
        float curvature = normals->points[i].curvature;
        if (curvature < curvature_threshold) {
            ground_indices->indices.push_back(i);  // 低曲率点视为地面
        } else {
            non_ground_indices->indices.push_back(i);  // 高曲率点视为非地面
        }
    }

    // 3. 提取地面和非地面点云
    pcl::ExtractIndices<PointT> extract;
    extract.setInputCloud(input_cloud);

    // 提取地面
    extract.setIndices(ground_indices);
    extract.setNegative(false);
    extract.filter(*ground_cloud);

    // 提取非地面
    extract.setIndices(non_ground_indices);
    extract.setNegative(false);
    extract.filter(*non_ground_cloud);
}

/**
 * @brief 裁剪点云
 *
 * 使用裁剪框裁剪输入的点云，将裁剪后的点云分别保存到 roi_in_cloud_ptr 和 roi_out_cloud_ptr 中。
 *
 * @param input_cloud_ptr 输入的点云指针
 * @param roi_out_cloud_ptr 裁剪框外的点云输出指针
 * @param roi_in_cloud_ptr 裁剪框内的点云输出指针
 */
void PointCloudFilter::CropCloud(CloudT::Ptr input_cloud_ptr,
                                 CloudT::Ptr roi_out_cloud_ptr,
                                 CloudT::Ptr roi_in_cloud_ptr) {
  pcl::CropBox<PointT> crop_box;
  crop_box.setMin(roi_min_point_);
  crop_box.setMax(roi_max_point_);
  crop_box.setInputCloud(input_cloud_ptr);
  crop_box.setNegative(false);
  crop_box.filter(*roi_in_cloud_ptr);
  crop_box.setNegative(true);
  crop_box.filter(*roi_out_cloud_ptr);
}

/**
 * @brief 裁剪点云
 *
 * 使用指定的矩形区域裁剪输入的点云，并将结果保存到输出点云中。
 *
 * @param input_cloud_ptr 输入点云指针
 * @param out_cloud_ptr 输出点云指针
 * @param rectangle 裁剪矩形区域
 */
void PointCloudFilter::CropCloud(CloudT::Ptr input_cloud_ptr,
                                 CloudT::Ptr out_cloud_ptr,
                                 Rectangle rectangle) {
  pcl::CropBox<PointT> crop_box;
  Eigen::Vector4f point_min(rectangle.x_min, rectangle.y_min, rectangle.z_min,
                            1);
  Eigen::Vector4f point_max(rectangle.x_max, rectangle.y_max, rectangle.z_max,
                            1);

  crop_box.setMin(point_min);
  crop_box.setMax(point_max);
  crop_box.setInputCloud(input_cloud_ptr);
  crop_box.setNegative(false);
  crop_box.filter(*out_cloud_ptr);
}

/**
 * @brief 裁剪点云去除盲区反光点云
 *
 * 使用裁剪框裁剪输入的点云, 去除盲区反光点云。
 *
 * @param input_cloud_ptr 输入的点云指针
 */
void PointCloudFilter::CropBlindAreaCloud(CloudT::Ptr input_cloud_ptr) {
  pcl::CropBox<PointT> crop_box;

  crop_box.setMin(blind_area_min_point_);
  crop_box.setMax(blind_area_max_point_);
  crop_box.setInputCloud(input_cloud_ptr);
  crop_box.setNegative(true);
  crop_box.filter(*input_cloud_ptr);
}

/**
 * @brief 计算两个点云之间的差异
 *
 * 使用给定的两个点云 cloud_a 和 cloud_b，计算它们之间的差异，并将结果存储在 cloud_a 中。
 *
 * @param cloud_a 第一个点云指针
 * @param cloud_b 第二个点云指针
 */
void PointCloudFilter::CloudSegmentDiff(CloudT::Ptr cloud_a,
                                        CloudT::Ptr cloud_b) {
  CloudT::Ptr cloud_diff(new CloudT);
  // 执行点云相减操作
  pcl::SegmentDifferences<PointT> segment_diff;
  segment_diff.setInputCloud(cloud_a);
  segment_diff.setTargetCloud(cloud_b);
  segment_diff.setDistanceThreshold(diff_distance_threshold_);
  segment_diff.segment(*cloud_diff);
  *cloud_a = *cloud_diff;
}

/**
 * @brief 体素滤波器
 *
 * 使用体素滤波器对点云数据进行下采样，减少点的数量。
 *
 * @param in_cloud_ptr 输入的点云数据指针
 * @param out_cloud_ptr 输出的点云数据指针
 * @param voxel_grid_size 体素网格的大小
 */
void PointCloudFilter::VoxelFilter(CloudT::Ptr in_cloud_ptr,
                                   CloudT::Ptr out_cloud_ptr,
                                   float voxel_grid_size) {
  pcl::VoxelGrid<PointT> voxel_grid_filter;
  voxel_grid_filter.setLeafSize(voxel_grid_size, voxel_grid_size,
                                voxel_grid_size);
  voxel_grid_filter.setInputCloud(in_cloud_ptr);
  voxel_grid_filter.filter(*out_cloud_ptr);
}
/**
 * @brief 将点云分割为两部分
 *
 * 根据 Z 轴的值将输入的点云分割为两部分，一部分为 Z 值在一定范围内的点云，另一部分为不在该范围内的点云。
 *
 * @param in_cloud_ptr 输入的点云指针
 * @param part_up 不在 Z 轴范围内的点云指针
 * @param part_down 在 Z 轴范围内的点云指针
 */
void SegmentCloudTwoPart(CloudT::Ptr in_cloud_ptr, CloudT::Ptr part_up,
                         CloudT::Ptr part_down) {
  pcl::PassThrough<PointT> pass;

  // 设置输入点云
  pass.setInputCloud(in_cloud_ptr);

  // 设置 Z 轴过滤条件，只保留 Z 值在一定范围内的点
  pass.setFilterFieldName("z");     // 设置过滤的轴为 Z 轴
  pass.setFilterLimits(-0.1, 0.1);  // 设置 Z 轴的最小值和最大值

  pass.setNegative(false);
  // 过滤并提取满足条件的点云（Z 轴范围内的点）
  pass.filter(*part_down);

  // 反转过滤器，获取不在 Z 轴范围内的点云
  pass.setNegative(true);

  pass.filter(*part_up);
}

bool PointCloudFilter::PartitionCloudWithOpenCl(const CloudT::Ptr& input_cloud_ptr,
                                                CloudT::Ptr& part_up,
                                                CloudT::Ptr& part_down) {
  if (!use_opencl_point_filters_) {
    return false;
  }
  if (!opencl_processor_) {
    opencl_processor_ = std::make_unique<OpenClPointCloudProcessor>(logger_);
  }

  return opencl_processor_->Partition(*input_cloud_ptr, cfg_->is_filter_blind_area_,
                                      blind_area_min_point_, blind_area_max_point_,
                                      kSegmentMinZ, kSegmentMaxZ, part_up, part_down);
}

bool PointCloudFilter::FilterCloudWithOpenCl(const CloudT::Ptr& input_cloud_ptr,
                                             CloudT::Ptr& output_cloud_ptr) {
  if (!use_opencl_point_filters_) {
    return false;
  }
  if (!opencl_processor_) {
    opencl_processor_ = std::make_unique<OpenClPointCloudProcessor>(logger_);
  }

  return opencl_processor_->FilterBaseBounds(*input_cloud_ptr,
                                             static_cast<float>(cfg_->base_max_x_),
                                             static_cast<float>(cfg_->base_max_y_),
                                             static_cast<float>(cfg_->base_min_y_),
                                             output_cloud_ptr);
}
/**
 * @brief 去除斜坡
 *
 * 从输入的点云数据中去除斜坡区域，并将结果存储在输出点云数据中。
 *
 * @param in_cloud_ptr 输入点云数据指针
 * @param out_cloud_ptr 输出点云数据指针
 */
void PointCloudFilter::RampRemove(CloudT::Ptr in_cloud_ptr,
                                  CloudT::Ptr out_cloud_ptr) {
  try {
    tf_transform_stamped_base = tf_buffer_->lookupTransform(
        "world", cfg_->pub_frame_, tf2::TimePointZero);

  } catch (tf2::TransformException& ex) {
    // ROS_WARN("syncCallback Transform exception: %s", ex.what());
    return;
  }

  int i = 0;
  for (const auto& rect : cfg_->rectangle_array_) {
    geometry_msgs::msg::Vector3 pos =
        tf_transform_stamped_base.transform.translation;
    if ((rect.x_max + 10) > pos.x && (rect.x_min - 10) < pos.x &&
        (rect.y_max + 10) > pos.y && (rect.y_min - 10) < pos.y &&
        rect.z_max > pos.z && rect.z_min < pos.z) {
      CloudT::Ptr cloud_diff(new CloudT);
      tf2::Transform tf_transform(
          tf2::Quaternion(tf_transform_stamped_base.transform.rotation.x,
                          tf_transform_stamped_base.transform.rotation.y,
                          tf_transform_stamped_base.transform.rotation.z,
                          tf_transform_stamped_base.transform.rotation.w),
          tf2::Vector3(tf_transform_stamped_base.transform.translation.x,
                       tf_transform_stamped_base.transform.translation.y,
                       tf_transform_stamped_base.transform.translation.z));
      pcl_ros::transformPointCloud(*ramp_cloud_array_[i], *cloud_diff,
                                   tf_transform.inverse());
      // ROS_INFO("----------<<<<<<<<<<<<----------%d",
      // cloud_diff->points.size());
      CloudSegmentDiff(in_cloud_ptr, cloud_diff);
    }
    i++;
  }
}

/**
 * @brief 计划移除点云中的平面
 *
 * 根据输入的点云数据，计划移除其中的平面部分，并将结果保存到输出点云指针中。
 *
 * @param in_cloud_ptr 输入点云指针
 * @param out_cloud_ptr 输出点云指针，存储不包含平面的点云数据
 */
void PointCloudFilter::PlanRemove(CloudT::Ptr& in_cloud_ptr,
                                  CloudT::Ptr& out_cloud_ptr,
                                  CloudT::Ptr& ground_cloud_ptr) {
  if (!in_cloud_ptr || in_cloud_ptr->empty()) {
    if (out_cloud_ptr) {
      out_cloud_ptr->clear();
    }
    if (ground_cloud_ptr) {
      ground_cloud_ptr->clear();
    }
    return;
  }

  // Progressive Morphological Filter (PMF) to extract ground indices.
  // Note: PMF works on height differences over an XY grid.
  pcl::ProgressiveMorphologicalFilter<PointT> pmf;
  pmf.setInputCloud(in_cloud_ptr);
  pmf.setCellSize(cfg_->pmf_cell_size_);
  pmf.setMaxWindowSize(cfg_->pmf_max_window_size_);
  pmf.setSlope(cfg_->pmf_slope_);
  pmf.setInitialDistance(cfg_->pmf_initial_distance_);
  pmf.setMaxDistance(cfg_->pmf_max_distance_);

  pcl::PointIndices::Ptr ground_indices(new pcl::PointIndices);
  pmf.extract(ground_indices->indices);

  pcl::ExtractIndices<PointT> extract;
  extract.setInputCloud(in_cloud_ptr);
  extract.setIndices(ground_indices);

  // Avoid in-place aliasing (CloudCallback passes the same ptr for in/out)
  CloudT::Ptr non_ground_tmp(new CloudT());
  CloudT::Ptr ground_tmp(new CloudT());

  extract.setNegative(true);
  extract.filter(*ground_tmp);

  extract.setNegative(false);
  extract.filter(*non_ground_tmp);

  if (ground_cloud_ptr) {
    *ground_cloud_ptr = *ground_tmp;
  }
  if (out_cloud_ptr) {
    *out_cloud_ptr = *non_ground_tmp;
  }


}

/**
 * @brief 配置回调函数
 *
 * 当节点处于配置状态时，此回调函数将被调用。
 *
 * @param state 节点当前的生命周期状态（在此函数中未使用）
 *
 * @return 返回配置操作的结果，成功则返回nav2_util::CallbackReturn::SUCCESS，否则返回其他值
 */
nav2_util::CallbackReturn PointCloudFilter::on_configure(
    const rclcpp_lifecycle::State& /*state*/) {
  RCLCPP_INFO(get_logger(), "Configuring");

  
  cfg_ = std::make_shared<Config>(shared_from_this());
  RCLCPP_INFO(get_logger(), "Configuring done");
  ror_radius_ = cfg_->ror_radius_;
  ror_min_pts_ = cfg_->ror_min_pts_;
  curvature_k_search_ = cfg_->curvature_k_search_;
  use_opencl_point_filters_ = cfg_->use_opencl_point_filters_;
  is_odom_data_received_ = false;
  
  blind_area_max_point_ =
      Eigen::Vector4f(cfg_->blind_area_max_point_[0], cfg_->blind_area_max_point_[1],
                      cfg_->blind_area_max_point_[2], 1);
  blind_area_min_point_ =
      Eigen::Vector4f(cfg_->blind_area_min_point_[0], cfg_->blind_area_min_point_[1],
                      cfg_->blind_area_min_point_[2], 1);

  if (use_opencl_point_filters_) {
    opencl_processor_ = std::make_unique<OpenClPointCloudProcessor>(logger_);
  } else {
    opencl_processor_.reset();
  }

  roi_max_point_ =
      Eigen::Vector4f(cfg_->roi_max_point_[0], cfg_->roi_max_point_[1],
                      cfg_->roi_max_point_[2], 1);
  roi_min_point_ =
      Eigen::Vector4f(cfg_->roi_min_point_[0], cfg_->roi_min_point_[1],
                      cfg_->roi_min_point_[2], 1);
  voxel_grid_size_ = cfg_->voxel_grid_size_;
  diff_distance_threshold_ = cfg_->diff_distance_threshold_;

  transform_tolerance_ = tf2::durationFromSec(cfg_->transform_tolerance_);

  // Transform buffer and listener initialization
  tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
  auto timer_interface = std::make_shared<tf2_ros::CreateTimerROS>(
      get_node_base_interface(), get_node_timers_interface());
  tf_buffer_->setCreateTimerInterface(timer_interface);
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

  footprint_sub_ = std::make_unique<nav2_costmap_2d::FootprintSubscriber>(
      shared_from_this(), cfg_->footprint_topic_, *tf_buffer_,
      cfg_->base_frame_, cfg_->transform_tolerance_);
  auto sensor_qos = rclcpp::QoS(rclcpp::SensorDataQoS());
  laser_cloud_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
      cfg_->sub_cloud_topic_, sensor_qos,
      std::bind(&PointCloudFilter::CloudCallback, this, std::placeholders::_1));

  sub_odom_ = this->create_subscription<nav_msgs::msg::Odometry>(
      cfg_->odom_topic_, sensor_qos,
      std::bind(&PointCloudFilter::OdomCallback, this, std::placeholders::_1));

  pub_cloud_filter_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
      cfg_->pub_cloud_topic_,
      sensor_qos);  //  world系下稠密点云
  pub_cloud_clear_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
      cfg_->pub_cloud_topic_ + "_clean",
      sensor_qos); 
    pub_cloud_ground_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
      cfg_->pub_cloud_topic_ + "_ground",
      sensor_qos);
  pub_cloud_all_ = this->create_publisher<aid_robot_msgs::msg::FilterCloud>(
      cfg_->pub_cloud_topic_ + "_all", sensor_qos);
     map_sub_ =
        this->create_subscription<sensor_msgs::msg::PointCloud2>(
            cfg_->sub_map_topic_, sensor_qos, std::bind(&PointCloudFilter::MapCallback, this, std::placeholders::_1));

  try {
    tf_transform_to_base = tf_buffer_->lookupTransform(
        cfg_->pub_frame_, cfg_->cloud_frame_, tf2::TimePointZero,
        tf2::durationFromSec(20));

  } catch (tf2::TransformException& ex) {
    RCLCPP_WARN(logger_, "TF returned a transform exception to frame %s: %s",
                cfg_->pub_frame_.c_str(), ex.what());
    nav2_util::CallbackReturn::ERROR;
  }

  // Register dynamic parameter callback
  param_callback_handle_ = this->add_on_set_parameters_callback(
      std::bind(&PointCloudFilter::dynamicParametersCallback, this, std::placeholders::_1));

  return nav2_util::CallbackReturn::SUCCESS;
}

nav2_util::CallbackReturn PointCloudFilter::on_deactivate(
    const rclcpp_lifecycle::State& /*state*/) {
  RCLCPP_INFO(get_logger(), "Deactivating");
  pub_cloud_filter_->on_deactivate();
  pub_cloud_all_->on_deactivate();
  pub_cloud_clear_->on_deactivate();
  pub_cloud_ground_->on_deactivate();
  destroyBond();
  // pub_cloud_filter_->on_deactivate();
  // sub_odom_->on_deactivate();
  return nav2_util::CallbackReturn::SUCCESS;
}

nav2_util::CallbackReturn PointCloudFilter::on_activate(
    const rclcpp_lifecycle::State& /*state*/) {
  createBond();
  pub_cloud_filter_->on_activate();
  pub_cloud_all_->on_activate();
  pub_cloud_clear_->on_activate();
  pub_cloud_ground_->on_activate();
  RCLCPP_INFO(get_logger(), "Activating");
  return nav2_util::CallbackReturn::SUCCESS;
}

nav2_util::CallbackReturn PointCloudFilter::on_cleanup(
    const rclcpp_lifecycle::State& /*state*/) {
  RCLCPP_INFO(get_logger(), "on_cleanup");
  return nav2_util::CallbackReturn::SUCCESS;
}

nav2_util::CallbackReturn PointCloudFilter::on_shutdown(
    const rclcpp_lifecycle::State& /*state*/) {
  RCLCPP_INFO(get_logger(), "Shutting down");
  return nav2_util::CallbackReturn::SUCCESS;
}

PointCloudFilter::PointCloudFilter(const rclcpp::NodeOptions& options)
    : nav2_util::LifecycleNode("point_cloud_filter", "", options) {
  cloud_body_ptr_ = CloudT::Ptr(new CloudT());
  global_map_ptr_ = CloudT::Ptr(new CloudT());
}

PointCloudFilter::~PointCloudFilter() {}
void PointCloudFilter::OdomCallback(
    const nav_msgs::msg::Odometry::SharedPtr odom_ptr) {
  std::lock_guard<std::mutex> lock(odom_mutex_);
  odom_ = *odom_ptr;
  is_odom_data_received_ = true;
}

/**
 * @brief 半径异常值移除
 *
 * 从输入的点云数据中移除半径范围内的异常值。
 *
 * @param in_cloud_ptr 输入的点云数据指针
 * @param radius 搜索半径
 * @param min_pts 半径范围内的最小邻近点数量阈值
 */
void RadiusOutlierRemoval(CloudT::Ptr in_cloud_ptr, double radius,
                          int min_pts) {
  pcl::RadiusOutlierRemoval<PointT> ror;
  ror.setInputCloud(in_cloud_ptr);
  ror.setRadiusSearch(radius);           // 设置半径
  ror.setMinNeighborsInRadius(min_pts);  // 设置邻近点数量阈值
  ror.filter(*in_cloud_ptr);
}

/**
 * @brief 创建物体点云
 *
 * 从输入的点云数据中创建物体点云。当机器人静止时，从 ROI（感兴趣区域）中提取点云作为背景数据。
 *
 * @param in_cloud_ptr 输入的点云指针
 */
void PointCloudFilter::CreateBodyCloud(CloudT::Ptr in_cloud_ptr) {
  // 静止时提取roi点云作为背景数据
  static rclcpp::Time last_save_time = now();
  float vx = 1.0;
  {
    std::lock_guard<std::mutex> lock(odom_mutex_);
    if(is_odom_data_received_){
      vx = odom_.twist.twist.linear.x;
      is_odom_data_received_ = false;
    }
  }
  if (cloud_body_ptr_->points.size() == 0) {
    *cloud_body_ptr_ += *in_cloud_ptr;
    VoxelFilter(cloud_body_ptr_, cloud_body_ptr_, voxel_grid_size_);
  }
  if (abs(vx) < 0.001) {
    if ((now() - last_save_time).seconds() > 1) {
      last_save_time = now();
      cloud_body_ptr_->clear();
      for (int i = 0; i < deque_body_cloud_.size() && i < 50; i++) {
        *cloud_body_ptr_ += deque_body_cloud_[i];
      }
      VoxelFilter(cloud_body_ptr_, cloud_body_ptr_, voxel_grid_size_);
      deque_body_cloud_.push_back(*in_cloud_ptr);
      if (deque_body_cloud_.size() > 50) {
        deque_body_cloud_.pop_front();
      }
    }
  }
}

  /**
   * @brief 地图回调函数
   *
   * 当接收到地图消息时，会触发此回调函数。
   *
   * @param msg 地图消息指针，类型为 sensor_msgs::msg::PointCloud2::SharedPtr
   */
  void PointCloudFilter::MapCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
    RCLCPP_INFO(rclcpp::get_logger("pointcloud_filter"), "Get map");
    pcl::fromROSMsg(*msg, *global_map_ptr_);
    for (const auto& rect : cfg_->rectangle_array_) {
      CloudT::Ptr cloud_ptr(new CloudT());
      CropCloud(global_map_ptr_, cloud_ptr, rect);
      VoxelFilter(cloud_ptr, cloud_ptr , cfg_->ramp_voxel_grid_size_);
      ramp_cloud_array_.push_back(cloud_ptr);
    }

  }

/**
 * @brief 云点回调函数
 *
 * 处理点云数据并执行一系列的点云滤波和分割操作。
 *
 * @param msg 点云消息
 */
void PointCloudFilter::CloudCallback(
    const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
  CloudT::Ptr cloud_pcl(new CloudT());
  CloudT::Ptr cloud_merge(new CloudT());
  CloudT::Ptr cloud_voxel(new CloudT());
  rclcpp::Time time1 = rclcpp::Time();
  pcl::fromROSMsg(*msg, *cloud_pcl);

  VoxelFilter(cloud_pcl, cloud_voxel, voxel_grid_size_);

  // 转到base_link坐标系
  pcl_ros::transformPointCloud(*cloud_voxel, *cloud_pcl, tf_transform_to_base);
  pcl::PointCloud<PointT>::Ptr part_up(new pcl::PointCloud<PointT>);
  pcl::PointCloud<PointT>::Ptr part_down(new pcl::PointCloud<PointT>);
  pcl::PointCloud<PointT>::Ptr part_ground(new pcl::PointCloud<PointT>);

  if (!PartitionCloudWithOpenCl(cloud_pcl, part_up, part_down)) {
    if (cfg_->is_filter_blind_area_) {
      CropBlindAreaCloud(cloud_pcl);
    }

    SegmentCloudTwoPart(cloud_pcl, part_up, part_down);
  }
  if (cfg_->is_filter_ramp_) {
    RampRemove(part_down, part_down);
  }
  if (cfg_->is_remove_ground_) {

    // 使用“平面曲率(法线曲率)”方式滤除地面：
    // ground_curvature_threshold 作为曲率阈值(越小越严格，地面越“平”)
    CloudT::Ptr non_ground_tmp(new CloudT());
    removeGroundByCurvature(part_down, part_ground, non_ground_tmp,
                            static_cast<float>(cfg_->ground_curvature_threshold_));
    part_down = non_ground_tmp;
    if (pub_cloud_ground_ && part_ground->size() > 0) {
      auto ground_msg = std::make_unique<sensor_msgs::msg::PointCloud2>();
      pcl::toROSMsg(*part_ground, *ground_msg);
      ground_msg->header.frame_id = cfg_->pub_frame_;
      ground_msg->header.stamp = msg->header.stamp;
      pub_cloud_ground_->publish(std::move(ground_msg));
    }
  }


  *cloud_merge = *part_up + *part_down;

  if (cfg_->is_filter_body_cloud_) {
  // 截取roi内部点云,外部点云
  CloudT::Ptr roi_in_cloud_ptr(new CloudT());
  CloudT::Ptr roi_out_cloud_ptr(new CloudT());
  CropCloud(cloud_merge, roi_out_cloud_ptr, roi_in_cloud_ptr);

  // // roi 内部点云减去背景数据,这里为了加速计算使用roi内部的点云来处理
  CreateBodyCloud(roi_in_cloud_ptr);
  CloudSegmentDiff(roi_in_cloud_ptr, cloud_body_ptr_);
  // if (roi_in_cloud_ptr->size() > 0) {
  //   RadiusOutlierRemoval(roi_in_cloud_ptr, ror_radius_, ror_min_pts_);
  // }

  // // 合并点云
  *cloud_merge = *roi_in_cloud_ptr + *roi_out_cloud_ptr;
  }
  CloudT::Ptr filtered_cloud(new CloudT());
  if (!FilterCloudWithOpenCl(cloud_merge, filtered_cloud)) {
    filtered_cloud->reserve(cloud_merge->size());

    for (const auto& p : cloud_merge->points) {
      if (p.x < cfg_->base_max_x_ && p.y < cfg_->base_max_y_ &&
          p.y > cfg_->base_min_y_) {
        filtered_cloud->push_back(p);
      }
    }
    filtered_cloud->width = filtered_cloud->size();
    filtered_cloud->height = filtered_cloud->empty() ? 0U : 1U;
    filtered_cloud->is_dense = false;
  }

  auto cloud_merge_msg = std::make_unique<sensor_msgs::msg::PointCloud2>();
  pcl::toROSMsg(*filtered_cloud, *cloud_merge_msg);
  cloud_merge_msg->header.frame_id = cfg_->pub_frame_;
  cloud_merge_msg->header.stamp = msg->header.stamp;

  auto all_cloud = std::make_unique<aid_robot_msgs::msg::FilterCloud>();
  auto cloud_raw_voxel_msg = std::make_unique<sensor_msgs::msg::PointCloud2>();
  pcl::toROSMsg(*cloud_voxel, *cloud_raw_voxel_msg);

  all_cloud->filtered_points = *cloud_merge_msg;
  all_cloud->raw_points = *cloud_raw_voxel_msg;
  all_cloud->header = msg->header;
  pub_cloud_clear_->publish(std::move(cloud_raw_voxel_msg));
  pub_cloud_filter_->publish(std::move(cloud_merge_msg));
  pub_cloud_all_->publish(std::move(all_cloud));
  rclcpp::Time time2 = now();
  // std::cout << "dt" << (time2 - time1).seconds() << std::endl;
}

rcl_interfaces::msg::SetParametersResult PointCloudFilter::dynamicParametersCallback(
    const std::vector<rclcpp::Parameter>& parameters) {
  rcl_interfaces::msg::SetParametersResult result;
  result.successful = true;
  
  for (const auto& param : parameters) {
    const std::string& name = param.get_name();
    
    // PMF parameters
    if (name == "pmf_cell_size" && param.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE) {
      cfg_->pmf_cell_size_ = param.as_double();
      RCLCPP_INFO(get_logger(), "Updated pmf_cell_size to: %f", cfg_->pmf_cell_size_);
    }
    else if (name == "pmf_max_window_size" && param.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER) {
      cfg_->pmf_max_window_size_ = param.as_int();
      RCLCPP_INFO(get_logger(), "Updated pmf_max_window_size to: %d", cfg_->pmf_max_window_size_);
    }
    else if (name == "pmf_slope" && param.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE) {
      cfg_->pmf_slope_ = param.as_double();
      RCLCPP_INFO(get_logger(), "Updated pmf_slope to: %f", cfg_->pmf_slope_);
    }
    else if (name == "pmf_initial_distance" && param.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE) {
      cfg_->pmf_initial_distance_ = param.as_double();
      RCLCPP_INFO(get_logger(), "Updated pmf_initial_distance to: %f", cfg_->pmf_initial_distance_);
    }
    else if (name == "pmf_max_distance" && param.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE) {
      cfg_->pmf_max_distance_ = param.as_double();
      RCLCPP_INFO(get_logger(), "Updated pmf_max_distance to: %f", cfg_->pmf_max_distance_);
    }
    // Other filter parameters
    else if (name == "voxel_grid_size" && param.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE) {
      cfg_->voxel_grid_size_ = param.as_double();
      voxel_grid_size_ = cfg_->voxel_grid_size_;
      RCLCPP_INFO(get_logger(), "Updated voxel_grid_size to: %f", cfg_->voxel_grid_size_);
    }
    else if (name == "ground_curvature_threshold" && param.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE) {
      cfg_->ground_curvature_threshold_ = param.as_double();
      RCLCPP_INFO(get_logger(), "Updated ground_curvature_threshold to: %f", cfg_->ground_curvature_threshold_);
    }
    else if (name == "diff_distance_threshold" && param.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE) {
      cfg_->diff_distance_threshold_ = param.as_double();
      diff_distance_threshold_ = cfg_->diff_distance_threshold_;
      RCLCPP_INFO(get_logger(), "Updated diff_distance_threshold to: %f", cfg_->diff_distance_threshold_);
    }
    else if (name == "ror_radius" && param.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE) {
      cfg_->ror_radius_ = param.as_double();
      ror_radius_ = cfg_->ror_radius_;
      RCLCPP_INFO(get_logger(), "Updated ror_radius to: %f", cfg_->ror_radius_);
    }
    else if (name == "ror_min_pts_" && param.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER) {
      cfg_->ror_min_pts_ = param.as_int();
      ror_min_pts_ = cfg_->ror_min_pts_;
      RCLCPP_INFO(get_logger(), "Updated ror_min_pts_ to: %d", cfg_->ror_min_pts_);
    }
    else if (name == "curvature_k_search" && param.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER) {
      cfg_->curvature_k_search_ = param.as_int();
      curvature_k_search_ = cfg_->curvature_k_search_;
      RCLCPP_INFO(get_logger(), "Updated curvature_k_search to: %d", cfg_->curvature_k_search_);
    }
    else if (name == "use_opencl_point_filters" && param.get_type() == rclcpp::ParameterType::PARAMETER_BOOL) {
      cfg_->use_opencl_point_filters_ = param.as_bool();
      use_opencl_point_filters_ = cfg_->use_opencl_point_filters_;
      if (use_opencl_point_filters_) {
        if (!opencl_processor_) {
          opencl_processor_ = std::make_unique<OpenClPointCloudProcessor>(logger_);
        }
      } else {
        opencl_processor_.reset();
      }
      RCLCPP_INFO(get_logger(), "Updated use_opencl_point_filters to: %s",
                  use_opencl_point_filters_ ? "true" : "false");
    }
    else if (name == "base_max_x" && param.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE) {
      cfg_->base_max_x_ = param.as_double();
      RCLCPP_INFO(get_logger(), "Updated base_max_x to: %f", cfg_->base_max_x_);
    }
    else if (name == "base_max_y" && param.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE) {
      cfg_->base_max_y_ = param.as_double();
      RCLCPP_INFO(get_logger(), "Updated base_max_y to: %f", cfg_->base_max_y_);
    }
    else if (name == "base_min_y" && param.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE) {
      cfg_->base_min_y_ = param.as_double();
      RCLCPP_INFO(get_logger(), "Updated base_min_y to: %f", cfg_->base_min_y_);
    }
    else if (name == "ground_thresh" && param.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE) {
      cfg_->ground_thresh_ = param.as_double();
      RCLCPP_INFO(get_logger(), "Updated ground_thresh to: %f", cfg_->ground_thresh_);
    }

  }
  
  return result;
}

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  std::shared_ptr<PointCloudFilter> node = std::make_shared<PointCloudFilter>();
  rclcpp::spin(node->get_node_base_interface());
  rclcpp::shutdown();

  return 0;
}
