#include "localization_confidence/localization_confidence_node.hpp"

#include <cmath>
#include <algorithm>
#include <tuple>

#include <tf2/exceptions.h>
#include <tf2_ros/create_timer_ros.h>

namespace localization_confidence {

using Msg = aid_robot_msgs::msg::LocalizationConfidence;

LocalizationConfidenceNode::LocalizationConfidenceNode(
  const rclcpp::NodeOptions & options)
: Node("localization_confidence_node", options),
  last_scan_time_(0, 0, RCL_ROS_TIME)
{
  declareParameters();

  // 创建 TrimmedMeanFilter（去极值平均）用于分数平滑与状态判定
  score_filter_ = aidlux::createFilter(
    aidlux::FilterStrategy::TRIMMED_MEAN,
    filter_window_size_);

  // TF 缓冲与监听器
  tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
  auto timer_interface = std::make_shared<tf2_ros::CreateTimerROS>(
    get_node_base_interface(), get_node_timers_interface());
  tf_buffer_->setCreateTimerInterface(timer_interface);
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

  initPubSub();

  RCLCPP_INFO(get_logger(),
    "[LocalizationConfidence] started: map=%s  scan=%s  rate=%.1fHz"
    "  trusted_thr=%.2f  filter_window=%d  min_samples=%d",
    map_topic_.c_str(), scan_topic_.c_str(), publish_rate_,
    trusted_high_threshold_,
    filter_window_size_, min_filter_samples_);
}

void LocalizationConfidenceNode::declareParameters()
{
  // 话题 & 坐标系
  map_topic_  = declare_parameter<std::string>("map_topic",  "/map");
  scan_topic_ = declare_parameter<std::string>("scan_topic", "scan_undistortion");
  map_frame_  = declare_parameter<std::string>("map_frame",  "map");

  // 激光过滤参数
  occupied_threshold_ = declare_parameter<double>("occupied_threshold", 65.0);
  min_range_          = declare_parameter<double>("min_range",           0.3);
  max_range_          = declare_parameter<double>("max_range",          12.0);
  angular_step_       = declare_parameter<int>   ("angular_step",          1);

  // 滤波参数（TrimmedMeanFilter 替代 EMA + 连续计数）
  filter_window_size_  = declare_parameter<int>   ("filter_window_size",   10);
  min_filter_samples_  = declare_parameter<int>   ("min_filter_samples",    3);

  //   注意：阈值不要设太高，否则得分在边界时会逐帧翻转
  trusted_high_threshold_   = declare_parameter<double>("trusted_high_threshold",  0.45);

  // 异常处理参数
  laser_timeout_sec_ = declare_parameter<double>("laser_timeout_sec", 2.0);
  min_valid_points_  = declare_parameter<int>   ("min_valid_points",   30);

  // 输出频率
  publish_rate_ = declare_parameter<double>("publish_rate", 10.0);
}

void LocalizationConfidenceNode::initPubSub()
{
  // 地图：使用 transient_local 保证节点启动时能拿到最新地图
  auto map_qos = rclcpp::QoS(rclcpp::KeepLast(1))
    .transient_local().reliable();

  map_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
    map_topic_, map_qos,
    std::bind(&LocalizationConfidenceNode::mapCallback, this, std::placeholders::_1));

  scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
    scan_topic_, rclcpp::SensorDataQoS(),
    std::bind(&LocalizationConfidenceNode::scanCallback, this, std::placeholders::_1));

  confidence_pub_ = create_publisher<Msg>(
    "localization_confidence", rclcpp::QoS(10));

  timer_ = create_wall_timer(
    std::chrono::duration<double>(1.0 / publish_rate_),
    std::bind(&LocalizationConfidenceNode::timerCallback, this));
}

void LocalizationConfidenceNode::mapCallback(
  nav_msgs::msg::OccupancyGrid::SharedPtr msg) {
  {
    std::lock_guard<std::mutex> lock(map_mutex_);
    map_ = msg;
  }
  map_available_.store(true);

  RCLCPP_INFO_ONCE(get_logger(),
    "[LocalizationConfidence] Map received: %ux%u  res=%.3fm  origin=(%.2f, %.2f)  frame_id=%s",
    msg->info.width, msg->info.height, msg->info.resolution,
    msg->info.origin.position.x, msg->info.origin.position.y,
    msg->header.frame_id.c_str());

  // 如果地图 origin 有旋转，给出警告（本模块只支持 identity 旋转）
  const auto & q = msg->info.origin.orientation;
  double map_origin_yaw = std::atan2(
    2.0 * (q.w * q.z + q.x * q.y),
    1.0 - 2.0 * (q.y * q.y + q.z * q.z));
  double rot_err = std::abs(q.x) + std::abs(q.y) +
                   std::abs(q.z) + std::abs(q.w - 1.0);
  if (rot_err > 0.01) {
    RCLCPP_WARN_ONCE(get_logger(),
      "[LocalizationConfidence] Map origin has non-zero rotation: yaw=%.4f rad (%.1f deg). "
      "Grid lookup will be INCORRECT — occupancy grid rotation is not supported.",
      map_origin_yaw, map_origin_yaw * 180.0 / M_PI);
  } else {
    RCLCPP_INFO_ONCE(get_logger(),
      "[LocalizationConfidence] Map origin yaw=%.4f rad (identity OK)", map_origin_yaw);
  }
}

void LocalizationConfidenceNode::scanCallback(
  sensor_msgs::msg::LaserScan::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(scan_mutex_);
  latest_scan_    = msg;
  last_scan_time_ = now();
}

// 按栅格列/行索引查询（调用方需持有 map_mutex_）
int LocalizationConfidenceNode::getGridValueByCell(int col, int row) const
{
  const auto & info = map_->info;
  if (col < 0 || col >= static_cast<int>(info.width) ||
      row < 0 || row >= static_cast<int>(info.height)) {
    return -1;  // 越界
  }
  // 索引公式 index = row * widt +col
  return static_cast<int>(
    map_->data[static_cast<size_t>(row) * info.width + static_cast<size_t>(col)]);
}

LocalizationConfidenceNode::EvalResult LocalizationConfidenceNode::evaluateScan(
  const sensor_msgs::msg::LaserScan & scan,
  const geometry_msgs::msg::TransformStamped & tf)
{
  EvalResult result;

  // 从四元数提取 yaw
  const auto & q = tf.transform.rotation;
  const auto & t = tf.transform.translation;
  double yaw = std::atan2(
    2.0 * (q.w * q.z + q.x * q.y),
    1.0 - 2.0 * (q.y * q.y + q.z * q.z));
  double cos_yaw = std::cos(yaw);
  double sin_yaw = std::sin(yaw);
  double tx = t.x;
  double ty = t.y;

  const int n    = static_cast<int>(scan.ranges.size());
  const int step = std::max(1, angular_step_);
  const int occ_thresh = static_cast<int>(std::lround(occupied_threshold_));

  uint32_t total_count = 0;
  uint32_t hit_count   = 0;

  std::lock_guard<std::mutex> map_lock(map_mutex_);
  if (!map_) {
    result.reason = Msg::REASON_NO_MAP;
    return result;
  }

  const auto & minfo = map_->info;
  const double res = minfo.resolution;
  const double ox  = minfo.origin.position.x;
  const double oy  = minfo.origin.position.y;

  for (int i = 0; i < n; i += step) {
    float r = scan.ranges[i];  // 距离 

    // 过滤无效测距
    if (!std::isfinite(r) ||
        r < static_cast<float>(min_range_) ||
        r > static_cast<float>(max_range_)) {
      continue;
    }

    double angle = scan.angle_min +
                   static_cast<double>(i) * scan.angle_increment; // 角度
    double lx = r * std::cos(angle); // 激光坐标系下的x/y
    double ly = r * std::sin(angle);

    total_count++;

    // 投影到地图坐标系 (mx, my) = R(yaw) · (lx, ly) + (tx, ty)
    double mx = cos_yaw * lx - sin_yaw * ly + tx; 
    double my = sin_yaw * lx + cos_yaw * ly + ty;

    // 计算栅格索引 index = row * width + col 
    int cell_col = static_cast<int>(std::floor((mx - ox) / res));
    int cell_row = static_cast<int>(std::floor((my - oy) / res));
    int grid_val = getGridValueByCell(cell_col, cell_row);

    if (grid_val < 0) {
      continue;
    }

    // 邻域搜索能容忍小偏差
    bool is_hit = false;  // dc（delta column）和 dr（delta row）
    for (int dr = -1; dr <= 1 && !is_hit; ++dr) {
      for (int dc = -1; dc <= 1 && !is_hit; ++dc) {
        if (getGridValueByCell(cell_col + dc, cell_row + dr) > occ_thresh) {
          is_hit = true;
        }
      }
    }
    if (is_hit) { hit_count++; }
  }

  result.valid_points = total_count;
  result.hit_points   = hit_count;

  if (total_count < static_cast<uint32_t>(min_valid_points_)) {
    result.reason = Msg::REASON_FEW_POINTS;
    return result;
  }

  // 分母用 total_count（所有在量程内的扫描点），越界/未知算未命中
  result.raw_score = static_cast<float>(hit_count) /
                     static_cast<float>(total_count);
  result.evaluable = true;
  result.reason    = Msg::REASON_OK;
  return result;
}

void LocalizationConfidenceNode::updateSmoothedScore(float raw_score)
{
  score_filter_->push(static_cast<double>(raw_score));

  // 样本不足时直接回传原始分数，避免滤波器初期偏置
  if (static_cast<int>(score_filter_->size()) < min_filter_samples_) {
    smooth_score_ = raw_score;
    return;
  }

  smooth_score_ = static_cast<float>(score_filter_->apply());
}

std::pair<uint8_t, uint8_t> LocalizationConfidenceNode::determineState(
  float score) const {
  if (static_cast<int>(score_filter_->size()) < min_filter_samples_) {
    return {Msg::STATE_NOT_EVALUABLE, Msg::REASON_OK};
  }

  if (score >= static_cast<float>(trusted_high_threshold_)) {
    return {Msg::STATE_TRUSTED, Msg::REASON_OK};
  }

  return {Msg::STATE_NOT_TRUSTED, Msg::REASON_LOW_SCORE};
}

void LocalizationConfidenceNode::publishResult(const Msg & msg) {
  confidence_pub_->publish(msg);
}

void LocalizationConfidenceNode::timerCallback() {
  Msg out;
  out.header.stamp    = now();
  out.header.frame_id = map_frame_;
  out.map_available   = map_available_.load();
  out.tf_available    = tf_available_.load();

  //  异常 1：无地图 
  if (!map_available_.load()) {
    out.state   = Msg::STATE_NOT_EVALUABLE;
    out.reason  = Msg::REASON_NO_MAP;
    out.trusted = false;
    publishResult(out);
    return;
  }

  //  异常 2：无激光 / 激光超时 
  {
    std::lock_guard<std::mutex> lock(scan_mutex_);
    if (!latest_scan_) {
      out.state   = Msg::STATE_NOT_EVALUABLE;
      out.reason  = Msg::REASON_LASER_TIMEOUT;
      out.trusted = false;
      publishResult(out);
      return;
    }
    double age = (now() - last_scan_time_).seconds();
    if (age > laser_timeout_sec_) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
        "[LocalizationConfidence] Laser timeout: age=%.2fs", age);
      current_state_   = Msg::STATE_NOT_TRUSTED;
      out.state        = Msg::STATE_NOT_TRUSTED;
      out.reason       = Msg::REASON_LASER_TIMEOUT;
      out.trusted      = false;
      out.score        = smooth_score_;
      publishResult(out);
      return;
    }
  }

  // 复制最新帧（在锁外评估，避免长时间持锁）
  sensor_msgs::msg::LaserScan scan_copy;
  {
    std::lock_guard<std::mutex> lock(scan_mutex_);
    scan_copy = *latest_scan_;
  }

  //  异常 3：TF 获取失败 
  geometry_msgs::msg::TransformStamped tf;
  try {
    // 优先使用扫描时间戳查找 TF（比 TimePointZero 更精确）
    tf = tf_buffer_->lookupTransform(
      map_frame_,
      scan_copy.header.frame_id,
      scan_copy.header.stamp,
      rclcpp::Duration::from_seconds(0.1));
    tf_available_.store(true);
    out.tf_available = true;
  } catch (const tf2::ExtrapolationException &) {
    // 扫描时间点超出 TF 缓冲范围，退而使用最新 TF
    try {
      tf = tf_buffer_->lookupTransform(
        map_frame_,
        scan_copy.header.frame_id,
        tf2::TimePointZero);
      tf_available_.store(true);
      out.tf_available = true;
    } catch (const tf2::TransformException & ex2) {
      tf_available_.store(false);
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
        "[LocalizationConfidence] TF failed (%s→%s): %s",
        scan_copy.header.frame_id.c_str(), map_frame_.c_str(), ex2.what());
      out.state        = Msg::STATE_NOT_TRUSTED;
      out.reason       = Msg::REASON_TF_FAILED;
      out.trusted      = false;
      out.tf_available = false;
      out.score        = smooth_score_;
      publishResult(out);
      return;
    }
  } catch (const tf2::TransformException & ex) {
    tf_available_.store(false);
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
      "[LocalizationConfidence] TF failed (%s→%s): %s",
      scan_copy.header.frame_id.c_str(), map_frame_.c_str(), ex.what());

    out.state        = Msg::STATE_NOT_TRUSTED;
    out.reason       = Msg::REASON_TF_FAILED;
    out.trusted      = false;
    out.tf_available = false;
    out.score        = smooth_score_;
    publishResult(out);
    return;
  }

  //  核心评估 
  EvalResult eval = evaluateScan(scan_copy, tf);
  out.valid_points = eval.valid_points;
  out.hit_points   = eval.hit_points;

  if (!eval.evaluable) {
    // 有效点不足 → 不可信
    uint8_t st = (eval.reason == Msg::REASON_FEW_POINTS)
      ? Msg::STATE_NOT_TRUSTED : Msg::STATE_NOT_EVALUABLE;
    out.state   = st;
    out.reason  = eval.reason;
    out.trusted = false;
    out.score   = smooth_score_;

    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000,
      "[LocalizationConfidence] Not evaluable: valid=%u  reason=%u",
      eval.valid_points, eval.reason);
    publishResult(out);
    return;
  }

  //  TrimmedMeanFilter 平滑后，按单阈值直接判定 
  updateSmoothedScore(eval.raw_score);

  uint8_t new_state;
  std::tie(new_state, out.reason) = determineState(smooth_score_);

  // 状态切换时打印日志
  if (new_state != current_state_) {
    if (new_state == Msg::STATE_TRUSTED) {
      RCLCPP_INFO(get_logger(),
        "[LocalizationConfidence] State → TRUSTED  (smooth_score=%.3f)", smooth_score_);
    } else if (new_state == Msg::STATE_NOT_TRUSTED) {
      RCLCPP_WARN(get_logger(),
        "[LocalizationConfidence] State → NOT_TRUSTED  (smooth_score=%.3f)", smooth_score_);
    }
  }
  current_state_ = new_state;

  out.score   = smooth_score_;
  out.state   = current_state_;
  out.trusted = (current_state_ == Msg::STATE_TRUSTED);

  publishResult(out);
}

}  // namespace localization_confidence
