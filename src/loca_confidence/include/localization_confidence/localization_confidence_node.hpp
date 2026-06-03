#pragma once

#include <atomic>
#include <memory>
#include <mutex>
#include <string>
#include <utility>

#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <aid_robot_msgs/msg/localization_confidence.hpp>

// aid_filter 内置滤波器（TrimmedMeanFilter）
#include "filter_factory.h"

namespace localization_confidence {

class LocalizationConfidenceNode : public rclcpp::Node
{
public:
  explicit LocalizationConfidenceNode(
    const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

  ~LocalizationConfidenceNode() override = default;

private:
  // 单帧评估结果
  struct EvalResult {
    float   raw_score{0.0f};
    uint32_t valid_points{0};
    uint32_t hit_points{0};
    uint8_t  reason{0};
    bool     evaluable{false};
  };

  // ----------- 初始化 -----------
  void declareParameters();
  void initPubSub();

  // ----------- 回调 -----------
  void mapCallback(nav_msgs::msg::OccupancyGrid::SharedPtr msg);
  void scanCallback(sensor_msgs::msg::LaserScan::SharedPtr msg);
  void timerCallback();

  // ----------- 核心评估 -----------
  EvalResult evaluateScan(
    const sensor_msgs::msg::LaserScan & scan,
    const geometry_msgs::msg::TransformStamped & tf);

  // 根据栅格索引查询（不做坐标转换，由 evaluateScan 调用）
  int getGridValueByCell(int col, int row) const;

  // ----------- 分数平滑 & 状态判定 -----------
  void updateSmoothedScore(float raw_score);
  // 返回 {state, reason}，并处理日志输出
  std::pair<uint8_t, uint8_t> determineState(float score) const;

  // ----------- 输出 -----------
  void publishResult(const aid_robot_msgs::msg::LocalizationConfidence & msg);

  // ----------- 参数 -----------
  std::string map_topic_;
  std::string scan_topic_;
  std::string map_frame_;
  double occupied_threshold_;
  double min_range_;
  double max_range_;
  double robot_body_radius_;
  int    angular_step_;
  // 滤波参数（TrimmedMeanFilter）
  int    filter_window_size_;    // 滑动窗口大小
  int    min_filter_samples_;    // 最少样本数后才进入可信度判定
  double trusted_high_threshold_;
  // 兼容旧参数保留，但不再参与判定
  double untrusted_low_threshold_;
  double laser_timeout_sec_;
  int    min_valid_points_;
  double publish_rate_;

  // ----------- 运行时状态 -----------
  nav_msgs::msg::OccupancyGrid::SharedPtr map_;
  sensor_msgs::msg::LaserScan::SharedPtr  latest_scan_;
  rclcpp::Time last_scan_time_;

  std::atomic<bool> map_available_{false};
  std::atomic<bool> tf_available_{false};

  float smooth_score_{0.0f};

  // 0=NOT_EVALUABLE  1=TRUSTED  2=NOT_TRUSTED（由单阈值直接判定）
  uint8_t current_state_{0};

  // TrimmedMeanFilter 实例（替代 EMA + 连续计数）
  std::unique_ptr<aidlux::Filter> score_filter_;

  // ----------- ROS 接口 -----------
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr  scan_sub_;

  rclcpp::Publisher<aid_robot_msgs::msg::LocalizationConfidence>::SharedPtr confidence_pub_;

  rclcpp::TimerBase::SharedPtr timer_;

  std::shared_ptr<tf2_ros::Buffer>            tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  mutable std::mutex map_mutex_;
  mutable std::mutex scan_mutex_;
};

}  // namespace localization_confidence
