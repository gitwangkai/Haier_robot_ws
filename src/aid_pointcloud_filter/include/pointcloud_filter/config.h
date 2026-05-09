//
// Created by dongfang on 2023/8/25.
//
#ifndef CONFIG_
#define CONFIG_
#include <yaml-cpp/yaml.h>

#include <rclcpp/rclcpp.hpp>
#include <vector>

#include "nav2_util/node_utils.hpp"

using namespace std;
struct Rectangle {
  double x_min;
  double y_min;
  double z_min;
  double x_max;
  double y_max;
  double z_max;
};
typedef std::vector<Rectangle> RectangleArray;
class Config {
 public:
  string world_frame_;
  string map_frame_;
  string odom_frame_;
  string base_frame_;
  string cloud_frame_;
  string sub_cloud_topic_;
  string pub_cloud_topic_;
  string sub_map_topic_;
  string map_dir_;
  string map_load_file_;
  string pub_frame_;
  string footprint_topic_;
  string odom_topic_;

  bool debug = false;
  bool is_filter_blind_area_ = false;
  bool is_filter_body_cloud_ = false;
  bool is_filter_ramp_ = false;
  bool is_remove_ground_ = false;
  bool use_opencl_point_filters_ = true;
  double transform_tolerance_;
  double ground_thresh_;
  double ground_curvature_threshold_;
  double voxel_grid_size_;
  double diff_distance_threshold_;
  double ramp_voxel_grid_size_;
  double ror_radius_;
  int ror_min_pts_;
  double base_max_x_;
  double base_max_y_;
  double base_min_y_;

  // Progressive Morphological Filter (PMF) ground removal parameters
  double pmf_cell_size_;
  int pmf_max_window_size_;
  double pmf_slope_;
  double pmf_initial_distance_;
  double pmf_max_distance_;

  // Curvature-based ground removal parameters
  int curvature_k_search_;


  std::vector<double> blind_area_min_point_;
  std::vector<double> blind_area_max_point_;

  std::vector<double> roi_min_point_;
  std::vector<double> roi_max_point_;

  RectangleArray rectangle_array_;
  nav2_util::LifecycleNode::WeakPtr node_;

  struct {
    double max_correspondence_distance = 0.1;
    double transformation_epsilon = 1e-6;
    double euclidean_fitness_epsilon = 1e-6;
    int maximum_iterations = 20;
  } icp;

#define READ_PARAM(TYPE, NAME, VAR, INIT)                                   \
  do {                                                                      \
    VAR = INIT;                                                             \
    if (!node->has_parameter(NAME)) {                                       \
      node->declare_parameter<TYPE>(NAME, VAR);                             \
    }                                                                       \
    node->get_parameter(NAME, VAR);                                         \
    std::cout << "param: " << std::string(NAME) << "=" << VAR << std::endl; \
  } while (0)
  explicit Config(const nav2_util::LifecycleNode::WeakPtr& parent)
      : node_(parent) {
    auto node = parent.lock();
    READ_PARAM(std::string, "sub_map_topic", sub_map_topic_,
               "global_map_cloud");
    READ_PARAM(std::string, "sub_cloud_topic", sub_cloud_topic_,
               "cloud_points_raw_front");
    READ_PARAM(std::string, "pub_cloud_topic", pub_cloud_topic_,
               "cloud_points_filter");
    READ_PARAM(std::string, "map_frame", map_frame_, "map");
    READ_PARAM(std::string, "odom_frame", odom_frame_, "odom");
    READ_PARAM(std::string, "base_frame", base_frame_, "base_link");
    READ_PARAM(std::string, "cloud_frame", cloud_frame_, "front_livox");
    READ_PARAM(std::string, "pub_frame", pub_frame_, "base_footprint");
    READ_PARAM(std::string, "footprint_topic", footprint_topic_, "footprint");
    READ_PARAM(std::string, "odom_topic", odom_topic_, "/odom");

    READ_PARAM(std::string, "map_dir", map_dir_, "");
    READ_PARAM(std::string, "map_load_file", map_load_file_, " ");
    READ_PARAM(bool, "is_filter_blind_area", is_filter_blind_area_, true);
    READ_PARAM(bool, "is_filter_body_cloud", is_filter_body_cloud_, true);
    READ_PARAM(bool, "is_filter_ramp", is_filter_ramp_, false);
    READ_PARAM(bool, "use_opencl_point_filters", use_opencl_point_filters_, true);
    READ_PARAM(bool, "debug", debug, false);
    READ_PARAM(double, "transform_tolerance", transform_tolerance_, 0.5);
    READ_PARAM(bool, "is_remove_ground", is_remove_ground_, false);
    READ_PARAM(double, "ground_thresh", ground_thresh_, 0.05);
    READ_PARAM(double, "ground_curvature_threshold", ground_curvature_threshold_, 0.05);
    READ_PARAM(double, "voxel_grid_size", voxel_grid_size_, 0.05);
    READ_PARAM(double, "diff_distance_threshold", diff_distance_threshold_,
               0.05);
    READ_PARAM(double, "ramp_voxel_grid_size", ramp_voxel_grid_size_, 0.1);
    READ_PARAM(double, "ror_radius", ror_radius_, 0.3);
    READ_PARAM(int, "ror_min_pts_", ror_min_pts_, 3);
    READ_PARAM(double, "base_max_x", base_max_x_, 1.5);
    READ_PARAM(double, "base_max_y", base_max_y_, 0.7);
    READ_PARAM(double, "base_min_y", base_min_y_, -0.7);

    // PMF parameters (tune per sensor / mounting height)
    READ_PARAM(double, "pmf_cell_size", pmf_cell_size_, 0.2);
    READ_PARAM(int, "pmf_max_window_size", pmf_max_window_size_, 20);
    READ_PARAM(double, "pmf_slope", pmf_slope_, 0.1);
    READ_PARAM(double, "pmf_initial_distance", pmf_initial_distance_, 0.05);
    READ_PARAM(double, "pmf_max_distance", pmf_max_distance_, 0.2);

    // Curvature ground removal parameters
    READ_PARAM(int, "curvature_k_search", curvature_k_search_, 30);

    nav2_util::declare_parameter_if_not_declared(
        node, "blind_area_min_point",
        rclcpp::ParameterValue(std::vector<double>{-2.0, -2.0, -0.2}));
    node->get_parameter("blind_area_min_point", blind_area_min_point_);

    nav2_util::declare_parameter_if_not_declared(
        node, "blind_area_max_point",
        rclcpp::ParameterValue(std::vector<double>{0.6, 0.35, 2.0}));
    node->get_parameter("blind_area_max_point", blind_area_max_point_);

    nav2_util::declare_parameter_if_not_declared(
        node, "roi_min_point",
        rclcpp::ParameterValue(std::vector<double>{-1.0, -0.6, 0.0}));
    node->get_parameter("roi_min_point", roi_min_point_);

    nav2_util::declare_parameter_if_not_declared(
        node, "roi_max_point",
        rclcpp::ParameterValue(std::vector<double>{1.0, 0.6, 2.0}));
    node->get_parameter("roi_max_point", roi_max_point_);

    nav2_util::declare_parameter_if_not_declared(
        node, "rectangles", rclcpp::ParameterValue(std::vector<string>{""}));
    std::vector<string> rectangles_string;

    node->get_parameter("rectangles", rectangles_string);

    for (auto source : rectangles_string) {
      Rectangle rectangle;
      READ_PARAM(double, source + ".x_min", rectangle.x_min, 0.0);
      READ_PARAM(double, source + ".x_max", rectangle.x_max, 0.0);
      READ_PARAM(double, source + ".y_min", rectangle.y_min, 0.0);
      READ_PARAM(double, source + ".y_max", rectangle.y_max, 0.0);
      READ_PARAM(double, source + ".z_min", rectangle.z_min, 0.0);
      READ_PARAM(double, source + ".z_max", rectangle.z_max, 0.0);
      rectangle_array_.push_back(rectangle);
    }
  }

 private:
};

#endif