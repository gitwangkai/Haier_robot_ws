
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <std_srvs/srv/trigger.hpp>

#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/static_transform_broadcaster.h>
#include <tf2_sensor_msgs/tf2_sensor_msgs.hpp>
#include <tf2_eigen/tf2_eigen.hpp>

#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_types.h>
#include <pcl/point_cloud.h>
#include <pcl/filters/passthrough.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/registration/icp.h>

#include <Eigen/Dense>
#include <mutex>
#include <optional>
#include <yaml-cpp/yaml.h> 
#include <filesystem>

class DualDepthCalibrator : public rclcpp::Node {
public:
  DualDepthCalibrator()
  : Node("dual_depth_calibrator"),
    tf_buffer_(this->get_clock()),
    tf_listener_(tf_buffer_)
  {
    // Parameters
    cam1_points_topic_ = this->declare_parameter<std::string>("cam1_points", "/aurora_2/points2");
    cam2_points_topic_ = this->declare_parameter<std::string>("cam2_points", "/aurora_1/points2");
    base_frame_        = this->declare_parameter<std::string>("base_frame", "base_footprint");
    cam1_frame_        = this->declare_parameter<std::string>("cam1_frame", "depth_camera_link_2");
    cam2_frame_        = this->declare_parameter<std::string>("cam2_frame", "depth_camera_link");
    z_min_             = this->declare_parameter<double>("z_min", 0.4);
    z_max_             = this->declare_parameter<double>("z_max", 0.8);
    leaf_size_         = this->declare_parameter<double>("voxel_leaf", 0.001);
    max_corr_dist_     = this->declare_parameter<double>("icp_max_corr", 0.01);
    icp_iter_          = this->declare_parameter<int>("icp_iter", 100);
    fitness_threshold_ = this->declare_parameter<double>("fitness_threshold", 0.02); // m^2

    const auto default_yaml = getDefaultConfigPath("down_rgbd2_extrinsic.yaml");
    save_yaml_path_    = this->declare_parameter<std::string>("save_yaml", default_yaml); // e.g. "/tmp/rgbd2_extrinsic.yaml"
    publish_static_tf_ = this->declare_parameter<bool>("publish_static_tf", false);
    auto_restart_tf_   = this->declare_parameter<bool>("auto_restart_tf", true);
    tf_restart_script_ = this->declare_parameter<std::string>("tf_restart_script", "restart_tf_loader.sh");

    using std::placeholders::_1;
    sub1_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
      cam1_points_topic_, rclcpp::SensorDataQoS(),
      std::bind(&DualDepthCalibrator::cam1Cb, this, _1));
    sub2_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
      cam2_points_topic_, rclcpp::SensorDataQoS(),
      std::bind(&DualDepthCalibrator::cam2Cb, this, _1));

    srv_ = this->create_service<std_srvs::srv::Trigger>(
      "calibrate_down_rgbd",
      std::bind(&DualDepthCalibrator::onCalibrate, this, std::placeholders::_1, std::placeholders::_2));

    if (publish_static_tf_) {
      static_broadcaster_ = std::make_shared<tf2_ros::StaticTransformBroadcaster>(this);
    }
    if (publish_static_tf_ && !save_yaml_path_.empty()) {
      if (loadYamlAndPublish(save_yaml_path_)) {
        RCLCPP_INFO(get_logger(), "Loaded calibration from %s", save_yaml_path_.c_str());
      } else {
        RCLCPP_WARN(get_logger(), "No valid calibration file at %s", save_yaml_path_.c_str());
      }
    }
    RCLCPP_INFO(get_logger(), "dual_depth_calibrator started. Waiting for point clouds...");
  }

private:
  static std::string getDefaultConfigPath(const std::string& filename)
  {
    const char *colcon_prefix_path = std::getenv("COLCON_PREFIX_PATH");
    if (colcon_prefix_path != nullptr) {
      std::string first_path(colcon_prefix_path);
      auto separator_pos = first_path.find(':');
      if (separator_pos != std::string::npos) {
        first_path = first_path.substr(0, separator_pos);
      }
      std::filesystem::path install_path(first_path);
      if (!install_path.empty()) {
        auto config_path = install_path.parent_path() / "config" / filename;
        return config_path.string();
      }
    }
    return std::string("/home/dongfang/code/aidbot_sim_ws/config/") + filename;
  }
  void cam1Cb(const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
    std::lock_guard<std::mutex> lock(mutex_);
    pc1_ = *msg;
  }
  void cam2Cb(const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
    std::lock_guard<std::mutex> lock(mutex_);
    pc2_ = *msg;
  }

  bool loadYamlAndPublish(const std::string& path) {
    try {
      YAML::Node node = YAML::LoadFile(path);
      if (!node["translation"] || !node["rotation_xyzw"]) {
        return false;
      }
      auto t = node["translation"].as<std::vector<double>>();
      auto q = node["rotation_xyzw"].as<std::vector<double>>();
      if (t.size() != 3 || q.size() != 4) return false;

      geometry_msgs::msg::TransformStamped tf;
      tf.header.stamp = now();
      tf.header.frame_id = node["base_frame"].as<std::string>(base_frame_);
      tf.child_frame_id = node["child_frame_calibrated"].as<std::string>(cam2_frame_ + "_calibrated");
      tf.transform.translation.x = t[0];
      tf.transform.translation.y = t[1];
      tf.transform.translation.z = t[2];
      tf.transform.rotation.x = q[0];
      tf.transform.rotation.y = q[1];
      tf.transform.rotation.z = q[2];
      tf.transform.rotation.w = q[3];

      static_broadcaster_->sendTransform(tf);
      return true;
    } catch (const std::exception& e) {
      RCLCPP_ERROR(get_logger(), "Failed to load calibration yaml: %s", e.what());
      return false;
    }
  }

  bool getTF(const std::string& target, const std::string& source, geometry_msgs::msg::TransformStamped& out) {
    try {
      out = tf_buffer_.lookupTransform(target, source, tf2::TimePointZero);
      return true;
    } catch (const tf2::TransformException& ex) {
      RCLCPP_WARN(get_logger(), "TF lookup failed %s->%s: %s", target.c_str(), source.c_str(), ex.what());
      return false;
    }
  }

  pcl::PointCloud<pcl::PointXYZ>::Ptr toPCLandCrop(const sensor_msgs::msg::PointCloud2& in_base) {
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>());
    pcl::fromROSMsg(in_base, *cloud);

    // Crop by z in base frame
    pcl::PassThrough<pcl::PointXYZ> pass;
    pass.setInputCloud(cloud);
    pass.setFilterFieldName("z");
    pass.setFilterLimits(z_min_, z_max_);
    pcl::PointCloud<pcl::PointXYZ>::Ptr cropped(new pcl::PointCloud<pcl::PointXYZ>());
    pass.filter(*cropped);

    // Downsample
    pcl::VoxelGrid<pcl::PointXYZ> vg;
    vg.setInputCloud(cropped);
    vg.setLeafSize(leaf_size_, leaf_size_, leaf_size_);
    pcl::PointCloud<pcl::PointXYZ>::Ptr ds(new pcl::PointCloud<pcl::PointXYZ>());
    vg.filter(*ds);

    return ds;
  }

  // Main service callback: run one-shot calibration
  void onCalibrate(const std::shared_ptr<std_srvs::srv::Trigger::Request> /*req*/,
                   std::shared_ptr<std_srvs::srv::Trigger::Response> resp) {
    sensor_msgs::msg::PointCloud2 pc1, pc2;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (!pc1_.has_value() || !pc2_.has_value()) {
        resp->success = false;
        resp->message = "Point clouds not received yet";
        return;
      }
      pc1 = *pc1_;
      pc2 = *pc2_;
    }

    // Transform both clouds to base_link
    geometry_msgs::msg::TransformStamped T_base_cam1, T_base_cam2;
    if (!getTF(base_frame_, cam1_frame_, T_base_cam1) || !getTF(base_frame_, cam2_frame_, T_base_cam2)) {
      resp->success = false;
      resp->message = "TF not available";
      return;
    }

    sensor_msgs::msg::PointCloud2 pc1_in_base, pc2_in_base;
    try {
      tf2::doTransform(pc1, pc1_in_base, T_base_cam1);
      tf2::doTransform(pc2, pc2_in_base, T_base_cam2);
    } catch (const std::exception& e) {
      resp->success = false;
      resp->message = std::string("Transform point cloud failed: ") + e.what();
      return;
    }

    // Crop + Downsample
    auto cloud1 = toPCLandCrop(pc1_in_base);
    auto cloud2 = toPCLandCrop(pc2_in_base);

    if (cloud1->empty() || cloud2->empty()) {
      resp->success = false;
      resp->message = "Cropped/downsampled clouds are empty. Adjust z_min/z_max or ensure scene overlap.";
      return;
    }

    // ICP: align cam2 -> cam1 in base frame
    pcl::IterativeClosestPoint<pcl::PointXYZ, pcl::PointXYZ> icp;
    icp.setInputSource(cloud2);
    icp.setInputTarget(cloud1);
    icp.setMaximumIterations(icp_iter_);
    icp.setMaxCorrespondenceDistance(max_corr_dist_);
    icp.setTransformationEpsilon(1e-9);
    icp.setEuclideanFitnessEpsilon(1e-9);

    pcl::PointCloud<pcl::PointXYZ> aligned;
    icp.align(aligned); // Identity as initial guess (since already in base)

    if (!icp.hasConverged()) {
      resp->success = false;
      resp->message = "ICP did not converge.";
      return;
    }

    double fitness = icp.getFitnessScore();
    Eigen::Matrix4f T_icp = icp.getFinalTransformation(); // base frame

    RCLCPP_INFO(get_logger(), "ICP converged. fitness=%.6f", fitness);
    RCLCPP_INFO(get_logger(), "T_icp (base):\n%f %f %f %f\n%f %f %f %f\n%f %f %f %f\n%f %f %f %f",
                T_icp(0,0),T_icp(0,1),T_icp(0,2),T_icp(0,3),
                T_icp(1,0),T_icp(1,1),T_icp(1,2),T_icp(1,3),
                T_icp(2,0),T_icp(2,1),T_icp(2,2),T_icp(2,3),
                T_icp(3,0),T_icp(3,1),T_icp(3,2),T_icp(3,3));

    if (fitness > fitness_threshold_) {
      RCLCPP_WARN(get_logger(), "Fitness %.6f worse than threshold %.6f — result may be unreliable.", fitness, fitness_threshold_);
    }

    // Current base->rgbd2
    Eigen::Isometry3d T_base_rgbd2_curr = tf2::transformToEigen(T_base_cam2);

    // Correction in base frame (apply to cloud2 to align to cam1): T_icp
    // So corrected extrinsic:
    //   T_base_rgbd2_corrected = T_icp * T_base_rgbd2_curr
    Eigen::Isometry3d T_icp_base = Eigen::Isometry3d(T_icp.cast<double>());
    Eigen::Isometry3d T_base_rgbd2_corr = T_icp_base * T_base_rgbd2_curr;



    geometry_msgs::msg::TransformStamped T_cam_depth;
    if (!getTF("rgbd_camera_link", cam2_frame_, T_cam_depth)) {
      resp->success = false;
      resp->message = "TF base->rgbd_link1 not available";
      return;
    }
    Eigen::Isometry3d T_camlink_rgbd1 = tf2::transformToEigen(T_cam_depth);

    // 求 base->rgbd_camera_link
    Eigen::Isometry3d T_base_camlink =
        T_base_rgbd2_corr * T_camlink_rgbd1.inverse();

    // 转换成 xyz + rpy
    Eigen::Vector3d t = T_base_camlink.translation();
    Eigen::Vector3d rpy = T_base_camlink.rotation().eulerAngles(0,1,2);

    std::ostringstream urdf_joint;
    urdf_joint << "<joint name=\"depth_down_camera_chassis_joint\" type=\"fixed\">\\n";
    urdf_joint << "  <parent link=\"base_footprint\"/>\\n";
    urdf_joint << "  <child link=\"rgbd_camera_link\"/>\\n";
    urdf_joint << "  <origin xyz=\""
              << t.x() << " " << t.y() << " " << t.z()
              << "\" rpy=\""
              << rpy[0] << " " << rpy[1] << " " << rpy[2]
              << "\"/>\\n";
    urdf_joint << "</joint>\\n";
    urdf_joint << "<link name=\"rgbd_camera_link\"/>\\n";

    RCLCPP_INFO(this->get_logger(), "Generated URDF joint: \\n%s", urdf_joint.str().c_str());
    // Publish static TF base->rgbd_link2_calibrated
    geometry_msgs::msg::TransformStamped T_out;
    T_out.header.stamp = now();
    T_out.header.frame_id = base_frame_;
    T_out.child_frame_id = "rgbd_camera_link";
    T_out.transform = tf2::eigenToTransform(T_base_camlink).transform;
    if (publish_static_tf_) {
      static_broadcaster_->sendTransform(T_out);
      RCLCPP_INFO(get_logger(), "Published corrected TF: %s -> %s", base_frame_.c_str(), T_out.child_frame_id.c_str());
    }

    // Optionally save YAML
    if (!save_yaml_path_.empty()) {
      saveYaml(save_yaml_path_, T_base_camlink, fitness);
      if (auto_restart_tf_) {
        triggerTfRestart();
      }
    }

    resp->success = true;
    std::ostringstream oss;
    oss << "Done. fitness=" << fitness << ", corrected child='" << T_out.child_frame_id << "'";
    resp->message = oss.str();
  }

  void triggerTfRestart() {
    RCLCPP_INFO(get_logger(), "Triggering TF restart via: %s", tf_restart_script_.c_str());
    int ret = std::system(tf_restart_script_.c_str());
    if (ret != 0) {
      RCLCPP_WARN(get_logger(), "TF restart script exited with code: %d", ret);
    }
  }

  void saveYaml(const std::string& path, const Eigen::Isometry3d& T, double fitness) {
    std::ofstream ofs(path);
    if (!ofs) return;
    Eigen::Quaterniond q(T.rotation());
    Eigen::Vector3d rpy = T.rotation().eulerAngles(0, 1, 2); // RPY (X=roll, Y=pitch, Z=yaw)

    ofs << "base_frame: " << base_frame_ << "\n";
    ofs << "child_frame: " << cam2_frame_ << "\n";
    ofs << "child_frame_calibrated: " << std::string("rgbd_camera_link") << "\n";
    ofs << "translation: [" << T.translation().x() << ", " << T.translation().y() << ", " << T.translation().z() << "]\n";
    ofs << "rotation_xyzw: [" << q.x() << ", " << q.y() << ", " << q.z() << ", " << q.w() << "]\n";
    ofs << "rpy: [" << rpy[0] << ", " << rpy[1] << ", " << rpy[2] << "]\n";
    ofs << "icp_fitness: " << fitness << "\n";
  }

private:
  // Params
  std::string cam1_points_topic_, cam2_points_topic_;
  std::string base_frame_, cam1_frame_, cam2_frame_;
  double z_min_, z_max_;
  double leaf_size_;
  double max_corr_dist_;
  int icp_iter_;
  double fitness_threshold_;
  std::string save_yaml_path_;
  bool publish_static_tf_;
  bool auto_restart_tf_;
  std::string tf_restart_script_;

  // Subs
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub1_, sub2_;

  // TF
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  std::shared_ptr<tf2_ros::StaticTransformBroadcaster> static_broadcaster_;

  // Data
  std::mutex mutex_;
  std::optional<sensor_msgs::msg::PointCloud2> pc1_;
  std::optional<sensor_msgs::msg::PointCloud2> pc2_;

  // Service
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr srv_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<DualDepthCalibrator>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
