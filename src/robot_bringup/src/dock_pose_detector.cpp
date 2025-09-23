#include <pcl/common/common.h>
#include <pcl/common/intersections.h>
#include <pcl/common/transforms.h>
#include <pcl/filters/extract_indices.h>
#include <pcl/kdtree/kdtree.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/registration/icp.h>
#include <pcl/segmentation/extract_clusters.h>
#include <pcl/segmentation/sac_segmentation.h>
#include <pcl_conversions/pcl_conversions.h>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>

struct VShapeInfo {
  pcl::PointXYZ vertex;  // V形顶点坐标
  double yaw;
  Eigen::Vector3f direction1;  // 第一条直线方向
  Eigen::Vector3f direction2;  // 第二条直线方向
  float angle;                 // 两条直线夹角(度)
};

class OptimizedVShapeDetector : public rclcpp::Node {
 public:
  OptimizedVShapeDetector() : Node("optimized_v_shape_detector") {
    // 参数声明
    this->declare_parameter("theta", 1.754);            // V字形夹角(弧度)
    this->declare_parameter("L", 0.23);                 // V字形宽度(米)
    this->declare_parameter("cluster_tolerance", 0.1);  // 聚类距离阈值
    this->declare_parameter("min_cluster_size", 10);    // 最小聚类点数

    // 订阅激光雷达数据
    scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
        "/scan", 10,
        std::bind(&OptimizedVShapeDetector::scanCallback, this,
                  std::placeholders::_1));

    pose_pub_ = this->create_publisher<geometry_msgs::msg::PoseStamped>(
        "detected_dock_pose", 10);
    cloud_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
        "v_shape_cloud", 10);

    initializeReferenceCloud();
  }

 private:
  void initializeReferenceCloud() {
    double theta = this->get_parameter("theta").as_double();
    double L = this->get_parameter("L").as_double();
    theta_dock_ = theta;
    double H = L / 2 * tan(theta / 2);
    for (double d = 0; d <= H; d += 0.002) {
      pcl::PointXYZ left, right;
      left.x = d * cos(theta / 2);
      left.y = d * sin(theta / 2);  // Fixed missing denominator
      right.x = d * cos(theta / 2);
      right.y = -d * sin(theta / 2);  // Fixed missing denominator
      reference_cloud_.push_back(left);
      reference_cloud_.push_back(right);
    }
  }
  void publishCloud(const pcl::PointCloud<pcl::PointXYZ>::Ptr &cloud,
                    const rclcpp::Time &stamp, const std::string &frame_id) {
    sensor_msgs::msg::PointCloud2 cloud_msg;
    pcl::toROSMsg(*cloud, cloud_msg);
    cloud_msg.header.stamp = stamp;
    cloud_msg.header.frame_id = frame_id;
    cloud_pub_->publish(std::move(cloud_msg));
  }

  pcl::PointXYZ calPointCenter(
      const pcl::PointCloud<pcl::PointXYZ>::Ptr &cloud) {
    pcl::PointXYZ p_c;
    p_c.x = 0;
    p_c.y = 0;
    p_c.z = 0;
    for (auto p : cloud->points) {
      p_c.x += p.x;
      p_c.y += p.y;
      p_c.z += p.z;
    }

    p_c.x /= cloud->points.size();
    p_c.y /= cloud->points.size();
    p_c.z /= cloud->points.size();
    return p_c;
  }

  Eigen::Vector3f computeObtuseAngleBisector(
      const pcl::ModelCoefficients::Ptr &coefficients1,
      const pcl::ModelCoefficients::Ptr &coefficients2) {
    // 提取两条直线的方向向量
    Eigen::Vector3f v1(coefficients1->values[3], coefficients1->values[4],
                       coefficients1->values[5]);
    Eigen::Vector3f v2(coefficients2->values[3], coefficients2->values[4],
                       coefficients2->values[5]);

    // 归一化方向向量
    Eigen::Vector3f u1 = v1.normalized();
    Eigen::Vector3f u2 = v2.normalized();

    // 计算点积
    float dot = u1.dot(u2);

    // 处理平行情况
    if (std::abs(dot + 1.0f) < 1e-5f) {  // 反向平行（180°）
      Eigen::Vector3f ref(1, 0, 0);      // 参考向量
      Eigen::Vector3f bisector = u1.cross(ref);
      if (bisector.norm() < 1e-5f) {  // 若叉积为零，换参考向量
        ref = Eigen::Vector3f(0, 1, 0);
        bisector = u1.cross(ref);
      }
      return bisector.normalized();
    } else if (std::abs(dot - 1.0f) < 1e-5f) {  // 同向平行（0°）
      return Eigen::Vector3f::Zero();           // 无钝角，返回零向量
    }

    // 计算平分线方向
    Eigen::Vector3f bisector;
    if (dot < 0) {
      bisector = u1 + u2;  // 钝角平分线
    } else {
      bisector = u1 - u2;  // 钝角（补角）的平分线
    }

    // 归一化并返回结果
    if (bisector.norm() < 1e-5f) {
      return Eigen::Vector3f::Zero();  // 避免零向量归一化
    }
    return bisector.normalized();
  }
  VShapeInfo calculateVShapeInfo(
      const pcl::PointCloud<pcl::PointXYZ>::Ptr &cloud) {
    VShapeInfo result;
    result.angle = -1.0f;

    pcl::PointXYZ mid_point;
    // mid_point.x = (cloud->front().x + cloud->back().x)/2.0f;
    // mid_point.y = (cloud->front().y + cloud->back().y)/2.0f;
    // mid_point.z = (cloud->front().z + cloud->back().z)/2.0f;

    if (cloud->empty()) {
      std::cerr << "输入点云为空!" << std::endl;
      return result;
    }

    // 第一次直线拟合
    pcl::ModelCoefficients::Ptr coefficients1(new pcl::ModelCoefficients);
    pcl::PointIndices::Ptr inliers1(new pcl::PointIndices);

    pcl::SACSegmentation<pcl::PointXYZ> seg;
    seg.setOptimizeCoefficients(true);
    seg.setModelType(pcl::SACMODEL_LINE);
    seg.setMethodType(pcl::SAC_RANSAC);
    seg.setDistanceThreshold(0.02);
    seg.setInputCloud(cloud);
    seg.segment(*inliers1, *coefficients1);

    if (inliers1->indices.empty()) {
      std::cerr << "第一次直线拟合失败" << std::endl;
      return result;
    }

    // 提取剩余点云
    pcl::PointCloud<pcl::PointXYZ>::Ptr remaining_cloud(
        new pcl::PointCloud<pcl::PointXYZ>);
    pcl::PointCloud<pcl::PointXYZ>::Ptr line_cloud1(
        new pcl::PointCloud<pcl::PointXYZ>);
    pcl::PointCloud<pcl::PointXYZ>::Ptr line_cloud2(
        new pcl::PointCloud<pcl::PointXYZ>);
    pcl::ExtractIndices<pcl::PointXYZ> extract;
    extract.setInputCloud(cloud);
    extract.setIndices(inliers1);

    extract.setNegative(false);
    extract.filter(*line_cloud1);
    extract.setNegative(true);
    extract.filter(*remaining_cloud);

    if (remaining_cloud->size() < 10) {
      return result;
    }

    // 第二次直线拟合
    pcl::ModelCoefficients::Ptr coefficients2(new pcl::ModelCoefficients);
    pcl::PointIndices::Ptr inliers2(new pcl::PointIndices);

    seg.setInputCloud(remaining_cloud);
    seg.segment(*inliers2, *coefficients2);

    extract.setInputCloud(remaining_cloud);
    extract.setIndices(inliers2);
    extract.setNegative(false);
    extract.filter(*line_cloud2);

    if (inliers2->indices.empty()) {
      std::cerr << "第二次直线拟合失败" << std::endl;
      return result;
    }

    // 提取方向向量和直线上点
    Eigen::Vector3f line1_pt(coefficients1->values[0], coefficients1->values[1],
                             coefficients1->values[2]);

    Eigen::Vector3f line1_dir(coefficients1->values[3],
                              coefficients1->values[4],
                              coefficients1->values[5]);
    line1_dir.normalize();

    Eigen::Vector3f line2_pt(coefficients2->values[0], coefficients2->values[1],
                             coefficients2->values[2]);

    Eigen::Vector3f line2_dir(coefficients2->values[3],
                              coefficients2->values[4],
                              coefficients2->values[5]);
    line2_dir.normalize();

    result.direction1 = line1_dir;
    result.direction2 = line2_dir;

    // 计算两条直线的最短距离和交点
    Eigen::Vector3f cross = line1_dir.cross(line2_dir);
    float denom = cross.dot(cross);

    if (denom < 1e-6) {  // 直线几乎平行
      // 使用两条直线上最近的点对的中点作为近似顶点
      Eigen::Vector3f diff = line2_pt - line1_pt;
      float t1 = diff.dot(line1_dir);
      result.vertex.x = line1_pt.x() + t1 * line1_dir.x();
      result.vertex.y = line1_pt.y() + t1 * line1_dir.y();
      result.vertex.z = line1_pt.z() + t1 * line1_dir.z();
    } else {  // 直线相交
      Eigen::Vector3f diff = line2_pt - line1_pt;
      float t1 = diff.cross(line2_dir).dot(cross) / denom;

      result.vertex.x = line1_pt.x() + t1 * line1_dir.x();
      result.vertex.y = line1_pt.y() + t1 * line1_dir.y();
      result.vertex.z = line1_pt.z() + t1 * line1_dir.z();
    }

    // pcl::PointXYZ vertex, p1, p2;
    // p1 = calPointCenter(line_cloud1);
    // p2 = calPointCenter(line_cloud2);

    // mid_point.x = (p1.x + p2.x) / 2.0f;
    // mid_point.y = (p1.y + p2.y) / 2.0f;
    // mid_point.z = (p1.z + p2.z) / 2.0f;

    // vertex.x = -mid_point.x + result.vertex.x;
    // vertex.y = -mid_point.y + result.vertex.y;
    // vertex.z = -mid_point.z + result.vertex.z;

    auto vertex = computeObtuseAngleBisector(coefficients1, coefficients2);

    double yaw = atan2(vertex.y(), vertex.x());
    if (yaw < 0)
      result.yaw = yaw + 2 * M_PI;
    else
      result.yaw = yaw + M_PI;
    // std::cout << "angle: " << result.yaw << std::endl;

    // 计算夹角
    float dot_product = line1_dir.dot(line2_dir);
    dot_product = std::max(-1.0f, std::min(1.0f, dot_product));
    float angle_deg = std::acos(dot_product) * 180.0f / M_PI;
    result.angle = std::min(angle_deg, 180.0f - angle_deg);

    return result;
  }
  void publishPose(const VShapeInfo &v_shape_info, const rclcpp::Time &stamp,
                   const std::string &frame_id) {
    geometry_msgs::msg::PoseStamped pose_msg;
    pose_msg.header.stamp = stamp;
    pose_msg.header.frame_id = frame_id;
    pose_msg.pose.position.x = v_shape_info.vertex.x;
    pose_msg.pose.position.y = v_shape_info.vertex.y;
    pose_msg.pose.position.z = v_shape_info.vertex.z;

    pose_msg.pose.orientation.x = 0;
    pose_msg.pose.orientation.y = 0;
    pose_msg.pose.orientation.z = sin(v_shape_info.yaw / 2);
    pose_msg.pose.orientation.w = cos(v_shape_info.yaw / 2);
    pose_pub_->publish(std::move(pose_msg));
  }

  void scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg) {
    // 转换激光数据为PCL点云
    std::vector<pcl::PointCloud<pcl::PointXYZ>::Ptr> clusters;
    pcl::PointCloud<pcl::PointXYZ>::Ptr current_cluster(
        new pcl::PointCloud<pcl::PointXYZ>);
    double L = this->get_parameter("L").as_double();
    // 距离误差阈值，可按需调整
    const double distance_threshold = 0.04;

    for (size_t i = 0; i < msg->ranges.size(); ++i) {
      if (!std::isinf(msg->ranges[i])) {
        pcl::PointXYZ point;
        point.x =
            msg->ranges[i] * cos(msg->angle_min + i * msg->angle_increment);
        point.y =
            msg->ranges[i] * sin(msg->angle_min + i * msg->angle_increment);
        point.z = 0;

        if (!current_cluster->empty()) {
          // 计算当前点与上一个点的距离
          double distance = abs(msg->ranges[i] - msg->ranges[i - 1]);
          // 计算距离阈值

          double threshold = msg->ranges[i] * msg->angle_increment * 5;

          if (distance > threshold || std::isinf(msg->ranges[i])) {
            // std::cout << "distance: " << distance << std::endl;  // 打印距离
            // std::cout << "threshold: " << threshold << std::endl;  //
            // 打印阈值 若距离大于阈值，检查首尾距离是否约等于 L
            if (!current_cluster->empty()) {
              pcl::PointXYZ first_point = current_cluster->front();
              pcl::PointXYZ end_point = current_cluster->back();
              double first_last_distance = std::hypot(
                  first_point.x - end_point.x, first_point.y - end_point.y);
              // std::cout << "first_point: " << first_point.x << ", " <<
              // first_point.y << std::endl; std::cout << "end_point: " <<
              // end_point.x << ", " << end_point.y << std::endl; std::cout <<
              // "first_last_distance: " << first_last_distance << std::endl;
              // std::cout << "current_cluster size: " <<
              // current_cluster->size() << std::endl;
              if (fabs(first_last_distance - L) < distance_threshold) {
                clusters.push_back(current_cluster);
              }
            }
            current_cluster = pcl::PointCloud<pcl::PointXYZ>::Ptr(
                new pcl::PointCloud<pcl::PointXYZ>);
          }
        }
        current_cluster->push_back(point);
      }
    }
    // 处理最后一个簇
    if (!current_cluster->empty()) {
      pcl::PointXYZ first_point = current_cluster->front();
      pcl::PointXYZ last_point = current_cluster->back();
      double first_last_distance = std::hypot(first_point.x - last_point.x,
                                              first_point.y - last_point.y);
      if (fabs(first_last_distance - L) < distance_threshold) {
        clusters.push_back(current_cluster);
      }
    }
    // std::cout << "Number of clusters: " << clusters.size() << std::endl;

    // 在候选聚类中寻找最佳匹配
    if (!clusters.empty()) {
      int best_match_index = 0;
      double best_score = std::numeric_limits<double>::max();
      Eigen::Matrix4f best_transformation = Eigen::Matrix4f::Identity();

      for (size_t i = 0; i < clusters.size(); ++i) {
        // 使用ICP进行匹配
        VShapeInfo vinfo = calculateVShapeInfo(clusters[i]);

        // std::cout << "angle: " << vinfo.angle << std::endl;
        if (vinfo.angle < 0 ||
            abs(vinfo.angle - (M_PI - theta_dock_) * 180 / M_PI) > 7) {
          continue;
        }

        publishPose(vinfo, msg->header.stamp, msg->header.frame_id);

        // pcl::IterativeClosestPoint<pcl::PointXYZ, pcl::PointXYZ> icp;
        // icp.setInputSource(reference_cloud_.makeShared());
        // icp.setInputTarget(clusters[i]);

        // pcl::PointCloud<pcl::PointXYZ> aligned_cloud;
        // icp.align(aligned_cloud);

        // if (icp.hasConverged()) {
        //     double score = icp.getFitnessScore();
        //     if (score < best_score) { // Changed to look for minimum score
        //         best_score = score;
        //         best_transformation = icp.getFinalTransformation();
        //         best_match_index = i;
        //     }
        // }
      }

      //     // 发布最佳匹配位置
      //     geometry_msgs::msg::PoseStamped pose_msg;
      //     pose_msg.header = msg->header;
      //     pose_msg.pose.position.x = best_transformation(0,3);
      //     pose_msg.pose.position.y = best_transformation(1,3);
      //     pose_msg.pose.position.z = 0;

      //     double yaw = atan2(best_transformation(1,0),
      //     best_transformation(0,0)); pose_msg.pose.orientation.z =
      //     sin(yaw/2); pose_msg.pose.orientation.w = cos(yaw/2);
      //    // pose_pub_->publish(pose_msg);

      //     // 发布最佳匹配的点云
      //     pcl::PointCloud<pcl::PointXYZ>::Ptr v_shape_cloud(new
      //     pcl::PointCloud<pcl::PointXYZ>);
      //     pcl::transformPointCloud(reference_cloud_, *v_shape_cloud,
      //     best_transformation);

      // publishCloud(v_shape_cloud, msg->header.stamp, msg->header.frame_id);
    }
  }

  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_pub_;
  pcl::PointCloud<pcl::PointXYZ> reference_cloud_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_pub_;
  VShapeInfo best_vinfo_;
  float theta_dock_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<OptimizedVShapeDetector>());
  rclcpp::shutdown();
  return 0;
}