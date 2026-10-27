#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/u_int8.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/segmentation/sac_segmentation.h>
#include <pcl/point_types.h>
#include <pcl/point_cloud.h>
#include <yaml-cpp/yaml.h>
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <tf2_ros/static_transform_broadcaster.h>  // 改为静态TF广播器
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <filesystem>
#include <cstdlib>  // std::getenv for HAIER_WS / COLCON_PREFIX_PATH resolution

using namespace std::chrono_literals;

typedef pcl::PointXYZ PointType;

enum CalibState
{
    CALIB_STATE_NORMAL = 0,
    CALIB_STATE_RUN,
    CALIB_STATE_RGBD_SUCCESS,
    CALIB_STATE_RGBD_FAILED,
    CALIB_STATE_NO_RGBD_POINTCLOUD
};

class RgbdPosCalibNode : public rclcpp::Node
{
public:
    RgbdPosCalibNode() : Node("rgbd_pos_calib_node")
    {
        const auto default_tf_yaml = getDefaultConfigPath("up_rgbd2_extrinsic.yaml");
        // 参数声明
        this->declare_parameter<std::string>("rgbd_topic_name", "/aurora_2/points2");
        this->declare_parameter<double>("distance_threshold", 0.05);
        this->declare_parameter<double>("extrnal_x", 0.0568);
        this->declare_parameter<double>("extrnal_y", 0.046);
        this->declare_parameter<std::string>("camera_frame", "rgbd_camera_link_2");
        this->declare_parameter<std::string>("base_frame", "base_footprint");
        this->declare_parameter<std::string>("tfYamlPath", default_tf_yaml);
        this->declare_parameter<std::string>("start_calib_rgbd_sub_name", "/calibrate_up_rgbd");
        //this->declare_parameter<std::string>("start_calib_rgbd_sub_name", "/calibrate_down_rgbd");
        this->declare_parameter<std::string>("rgbd_pos_calib_status_pub_name", "/rgbd_calib_status");
        this->declare_parameter<bool>("publish_static_tf", false);
        this->declare_parameter<double>("min_valid_distance", 0.3);
        this->declare_parameter<double>("calib_timeout", 20.0);
        this->declare_parameter<bool>("auto_restart_tf", true);
        this->declare_parameter<std::string>("tf_restart_script", "restart_tf_loader.sh");


        // 获取参数
        extrnal_x_ = this->get_parameter("extrnal_x").as_double();
        extrnal_y_ = this->get_parameter("extrnal_y").as_double();
        rgbd_topic_name_ = this->get_parameter("rgbd_topic_name").as_string();
        distance_threshold_ = this->get_parameter("distance_threshold").as_double();
        camera_frame_ = this->get_parameter("camera_frame").as_string();
        base_frame_ = this->get_parameter("base_frame").as_string();
        tf_yaml_path_ = this->get_parameter("tfYamlPath").as_string();
        start_calib_topic_ = this->get_parameter("start_calib_rgbd_sub_name").as_string();
        calib_status_topic_ = this->get_parameter("rgbd_pos_calib_status_pub_name").as_string();
        publish_static_tf_ = this->get_parameter("publish_static_tf").as_bool();
        min_valid_distance_ = this->get_parameter("min_valid_distance").as_double();
        calib_timeout_ = this->get_parameter("calib_timeout").as_double();
        auto_restart_tf_ = this->get_parameter("auto_restart_tf").as_bool();
        tf_restart_script_ = this->get_parameter("tf_restart_script").as_string();

        // 创建发布者和订阅者
        calib_status_pub_ = this->create_publisher<std_msgs::msg::UInt8>(calib_status_topic_, 10);
        
        start_calib_srv_ = this->create_service<std_srvs::srv::Trigger>(
        start_calib_topic_,
        std::bind(&RgbdPosCalibNode::startCalibCallback, this, std::placeholders::_1, std::placeholders::_2));

        pointcloud_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
            rgbd_topic_name_, 1, 
            std::bind(&RgbdPosCalibNode::pointcloudCallback, this, std::placeholders::_1));

        if (publish_static_tf_) {
            static_tf_broadcaster_ = std::make_shared<tf2_ros::StaticTransformBroadcaster>(this);
        }

        // 初始化变量
        calib_count_ = 0;
        roll_ = 0.0; pitch_ = 0.0; yaw_ = 0.0; height_ = 0.0;
        need_calib_ = false;
        got_pointcloud_ = false;
        has_calibration_ = false;

        // 尝试加载已有的标定参数
        loadCalibrationParams();

        // 如果已有标定参数且启用静态TF发布，则立即发布静态TF
        if (has_calibration_ && publish_static_tf_) {
            publishStaticTf();
        }

        RCLCPP_INFO(this->get_logger(), "RGBD Position Calibration Node Started");
        if (has_calibration_) {
            RCLCPP_INFO(this->get_logger(), "Loaded existing calibration parameters");
        }
    }

private:
    static std::string getDefaultConfigPath(const std::string& filename)
    {
        const char *haier_ws = std::getenv("HAIER_WS");
        if (haier_ws != nullptr && *haier_ws != '\0') {
            return (std::filesystem::path(haier_ws) / "config" / filename).string();
        }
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
        // Workspace-relative fallback. The previous code hard-coded the factory tree
        // (/home/aidlux/Haier_robot_ws/config/); site values are in config/site_paths.yaml.
        return (std::filesystem::path("config") / filename).string();
    }
    void pointcloudCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
    {
        got_pointcloud_ = true;
        
        if (need_calib_) {
            auto now = this->now();
            double elapsed = (now - calib_start_time_).seconds();
            if (elapsed > calib_timeout_) {
                need_calib_ = false;
                std_msgs::msg::UInt8 status_msg;
                status_msg.data = CALIB_STATE_RGBD_FAILED;
                calib_status_pub_->publish(status_msg);

                RCLCPP_ERROR(this->get_logger(), 
                            "Calibration timeout (%.1f sec)!", elapsed);
                return;
            }
        } else {
            return;
        }

        // 转换点云数据
        pcl::PointCloud<pcl::PointXYZ> cloud;
        pcl::fromROSMsg(*msg, cloud);

        // 过滤距离过小的无效点
        pcl::PointCloud<pcl::PointXYZ> filtered_cloud;
        filtered_cloud.reserve(cloud.size());

        for (const auto &p : cloud.points) {
            // double dist = std::sqrt(p.x * p.x + p.y * p.y + p.z * p.z);
            if (abs(p.x) > min_valid_distance_ ||
                abs(p.y) > min_valid_distance_ ||
                abs(p.z) > min_valid_distance_) {
                filtered_cloud.push_back(p);
            }
        }

        if (filtered_cloud.empty()) {
            RCLCPP_WARN(this->get_logger(), 
                        "Filtered cloud empty (no points > %.3f m)", min_valid_distance_);
            return;
        }

        RCLCPP_DEBUG(this->get_logger(), 
                    "Filtered pointcloud: original=%zu, filtered=%zu", 
                    cloud.size(), filtered_cloud.size());

        // 平面分割
        pcl::ModelCoefficients::Ptr coefficients(new pcl::ModelCoefficients);
        pcl::PointIndices::Ptr inliers(new pcl::PointIndices);
        pcl::SACSegmentation<pcl::PointXYZ> seg;

        seg.setOptimizeCoefficients(true);
        seg.setModelType(pcl::SACMODEL_PLANE);
        seg.setMethodType(pcl::SAC_RANSAC);
        seg.setDistanceThreshold(distance_threshold_);
        seg.setInputCloud(filtered_cloud.makeShared());
        seg.segment(*inliers, *coefficients);

        if (inliers->indices.empty()) {
            RCLCPP_WARN(this->get_logger(), "No plane found in pointcloud");
            return;
        }
        if(coefficients->values[3] < 0) {
            coefficients->values[0] = -coefficients->values[0];
            coefficients->values[1] = -coefficients->values[1];
            coefficients->values[2] = -coefficients->values[2];
            coefficients->values[3] = -coefficients->values[3];

        }

        std::cout << "平面模型系数: "
            << coefficients->values[0] << " "
            << coefficients->values[1] << " "
            << coefficients->values[2] << " "
            << coefficients->values[3] << std::endl;
        if(coefficients->values[3] < 0.5) {
            return;
        }
        // 计算姿态
        if (std::isnormal(coefficients->values[0]) &&
            std::isnormal(coefficients->values[1]) &&
            std::isnormal(coefficients->values[2]) &&
            std::isnormal(coefficients->values[3])) {
            
            // 更新标定状态
            std_msgs::msg::UInt8 status_msg;
            status_msg.data = CALIB_STATE_RUN;
            calib_status_pub_->publish(status_msg);

            // 计算欧拉角
            Eigen::Vector3f ground_normal(
                coefficients->values[2],
                -coefficients->values[0],
                -coefficients->values[1]
            );

            Eigen::Vector3f euler_angle;
            estimatePitchRoll(ground_normal, euler_angle);

            // 平滑滤波
            if (calib_count_ == 0) {
                roll_ = euler_angle[0];
                pitch_ = euler_angle[1];
                yaw_ = euler_angle[2];
                height_ = coefficients->values[3];
            } else {
                roll_ = roll_ * 0.95 + euler_angle[0] * 0.05;
                pitch_ = pitch_ * 0.95 + euler_angle[1] * 0.05;
                yaw_ = yaw_ * 0.95 + euler_angle[2] * 0.05;
                height_ = height_ * 0.95 + coefficients->values[3] * 0.05;
            }

            calib_count_++;

            RCLCPP_INFO(this->get_logger(), "Calibration count: %d", calib_count_);
            RCLCPP_INFO(this->get_logger(), "Pitch: %.2f deg", pitch_ * 57.3);
            RCLCPP_INFO(this->get_logger(), "Roll: %.2f deg", roll_ * 57.3);
            RCLCPP_INFO(this->get_logger(), "Yaw: %.2f deg", yaw_ * 57.3);
            RCLCPP_INFO(this->get_logger(), "Height: %.3f m", height_);

            // 完成标定
            if (calib_count_ > 50) {
                saveCalibrationParams();
                
                status_msg.data = CALIB_STATE_RGBD_SUCCESS;
                calib_status_pub_->publish(status_msg);
                
                need_calib_ = false;
                calib_count_ = 0;
                has_calibration_ = true;
                
                // 标定完成后发布静态TF
                if (publish_static_tf_) {
                    publishStaticTf();
                }
                
                RCLCPP_INFO(this->get_logger(), "Calibration completed successfully!");
            }
        }
    }

    void startCalibCallback(const std::shared_ptr<std_srvs::srv::Trigger::Request> /*req*/,
                   std::shared_ptr<std_srvs::srv::Trigger::Response> resp)
    {

        if (!got_pointcloud_) {
            std_msgs::msg::UInt8 status_msg;
            status_msg.data = CALIB_STATE_NO_RGBD_POINTCLOUD;
            calib_status_pub_->publish(status_msg);
            RCLCPP_WARN(this->get_logger(), "No pointcloud data received");
            resp->success = false;
            resp->message = "Point clouds not received yet";
            return;
        }


        RCLCPP_INFO(this->get_logger(), "Starting RGBD position calibration");
        need_calib_ = true;
        calib_count_ = 0;
        calib_start_time_ = this->now();
        resp->success = true;
        resp->message = "calibration start";
        
    }

    void estimatePitchRoll(const Eigen::Vector3f& ground_normal, Eigen::Vector3f& euler_angle)
    {
        Eigen::Vector3f camera_vec(0.0f, 0.0f, 1.0f);
        Eigen::Matrix3f rotation;
        
        // 计算旋转矩阵
        Eigen::Vector3f v = camera_vec.cross(ground_normal);
        float cos_angle = camera_vec.dot(ground_normal);
        float k = 1.0f / (1.0f + cos_angle);
        
        rotation << v.x() * v.x() * k + cos_angle, v.x() * v.y() * k - v.z(), v.x() * v.z() * k + v.y(),
                    v.y() * v.x() * k + v.z(), v.y() * v.y() * k + cos_angle, v.y() * v.z() * k - v.x(),
                    v.z() * v.x() * k - v.y(), v.z() * v.y() * k + v.x(), v.z() * v.z() * k + cos_angle;

        // 提取欧拉角
        euler_angle[0] = std::atan2(rotation(2, 1), rotation(2, 2));  // roll
        euler_angle[1] = std::asin(-rotation(2, 0));                  // pitch
        euler_angle[2] = std::atan2(rotation(1, 0), rotation(0, 0));  // yaw
    }

    void loadCalibrationParams()
    {
        try {
            YAML::Node node = YAML::LoadFile(tf_yaml_path_);
            
            if (node["camera_calibration"]) {
                auto calib_node = node["camera_calibration"];
                
                if (calib_node["roll"] && calib_node["pitch"] && calib_node["yaw"] && calib_node["height"]) {
                    roll_ = calib_node["roll"].as<float>();
                    pitch_ = calib_node["pitch"].as<float>();
                    yaw_ = calib_node["yaw"].as<float>();
                    height_ = calib_node["height"].as<float>();
                    
                    has_calibration_ = true;
                    
                    RCLCPP_INFO(this->get_logger(), "Loaded calibration: roll=%.3f, pitch=%.3f, yaw=%.3f, height=%.3f",
                               roll_, pitch_, yaw_, height_);
                }
            }
        } catch (const YAML::BadFile&) {
            RCLCPP_WARN(this->get_logger(), "No existing calibration file found: %s", tf_yaml_path_.c_str());
        } catch (const std::exception& e) {
            RCLCPP_ERROR(this->get_logger(), "Error loading calibration file: %s", e.what());
        }
    }

    void saveCalibrationParams()
    {
        try {
            YAML::Node node;
            
            // 创建或加载现有配置文件
            try {
                node = YAML::LoadFile(tf_yaml_path_);
            } catch (const YAML::BadFile&) {
                RCLCPP_INFO(this->get_logger(), "Creating new calibration file");
            }

            // 保存标定参数
            node["camera_calibration"]["roll"] = roll_;
            node["camera_calibration"]["pitch"] = pitch_;
            node["camera_calibration"]["yaw"] = yaw_;
            node["camera_calibration"]["height"] = height_;
            node["camera_calibration"]["timestamp"] = this->now().seconds();

            // 写入文件
            std::ofstream fout(tf_yaml_path_);
            fout << node;
            fout.close();

            RCLCPP_INFO(this->get_logger(), "Calibration parameters saved to: %s", tf_yaml_path_.c_str());

            if (auto_restart_tf_) {
                triggerTfRestart();
            }

        } catch (const std::exception& e) {
            RCLCPP_ERROR(this->get_logger(), "Failed to save calibration parameters: %s", e.what());
        }
    }

    void triggerTfRestart()
    {
        RCLCPP_INFO(this->get_logger(), "Triggering TF restart via: %s", tf_restart_script_.c_str());
        int ret = std::system(tf_restart_script_.c_str());
        if (ret != 0) {
            RCLCPP_WARN(this->get_logger(), "TF restart script exited with code: %d", ret);
        }
    }

    void publishStaticTf()
    {
        if (!has_calibration_) {
            RCLCPP_WARN(this->get_logger(), "No calibration data available, cannot publish static TF");
            return;
        }

        geometry_msgs::msg::TransformStamped transform;
        transform.header.stamp = this->now();
        transform.header.frame_id = base_frame_;
        transform.child_frame_id = camera_frame_;

        // 设置平移
        transform.transform.translation.x = extrnal_x_;
        transform.transform.translation.y = extrnal_y_;
        transform.transform.translation.z = height_;


        tf2::Quaternion calibrated_rotation;
        calibrated_rotation.setRPY(roll_, pitch_, yaw_);
        tf2::Quaternion q = calibrated_rotation.inverse();
        q.normalize();
        
        transform.transform.rotation.x = q.x();
        transform.transform.rotation.y = q.y();
        transform.transform.rotation.z = q.z();
        transform.transform.rotation.w = q.w();

        // 发布静态TF（只发布一次）
        static_tf_broadcaster_->sendTransform(transform);

        RCLCPP_INFO(this->get_logger(), "Published static TF: %s to %s", 
                   base_frame_.c_str(), camera_frame_.c_str());
        RCLCPP_INFO(this->get_logger(), "Translation: (%.3f, %.3f, %.3f)", extrnal_x_, extrnal_y_, height_);
        RCLCPP_INFO(this->get_logger(), "Rotation: (%.3f, %.3f, %.3f, %.3f)", 
                   q.x(), q.y(), q.z(), q.w());
    }

    // 参数和变量
    std::string rgbd_topic_name_;
    std::string camera_frame_;
    std::string base_frame_;
    std::string tf_yaml_path_;
    std::string start_calib_topic_;
    std::string calib_status_topic_;
    std::string tf_restart_script_;
    bool auto_restart_tf_;
    
    double distance_threshold_;
    int calib_count_;
    float roll_, pitch_, yaw_, height_, extrnal_x_, extrnal_y_;
    bool need_calib_;
    bool got_pointcloud_;
    bool has_calibration_;
    bool publish_static_tf_; 
    double min_valid_distance_;
    double calib_timeout_;
    rclcpp::Time calib_start_time_;   // 标定启动时间

    // ROS2组件
    rclcpp::Publisher<std_msgs::msg::UInt8>::SharedPtr calib_status_pub_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr start_calib_srv_;
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr pointcloud_sub_;
    std::shared_ptr<tf2_ros::StaticTransformBroadcaster> static_tf_broadcaster_;  // 改为静态广播器
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<RgbdPosCalibNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}