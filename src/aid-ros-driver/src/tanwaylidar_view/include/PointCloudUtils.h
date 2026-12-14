#ifndef POINTCLOUD_UTILS_H
#define POINTCLOUD_UTILS_H
#ifdef USE_FOR_ROS
#include <ros/ros.h>
#include <sensor_msgs/point_cloud2_iterator.h>
#endif
#include "user_define.h"
#include "ILidarDevice.h"
#include "ILidarAlgo.h"
#include "LaunchConfig.h"
#include "spdlogger_init.h"
namespace tanway{
#ifdef DISABLE_PCL_ROS
//将点云转换为ros msg
void ConvertToPointCloud2(const UserPointCloud& pcl_cloud, 
                                sensor_msgs::PointCloud2& ros_cloud, 
                                int lidarType = 21, bool is_rawPointTimeSec = false);
#endif

//设置雷达参数
void ConfigureLidar(const std::unique_ptr<ILidarDevice>& lidar, 
                    const LaunchConfig& launchConfig,
                    const std::unique_ptr<ILidarAlgo>& algo);

//将ros节点参数记录log中
void LogAllParameters(
#ifdef USE_FOR_ROS
    ros::NodeHandle& nh_private
#elif USE_FOR_ROS2
    rclcpp::Node::SharedPtr node
#endif
);

} // namespace tanway
#endif // POINTCLOUD_UTILS_H
