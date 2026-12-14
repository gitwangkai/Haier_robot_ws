
#pragma once
#include "user_define.h"
#include "LaunchConfig.h"

#ifdef USE_FOR_ROS
#include <ros/ros.h>
#include <ros/package.h>
#include <ros/console.h>
#include <sensor_msgs/Imu.h>
#include <std_msgs/String.h>
#include "tanwaylidar_view/DIFString.h"
#include "tanwaylidar_view/UDPPackage.h"
#ifndef DISABLE_PCL_ROS
#include <pcl_conversions/pcl_conversions.h>
#endif


#elif USE_FOR_ROS2
#include <rclcpp/rclcpp.hpp>
#include "std_msgs/msg/header.hpp"
#include "std_msgs/msg/string.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include <pcl_conversions/pcl_conversions.h>

#endif

#include "utils.h"
#include "PointCloudUtils.h"
namespace tanway {
class LidarObserver : public ILidarObserver
{
public:
    LidarObserver(void* node, LaunchConfig& config);
	void OnPointCloud(const LidarInfo &lidarInfo, const UserPointCloud &pointCloud) override;
	void OnIMU(const LidarInfo &lidarInfo, const IMUData &imu) override;

	void OnException(const LidarInfo &lidarInfo, const Exception &e) override;
	
	void OnDeviceInfoFrame(const LidarInfo &lidarInfo, const DeviceInfoFrame &deviceInfoFrame) override;
	
	void OnParsePcapProcess(const LidarInfo &lidarInfo, int process, uint64_t frame, uint64_t stamp) override{};
	void OnRawPacket(const UDPPackage::Ptr &udp) override;
	
protected:
#ifdef USE_FOR_ROS
    ros::Publisher m_rosPublisher;
    ros::Publisher m_rosIMUPublisher;
    ros::Publisher m_rosDIFPublisher;
    ros::Publisher m_rosUDPPublisher;
#elif USE_FOR_ROS2
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr m_rosPublisher;
    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr m_rosIMUPublisher;
#endif
    LaunchConfig& m_launchConfig;
};
} // namespace tanway
