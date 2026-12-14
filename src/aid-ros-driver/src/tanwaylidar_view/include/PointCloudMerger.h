#pragma once
#include <mutex>

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include "ILidarDevice.h"  

namespace tanway{
class PointCloudMerger : public LidarObserver {
private:  
    std::mutex m_dataMutex;
    UserPointCloud m_mergedCloud;
    std::atomic<uint64_t> m_stampPrevious{0};  // 原子时间戳  //单位us
    const uint64_t m_timeDiffMs = 95;  //单位ms  该默认值测试时使用4618000

    //添加点云
    void AddPointCloud(const UserPointCloud& cloud)
    {
        m_stampPrevious = cloud.header.stamp;
        m_mergedCloud += cloud;

    }
    //发布点云
    void PublishPointCloud()
    {
#ifdef USE_FOR_ROS
        sensor_msgs::PointCloud2 rosPointCloud;
        pcl::toROSMsg(m_mergedCloud, rosPointCloud);
        rosPointCloud.header.stamp = ros::Time::now();
        rosPointCloud.header.frame_id = m_launchConfig.m_frameID;
        m_rosPublisher.publish(rosPointCloud);

#elif USE_FOR_ROS2
		sensor_msgs::msg::PointCloud2 rosPointCloud;
		pcl::toROSMsg(m_mergedCloud, rosPointCloud); // convert between PCL and ROS datatypes
        rosPointCloud.header.stamp = rclcpp::Time();
        rosPointCloud.header.frame_id = m_launchConfig.m_frameID;
        m_rosPublisher->publish(rosPointCloud);

#endif
        m_mergedCloud.clear();
    }

public:
    using LidarObserver::LidarObserver;

    void OnPointCloud(const LidarInfo& lidarInfo, 
                     const UserPointCloud& cloud) override {
        std::lock_guard<std::mutex> data_lock(m_dataMutex); 
        //std::cout << "lidar id:" << lidarInfo.lidarID << std::endl; 
        if (m_mergedCloud.empty()) 
        {
            AddPointCloud(cloud);
            return;
        }
        
        uint64_t stamp_now = cloud.header.stamp;
        uint64_t time_diff = static_cast<uint64_t>(std::llabs(stamp_now - m_stampPrevious.load()) / 1000); // ms
        //std::cout << "time diff:" << time_diff <<" now time:" << stamp_now/1000 << " previous time:" << m_stampPrevious/1000 << std::endl;
        
        if(time_diff < m_timeDiffMs)  //单位ms
        {
            m_mergedCloud += cloud;
            // std::cout << "Publish two lidar cloud:" << m_mergedCloud.size() << std::endl;
            // std::cout << "------------------------------------------------" << std::endl;
            PublishPointCloud();
        }
        else{
            // std::cout << "Miss one lidar data:" << m_mergedCloud.size() << std::endl;
            // std::cout << "------------------------------------------------" << std::endl;
            PublishPointCloud();
            AddPointCloud(cloud);
        }
    }
};
}  // namespace tanway