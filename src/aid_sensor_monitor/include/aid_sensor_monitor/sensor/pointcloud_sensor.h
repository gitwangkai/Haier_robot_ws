#ifndef _AID_SENSOR_MONITOR_BASE_POINTCLOUD_SENSOR_H
#define _AID_SENSOR_MONITOR_BASE_POINTCLOUD_SENSOR_H

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud.hpp>


#include "base/common_base.h"


class PointCloudSensor : public CommonBase{
public:
    PointCloudSensor(void);
    virtual ~PointCloudSensor(void);
  
private:
    void BaseInit(void); 
    void PointCloudDataCallBack(const sensor_msgs::msg::PointCloud::SharedPtr msg);

protected:
    rclcpp::Subscription<sensor_msgs::msg::PointCloud>::SharedPtr pointcloud_sub_;
};
























#endif


