#ifndef _AID_SENSOR_MONITOR_BASE_POINTCLOUD2_SENSOR_H
#define _AID_SENSOR_MONITOR_BASE_POINTCLOUD2_SENSOR_H

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>


#include "base/common_base.h"


class PointCloud2Sensor : public CommonBase{
public:
    PointCloud2Sensor(void);
    virtual ~PointCloud2Sensor(void);
  
private:
    void BaseInit(void); 
    void PointCloud2DataCallBack(const sensor_msgs::msg::PointCloud2::SharedPtr msg);

protected:
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr pointcloud2_sub_;
};
























#endif


