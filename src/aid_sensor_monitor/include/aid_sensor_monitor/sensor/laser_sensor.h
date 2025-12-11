#ifndef _AID_SENSOR_MONITOR_BASE_LASER_SENSOR_H
#define _AID_SENSOR_MONITOR_BASE_LASER_SENSOR_H

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>


#include "base/common_base.h"


class LaserSensor : public CommonBase{
public:
    LaserSensor(void);
    virtual ~LaserSensor(void);

private:
    void BaseInit(void);   
    void LaserDataCallBack(const sensor_msgs::msg::LaserScan::SharedPtr msg);

protected:
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr laser_sub_;
};
























#endif


