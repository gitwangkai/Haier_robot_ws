#ifndef _AID_SENSOR_MONITOR_BASE_ODOM_SENSOR_H
#define _AID_SENSOR_MONITOR_BASE_ODOM_SENSOR_H

#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>


#include "base/common_base.h"


class OdomSensor : public CommonBase{
public:
    OdomSensor(void);
    virtual ~OdomSensor(void);

private:
    void BaseInit(void);   
    void OdomDataCallBack(const nav_msgs::msg::Odometry::SharedPtr msg);

protected:
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
};
























#endif


