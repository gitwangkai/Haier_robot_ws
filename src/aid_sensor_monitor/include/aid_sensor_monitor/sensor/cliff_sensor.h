#ifndef _AID_SENSOR_MONITOR_BASE_CLIFF_SENSOR_H
#define _AID_SENSOR_MONITOR_BASE_CLIFF_SENSOR_H

#include <rclcpp/rclcpp.hpp>
#include <aid_robot_msgs/msg/bool_sensor.hpp>


#include "base/common_base.h"


class CliffSensor : public CommonBase{
public:
    CliffSensor(void);
    virtual ~CliffSensor(void);

private:
    void BaseInit(void);   
    void CliffDataCallBack(const aid_robot_msgs::msg::BoolSensor::SharedPtr msg);

protected:
    rclcpp::Subscription<aid_robot_msgs::msg::BoolSensor>::SharedPtr cliff_sub_;
};
























#endif


