#ifndef _AID_SENSOR_MONITOR_BASE_ULTRASONIC_SENSOR_H
#define _AID_SENSOR_MONITOR_BASE_ULTRASONIC_SENSOR_H

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/range.hpp>


#include "base/common_base.h"


class UltrasonicSensor : public CommonBase{
public:
    UltrasonicSensor(void);
    virtual ~UltrasonicSensor(void); 
private:
    void BaseInit(void);  
    void UltrasonicDataCallBack(const sensor_msgs::msg::Range::SharedPtr msg);

protected:
    rclcpp::Subscription<sensor_msgs::msg::Range>::SharedPtr ultrasonic_sub_;
};
























#endif


