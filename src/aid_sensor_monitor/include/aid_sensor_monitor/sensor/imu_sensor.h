#ifndef _AID_SENSOR_MONITOR_BASE_IMU_SENSOR_H
#define _AID_SENSOR_MONITOR_BASE_IMU_SENSOR_H

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>


#include "base/common_base.h"


class ImuSensor : public CommonBase{
public:
    ImuSensor(void);
    virtual ~ImuSensor(void);
  
private:
    void BaseInit(void);   
    void ImuDataCallBack(const sensor_msgs::msg::Imu::SharedPtr msg);

protected:
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
};
























#endif


