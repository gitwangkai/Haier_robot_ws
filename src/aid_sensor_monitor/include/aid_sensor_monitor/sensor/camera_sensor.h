#ifndef _AID_SENSOR_MONITOR_BASE_CAMERA_SENSOR_H
#define _AID_SENSOR_MONITOR_BASE_CAMERA_SENSOR_H

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>


#include "base/common_base.h"


class CameraSensor : public CommonBase{
public:
    CameraSensor(void);
    virtual ~CameraSensor(void);
private:
    void BaseInit(void);   
    void CameraDataCallBack(const sensor_msgs::msg::Image::SharedPtr msg);

protected:
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr camera_sub_;
};
























#endif


