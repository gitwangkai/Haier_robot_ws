#include "sensor/camera_sensor.h"


CameraSensor::CameraSensor(void){

}

CameraSensor::~CameraSensor(void){

}

void CameraSensor::BaseInit(void){
    auto node = node_weak_.lock();
    if(node){
        using std::placeholders::_1;
        camera_sub_ = node->create_subscription<sensor_msgs::msg::Image>(
            config_.topic, rclcpp::SensorDataQoS(), std::bind(&CameraSensor::CameraDataCallBack, this, _1));
    }
}  

void CameraSensor::CameraDataCallBack(const sensor_msgs::msg::Image::SharedPtr msg){
    (void)msg;
    SensorUpdateTime();
}





