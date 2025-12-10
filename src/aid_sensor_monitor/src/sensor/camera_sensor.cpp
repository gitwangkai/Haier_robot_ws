#include "sensor/camera_sensor.h"


CameraSensor::CameraSensor(void){

}

CameraSensor::~CameraSensor(void){

}

void CameraSensor::BaseInit(void){
    auto node = node_weak_.lock();
    if(node){
        using std::placeholders::_1;
        auto reliable_qos = rclcpp::QoS(5).reliability(rclcpp::ReliabilityPolicy::Reliable).durability(rclcpp::DurabilityPolicy::Volatile);
        auto gruop = group_.lock();
        if(gruop == nullptr){
            camera_sub_ = node->create_subscription<sensor_msgs::msg::Image>(
                config_.topic, reliable_qos, std::bind(&CameraSensor::CameraDataCallBack, this, _1));
        }else{
            auto options = rclcpp::SubscriptionOptions();
            options.callback_group = gruop;
            camera_sub_ = node->create_subscription<sensor_msgs::msg::Image>(
                config_.topic, reliable_qos, std::bind(&CameraSensor::CameraDataCallBack, this, _1),options);
        }

    }
}  

void CameraSensor::CameraDataCallBack(const sensor_msgs::msg::Image::SharedPtr msg){
    (void)msg;
    SensorUpdateTime();
}





