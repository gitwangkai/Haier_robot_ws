#include "sensor/imu_sensor.h"


ImuSensor::ImuSensor(void){

}

ImuSensor::~ImuSensor(void){

}

void ImuSensor::BaseInit(void){
    auto node = node_weak_.lock();
    if(node){
        using std::placeholders::_1;
        auto gruop = group_.lock();
        if(gruop == nullptr){
            imu_sub_ = node->create_subscription<sensor_msgs::msg::Imu>(
                config_.topic, rclcpp::SensorDataQoS(), std::bind(&ImuSensor::ImuDataCallBack, this, _1));
        }else{
            auto options = rclcpp::SubscriptionOptions();
            options.callback_group = gruop;
            imu_sub_ = node->create_subscription<sensor_msgs::msg::Imu>(
                config_.topic, rclcpp::SensorDataQoS(), std::bind(&ImuSensor::ImuDataCallBack, this, _1));
        }
    }
}  

void ImuSensor::ImuDataCallBack(const sensor_msgs::msg::Imu::SharedPtr msg){
    (void)msg;
    SensorUpdateTime();
}



