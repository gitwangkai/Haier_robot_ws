#include "sensor/odom_sensor.h"


OdomSensor::OdomSensor(void){

}

OdomSensor::~OdomSensor(void){

}

void OdomSensor::BaseInit(void){
    auto node = node_weak_.lock();
    if(node){
        using std::placeholders::_1;
        odom_sub_ = node->create_subscription<nav_msgs::msg::Odometry>(
            config_.topic, rclcpp::SensorDataQoS(),  std::bind(&OdomSensor::OdomDataCallBack, this, _1));
    }
}  

void OdomSensor::OdomDataCallBack(const nav_msgs::msg::Odometry::SharedPtr msg){
    (void)msg;
    SensorUpdateTime();
}



