#include "sensor/cliff_sensor.h"


CliffSensor::CliffSensor(void){

}

CliffSensor::~CliffSensor(void){

}

void CliffSensor::BaseInit(void){
    auto node = node_weak_.lock();
    if(node){
        using std::placeholders::_1;
        cliff_sub_ = node->create_subscription<aid_robot_msgs::msg::BoolSensor>(
            config_.topic, rclcpp::SensorDataQoS(), std::bind(&CliffSensor::CliffDataCallBack, this, _1));
    }
}  

void CliffSensor::CliffDataCallBack(const aid_robot_msgs::msg::BoolSensor::SharedPtr msg){
    (void)msg;
    SensorUpdateTime();
}





















