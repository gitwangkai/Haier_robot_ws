#include "sensor/cliff_sensor.h"


CliffSensor::CliffSensor(void){

}

CliffSensor::~CliffSensor(void){

}

void CliffSensor::BaseInit(void){
    auto node = node_weak_.lock();
    if(node){
        using std::placeholders::_1;
        auto gruop = group_.lock();
        if(gruop == nullptr){
            cliff_sub_ = node->create_subscription<aid_robot_msgs::msg::BoolSensor>(
            config_.topic, rclcpp::SensorDataQoS(), std::bind(&CliffSensor::CliffDataCallBack, this, _1));
        }else{
            auto options = rclcpp::SubscriptionOptions();
            options.callback_group = gruop;
            cliff_sub_ = node->create_subscription<aid_robot_msgs::msg::BoolSensor>(
                config_.topic, rclcpp::SensorDataQoS(), std::bind(&CliffSensor::CliffDataCallBack, this, _1),options);
        }
    }
}  

void CliffSensor::CliffDataCallBack(const aid_robot_msgs::msg::BoolSensor::SharedPtr msg){
    (void)msg;
    SensorUpdateTime();
}





















