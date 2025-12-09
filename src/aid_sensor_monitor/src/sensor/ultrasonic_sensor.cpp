#include "sensor/ultrasonic_sensor.h"


UltrasonicSensor::UltrasonicSensor(void){

}

UltrasonicSensor::~UltrasonicSensor(void){

}

void UltrasonicSensor::BaseInit(void){
    auto node = node_weak_.lock();
    if(node){
        using std::placeholders::_1;

                    auto gruop = group_.lock();
        if(gruop == nullptr){
            ultrasonic_sub_ = node->create_subscription<sensor_msgs::msg::Range>(
                config_.topic, rclcpp::SensorDataQoS(),  std::bind(&UltrasonicSensor::UltrasonicDataCallBack, this, _1));
        }else{
            auto options = rclcpp::SubscriptionOptions();
            options.callback_group = gruop;
            ultrasonic_sub_ = node->create_subscription<sensor_msgs::msg::Range>(
                config_.topic, rclcpp::SensorDataQoS(),  std::bind(&UltrasonicSensor::UltrasonicDataCallBack, this, _1),options);
        }
    }
}  

void UltrasonicSensor::UltrasonicDataCallBack(const sensor_msgs::msg::Range::SharedPtr msg){
    (void)msg;
    SensorUpdateTime();
}



