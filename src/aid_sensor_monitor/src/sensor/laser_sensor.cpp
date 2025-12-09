#include "sensor/laser_sensor.h"


LaserSensor::LaserSensor(void){

}

LaserSensor::~LaserSensor(void){

}

void LaserSensor::BaseInit(void){
    auto node = node_weak_.lock();
    if(node){
        using std::placeholders::_1;

        auto gruop = group_.lock();
        if(gruop == nullptr){
            laser_sub_ = node->create_subscription<sensor_msgs::msg::LaserScan>(
                config_.topic, rclcpp::SensorDataQoS(),  std::bind(&LaserSensor::LaserDataCallBack, this, _1));
        }else{
            auto options = rclcpp::SubscriptionOptions();
            options.callback_group = gruop;
            laser_sub_ = node->create_subscription<sensor_msgs::msg::LaserScan>(
                config_.topic, rclcpp::SensorDataQoS(),  std::bind(&LaserSensor::LaserDataCallBack, this, _1),options);
        }
    }
}  

void LaserSensor::LaserDataCallBack(const sensor_msgs::msg::LaserScan::SharedPtr msg){
    (void)msg;
    SensorUpdateTime();
}



