#include "sensor/pointcloud_sensor.h"


PointCloudSensor::PointCloudSensor(void){

}

PointCloudSensor::~PointCloudSensor(void){

}

void PointCloudSensor::BaseInit(void){
    auto node = node_weak_.lock();
    if(node){
        using std::placeholders::_1;

        auto gruop = group_.lock();
        if(gruop == nullptr){
            pointcloud_sub_ = node->create_subscription<sensor_msgs::msg::PointCloud>(
                config_.topic,rclcpp::SensorDataQoS(), std::bind(&PointCloudSensor::PointCloudDataCallBack, this, _1));
        }else{
            auto options = rclcpp::SubscriptionOptions();
            options.callback_group = gruop;
            pointcloud_sub_ = node->create_subscription<sensor_msgs::msg::PointCloud>(
                config_.topic,rclcpp::SensorDataQoS(), std::bind(&PointCloudSensor::PointCloudDataCallBack, this, _1),options);
        }
    }
}  

void PointCloudSensor::PointCloudDataCallBack(const sensor_msgs::msg::PointCloud::SharedPtr msg){
    (void)msg;
    SensorUpdateTime();
}



