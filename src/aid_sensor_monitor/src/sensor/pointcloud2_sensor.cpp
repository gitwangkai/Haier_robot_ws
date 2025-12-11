#include "sensor/pointcloud2_sensor.h"


PointCloud2Sensor::PointCloud2Sensor(void){

}

PointCloud2Sensor::~PointCloud2Sensor(void){

}

void PointCloud2Sensor::BaseInit(void){
    auto node = node_weak_.lock();
    if(node){
        using std::placeholders::_1;
        auto reliable_qos = rclcpp::QoS(5).reliability(rclcpp::ReliabilityPolicy::Reliable).durability(rclcpp::DurabilityPolicy::Volatile);
        auto gruop = group_.lock();
        if(gruop == nullptr){
            pointcloud2_sub_ = node->create_subscription<sensor_msgs::msg::PointCloud2>(
                config_.topic, reliable_qos, std::bind(&PointCloud2Sensor::PointCloud2DataCallBack, this, _1));
        }else{
            auto options = rclcpp::SubscriptionOptions();
            options.callback_group = gruop;
            pointcloud2_sub_ = node->create_subscription<sensor_msgs::msg::PointCloud2>(
                config_.topic, reliable_qos, std::bind(&PointCloud2Sensor::PointCloud2DataCallBack, this, _1),options);
        }
    }
}  

void PointCloud2Sensor::PointCloud2DataCallBack(const sensor_msgs::msg::PointCloud2::SharedPtr msg){
    (void)msg;
    SensorUpdateTime();
}



