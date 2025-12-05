#include "sensor/pointcloud2_sensor.h"


PointCloud2Sensor::PointCloud2Sensor(void){

}

PointCloud2Sensor::~PointCloud2Sensor(void){

}

void PointCloud2Sensor::BaseInit(void){
    auto node = node_weak_.lock();
    if(node){
        using std::placeholders::_1;
        pointcloud2_sub_ = node->create_subscription<sensor_msgs::msg::PointCloud2>(
            config_.topic, rclcpp::SensorDataQoS(), std::bind(&PointCloud2Sensor::PointCloud2DataCallBack, this, _1));
    }
}  

void PointCloud2Sensor::PointCloud2DataCallBack(const sensor_msgs::msg::PointCloud2::SharedPtr msg){
    (void)msg;
    SensorUpdateTime();
}



