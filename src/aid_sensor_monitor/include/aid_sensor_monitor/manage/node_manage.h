#ifndef _AID_SENSOR_MONITOR_MANAGE_NODE_MANAGE_H
#define _AID_SENSOR_MONITOR_MANAGE_NODE_MANAGE_H

#include <unordered_map>
#include <atomic>

#include <jsoncpp/json/json.h>

#include <rclcpp/rclcpp.hpp>



typedef struct _NodeConfig{
    std::string node_name;
    std::string desc;
    bool switch_status;
}NodeConfig;

class NodeManage{
public:
    explicit NodeManage(const rclcpp::Node::SharedPtr& node);
    ~NodeManage(void);
    void InitNodeManage(void);
    void DealNodeStatus(void);
    Json::Value get_node_name_json(void);
    void set_check_node_status(bool status);
private:
    void LoadNodeParam(void);
    std::vector<std::string> get_ros2_node_list();
private:
    rclcpp::Node::SharedPtr node_;
    std::unordered_map<std::string,NodeConfig> node_list_;
    std::atomic_bool check_node_status_{true};
    std::mutex data_mtx_;
    std::vector<std::string> failed_node_name_;
};








#endif


