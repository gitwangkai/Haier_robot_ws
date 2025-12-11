#include "manage/node_manage.h"

#include "base/common_function.hpp"

#include "log/common_log.h"

static const SpdLogger LOGGER = get_logger("node_manage");

NodeManage::NodeManage(const rclcpp::Node::SharedPtr& node){
    node_ = node;
}

NodeManage::~NodeManage(void){

}


void NodeManage::InitNodeManage(void){
    LoadNodeParam();
}

void NodeManage::LoadNodeParam(void){
    auto [all_params, _] = node_->list_parameters({"node_list"}, 10);

    std::unordered_map<std::string, NodeConfig> temp_items;
    for (const auto& param_name : all_params) {
        // 解析参数名:node_list.0.node → 分割为 ["node_list", "0", "node"]
        auto parts = SplitStr(param_name, '.');
        if (parts.size() != 3) {
            LOG_WARN(LOGGER,"参数名格式错误：{}(应为 node_list.索引.字段）", param_name);
            continue;
        }

        std::string index_str = parts[1];    // "0"
        std::string field = parts[2];        // "node" 或 "desc" 或 "switch"

        rclcpp::Parameter param;
        if (!node_->get_parameter(param_name, param)) {
            LOG_WARN(LOGGER, "参数 {} 读取失败", param_name);
            continue;
        }

        std::string key =  "node_" + index_str;
        if (field == "node") {
            // node_name 是字符串类型
            if (param.get_type() == rclcpp::ParameterType::PARAMETER_STRING) {
                temp_items[key].node_name = param.as_string();
            } else {
                LOG_WARN(LOGGER, "参数 {} 类型错误（应为字符串）", param_name);
            }
        } else if (field == "desc") {
            // desc 是字符串类型
            if (param.get_type() == rclcpp::ParameterType::PARAMETER_STRING) {
                temp_items[key].desc = param.as_string();
            } else {
                LOG_WARN(LOGGER, "参数 {} 类型错误（应为字符串）", param_name);
            }
        } else if (field == "switch") {
            if (param.get_type() == rclcpp::ParameterType::PARAMETER_BOOL) {
                temp_items[key].switch_status = param.as_bool();
     
            } else {
                LOG_WARN(LOGGER, "参数 {} 类型错误（应为布尔值）", param_name);
                temp_items[key].switch_status = true;
            }
        } else {
            LOG_WARN(LOGGER, "未知字段：{}", field);
        }
    }

    for(auto& [key,item]:temp_items){
        auto key_parts = SplitStr(key, '_');
        if (key_parts.size() != 2) 
            continue;

        if (item.node_name.empty()) {
            LOG_WARN(LOGGER, "node信息缺少 node_name,跳过");
            continue;
        }
        if (item.desc.empty()) {
            LOG_WARN(LOGGER, "node信息 缺少 desc,跳过");
            continue;
        }

        if(node_list_.find(item.node_name) == node_list_.end()){
            LOG_INFO(LOGGER, "node name:{} desc:{} switch:{} ",item.node_name,item.desc,item.switch_status);
            node_list_.emplace(std::make_pair(item.node_name,item));
        }else{
            LOG_WARN(LOGGER, "node的 名称:{} 重复", item.node_name.c_str());
        }
    }

    LOG_INFO(LOGGER, "init node success total:{}", node_list_.size());
}

void NodeManage::DealNodeStatus(void){
    if(check_node_status_.load() == false){
        return;
    }
    if (!rclcpp::ok()) {
        return;  
    }
    auto node_name_list = node_->get_node_names();
    std::lock_guard<std::mutex> lock(data_mtx_);
    failed_node_name_.clear();
    for(const auto& [key,item]:node_list_){
        bool found = std::any_of(
            node_name_list.begin(),
            node_name_list.end(),
            [&](const std::string& name){
                return name.find(key) != std::string::npos;  
            }
        );

        if (!found) {
            LOG_WARN(LOGGER, "node 名称:{} ---> {}", key, item.desc);
            failed_node_name_.emplace_back(item.desc);
        }
    }
}

Json::Value NodeManage::get_node_name_json(void){
    std::lock_guard<std::mutex> lock(data_mtx_);
    Json::Value nodes;
    for(const auto& item:failed_node_name_){
        std::string info = item +"异常";
        nodes.append(info);
    }

    Json::Value sensor_status;
    sensor_status["status"] = nodes.empty()?true:false;
    sensor_status["nodes"] = nodes;
    return sensor_status;
}

void NodeManage::set_check_node_status(bool status){
    check_node_status_.store(status);
    LOG_INFO(LOGGER, "node manage set check node status :{}", status);
}