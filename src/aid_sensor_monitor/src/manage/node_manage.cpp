#include "manage/node_manage.h"

#include <unistd.h>     // fork, pipe, execvp
#include <sys/wait.h>   // waitpid
#include <cstdio>       // popen, pclose (作为对比，但在本例中用于文件描述符操作)
#include <cstring>      // strerror
#include <cerrno>       // errno

#include "base/common_function.hpp"

#include "log/common_log.h"
#include <rclcpp/node.hpp>
static const SpdLogger LOGGER = get_logger("node_manage");

NodeManage::NodeManage(const rclcpp::Node::SharedPtr& node){
    node_ = node;
}

NodeManage::~NodeManage(void){

}


void NodeManage::InitNodeManage(void){
    LoadNodeParam();
}

std::vector<std::string> NodeManage::get_ros2_node_list() {
    std::vector<std::string> node_names;
    int pipefd[2]; // pipefd[0] 为读取端，pipefd[1] 为写入端

    // 1. 创建管道
    if (pipe(pipefd) == -1) {
        LOG_ERROR(LOGGER,"Error: pipe() failed: {}",strerror(errno));
        return node_names;
    }

    // 2. 创建子进程
    pid_t pid = fork();

    if (pid == -1) {
        // fork 失败
        LOG_ERROR(LOGGER,"Error: fork() failed: {}",strerror(errno));
        close(pipefd[0]);
        close(pipefd[1]);
        return node_names;
    } 
    
    else if (pid == 0) {
        // *** 子进程代码 ***
        close(pipefd[0]); 
        
        // 将子进程的标准输出 (stdout, 文件描述符 1) 重定向到管道的写入端
        if (dup2(pipefd[1], STDOUT_FILENO) == -1) {
            LOG_ERROR(LOGGER,"Error (Child): dup2() failed: {}",strerror(errno));
            exit(EXIT_FAILURE);
        }
        
        // 关闭管道的写入端 (dup2 后不再需要)
        close(pipefd[1]);

        // 4. 准备和执行命令
        const char* command = "ros2";
        char* argv[] = {
            (char*)command,
            (char*)"node",
            (char*)"list",
            nullptr // 命令行参数列表必须以 nullptr 结尾
        };

        // 执行 ros2 node list
        // execvp 将子进程替换为新程序。如果成功，execvp 不会返回；如果失败，它将返回 -1。
        execvp(command, argv);
        
        // 如果 execvp 失败，打印错误并退出子进程
        LOG_ERROR(LOGGER,"Error (Child): execvp() failed to execute: {} with error: {}",command,strerror(errno));
        exit(EXIT_FAILURE);

    } else {
        close(pipefd[1]);

        std::stringstream ss;
        char buffer[1024];
        ssize_t bytes_read;

        // 从管道的读取端读取数据
        while ((bytes_read = read(pipefd[0], buffer, sizeof(buffer) - 1)) > 0) {
            buffer[bytes_read] = '\0'; // 确保字符串终止
            ss << buffer;
        }

        // 关闭管道的读取端
        close(pipefd[0]);

        int status;
        if (waitpid(pid, &status, 0) == -1) {
            LOG_ERROR(LOGGER,"Error: waitpid() failed: {}",strerror(errno));
        } else if (WIFEXITED(status) && WEXITSTATUS(status) != 0) {
            LOG_ERROR(LOGGER,"Warning: Child process (ros2 node list) exited with status: {}",WEXITSTATUS(status));
        }

        // 7. 解析输出
        std::string line;
        std::string output = ss.str();
        std::istringstream stream(output);

        while (std::getline(stream, line)) {
            if (!line.empty()) {
                node_names.push_back(line);
            }
        }
    }

    return node_names;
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
    std::vector<std::string> node_name_list;
    if (!node_) { // 第一步：校验node句柄是否有效
        LOG_WARN(LOGGER, "Node handle is null!");
        return ;
    }
    auto node_graph = node_->get_node_graph_interface();
    if (!node_graph) {
        LOG_WARN(LOGGER, "Failed to get NodeGraph interface!");
        return;
    }

    node_name_list = get_ros2_node_list();
    // auto node_name_list = node_->get_node_names();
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