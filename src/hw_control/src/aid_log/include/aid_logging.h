#ifndef COMMON_AID_LOG_INCLUDE_AID_LOGGING_H
#define COMMON_AID_LOG_INCLUDE_AID_LOGGING_H

#include "glog/logging.h"
#include <chrono>
#include <mutex>
#include <string>
#include <filesystem>

#define LOG_DEBUG VLOG(1)

/**
 * @brief 统一初始化 glog 的宏，自动创建日志目录并配置常用 FLAGS。
 *
 * 用法：在 main 的开头调用  AID_INIT_LOG(argv[0]);
 *       程序退出前调用        AID_SHUTDOWN_LOG();
 *
 * 日志文件将写入 /tmp/aid_logs/<node_name>/ 目录，
 * 同时也会打印到终端 (alsologtostderr)。
 */
#define AID_INIT_LOG(program_name)                                            \
    do {                                                                      \
        /* 从 argv[0] 提取可执行文件名作为子目录 */                            \
        std::string _aid_prog(program_name);                                  \
        std::string _aid_node_name = _aid_prog;                               \
        auto _aid_pos = _aid_prog.rfind('/');                                 \
        if (_aid_pos != std::string::npos)                                    \
            _aid_node_name = _aid_prog.substr(_aid_pos + 1);                  \
        std::string _aid_log_dir = "/opt/ros/aid/logs/" + _aid_node_name;    \
        /* 递归创建多级目录，等效 mkdir -p，任意层不存在都能创建 */             \
        std::filesystem::create_directories(_aid_log_dir);                   \
        /* 初始化 glog */                                                     \
        google::InitGoogleLogging(program_name);                              \
        FLAGS_log_dir          = _aid_log_dir;                                \
        FLAGS_alsologtostderr  = true;                                        \
        FLAGS_max_log_size     = 10;   /* 单文件最大 10 MB */                 \
        FLAGS_stop_logging_if_full_disk = true;                               \
        FLAGS_colorlogtostderr = true;                                        \
        LOG(INFO) << "glog initialized, log dir: " << _aid_log_dir;          \
    } while (0)

#define AID_SHUTDOWN_LOG()  google::ShutdownGoogleLogging()

// 定义节流日志宏
#define LOG_DEBUG_THROTTLE(throttle_ms, message) \
    do { \
        static std::chrono::steady_clock::time_point last_log_time = std::chrono::steady_clock::now(); \
        static std::mutex mutex; \
        auto now = std::chrono::steady_clock::now(); \
        std::lock_guard<std::mutex> lock(mutex); \
        auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(now - last_log_time).count(); \
        if (duration >= throttle_ms) { \
            LOG_DEBUG << message; \
            last_log_time = now; \
        } \
    } while (0)

#define LOG_WARN_THROTTLE(throttle_ms, message) \
    do { \
        static std::chrono::steady_clock::time_point last_log_time = std::chrono::steady_clock::now(); \
        static std::mutex mutex; \
        auto now = std::chrono::steady_clock::now(); \
        std::lock_guard<std::mutex> lock(mutex); \
        auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(now - last_log_time).count(); \
        if (duration >= throttle_ms) { \
            LOG(WARNING) << message; \
            last_log_time = now; \
        } \
    } while (0)

#endif