#include "log/common_log.h"

#include <filesystem>
#include <iostream>


namespace fs = std::filesystem;

inline std::shared_ptr<spdlog::logger>& get_logger_instance() {
    static std::shared_ptr<spdlog::logger> logger = nullptr;
    return logger;
}

static std::shared_ptr<spdlog::logger> create_logger(const std::string& log_dir,const std::string& log_name){
    // 创建日志文件夹（若不存在）
    std::error_code ec;
    fs::create_directories(log_dir, ec);
    if (ec) {
        std::cerr << "创建日志目录失败:: " << ec.message() << std::endl;
        return nullptr;
    }

    std::string log_path = fs::path(log_dir) / fs::path(log_name);
    auto file_sink = std::make_shared<spdlog::sinks::rotating_file_sink_mt>(
        log_path,
        1024 * 1024 * 10,
        4  
    );

    // 创建控制台输出器（带颜色）
    // auto console_sink = std::make_shared<spdlog::sinks::stdout_color_sink_mt>();
    // console_sink->set_level(spdlog::level::info);
    // // 组合输出器
    // std::vector<spdlog::sink_ptr> sinks{console_sink, file_sink};
    std::vector<spdlog::sink_ptr> sinks{file_sink};
    auto logger = std::make_shared<spdlog::logger>("system", sinks.begin(), sinks.end());

    // 配置日志格式：[等级] [时间] 消息
    logger->set_pattern("[%L] [%Y-%m-%d %H:%M:%S.%e] %v");
    // 设置日志级别（默认info及以上）
    logger->set_level(spdlog::level::info);
    logger->flush_on(spdlog::level::info);

    // 注册到spdlog全局管理器（可选，便于通过名称获取）
    spdlog::register_logger(logger);

    return logger;
}


std::shared_ptr<spdlog::logger> get_global_spdlogger(void){
    return get_logger_instance();
}

void InitSpdLog(const std::string& log_dir,const std::string& log_name){
    auto &logger = get_logger_instance();
    if (!logger) {
        logger = create_logger(log_dir, log_name);
    }
}