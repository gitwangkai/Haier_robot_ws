#ifndef AIDLUX_RM_CONTROL_COMMON_LOG_H
#define AIDLUX_RM_CONTROL_COMMON_LOG_H

#include <sstream>
#include <iostream>

#include <spdlog/spdlog.h>
#include <spdlog/sinks/rotating_file_sink.h>
#include <spdlog/sinks/stdout_color_sinks.h>
#include <spdlog/fmt/fmt.h>




void InitSpdLog(const std::string& log_dir,const std::string& log_name);


std::shared_ptr<spdlog::logger> get_global_spdlogger(void);


typedef struct _SpdLogger {
    std::string name;
}SpdLogger;


inline SpdLogger get_logger(const std::string &name) {
    return SpdLogger{name};
}


#define _GET_LOGGER_PTR(LOGGER) get_global_spdlogger()

#define LOG_INFO(LOGGER, fmt_str, ...)                             \
    do {                                                           \
        if (auto _logger = _GET_LOGGER_PTR(LOGGER)) {              \
            _logger->info("[{}]: {}", (LOGGER).name,               \
                          fmt::format(fmt_str, ##__VA_ARGS__));    \
        } else {                                                   \
            std::cerr << "[WARN] Logger not initialized yet: "      \
                      << (LOGGER).name << " — "                    \
                      << fmt::format(fmt_str, ##__VA_ARGS__)        \
                      << std::endl;                                \
        }                                                          \
    } while (0)

#define LOG_WARN(LOGGER, fmt_str, ...)                             \
    do {                                                           \
        if (auto _logger = _GET_LOGGER_PTR(LOGGER)) {              \
            _logger->warn("[{}]: {}", (LOGGER).name,               \
                           fmt::format(fmt_str, ##__VA_ARGS__));   \
        } else {                                                   \
            std::cerr << "[WARN] (no logger) "                     \
                      << (LOGGER).name << ": "                     \
                      << fmt::format(fmt_str, ##__VA_ARGS__)        \
                      << std::endl;                                \
        }                                                          \
    } while (0)

#define LOG_ERROR(LOGGER, fmt_str, ...)                            \
    do {                                                           \
        if (auto _logger = _GET_LOGGER_PTR(LOGGER)) {              \
            _logger->error("[{}]: {}", (LOGGER).name,              \
                            fmt::format(fmt_str, ##__VA_ARGS__));  \
        } else {                                                   \
            std::cerr << "[ERROR] Logger not initialized yet: "     \
                      << (LOGGER).name << " — "                    \
                      << fmt::format(fmt_str, ##__VA_ARGS__)        \
                      << std::endl;                                \
        }                                                          \
    } while (0)


#define LOG_STREAM(LOGGER, LEVEL, EXPR)                                      \
    do {                                                                     \
        std::ostringstream _oss;                                             \
        _oss << EXPR;                                                        \
        if (auto _logger = _GET_LOGGER_PTR(LOGGER)) {                        \
            _logger->log(LEVEL, "[{}]: {}", (LOGGER).name, _oss.str());      \
        } else {                                                             \
            std::cerr << "[WARN] Logger not initialized yet ("               \
                      << (LOGGER).name << "): " << _oss.str() << std::endl;  \
        }                                                                    \
    } while (0)

#define LOG_INFO_STREAM(LOGGER, EXPR)  LOG_STREAM(LOGGER, spdlog::level::info, EXPR)
#define LOG_WARN_STREAM(LOGGER, EXPR)  LOG_STREAM(LOGGER, spdlog::level::warn, EXPR)
#define LOG_ERROR_STREAM(LOGGER, EXPR) LOG_STREAM(LOGGER, spdlog::level::err,  EXPR)



#endif

