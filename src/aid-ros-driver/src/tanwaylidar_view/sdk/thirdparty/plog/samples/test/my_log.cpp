#include <iostream>
#include <plog/Log.h>
#include <plog/Init.h>
#include <plog/Appenders/RollingFileAppender.h>
#include <plog/Formatters/TxtFormatter.h>

#include "./func.h"

int main()
{
    // 设置日志文件轮转的输出
    static plog::RollingFileAppender<plog::TxtFormatter> fileAppender("sample.log", 1024  * 5, 5); // 文件大小限制5MB，最多保留5个备份文件
    plog::init(plog::warning, &fileAppender);

    // 记录日志
    for (int i=0;i< 10000;i++){
        PLOG(plog::info) << "This is an informational message." << i;
        PLOG(plog::debug) << "This is a debug message." << 2.1111;
        PLOG(plog::warning) << "This is a warning message.";
        PLOG(plog::error) << "This is an error message.";
        PLOG(plog::fatal) << "This is a fatal message." << 333.333333;
        funcdd();
    }
    

    return 0;
}
