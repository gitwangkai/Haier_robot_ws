#ifndef _AID_SENSOR_MONITOR_BASE_COMMON_FUNCTION_H
#define _AID_SENSOR_MONITOR_BASE_COMMON_FUNCTION_H

#include <vector>
#include <string>
#include <sstream>





static std::vector<std::string> SplitStr(const std::string& str, char delimiter) {
    std::vector<std::string> parts;
    std::stringstream ss(str);
    std::string part;
    while (std::getline(ss, part, delimiter)) {
        if (!part.empty()) parts.emplace_back(part);
    }
    return parts;
}











#endif