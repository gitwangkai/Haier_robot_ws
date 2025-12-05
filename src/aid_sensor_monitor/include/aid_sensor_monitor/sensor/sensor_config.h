#ifndef _AID_SENSOR_MONITOR_SENSOR_SENSOR_CONFIG_H
#define _AID_SENSOR_MONITOR_SENSOR_SENSOR_CONFIG_H

#include <string>
#include <atomic>

typedef struct _SensorConfig{
    std::string topic;
    std::string desc;
    double timeout;
    bool switch_status;
}SensorConfig;




#endif


