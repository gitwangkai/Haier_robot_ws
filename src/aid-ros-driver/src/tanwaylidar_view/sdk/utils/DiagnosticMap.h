// DiagnosticMessages.h
#ifndef DIAGNOSTIC_MAP_H
#define DIAGNOSTIC_MAP_H

#include <map>
#include <string>

namespace DiagnosticMaps {
    const std::map<int, std::string> LIDAR_TYPE_TW360_DIAG_MAP = {
    {63, "[63] WARNING: DEM_EVENT_Motor_High_Speed_Warn"},
    {58, "[58] FATAL: DEM_EVENT_Code_Plate_Abnormal"},
    {57, "[57] ERROR: DEM_EVENT_Motor_Speed_Abnormal"},
    {56, "[56] WARNING: DEM_EVENT_Motor_Low_Speed_Warn"},
    {54, "[54] FATAL: DEM_EVENT_Laser_Charge_Abnormal"},
    {53, "[53] ERROR: DEM_EVENT_Laser_Charge_Temp_Abnormal"},
    {52, "[52] FATAL: DEM_EVENT_Laser_Discharge_Abnormal"},
    {50, "[50] ERROR: DEM_EVENT_Spad_Nhv_Abnormal"},
    {47, "[47] ERROR: DEM_EVENT_Imu_Temp_Abnormal"},
    {46, "[46] WARNING: DEM_EVENT_Env_Temp_Warn"},
    {45, "[45] ERROR: DEM_EVENT_Env_Temp_Error"},
    {44, "[44] FATAL: DEM_EVENT_Env_Temp_Fatal"},
    {42, "[42] ERROR: DEM_EVENT_Laser1_Temp_Abnormal"},
    {40, "[40] ERROR: DEM_EVENT_Spad_Temp_Abnormal"},
    {38, "[38] FATAL: DEM_EVENT_Spad_Work_Abnormal"},
    {25, "[25] FATAL: DEM_EVENT_Ram_Rw_Abnormal"},
    {21, "[21] WARNING: DEM_EVENT_Com_Eth_Abnormal"},
    {20, "[20] WARNING: DEM_EVENT_Up_No_Light_Com"},
    {19, "[19] WARNING: DEM_EVENT_Light_Com_Error_Code"},
    {18, "[18] FATAL: DEM_EVENT_Down_No_Light_Com"},
    {17, "[17] ERROR: DEM_EVENT_Imu_Com_Abnormal"},
    {13, "[13] FATAL: DEM_EVENT_Internel_Cali_Abnormal"},
    {9, "[9] WARNING: DEM_EVENT_12V_Current_Abnormal"},
    {8, "[8] FATAL: DEM_EVENT_12V_Voltage_Abnormal"},
    {5, "[5] WARNING: DEM_EVENT_Time_Sync_Abnormal"},
    {3, "[3] ERROR: DEM_EVENT_Device_Power_Abnormal"},
    {1, "[1] ERROR: DEM_EVENT_Device_Init_Abnormal"}             
};
}

#endif // DIAGNOSTIC_MAP_H