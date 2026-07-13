# Timestamp of the event that triggered this publication.
builtin_interfaces/Time timestamp

# Current telemetry (A).
float32 chassis_motor_current
float32 arm_joint_current
float32 power_12v_current

# Voltage telemetry (V).
float32 adapter_voltage # 适配器
float32 power_voltage # 电池
float32 qualcomm_power_12v_voltage # 高通板卡

# Power board IO states decoded from data[7].
bool flag_power_hold # 开机按键
bool flag_mcu_12v_enabled # mcu 12V
bool flag_ven_12v # 12V使能
bool flag_chassis_24v_enabled # 底盘24V
bool flag_arm_24v_enabled # 关节电机/手臂24v
bool flag_fan_enabled # 风扇控制
bool flag_chest_light_enabled # 灯光板
