# gy95t_driver

GY-95T UART IMU driver for ROS2 (C++).

## Protocol

- Read registers: `[ID][0x03][start_reg][count][checksum]`
- Write register(s): `[ID][0x06][reg][data...][checksum]`
- `checksum = (sum(all previous bytes) & 0xFF)`

This driver uses `serial_driver` and a byte-wise state machine (same style as `uart_ultrasonics`).

## Topics

- `imu/data` (`sensor_msgs/msg/Imu`)
- `imu/mag` (`sensor_msgs/msg/MagneticField`) optional
- `imu/temperature` (`sensor_msgs/msg/Temperature`) optional

## Launch

`ros2 launch gy95t_driver gy95t.launch.py serial_port:=/dev/ttyUSB0 baud_rate:=115200`
