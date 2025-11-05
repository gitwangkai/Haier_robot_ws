



## 概述

## ros2 install

### 参考https://mirrors.tuna.tsinghua.edu.cn/help/ros2/
### 安装
```
sudo apt update
sudo apt install curl gnupg2
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key  -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] https://mirrors.tuna.tsinghua.edu.cn/ros2/ubuntu jammy main" | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null

sudo apt update

sudo apt install -y ros-humble-ros-base
sudo apt install ros-dev-tools
```

### 安装依赖
```
sudo apt install python3-colcon-common-extensions
sudo apt install python3-rosdep
sudo rosdep init
rosdep update

Aurora930 资料包--> https://drive.weixin.qq.com/s?k=ANUA-wdkABAg65LQ5a
```

### 编译
```
cd ~/Haier_robot_ws/src
rosdep install --from-paths src --ignore-src --rosdistro=${ROS_DISTRO} -y
source /opt/ros/humble/setup.bash
colcon build --symlink-install
```

### 环境变量
```
echo "source ~/ros2_ws/install/setup.bash" >> ~/.bashrc
source ~/.bashrc
```

### 配置can0
```

sudo ip link set can0 down 
sudo ip link set can0 type can bitrate 1000000
sudo ip link set can0 up
```


### 运行
```
source ~/Haier_robot_ws/install/setup.bash
ros2 launch robot_bringup robot.launch.py
```


### 云台电机说明
- 目录：src/dm_hw
- 电机控制节点：src/dm_hw/src/motor_control_node.cpp
- 启动节点： ros2 run dm_motor motor_control_node
- 电机控制topic：/target_head_position (std_msgs/msg/Float32) 发布目标位置 (单位：弧度)
- 电机状态订阅topic：/joint_states (sensor_msgs/msg/JointState) 接收电机当前位置 速度 力矩
- 订阅限位topic：/head_upper_limit (std_msgs/msg/Float32) 接收头部电机上限位 (单位：弧度) /head_lower_limit (std_msgs/msg/Float32) 接收头部电机下限位

### 陀螺仪说明
- 目录：src/dm_imu
- 陀螺仪控制节点：src/dm_imu/src/test_imu.cpp
- 启动节点： ros2 run dm_imu test_imu
- 陀螺仪状态订阅topic：/imu1/data imu2/data (sensor_msgs/msg/Imu) 接收陀螺仪数据，分别对应头部陀螺仪和身体陀螺仪


### 底盘电机说明
- 目录：src/zlac_diff_drive_controller
- 启动节点： ros2 launch zlac_diff_drive_controller chassis_control.launch.py
- 底盘电机控制节点：src/zlac_diff_drive_controller/src/differential_drive_node.cpp
- 底盘电机状态订阅topic：/odom (nav_msgs/msg/Odometry) 接收底盘电机当前位置、速度信息
- 底盘电机控制topic：/cmd_vel (geometry_msgs/msg/Twist) 发布目标速度


### 整体驱动启动
- 启动文件：src/robot_bringup/launch/robot.launch.py
- 启动命令：ros2 launch robot_bringup robot.launch.py



## 自启配置

### can 配置自启动


```

cd ~/Haier_robot_ws-main/src/robot_bringup/script
sudo bash install.bash
```

- 备忘：查看服务状态、关闭服务、停用服务

```
systemctl status ros_launch
systemctl stop ros_launch
systemctl disable ros_launch


查看can 配置 确认can0 为1M波特率

ip -details -statistics link show can0 


```

## 电源控制

```
ros2 topic pub /CAN/can1/transmit can_msgs/msg/Frame "header:
  stamp:
    sec: 0
    nanosec: 0
  frame_id: ''
id: 769
is_rtr: false
is_extended: false
is_error: false
dlc: 2
data:
- 0 #24v_1电源开关(默认开,升降台驱动模拟供电) 0关 1开
- 0 #24v_2电源开关(默认开，底盘电机) 0关 1开  
- 0 #12v_1电源开关(默认开 云台，hub) 0关 1开
- 0 #12v_2电源开关(默认开，高通 雷达 功放 电源) 0关 1开
- 0 
- 0 #5v器件供电(默认关，超声波，悬崖跌落电源) 0关 1开
- 0
- 0 
```

## 灯光控制
```
ros2 topic pub /CAN/can1/transmit can_msgs/msg/Frame "header:
  stamp:
    sec: 0
    nanosec: 0
  frame_id: ''
id: 768
is_rtr: false
is_extended: false
is_error: false
dlc: 3
data:
- 0 #蓝灯 0灭 1常亮 2呼吸
- 0 #红灯 0灭 1常亮 2呼吸
- 0 #绿灯 0灭 1常亮 2呼吸
- 0 
- 0 
- 0
- 0
- 0 
```

## 电磁铁控制
```
ros2 topic pub /CAN/can1/transmit can_msgs/msg/Frame "header:
  stamp:
    sec: 0
    nanosec: 0
  frame_id: ''
id: 771
is_rtr: false
is_extended: false
is_error: false
dlc: 1
data:
- 0 # 1使能 2禁用
- 0 
- 0 
- 0 
- 0 
- 0
- 0
- 0 
```


## 底盘控制

topic: /cmd_vel
type: geometry_msgs/msg/Twist
struct:    
```
linear:
  x: 0.0
  y: 0.0
  z: 0.0 
angular:
  x: 0.0
  y: 0.0
  z: 0.0
```

## can配置

```
https://python-can.readthedocs.io/en/stable/interfaces/socketcan.html

```

ros2 launch robot_bringup robot.launch.py
ros2 run teleop_twist_keyboard teleop_twist_keyboard
candump can1 #查看can设备数据

### usb 确定
3251:1930 Linux Foundation Aurora 930 2个
0c45:6366 Microdia Webcam Vitade AF 
1d6b:a4a6 Linux Foundation Bothlent UAC Dongle

### 配置rgbd usb_port_number
lsusb 
得到：
```
Bus 003 Device 008: ID 3251:1930 Linux Foundation Aurora 930
Bus 003 Device 007: ID 3251:1930 Linux Foundation Aurora 930
```

```
udevadm info -a -p $(udevadm info -q path -n /dev/bus/usb/003/008) | grep KERNEL

KERNEL=="3-4.3.2"
KERNELS=="3-4.3"
KERNELS=="3-4"
KERNELS=="usb3"
KERNELS=="0001:03:00.0"
KERNELS=="0001:02:01.0"
KERNELS=="0001:01:00.0"
KERNELS=="0001:00:00.0"
KERNELS=="pci0001:00"
KERNELS=="1c08000.qcom,pcie"
KERNELS=="soc"
KERNELS=="platform"

第一行的"3-4.3.2" 即为usb_port_number 
改到src/robot_bringup/launch/aurora930_multi_launch.py 中

```

### 标定rgbd
```
ros2 service call /calibrate_down_rgbd std_srvs/srv/Trigger
ros2 service call /calibrate_down_rgbd std_srvs/srv/Trigger

```