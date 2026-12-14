# tanwaylidar_view[v3.0.21]

# 1.1 Table of Contents

[toc]

# 1.2 Introduction

**tanwaylidar_view** is a host-side software developed by Tanway Technology for its series of LiDAR products. It includes:

1. LiDAR Software Development Kit (SDK);
2. ROS extension features;
3. ROS2 extension features.

The software has been developed and tested on Ubuntu 18.04 (ROS) and 22.04 (ROS2), and is compatible with ROS (Ubuntu 18.04, 20.04) and ROS2 (Ubuntu 20.04, 22.04) environments. For ROS installation, please refer to the [installation guide](http://wiki.ros.org/ROS/Installation). For ROS2 installation, please refer to the [installation guide](https://docs.ros.org/en/humble/Installation.html).

# 1.3 Software Installation and Parameter Description

## 1.3.1 Software Download and Compilation

### a. ROS Environment

1. Open the terminal (Shortcut: Ctrl+Alt+T)
2. Create a ROS workspace

```bash
mkdir -p ~/tanwaylidar_driver/src
cd ~/tanwaylidar_driver/src
```

3. Download the Code

Note: For obtaining a specific version, please contact Tanway Technology’s technical support.

```bash
git clone https://github.com/TanwayLab/tanwaylidar_view.git
cd tanwaylidar_view/sdk
git submodule init
git submodule update
```

Enter your username and password. After a successful download, the package will appear in the \~\/tanwaylidar_driver/src folder. Alternatively, you can directly download the program’s ZIP archive from the GitHub project page and then extract it into the ~/tanwaylidar_driver/src folder.

4. Compile the Program

```bash
cd ~/tanwaylidar_driver && catkin_make
```

5. Configure the .launch File (LiDAR Connection Parameters)

   Locate the corresponding device model’s .launch file under the path ~/tanwaylidar_driver/src/tanwaylidar_view/launch/ and make the following modifications:

   - Example of Real-time Connection Parameter Configuration (i.e., direct LiDAR connection, using Duetto device model as an example)

     ```xml
     	<!-- Connection mode: only "on-line" and "off-line" modes are supported -->
     	<param name="ConnectType" type="string" value="on-line" />

     	<!-- Configuration for real-time mode -->
     	<!-- Local machine IP address -->
     	<param name="LocalHost" type="string" value="192.168.111.204" />

     	<!-- LiDAR device IP address -->
     	<param name="LidarHost" type="string" value="192.168.111.51" />
     	<!-- Destination port for LiDAR point cloud data (i.e., port for receiving point cloud data) -->
     	<param name="LocalPointloudPort" type="int" value="5600" />
     	<!-- Destination port for LiDAR DIF data (i.e., port for receiving DIF data) -->
     	<param name="LocalDIFPort" type="int" value="5700" />
     	<param name="LocalDIFPort" type="int" value="5700" />
     ```

     - Example of Replay LiDAR Data Parameter Configuration (Supports reading pcap files only, using Duetto device model as an example)

       ```xml
       	<!-- Connection mode: only "on-line" and "off-line" modes are supported -->
       	<param name="ConnectType" type="string" value="off-line" />

       	<!-- Configuration for replay mode -->
       	<!-- Absolute path of the PCAP file -->
       	<param name="PcapFilePath" type="string" value="/home/tanway/lidar_data/duetto.pcap" />

       	<!-- LiDAR device IP address -->
       	<param name="LidarHost" type="string" value="192.168.111.51" />
       	<!-- Destination port for LiDAR point cloud data (i.e., port for receiving point cloud data) -->
       	<param name="LocalPointloudPort" type="int" value="5600" />
       	<!-- Destination port for LiDAR DIF data (i.e., port for receiving DIF data) -->
       	<param name="LocalDIFPort" type="int" value="5700" />
       ```
6. Set Environment Variables

   - For the current user, to make the changes persistent long-term, use the following method:

   ```bash
      echo "source ~/tanwaylidar_driver/devel/setup.bash" >> ~/.bashrc
      source ~/.bashrc
   ```

   - For the current terminal session, to apply changes temporarily, use the following method:

   ```bash
      cd ~/tanwaylidar_driver
      source devel/setup.bash
   ```

### b. ROS2 Environment

1. Download the Code

Note: For obtaining a specific version, please contact Tanway Technology’s technical support.

```bash
#解压软件包
cd ~
tar xzvf tanwaylidar_view-*.tar.gz
```

2. Compile the Program

(1) Modify the macro COMPILE_METHOD in the CMakeLists.txt file to COLCON.

```bash
set(COMPILE_METHOD COLCON)
```

(2) If the current ROS2 uses a PCL version that depends on STL smart pointers (i.e., Ubuntu 22.04), locate rclcpp_FOUND in the CMakeLists.txt file and comment out the line add_definitions(-DPCL_USE_BOOST).

```bash
#add_definitions(-DPCL_USE_BOOST)
```

(3) 编译

```bash
source /opt/ros/<distro>/setup.bash   #replace <distro> with your ROS2 distribution, such as galactic or humble
cd ~/tanwaylidar_view
colcon build
```

3. Configure the .launch File (LiDAR Connection Parameters)

Locate the `tanwaylidar.py` file under the `launch/` directory and make the following modifications:

- Example of Real-time Connection Parameter Configuration (i.e., direct LiDAR connection, using Tempo-A2 device model as an example)

  (1) Change the computer IP to communicate with the LiDAR, default is `"192.168.111.204"`, and also update the gateway to `"192.168.111.1"`;

  (2) Modify the launch start mode to `on-line` and update parameters such as the LiDAR model:

  ```python
     Node(
         package='tanwaylidar_view',
         namespace='tanwaylidar_view',
         executable='TanwayLidar_MainNode',
         name='TanwayLidar_MainNode',

         parameters=[{
             'LidarType': 5,
             'ConnectType': 'on-line', 
             'topic': "/tanwaylidar_pointcloud",
             'LocalHost': "192.168.111.204",
             'LocalPointloudPort': 5600,
             'LocalDIFPort': 5700,
             'LidarHost': "192.168.111.51",
             # other parameters...
             }],
         output='screen'
     ),
  ```

  (3) Open a new terminal and execute the following command:

  ```bash
  cd ~/tanwaylidar_view
  source install/setup.bash
  ros2 launch launch/tanwaylidar.py
  ```
- Example of LiDAR Data Replay Parameter Configuration (supports reading pcap files only, using Tempo-A2 device model as an example)

  (1) According to the instructions above, modify the launch start mode, absolute path of the pcap file, LiDAR model, network configuration, and other parameters:

  ```python
     Node(
         package='tanwaylidar_view',
         namespace='tanwaylidar_view',
         executable='TanwayLidar_MainNode',
         name='TanwayLidar_MainNode',

         parameters=[{
             'LidarType': 5,
             'ConnectType': 'off-line', 
             'PcapFilePath': '/home/tanway/lidar_data/tempo.pcap', # your pcap file path
             'topic': "/tanwaylidar_pointcloud",
             'LocalHost': "192.168.111.204",
             'LocalPointloudPort': 5600,
             'LocalDIFPort': 5700,
             'LidarHost': "192.168.111.51",
             # other parameters...
             }],
         output='screen'
     ),
  ```

  - LiDAR Model Configuration Instructions

    The LidarType parameter in the configuration corresponds to the LiDAR model. Please refer to the table below for setting the LiDAR model. This parameter can be found in the common.h file:

  ```xml
  LT_Tensor16            :0
  LT_Tensor32            :1
  LT_Scope192            :2
  LT_Duetto              :3
  LT_TempoA1             :4
  LT_TempoA2             :5
  LT_ScopeMini           :6
  LT_TempoA3             :7
  LT_TempoA4             :8
  LT_Tensor48            :9
  LT_Tensor48_Depth      :10
  LT_Scope256            :11
  LT_Scope256_Depth      :12
  LT_FocusB1             :13
  LT_Scope256_SmallBlind :14
  LT_FocusB2_B3_MP,      :15
  LT_Scope128H,          :16
  LT_Scope128,           :17
  LT_Scope128F,          :18
  LT_FocusB2_64,         :19 
  LT_FocusT,             :20
  LT_TW360,              :21
  LT_Scope128S,         :22
  ```

  (2) Open a new terminal and execute the following command:

  ```bash
  cd ~/tanwaylidar_view
  source install/setup.bash
  ros2 launch launch/tanwaylidar.py
  ```

4. Rviz2 Parameter Configuration Instructions

When running launch/tanwaylidar.py, the rviz2 node will automatically start and load the config/show.rviz configuration.

If the user opens rviz manually, please be sure to modify the following settings as shown in the figure below:

* Change **Fixed Frame** to TanwayTP
* Add a PointCloud2 data type with the topic set to /tanwaylidar_pointcloud

![rviz2 ](resource/pic/rviz2 .png)

## 1.3.2 lLaunch Parameters Introduction

1.Point Cloud Timestamp Parameters

* The point timestamp is defined by the `UseLidarClock` switch in the launch file, with the default value set to `true`. When `true`, the timestamp corresponds to the LiDAR time, meaning each point's timestamp is assigned based on the exact scanning time by the LiDAR, uploaded via UDP and parsed according to the network protocol; when `false`, the timestamp is the system time of the host computer at the moment the UDP packet containing the points is received, so all points within the same UDP packet share the same timestamp.

  Note: In offline mode, the point timestamp system time corresponds to when the UDP packet is received, not the PCF frame header time.
* The frame timestamp is defined by the `FrameTimeStampType` switch in the launch file, with the default value set to `last_point`. `first_point` indicates the timestamp of the first point within the current frame's FOV, while `last_point` indicates the timestamp of the last point within the current frame's FOV.

  Note: The first/last point within the FOV is not limited to valid points.

2.Frame Segmentation Mode Parameters

* The frame segmentation mode is controlled by the CycleCountFrameSplit switch in the launch file, with a default value of false.

  **This parameter currently supports only the Scope256 and Scope128H models.**

  * When set to `true`, frame segmentation is based solely on cycle count and frame count. The cycle count increments every 100 milliseconds, and the frame count increments for each UDP packet within each 100ms cycle. This mode determines frame boundaries by comparing the cycle count of each UDP packet and checking if the current packet’s frame count is less than that of the previous packet.

    **Note:** Compared to the default segmentation mode, the cycle count mode may introduce some delay in data publishing because the end of a frame is recognized only when the next frame's data arrives, triggering the callback.
  * When set to `false`, the default segmentation mode is used, where segmentation depends jointly on the last scanning point of the current frame and the cycle count. The last scanning point acts as the primary trigger, determined by the horizontal angle, mirror number, and sensor unit number of points to identify the frame’s end; once found, a callback is triggered. The cycle count serves as a secondary condition to prevent segmentation failure due to UDP packet loss by checking for changes in cycle count between UDP packets, thereby enhancing fault tolerance.

# 1.4 Usage of Point Cloud Visualization Software (Using ROS as an Example)

1. Change the computer IP to communicate with the LiDAR, default is "192.168.111.204"
2. Run the program and verify that the point cloud is displayed correctly

```bash
【For Tensor32 device】roslaunch tanwaylidar_view Tensor32.launch
【For Tensor48 device】roslaunch tanwaylidar_view Tensor48.launch
【For Scope256 device】roslaunch tanwaylidar_view Scope256.launch
【For Duetto device】roslaunch tanwaylidar_view Duetto.launch
【For Tempo device】roslaunch tanwaylidar_view TempoA4.launch
【For FocusB1 device】roslaunch tanwaylidar_view FocusB1.launch
【For FocusB2 device】roslaunch tanwaylidar_view FocusB2.launch
```

![](./resource/pic/example.png)

# 1.5 Use of IP Modification Tool (TensorPro Only)

## 1.5.1 Operation

Use the command:

```bash
rosrun tanwaylidar_view tensorpro_interfaces
```

User interaction interface will appear as follows:

![](./resource/pic/user_interfaces.png)

## 1.5.2 Parameter Description

Input for MAC address, IP address, and port information must comply with the following rules; otherwise, errors may occur:

* IP address range: 0.0.0.0 to 255.255.255.255
* Port range: 0 to 65535; it is recommended to use ports greater than 1024
* MAC address range: 00-00-00-00-00-00 to FF-FF-FF-FF-FF-FF
* The host computer and LiDAR IP addresses should be within the same subnet
* Default factory settings for the LiDAR device IP and port are as follows:
  LiDAR IP: 192.168.111.51, LiDAR port: 5050
  Host computer IP: 192.168.111.204, host port: 5600

## 1.5.3 Verify Connection

- Power on the LiDAR device, connect the host computer and LiDAR using a network cable, and set the host computer’s IP address as the destination address for LiDAR data transmission.
- In the “Verify Communication with LiDAR” section, enter the IP and port information (default values are the LiDAR’s factory network parameters), then click “Test LiDAR Connection.”When the connection is successful and the information is entered correctly, a status bar will appear as shown in the figure below, indicating the source of the data and the data length.

![](./resource/pic/connection.png)

## 1.5.4 Modify Network Parameters

* Power on the LiDAR device, connect the host computer and LiDAR with a network cable, and set the host computer IP address as the original destination address for LiDAR data transmission.
* In the “Verify Communication with LiDAR” section, enter the host computer IP and port information. This IP must match the host computer IP; otherwise, modification commands cannot be sent.
* In the “Modify LiDAR and Receiver Information” section, fill in the LiDAR device’s MAC address (usually obtained from the label on the LiDAR device or captured using Wireshark), the new IP address, and port information, then click “Confirm Modification.” (Due to permission differences across operating systems, a terminal window may automatically pop up requesting the user to enter their password to grant permissions—please enter your password promptly to ensure the operation succeeds.)
* When the connection is normal and the information is entered correctly, a status bar will appear as shown below, indicating: " [Success] LiDAR modification operation succeeded, please restart the LiDAR to apply the latest configuration! "
* Power off the LiDAR device and power it back on; the new configuration will take effect.
* Use the verification function of this software or network debugging tools like Wireshark to confirm that the LiDAR IP information modification has taken effect.

![](./resource/pic/SetIP.png)
