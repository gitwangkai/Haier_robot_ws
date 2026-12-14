## Interface Description

A pure virtual interface class is defined in `ILidarDevice.h`, which encapsulates a series of interfaces related to interaction with the LiDAR device or basic parameter configuration. The following explains the functions and purposes of these interfaces one by one:

## 1 `ILidarObserver`

  \- Purpose: Used for callback of Tanway LiDAR point cloud data and for obtaining basic device information.

  \- Methods:

- `OnPointCloud`：Callback a frame of point cloud data.

  ```cpp
  virtual void OnPointCloud(const LidarInfo &lidarInfo,
                              const UserPointCloud &pointCloud) = 0;
  ```

  * `lidarInfo`: Information of the LiDAR device, including LiDAR ID, IP address, port number, etc. Please refer to the definition of `LidarInfo` in [Parameter Description](./ParameterDescription.md) for specifics.
  * `pointCloud`: Point cloud data, where each point's attribute `UserPoint` can be customized in `include/user_define.h`. For more details, please refer to [Parameter Description](./ParameterDescription.md).

  ---
- `OnIMU`：Callback for IMU data.

  ```cpp
  virtual void OnIMU(const LidarInfo &lidarInfo, const IMUData &imu) = 0;
  ```

  - `imu`：Inertial Measurement Unit (IMU) data, including angular velocity and linear acceleration. Please refer to the definition of `IMUData` in [Parameter Description](./ParameterDescription.md) for more information.

  ---
- `OnException`：Callback for error information from the LiDAR device.

  ```cpp
  virtual void OnException(const LidarInfo &lidarInfo, const Exception &e) = 0;
  ```

  - `e`：Exception handling class, which includes storage for the error code, tip code, and detailed message of the exception. For more details, please refer to the definition of `Exception` in [Status Code Description](./StatusCodeDescription.md).

  ---
- `OnDeviceInfoFrame`：Callback for LiDAR device information data.

  ```cpp
  virtual void OnDeviceInfoFrame(const LidarInfo &lidarInfo,
                                   const DeviceInfoFrame &deviceInfoFrame) = 0;
  ```

  - `deviceInfoFrame`：Device information, including device ID, PS/PL version numbers, device operating status, etc. For details, please refer to the definition of `DeviceInfoFrame` in [Parameter Description](./ParameterDescription.md).

  ---
- `OnParsePcapProcess`：The host computer preloads the PCAP file. When the progress reaches 100, it indicates that parsing is complete.

  ```cpp
  virtual void OnParsePcapProcess(const LidarInfo &lidarInfo, int process,
                                    uint64_t frame, uint64_t stamp) = 0;
  ```

  * `process`: Loading progress of the PCAP file on the host computer; a value of 100 indicates parsing is complete.
  * `frame`: The current frame number being processed.
  * `stamp`: Timestamp for each frame.

## 2 `ILidarDevice`

  \- Purpose: Used to connect to the Tanway LiDAR.

  \- Methods:

- `Create`：Create an instance of the LiDAR device.

  ```cpp
  static std::unique_ptr<ILidarDevice>
      Create(const std::string &lidarIPOrPcapPath,
             const std::string &hostIPOrLidarIPForFilter, int pointcloudPort,
             int DIFPort, ILidarObserver *lidarObserver, LidarType lidarType,
             bool repeat = false, int lidarID = 0);
  ```

  * `lidarIPOrPcapPath`: IP address of the LiDAR or the path to the PCAP file. For online mode, input the LiDAR’s IP address; for offline mode, input the PCAP file path.
  * `hostIPOrLidarIPForFilter`: Host IP address or LiDAR IP address. For online mode, input the host IP address; for offline mode, input the LiDAR IP address.
  * `pointcloudPort`: Port number for point cloud data. Default is 5600 and can be verified via Wireshark.
  * `DIFPort`: Port number for Device Information Frame (DIF). Default is 5700 and can be verified via Wireshark.
  * `lidarObserver`: An instance of the `ILidarObserver` interface, providing an observer object to receive event notifications from the LiDAR. Multiple callback methods are defined in `ILidarObserver`; refer to [Section 1](#1 `ILidarObserver`).
  * `lidarType`: Model of the LiDAR. All supported models can be found in [Parameter Description](./ParameterDescription.md).
  * `repeat`: Whether to repeat playback of the PCAP file. Effective only in  **offline mode** . If set to true, the PCAP file will replay continuously until the program stops; if false, the PCAP file plays only once.
  * `lidarID`: LiDAR ID. When connecting a single LiDAR, this parameter is not required and defaults to 0.

  ---
- `VersionNumber`：Get the SDK version number.。

  ```cpp
  static std::string VersionNumber();
  ```

  ---
- `DebugString`：Get the SDK debug string.

  ```cpp
  static std::string DebugString();
  ```

  ---
- `Start`：Start the LiDAR data receiving and processing workflow.

  ```cpp
  virtual bool Start(bool play = true) = 0;
  ```

  - `play`：Defaults to true; returns true upon successful startup.

  ---
- `Stop`：Stop the LiDAR data receiving and processing workflow.virtual void Stop() = 0;

  ---
- `SetPlayRate`：Set the PCAP playback rate.

  ```cpp
  virtual void SetPlayRate(float rate = 1.0) = 0;
  ```

  - `rate`：Playback multiplier, default is 1x speed, supports 0.5x to 4x speed.

  ---
- `Play`：Play or pause the PCAP (effective only in offline mode).

  ```cpp
  virtual void Play(bool play) = 0;
  ```

  - `play`：Set to true to play the PCAP.

  ---
- `SeekFrame`：Seek to a specific frame in the PCAP (effective only in host offline mode).

  ```cpp
  virtual void SeekFrame(int index) = 0;
  ```

  - `index`：Frame number: Seek to a specific frame when playing the PCAP file on the host.

  ---
- `UpdateFrame`：Update the current frame index on the host.

  ```cpp
  virtual void UpdateFrame() = 0;
  ```

  ---
- `GetPlayMode`：Get the playback mode. Returns true for online mode, false for offline mode.

  ```cpp
  virtual bool GetPlayMode() = 0;
  ```

  ---
- `SetEchoNum`：Set the LiDAR echo number: echo 1, echo 2, or echo 1|2. The default is echo 1.

  ```cpp
  virtual void SetEchoNum(EchoNum echoNum = Echo1) = 0;
  ```

  ---
- `SetFrameID`：Set the point cloud ID number for each frame.

  ```cpp
  virtual void SetFrameID(const std::string &frameID) = 0;
  ```

  - `frameID`：ID number for each frame.

  ---
- `SetMirrorVerAngleOffset`：Set the vertical angle offset of the LiDAR’s ABC mirror surfaces.

  ```cpp
  virtual void SetMirrorVerAngleOffset(float a = 0.0, float b = 0.0,
                                         float c = 0.0) = 0;
  ```

  - `a`: Vertical angle offset of mirror A (mirror ID = 0), in degrees; `b`: Vertical angle offset of mirror B (mirror ID = 1), in degrees; `c`: Vertical angle offset of mirror C (mirror ID = 2), in degrees.

  ---
- `SetMirrorHorAngleOffset`：Set the horizontal angle offset of the LiDAR’s ABC mirror surfaces.

  ```cpp
  virtual void SetMirrorHorAngleOffset(float a = 0.0, float b = 0.0,
                                         float c = 0.0) = 0;
  ```

  - `a`: Horizontal angle offset of mirror A (mirror ID = 0), in degrees; `b`: Horizontal angle offset of mirror B (mirror ID = 1), in degrees; `c`: Horizontal angle offset of mirror C (mirror ID = 2), in degrees.

  ---
- `SetCoreVerAngleOffset`：Set the vertical angle offset for the LiDAR’s positive and negative modules.

  ```cpp
  virtual void SetCoreVerAngleOffset(float l = 0.0, float r = 0.0) = 0;
  ```

  - `l`: Vertical angle offset of the positive module, in degrees; `r`: Vertical angle offset of the negative module, in degrees.

  ---
- `SetCoreHorAngleOffset`：Set the horizontal angle offset of the LiDAR’s positive and negative modules.

  ```cpp
  virtual void SetCoreHorAngleOffset(float l = 0.0, float r = 0.0) = 0;
  ```

  - `l`: Horizontal angle offset of the positive module, in degrees; `r`: Horizontal angle offset of the negative module, in degrees.

---

- `SetXYZRotateAngle`：Set the rotation angles of the point cloud around the X, Y, and Z axes.

  ```cpp
  virtual void SetXYZRotateAngle(float x = 0.0, float y = 0.0,
                                   float z = 0.0) = 0;
  ```

  - `x`: Rotation angle around the X axis; `y`: Rotation angle around the Y axis; `z`: Rotation angle around the Z axis.

---

- `SetXYZTransVec`：Set the translation vector of the point cloud along the X, Y, and Z axes.

  ```cpp
  virtual void SetXYZTransVec(float x = 0.0, float y = 0.0, float z = 0.0) = 0;
  ```

  - `x`: Translation distance along the X axis; `y`: Translation distance along the Y axis; `z`: Translation distance along the Z axis, in meters.

---

- `SetDistanceRange`：Set the effective measurement range of the LiDAR. Any point clouds beyond this range will not be output.

  ```cpp
  virtual void SetDistanceRange(double min = DBL_MIN, double max = DBL_MAX) = 0;
  ```

  * `min`: Minimum measurement range of the LiDAR, in meters. Default is DBL_MIN, representing the smallest positive normalized double-precision floating-point value (i.e., the smallest positive non-zero value).
  * `max`: Maximum measurement range of the LiDAR, in meters. Default is DBL_MAX, representing the largest positive finite double-precision floating-point value.

---

- `SetAngleRange`：Set the LiDAR’s field of view (FOV) range. Any point clouds outside this angular range will not be output.

  ```cpp
  virtual void SetAngleRange(double min = 30, double max = 150) = 0;
  ```

  * `min`: Minimum angle in degrees, default is 30°.
  * `max`: Maximum angle in degrees, default is 150°.

---

- `StartParsePcap`：Start parsing PCAP (valid in offline mode only).

  ```cpp
  virtual bool StartParsePcap() = 0;
  ```

---

- `StopParsePcap`：Stop parsing PCAP (valid in offline mode only).

  ```cpp
  virtual void StopParsePcap() = 0;
  ```

---

- `GetPcapFrameNum`：Get the total number of point cloud frames in the PCAP (valid in offline mode only).

  ```cpp
  virtual int GetPcapFrameNum() = 0;
  ```

---

- `SetLidarAlgo`：Set the LiDAR algorithm configuration.

  ```cpp
  virtual void SetLidarAlgo(ILidarAlgo *lidarAlgo) = 0;
  ```

  - `lidarAlgo`：Algorithm instance, for details refer to the definition of `ILidarAlgo` in [Parameter Description](./ParameterDescription.md).

---

- `SetTimeStampType`：Set the timestamp type for each frame.

  ```cpp
  virtual void SetTimeStampType(const std::string &timestamp) = 0;
  ```

  - `timestamp`：The type of frame timestamp, supports *last_point* and  *first_point* . The default is  *last_point* . For detailed explanations, please refer to [Parameter Description](./ParameterDescription.md).

---

- `SetLidarTime`：Set whether to use LiDAR time.

  ```cpp
  virtual void SetLidarTime(bool lidartime) = 0;
  ```

  - `lidartime`：Default is true, meaning LiDAR time is used; if set to false, system time is used. For detailed explanation, please refer to [Parameter Description](./ParameterDescription.md).

---

- `SetFrameSplit`：

  Set the frame-splitting mode,  **only supported for models Scope256 and Scope128H**.

  ```cpp
  virtual void SetFrameSplit(bool frameSplit) = 0;
  ```
  - `frameSplit`：Default is `false`, which means frames are split based on angle. If set to `true`, frames are split based on scan frame count. For detailed explanation, please refer to [Parameter Description](./ParameterDescription.md).
