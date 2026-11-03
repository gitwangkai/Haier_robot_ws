# aid_person_follow

人体检测 + ReID 身份跟踪流水线。

在**板端（AidLux / Qualcomm QCS8550）**上，YOLOv8 检测与 OSNet ReID 通过
`aidlite` 跑在 **QNN DSP** 上，多目标关联使用**纯 NumPy 跟踪器**
（板端没有 PyTorch/BoxMOT，不能用 BoT-SORT），并以 **ROS 2 节点**的形式
订阅压缩图像话题，输出锁定目标的框、track id、相似度与状态。

> 使用/操作说明：`protocol/人形跟随使用说明.md`
> 前端接口：`protocol/交互式跟随接口.md`　测试：`test/README.md`

## 目录结构

```
aid_person_follow/
├── package.xml / setup.py / setup.cfg   # ament_python ROS 2 包
├── launch/person_tracker.launch.py      # 相机 + 融合点云 + 跟踪节点
├── launch/person_follower.launch.py     # PD 跟随控制节点（直连 cmd_vel）
├── launch/person_path_follower.launch.py # 直线规划器 + Nav2 控制器跟随
├── models/                              # .aidem(QNN) 与 .onnx 模型
└── aid_person_follow/
    ├── person_tracker_node.py   # ROS 2 节点（图像检测/跟踪 + 点云投影定位）
    ├── person_follower_node.py  # PD 跟随控制器（目标点 → cmd_vel）
    ├── person_path_planner_node.py # 直线规划器（standoff 目标 → /follow_path）
    ├── geometry_utils.py        # 四元数/旋转/角度/钳位小工具
    ├── qnn_person_tracker.py    # QNN 检测+ReID+身份状态机（不依赖 torch）
    ├── qnn_backends.py          # aidlite/QNN 封装
    ├── simple_tracker.py        # 纯 NumPy 多目标跟踪（ByteTrack 风格两段式 IoU）
    ├── target_identity.py       # 单人身份记忆（锁定/丢失/重识别/重选）
    ├── model_paths.py           # 模型路径解析（share 优先，源码树回退）
    ├── onnx_person_tracker.py   # 原 ONNX/BoT-SORT 版本（研发机，需 torch+boxmot）
    ├── track_onnx.py            # 视频文件推理入口（研发机）
    └── tracker_robot.py         # 旧版：直接开摄像头并控制底盘
```

## 运行（板端 / ROS 2）

```bash
colcon build --packages-select aid_person_follow --merge-install --symlink-install
source install/setup.bash

# 默认：R04M 头部相机 + 融合点云 + 跟踪节点（**跟踪默认关闭**，见下节）
ros2 launch aid_person_follow person_tracker.launch.py

# 相机 / 点云融合已在别处运行
ros2 launch aid_person_follow person_tracker.launch.py \
  start_camera:=false start_cloud_merge:=false

# 带事件日志
ros2 launch aid_person_follow person_tracker.launch.py event_logs:=true
```

`person_tracker.launch.py` 会拉起两样东西（相机默认**不在启动时拉起**，见下节）：

| 组件 | 话题 |
|---|---|
| `robot_bringup/camera_r04m.launch.py` | `/header_camera/image_raw/compressed`、`/header_camera/camera_info`（**按需启动**：`enable`/`preview` 打开，空闲时释放） |
| `aid_pointcloud_filter/cloud_merge.launch.py`（`cloud_merge_node`） | `/merged_points`（上/下 RGBD + 2D 雷达 `/scan` 融合，`base_footprint`） |
| `aid_person_follow/person_tracker_node` | 见下方发布话题表 |

### 相机按需启动（空闲时释放 `/dev/video_header`）

R04M 头部相机是独占的 USB 设备，常开会和别的程序抢。现在**只有需要画面时才开**：

- 跟踪器通过 `launch_manager` 的 `/start_launch` / `/stop_launch` 起停
  `robot_bringup/camera_r04m.launch.py`，相机是独立进程组，停止后设备真正释放；
- 相机需要的条件：**跟踪已使能**（`~/enable` 为真）**或** **预览已请求**（`~/preview` 为真）；
  两者都为假就停相机；
- 节点启动时会先同步一次（调一次 `/stop_launch`），把上次会话遗留的相机收掉；
- 开机后：跟踪关 → 相机不占用；APP 框选页面进入 → 开相机预览；离开页面 → 关相机。

```bash
# 只开相机（不跟踪），给 APP 框选用
ros2 service call /person_tracker/preview std_srvs/srv/SetBool "{data: true}"
# 释放（若跟踪也没开）
ros2 service call /person_tracker/preview std_srvs/srv/SetBool "{data: false}"
```

| 参数 | 默认 | 说明 |
|---|---|---|
| `manage_camera` | `auto` | launch 参数：`auto` = `start_camera:=true` 时不管、否则由节点管；`true`/`false` 强制 |
| `camera_launch_file` | `robot_bringup/camera_r04m.launch.py` | 由节点起停的相机 launch；空串 = 不管理 |
| `camera_start_service` / `camera_stop_service` | `/start_launch` / `/stop_launch` | `launch_manager` 的 `ControlLaunch` 服务 |
| `preview`（节点） / `preview`（launch） | `false` | 启动时是否先开相机预览 |
| `camera_wait_seconds` | `20.0` | `/start_launch` 迟迟不可用时的重试时长 |

`~/status` 里对应字段：`preview`、`camera_managed`、`camera_on`。
若相机由外部管理（比如 `start_camera:=true` 或别的程序启动），用
`manage_camera:=false` 告诉节点不要动它。

### 用 service 启动 / 关闭（默认关闭）

跟踪**默认不工作**：节点、话题、service 都在，但每一帧在解码前就被丢掉，
不发布目标、不动脖子、不占 DSP。要跟人时必须先"使能"。

| service | 类型 | 说明 |
|---|---|---|
| `/person_tracker/enable` | `std_srvs/SetBool` | 使能/关闭跟踪（`data: true` / `false`） |
| `/person_tracker/start` | `std_srvs/Trigger` | = `enable true`（同义，方便脚本/APP 统一调用） |
| `/person_tracker/stop` | `std_srvs/Trigger` | = `enable false` |
| `/person_path_planner/enable` | `std_srvs/SetBool` | 跟随规划器开关（`person_path_follower` 提供） |
| `/person_path_planner/start`、`/stop` | `std_srvs/Trigger` | 同上，Trigger 别名 |
| `/person_tracker/select_box` | `aid_robot_msgs/SelectPerson` | **交互式框选**：APP/前端在画面上框住某个人 → 锁定该人并开始跟随（见下节） |
| `/person_tracker/preview` | `std_srvs/SetBool` | 只开头部相机（不跟踪），供 APP 框选页面预览 |
| `/person_tracker/status` | `std_msgs/String` (JSON) | 含 `enabled` / `state`（`DISABLED`、`WAITING_FRAMES`、`TRACKING`…） |

```bash
# 一条命令启动整套：开始跟踪 + 同时使能跟随规划器
ros2 service call /person_tracker/enable std_srvs/srv/SetBool "{data: true}"
# 或
ros2 service call /person_tracker/start std_srvs/srv/Trigger

# 一条命令全部停止（跟踪 + 跟随）
ros2 service call /person_tracker/stop std_srvs/srv/Trigger

# 只看跟踪、不跟（把转发目标清空）
ros2 launch aid_person_follow person_tracker.launch.py follower_enable_service:=""
```

关键行为：

- **默认关闭**：`enable` 参数默认 `false`；关闭时 `on_image` 在解码前直接 return，
  `dropped` 计数累加，`~/status` 仍以 0.5 s 周期回报 `"enabled": false`，
  所以外部用 `ros2 topic echo /person_tracker/status --once` 就能确认状态；
- **一条 service 启动整体**：使能跟踪时节点会把同一请求转发到
  `/person_path_planner/enable`（参数 `follower_enable_service`，默认就是它），
  因此跟随规划器会一起使能；`/person_tracker/stop` 会把两边一起关掉。
  转发是**惰性**的：规划器没起也不会报错，只记一条 info
  （`follower_service_timeout` 默认 0.5 s）；
- **重新使能会重新认人**：关闭时调用 `tracker.reset()` 清掉已锁定的人物特征，
  下次使能时重新锁相机前的第一个人，而不是继续找上一个已经走掉的人；
- **关闭时会松开脖子**：调用 `_head_follow(False)`，避免低头姿态一直保持着
  （`head_restore_on_lost:=true` 时会恢复到此前的命令值）。

| 参数 | 默认 | 说明 |
|---|---|---|
| `enable` | `false` | 启动时是否立即开始跟踪 |
| `follower_enable_service` | `/person_path_planner/enable` | 使能时一起转发的跟随服务，空串=不转发 |
| `follower_retry_seconds` | `20.0` | 转发请求最多排队多久（s）。规划器比跟踪器晚起来时靠它补发 |

#### `ros2 service call` 看起来"卡很久"的两个原因

1. **节点还没 READY 就调用了**（最常见）。`person_tracker_node` 在
   `__init__` 里加载 QNN 模型（板端 5–10 s），之后才广告 service；在那之前
   `ros2 service call` 只是在等 ROS 图里出现这个服务。
   现在 `__init__` 末尾会打一行确认：

   ```
   Person tracker READY (services: ~/enable, ~/start, ~/stop; state: DISARMED)
   ```

   看到这行再调用就不会等。或者直接查状态：
   `ros2 topic echo /person_tracker/status --once`（关闭时也 0.5 s 发布一次）。

2. **转发给跟随器的请求曾经是阻塞的**。旧实现里 service 回调内部会
   `wait_for_service(...)`，规划器没起时这条调用要多等半个超时。
   现在改成**排队 + 0.2 s 定时器补发**（`_request_follower` /
   `_flush_follower_request`）：`/person_tracker/enable` 立即返回，
   规划器随后出现时自动补发，超时才记一条 info。

实测（无规划器在场，同一个节点连续三次调用）：591 / 590 / 782 ms，
其中约 500 ms 是 `ros2 service call` 自身的进程启动，节点侧几乎为 0。
改前同场景为 1.39 s。

如果连**相机 / 点云融合**都不想常驻，用 `start_person_tracker:=false`（在
`robot_sim.launch.py` 里）或直接用 `launch_manager` 的 `/start_launch` 起停整份 launch
（该服务要的是 launch **文件的绝对路径**，不是 `包名 文件名`）：

```bash
ros2 service call /start_launch aid_robot_msgs/srv/ControlLaunch \
  "{launch_file: '/home/aidlux/Haier_robot_ws/install/share/aid_person_follow/launch/person_tracker.launch.py'}"
ros2 service call /stop_launch aid_robot_msgs/srv/ControlLaunch \
  "{launch_file: '/home/aidlux/Haier_robot_ws/install/share/aid_person_follow/launch/person_tracker.launch.py'}"
```

两套机制的取舍：service 使能是**毫秒级、不重载模型**，适合"人来了开始跟、人走了停"；
`start_launch/stop_launch` 是**整进程起停**，会把 QNN 模型重新加载（数秒），
只在完全不打算用跟踪时才有意义。

### 交互式框选跟随（APP 指定某个人）

默认选人逻辑是"画面里最大、且连续稳定 2 s 的那个人"，多人场景（尤其是有路人
从镜头前走过）容易认错人。`/person_tracker/select_box` 让前端直接**指定**目标。

```bash
ros2 service call /person_tracker/select_box aid_robot_msgs/srv/SelectPerson \
  "{box: [420, 180, 610, 700], box_in_raw_image: false, \
     enable_tracking: true, enable_follow: true}"
```

| 字段 | 说明 |
|---|---|
| `box` | `[x1, y1, x2, y2]`，像素坐标，原点左上角；顺序随便写，节点内部排序；最小 4×8 px |
| `box_in_raw_image` | 框是否来自**未翻转**的原始相机画面。`true` = APP 直接显示 `/header_camera/image_raw/compressed` 且没做旋转；`false` = 框坐标已经与跟踪内部一致（画面来自 `~/debug/compressed`，或前端自己旋转了 180°，例如 `aidrobo_client` 的 `personFollow.vue`）。R04M 装反了，两者差一个 180° 旋转，选错就会锁到画面里对称位置的人 |
| `enable_tracking` | 同时使能跟踪（节点默认 `DISARMED`） |
| `enable_follow` | 同时使能跟随规划器（`/person_path_planner/enable`） |

返回 `success` / `message`；`track_id` 在提交时还没匹配，固定 `-1`，匹配结果
请读 `/person_tracker/target_track_id` 或 `/person_tracker/status`（`select_pending`
表示还在等帧匹配，`target_box` 就是最终锁定的框）。

匹配规则（`ONNXPersonTracker.request_box` / `_match_box`）：

1. 框入队后**抑制**"最大的人"自动入册，避免和启发式抢人；
2. 下一帧用框和所有检测候选算 IoU，取最大者（阈值 `select_box_min_iou`，默认 0.10）；
3. IoU 不够（画得太松）时，退化为"包含框中心的最小候选框"；
4. 匹配上就 `TargetIdentity.select()` 入册 → 后续全部走原有的 ReID 跟踪/丢失重识别；
5. `select_box_hold_seconds`（默认 5 s）内一直匹配不上就丢弃该框，自动选人逻辑恢复。

| 参数 | 默认 | 说明 |
|---|---|---|
| `select_box_hold_seconds` | `5.0` | 框等待匹配的时长（按处理帧折算，0 = 永不过期） |
| `select_box_min_iou` | `0.10` | 低于该 IoU 时改用"框中心落在候选内"匹配 |

前端要点：框坐标必须是**画面像素**（不是归一化坐标）；把 APP 显示分辨率换算成
相机原始分辨率后再发；建议只在 `enable_tracking` 的那次调用里画框，后续可以用
`/person_tracker/target_box` 显示锁定状态。


### 输入话题与消息类型

节点同时支持两种消息，`image_type` 默认为 `compressed`（也可设为 `auto`，
从话题声明的类型自动判定，话题还没出现时会每 0.5 s 重试）：

| `image_type` | 消息类型 | 例子 |
|---|---|---|
| `auto` | 自动判定 | — |
| `raw` | `sensor_msgs/Image` | `/aurora_1/rgb/image_raw`（`bgr8` 640×400 @11.5 Hz） |
| `compressed`（默认） | `sensor_msgs/CompressedImage` | `/header_camera/image_raw/compressed` |

`raw` 支持 `bgr8` / `rgb8` / `bgra8` / `rgba8` / `mono8`，并处理行填充（`step`）。

发布话题（命名空间 `/person_tracker`）：

| 话题 | 类型 | 说明 |
|---|---|---|
| `/person_tracker/target_box` | `std_msgs/Float32MultiArray` | 目标框 `[x1,y1,x2,y2]`；无目标时为空 |
| `/person_tracker/target_track_id` | `std_msgs/Int32` | 稳定 track id；无目标为 `-1` |
| `/person_tracker/similarity` | `std_msgs/Float32` | ReID 相似度；不可用时为 `-1` |
| `/person_tracker/status` | `std_msgs/String` | JSON 状态快照（state/丢失方向/耗时/FPS/position_source/ankle_ignored/cloud_ring_dropped/坐标） |
| `/person_tracker/target_position` | `geometry_msgs/PoseStamped` | 目标**重心**，默认在 `odom` 下（融合点云框内的点求平均） |
| `/person_tracker/target_points` | `sensor_msgs/PointCloud2` | 被选中的目标点（rviz 可用于检查投影） |
| `/person_tracker/camera_extrinsic_correction` | `geometry_msgs/Vector3` | **输入**：相机外参在线修正（x=roll, y=pitch, z=yaw，单位度） |
| `/person_tracker/ankle_points` | `sensor_msgs/PointCloud2` | 筛选出的脚踝激光点（`base_scan` 系，rviz 可看） |
| `/person_tracker/debug/compressed` | `sensor_msgs/CompressedImage` | RGB 标注图 + 全点云投影（彩虹点）+ 命中点（橙点） |
| `/person_tracker/depth_debug/compressed` | `sensor_msgs/CompressedImage` | 仅在旧版深度图模式下发布 |

## 融合点云 → 三维重心（默认方式）

`cloud_merge_node` 把上/下 RGBD 与**2D 雷达 `/scan`** 融合成 `/merged_points`
（`base_footprint`）：LaserScan 每束按 `range`/`angle` 展开成 `base_scan` 下 z=0 的平面点，
再经 TF 转到 `base_footprint`（实测约 715 点落在 z=0.15 m 的高度切面上）。
跟踪节点不再用深度图，而是把**融合点云投影到图像里**，取落在人体框内的点求重心：

1. 由 TF 取 `camera_frame ← 点云帧` 的外参（`head_camer_Link`），叠加
   `camera_rpy_deg` 把该 link 旋到**光学坐标系**（REP-103：x 右、y 下、z 前）；
2. 用**内参**把点云投到像素：`u = fx·x/z + cx`，`v = fy·y/z + cy`；
   内参来自 `camera_info_topic`，R04M 未标定（K 全 0）时按 `camera_hfov_deg`
   估算 `fx=fy=(W/2)/tan(hfov/2)`，也可用 `fx/fy/cx/cy` 直接指定；
3. 只保留落在目标框内的点（框先按 `pointcloud_box_scale` 内缩，避免边缘混入背景），
   点数 < `pointcloud_min_points` 则本次不出坐标；
4. **最近密集深度切片**：在框内按 `pointcloud_depth_bin` 做深度直方图，只保留
   最前面的密集切片 ±`pointcloud_depth_window`（默认 1.0 m），把墙、背后的人剔除；
5. 命中点求平均得到重心，经 TF 变到 `target_frame`（默认 `odom`），
   发布 `~/target_position`，供 `person_follower` 直接使用。

调试：`~/debug/compressed` 会把命中的点画成橙色小点。点若没贴在人体上，
说明外参/内参需要调整（见下）。

### 图像 ↔ 点云时间同步（人走得快时不重合的根因）

相机 15 Hz、融合点云 15 Hz 但二者**不是同一帧**，且点云从采集到发布还有几十毫秒
流水线延迟。若直接用「最新一帧点云」投影到「当前图像」，人到相机之间的
相对运动会变成固定偏差：以 1 m/s 走、滞后 100 ms 就是 10 cm 的错位，
表现为框与点云“错开半个身位”。

节点默认按**时间戳匹配**，分三层处理：

1. **选帧**：缓存最近 `pointcloud_history_size`（默认 30 帧 ≈ 2 s）点云，
   对每张图像选**时间戳最接近**的那一帧，而不是最新一帧
   （`pointcloud_sync:=true`）。`~/status` 的 `cloud_sync_ms` 是
   `点云时间戳 − 图像时间戳`，`--` 表示暂无点云；
2. **运动补偿**：把点云用 `sync_frame`（默认 `odom`）串起来，
   按 `T_cam(image_stamp) ← sync ← cloud(cloud_stamp)` 投影，
   把机器人自身在这段时间里的平移/旋转扣掉
   （`pointcloud_motion_compensate:=true`）。原地转 1.75 rad/s、滞后 30 ms
   的实测偏差从 **31 px** 降到 **0**；
3. **延迟等待**：若最近的云也超出 `pointcloud_sync_tolerance`（默认 0.08 s），
   这一帧**先不发坐标**，把框挂起；等时间戳合适的点云到达时立刻补发
   `~/target_position`（最长等 `pointcloud_sync_wait`＝0.15 s）。
   稳态下触发率约 **1%**。

同时 `cloud_merge_node` 也加了 `sync_window`（默认 0.15 s）：三路传感器帧
时间差超过它就**不参与**本帧融合，避免把 0.4 s 前的 RGBD 帧和当前雷达帧混在
一起（那同样会让运动的人“重影”）。发布频率提到 15 Hz（与相机同频），实测
`cloud_sync_ms` 从 10 Hz 时的 **−65 ms**（中位）降到 **−18 ms**，
94% 的帧落在 ±80 ms 内。

> 若两个话题的时间基准不同（例如相机用系统时间、点云用 ROS 时间），偏差会
> 超过 `sync_max_offset`（默认 2 s），节点会打印一次警告并**自动退回**
> “用最新点云”的旧行为，不会因为同步而丢帧。

### 脚踝激光过滤（2D 雷达 → 人体脚踝点）

参考 [TeamSOBITS/2d_lidar_person_detection (humble-devel)](https://github.com/TeamSOBITS/2d_lidar_person_detection/tree/humble-devel)
的 `dr_spaam/utils/utils.py::generate_pseudo_labels`：2D 雷达装在脚踝高度，
人体在扫描平面上只是一小段圆弧，这段圆弧比"整框点云求平均"可靠得多。
节点直接在 `/scan` 上做同样的三步筛选（`ankle_enable:=true`，默认开启）：

1. **框下半部分**：只保留投影到目标框下 `ankle_bottom_fraction`（默认 0.5，
   即下半身）之内的扫描点，并丢掉 `ankle_max_range`（默认 20 m）以外的回波；
2. **距离 k-means（k=2）**：对框内点的距离 `r` 做两中心聚类，
   近的一簇才是人，远的一簇是背景（墙、后面的人）——与参考实现一致；
3. **mean-shift 找脚踝簇**：以近簇中心为种子，在 xy 平面上按
   `ankle_mean_shift_radius`（默认 0.5 m）迭代收敛，
   收敛后的簇就是该人的脚踝圆弧；点数不足 `ankle_min_points`
   或宽度超过 `ankle_max_width`（近似直线的一段墙）则丢弃。
### 定位源优先级（`pointcloud_priority`，默认 true）

**深度点云优先，雷达只是兜底。** 每帧的处理顺序是：

1. **融合点云**（`/merged_points`）先算：框内点数 ≥ `pointcloud_min_points`
   且通过最近深度切片筛选 → 用它作定位结果；
2. 点云成功时，**同一框内的雷达数据直接忽略**——脚踝过滤**根本不会运行**，
   因此 `~/ankle_points` 不发布、调试图不画绿点，`~/status` 里
   `ankle_ignored: true`、HUD 显示 `ankle: ignored (cloud)`。
   同时省掉一次 `/scan` 投影与聚类；
3. 点云失败（框内点数不足，例如人比 RGBD 最小量程还近；或没有时间对齐的帧
   `cloud_need_sync`）才退回脚踝激光弧；
4. 旧版深度图模式仍在二者之间作为补充（默认关闭）。

```bash
# 恢复旧行为：脚踝弧永远优先
ros2 launch aid_person_follow person_tracker.launch.py pointcloud_priority:=false
# 点云生效时仍想看脚踝弧（只做可视化，不影响定位）
ros2 launch aid_person_follow person_tracker.launch.py ankle_debug_when_cloud:=true
```

> 为什么要这样：融合点云带真实三维形状（人的躯干），而 2D 雷达只看到**脚踝前表面**
> 那一小段弧，质心必然偏近约一个腿半径、高度也固定在 z≈0.15 m。
> 两者混用会把重心拉低拉近，所以能用点云就不掺雷达。

### 剔除点云里的雷达环（`pointcloud_drop_lidar_ring`，默认 true）

只"跳过脚踝过滤"还不够：`cloud_merge_node` 把 `/scan` 也并进了 `/merged_points`，
那圈点**本身就在框内**，直接平均同样会把重心拉下去。所以点云路径会先剔除雷达环：

- 雷达扫描平面由 TF 给出——`base_scan` 的原点与 z 轴：点 `p` 满足
  `|dot(p − origin, normal)| ≤ pointcloud_lidar_ring_tolerance`（默认 0.03 m）
  就判定为雷达回波并丢弃；
- 用 TF 而不是硬编码高度，雷达重新安装后仍然有效；
- 平面只查一次 TF 并按 (帧, 时间戳) 缓存；`~/status` 的 `cloud_ring_dropped`
  给出本帧丢掉的点数。

实测（本机当前场景）：`/merged_points` 共 623 点，其中 **623 点（100%）落在扫描平面上**，
即该帧只有雷达（上 RGBD 的输入 `/aurora_2/points2_filted` 当时是空的）。
剔除后框内不足 `pointcloud_min_points`，于是正确回落到脚踝过滤——
而不是像以前那样把 600 多个雷达点平均成一个 z≈0.11 m 的"人"。

```bash
# 关掉环剔除（回到把雷达点和深度点一起平均的旧行为）
ros2 launch aid_person_follow person_tracker.launch.py pointcloud_drop_lidar_ring:=false
# 雷达装得更高/更斜，放宽平面厚度
ros2 launch aid_person_follow person_tracker.launch.py pointcloud_lidar_ring_tolerance:=0.05
```
随后簇的质心经 TF 变到 `odom`，作为 `~/target_position`
（`ankle_use_for_position:=true`，失败时自动回退到整框点云重心），
同时把这一圈点云发布到 `~/ankle_points`（`base_scan` 系）供 rviz 查看。

```bash
# 只输出脚踝点，不用它做定位
ros2 launch aid_person_follow person_tracker.launch.py ankle_use_for_position:=false
# 调阈值：人远时可放大最大距离，密集场景可缩小 mean-shift 半径
ros2 launch aid_person_follow person_tracker.launch.py \
  ankle_max_range:=15.0 ankle_mean_shift_radius:=0.4
# 关掉
ros2 launch aid_person_follow person_tracker.launch.py ankle_enable:=false
```

调试图上的颜色约定：

| 颜色 | 含义 |
|---|---|
| 暗青色小点 | 当前帧投影到图像里的**全部** `/scan` 点（`debug_project_scan`） |
| **亮绿色点 + 绿框 `ANKLE n pts`** | 筛选出的脚踝圆弧及其包围框（点云生效时不画，HUD 显示 `ankle: ignored (cloud)`） |
| 彩虹色点 | 整个融合点云投影（红近蓝远） |
| 橙色点 | 落在目标框内、参与点云重心的点 |

> 实测（3 m 外静止目标）：脚踝簇质心与真实簇中心的偏差 **0.07 m**，
> 落在墙上的框返回空（被 `ankle_max_width` / 距离聚类丢弃）。
> 2D 雷达只能看到脚踝的**前表面**，所以质心比人体中心略近约一个腿半径，
> 对跟随（0.5 m 间距）无影响。

### 相机外参标定（俯仰不准时用 topic 现场修正）

本机 URDF 的头部相机 link 拼写为 **`head_camer_Link`**，且它是**机体坐标系**
（x 前、y 左、z 上）；`usb_cam` 给图像打的是 `head_camera_link`（TF 里不存在）。
另外 URDF 里 `head_camer_joint` 有 **-19° 俯仰**，但运行期 TF 里该 link 基本是水平的，
所以投影常常偏低——尤其**2D 雷达环在 z≈0.15 m（近地面）**，相机平视时它整圈落在图像
下边界以外，看起来就像“雷达数据没进画面”。

节点提供**在线修正 topic**（不用重启、不用重编译）：

```bash
# Vector3 单位是「度」：x=roll, y=pitch, z=yaw，叠加在 camera_rpy_deg 之上
ros2 topic pub --once /person_tracker/camera_extrinsic_correction \
  geometry_msgs/msg/Vector3 "{x: 0.0, y: -19.0, z: 0.0}"
```

修正值会显示在调试图 HUD 上（`offset r+0.0 p-19.0 y+0.0 deg`），也出现在
`~/status` 的 `camera_extrinsic_correction_deg` 里。

**一条命令自动扫描**（推荐）。它会逐个发布角度、读回 `~/status` 里的
`cloud_debug_points`，直接给出可见点最多的一组：

```bash
# 先起跟踪节点（需 publish_debug_image:=true，HUD/调试图是统计来源）
ros2 launch aid_person_follow person_tracker.launch.py
# 扫俯仰 -40..+10，步长 5
ros2 run aid_person_follow tune_camera_offset --axis pitch --start -40 --stop 10 --step 5
# 也可以扫 roll / yaw / 三个一起
ros2 run aid_person_follow tune_camera_offset --axis all --start -20 --stop 20 --step 5
# 只设一个值不扫描
ros2 run aid_person_follow tune_camera_offset --set 0 -19 0
```

找到合适值后写进 launch 参数（与 topic 数值一一对应，下次启动自动生效）：

```bash
ros2 launch aid_person_follow person_tracker.launch.py camera_offset_deg:='0 -19 0'
```

> 判定标准：**让橙色/彩色点贴在真实物体表面上**。最直观的是雷达环（近地面那一圈）
> 应该与画面里的地面/墙脚重合；点整体偏低就把 pitch 调负，偏高就调正。
> `debug_cloud_max_range`（默认 15 m）决定最多画多远，调小画面更干净。

### 调试图说明（`/person_tracker/debug/compressed`）

- 绿色框 = 锁定的目标人，灰色框 = 其它候选；
- **彩虹色小点 = 整个融合点云投影**（红=近、蓝=远，含 2D 雷达环与墙面），
  这就是检查内参/外参是否正确的依据；
- 橙色点 = 落在人体框内、参与重心计算的那些点；
- HUD 第三行显示 `cloud: N pts`、`sync ±Nms`（点云与图像的时间差）
  与当前外参偏移。

### 相机内参

内参来自 `camera_info_topic`；R04M 出的是**未标定** `CameraInfo`（K 全 0），
此时按 `camera_hfov_deg`（默认 60°）估算 `fx=fy=(W/2)/tan(hfov/2)`，也可用
`fx/fy/cx/cy` 直接给值。若发现投影整体“缩放”不对（近处挤、远处散），先怀疑 FOV：
1280×720 时 60° HFOV → fx≈1109，90° → fx≈640。

## 旧版：深度图 → 三维坐标（`depth_enable:=true`）

`pointcloud_enable:=false depth_enable:=true` 时回退到原来的深度图方案：

1. 取目标框在**传感器坐标系**下的位置（自动反掉 `flip_*` 的显示翻转，并缩放到深度图分辨率）；
2. 只对目标框**中心 `depth_roi_scale` 部分**（默认 50%）采样——框边缘容易混入背景；
3. 过滤无效/越界深度（`depth_min`~`depth_max`），按 `depth_stat`（`mean`/`median`）
   取平均，并要求有效像素 ≥ `depth_min_pixels`；
4. 用**内参**把 ROI 中心反投影为相机坐标系下的三维点，再经 TF 到 `target_frame`。

## 跟踪时降低脖子电机（`head_track_enable`）

锁定目标后，跟踪节点会把脖子（`bozi_joint`，`dm_motor_node` 驱动）打到**最低角度**。

**注意：指令方向与物理方向相反**（`motor_control_node.cpp`：
`target_motor = upper_limit + lower_limit - value`），实测映射：

| `/target_head_position` | 电机 | `bozi_joint` | 物理姿态 |
|---|---|---|---|
| `head_upper_limit`（−1.970） | 低端限位 | **+0.34** | **最低**（相机光轴水平） |
| `head_lower_limit`（−2.628） | 高端限位 | −0.30 | 最高（光轴抬高约 36°） |

所以**低头要发 `head_upper_limit`**，发 `head_lower_limit` 反而仰头（早期版本就是发错了，
表现为“头仰到最高”）。`sensor_diagnostics` 的 `header_down` 服务同样是用
`head_upper_limit - 0.05`，与这里一致。

实现要点：

- 订阅 `head_lower_limit` / `head_upper_limit`（`transient_local` + reliable，
  与电机节点同 QoS，晚启动也能收到），`down` 时取 `upper - margin`；
- **必须留边距**：`dm_motor_node` 用 `value < lower || value > upper` 丢弃越界指令，
  而限位值经 Float32 往返后会略微越界（实测发精确限位被静默丢弃）；
  节点还会把 margin 限制在量程一半以内，保证夹取窗口不会反转；
- **不能周期性重发**（见下），只在脖子偏离目标超过 `head_hold_tolerance`
  （默认 0.06 rad）时才重新下达；有 `/joint_states` 反馈就用反馈判断，
  拿不到反馈才退回定时重发（并且只警告一次）。

### 为什么会上下晃动（已修）

`dm_motor_node` 在“到位且底盘静止”时会**主动松开力矩**：

```cpp
// motor_control_node.cpp:555-578
if (command_in_progress_ && isTargetReached(motor)) {
    command_in_progress_ = false;           // 目标达成
    target_position_ = motor->Get_Position();
}
const bool should_hold_position = robot_is_moving_ || command_in_progress_;
if (!should_hold_position) setTorqueEnabled(motor, false);   // ← 力矩归零
```

力矩归零后脖子靠重力自由下垂，实测静止角比“最低指令位置”还低 **0.034 rad**
（电机坐标 −2.6423 vs 指令 −2.6083，甚至略越过软件限位 −2.6283）。
若跟踪时**每 0.3 s 重发指令**，就形成极限环：

```
重发 → 力矩恢复 → 抬到 −2.6083 → 到位 → 力矩归零 → 重力掉到 −2.6423 → 重发 …
```

电机节点日志实测 **610 次 “Motor torque restored”**，周期 0.6–1.0 s，
峰值约 **0.02 rad ≈ 1.1°**，就是看到的“上下晃动”。

修法：用 `/joint_states` 的 `bozi_joint` 做反馈，指令角 = `value - mid`
（`mid=(lower+upper)/2`，实测 −1.990 → +0.309，与真机 +0.32 一致），
只有 `|实测 - 指令| > head_hold_tolerance` 才重发。由于重力静息误差只有 0.034 rad，
默认 0.06 的容差内**完全不会重发**，头稳稳停住。

实测对比（同为跟踪状态）：

| 指标 | 修前 | 修后 |
|---|---|---|
| `bozi_joint` 峰峰值 | 0.0200 rad | **0.0000 rad**（401 帧） |
| 力矩循环次数 | 610 | **1**（仅接管那一次） |
| 静止角 | 0.323↔0.343 抖动 | 恒定 **+0.3431** |

> 为什么干脆不“抱死”：最低位置本身就是靠重力压到的机械止点，
> 软件可下达的范围到不了更下面（`value ∈ [lower, upper]` 映射出的电机目标
> 最远只到 −2.6283），所以最稳的状态就是松力矩后停在那里。

调参：

```bash
# 头仍轻微上下动 → 加大容差（0.06 → 0.10）
ros2 launch aid_person_follow person_tracker.launch.py head_hold_tolerance:=0.10
# 完全没有 /joint_states → 只能退回定时重发（会晃），务必保证 dm_motor 在运行
ros2 launch aid_person_follow person_tracker.launch.py head_joint_topic:=/joint_states
```

```bash
# 默认：跟踪即低头（最低角度）
ros2 launch aid_person_follow person_tracker.launch.py
# 反过来（跟踪时抬头）
ros2 launch aid_person_follow person_tracker.launch.py head_track_target:=up
# 关闭脖子联动
ros2 launch aid_person_follow person_tracker.launch.py head_track_enable:=false
# 用固定角度（直接给 /target_head_position 的值）
ros2 launch aid_person_follow person_tracker.launch.py head_track_position:=-2.45
# 丢失目标后恢复跟踪前的位置
ros2 launch aid_person_follow person_tracker.launch.py head_restore_on_lost:=true
```

`~/status` 里的 `head_tracking` / `head_target` / `head_command` /
`head_lower_limit` / `head_upper_limit` 可直接确认状态。

> 注意 1：`rosbridge_websocket`、`sensor_diagnostics_node`、`aging_control_node` 也发布
> `/target_head_position`，老化测试（`aging_control`）会周期性上下摆头，
> 与本节点抢控制权，测试跟随时请先暂停老化程序。
>
> 注意 2：跟踪开始时本节点会下达一次指令并在脖子偏离超过 `head_hold_tolerance`
> 时纠正，因此**手动 `ros2 topic pub` 会被下一次纠正覆盖**；想手动摆头请先
> `head_track_enable:=false`。
>
> 注意 3：实测 R04M 头部相机**不随脖子转动**（两个极限位置的图像完全一致），
> 所以低头不影响图像内容；但 URDF 把 `head_camer_Link` 挂在 `pingmu_Link` 下，
> 脖子转动时 TF 会随之变化。当前“最低角度”对应的 TF 姿态≈水平，
> 与已标定的 `camera_offset_deg` 一致，故点云投影不受影响。

## 直线规划器 + Nav2 控制器跟随（`person_path_follower.launch.py`）

除了上面的 PD 直连 `cmd_vel`，还有一条**走导航控制器**的跟随链路：
`person_path_planner_node` 把"与人保持 `standoff_distance`（默认 1 m）"变成一条**直线路径**，
通过 Nav2 的 `/follow_path` action 交给 `controller_server`（MPPI / 纯跟踪 shim）执行，
因此自带代价地图避障、速度平滑与碰撞监控：

```
person_tracker ──target_position(odom)──> person_path_planner
        │                                      │ /follow_path (action)
        │                                      ▼
        └──────────────  controller_server ──> cmd_vel_nav
                                                 │
                            velocity_smoother ──> cmd_vel
                                                 │
                       collision_monitor ──> cmd_vel_remote_ctrl_safe ──> 底盘
```

几何：目标点在人→机器人方向、离人正好 `standoff_distance`，
**不会为了追人而穿过人**；目标朝向始终面向人。

```
person ──── 1.0 m ────● goal          ● 目标点
        (机器人一侧)   ↑ 朝向人        机器人沿直线走到 ● 并面向人
```

- 机器人比 1 m 更近且 `allow_backup:=false`（默认，MPPI 为单向前进）时，
  目标点改成本机位置 → 只做原地转向面向人，**不倒车**；
- 还有一个容易忽略的**近距离区间**：人在 1.0–1.05 m（刚好在 standoff 之外、但偏在
  侧面/身后）时，几何算出的 standoff 目标点会落在**机器人身后几厘米**。MPPI 单向前进，
  纯跟踪的前视点在后 → 机器人会**往反方向转**，永远转不正（真机实测：应转 +60°，
  实际转了 −5.6°，朝向误差 65.6°）。处理规则：`allow_backup:=false` 时，若 standoff
  目标点落在当前朝向的后方（`along = dx·cosθ + dy·sinθ < 0`），同样退化为
  **原地转向面向人**（目标=本机位置，yaw 指向人）。
  → 只有 `allow_backup:=true` 才真的倒车补足 1 m 间距。
- 重规划很克制：人移动超过 `replan_distance`（0.2 m）才换目标，
  或 `replan_period`（1.5 s）刷新一次**原地转向**的朝向（人没动但机器人被转偏/里程计漂移/
  转向没转够时会补一次；机器人正在跑真实路径时**不会**被这个心跳打断，避免中途取消
  goal 造成走走停停）；抖动 5 cm 不会引起换目标；
- 换目标时**先取消旧 goal 再把新路径接上**，中间不留空档（否则控制器会先停车）；
- 丢目标超过 `target_timeout`（0.7 s）或节点关闭时取消 goal。

### 近距离：PID 直接控制转向（`close_rotate_enable`）

**判定条件改成"还有没有路可走"**：`goal_for()` 算出的 standoff 目标离机器人很近
（`<= max(goal_tolerance, min_path_length)`，默认 0.12 m）且朝向误差也不大时，说明
目标点就在脚下，`/follow_path` 一个来回（发 goal → 接受 → 控制器规划 → 纯跟踪）
要好几百毫秒，转起来又慢又抖。这一区间改为**释放 Nav2，直接对底盘做偏航 PID**。

> 旧版用固定距离带（`<= close_distance` 1.2 m 进、`> close_distance + close_hysteresis`
> 1.35 m 出）判断，导致人往后退 20–30 cm 时机器人还在原地只转头、看起来像卡死；
> 现在只要 standoff 目标重新出现在前方 12 cm 以外就立刻交回 Nav2。

```
e = wrap(atan2(person - robot) - robot_yaw)
wz = kp·e + ki·∫e dt + kd·de/dt      → clamp(±rot_max_angular)
```

- 只发 `angular.z`，`linear.x` 恒为 0（近了就只转头，不往前顶人）；
- 独立 `rot_rate`（20 Hz）定时器，不受 `control_rate`（5 Hz）拖累；
- 抗积分饱和：输出饱和时停止积分，积分项单独夹到 `rot_i_clamp`；
- 微分项一阶低通（`rot_d_filter`），避免视觉抖动放大成抖动转向；
- `|e| <= rot_tolerance`（0.05 rad ≈ 2.9°）→ 清零积分并持续发 0，原地停住；
- 人重新走远、standoff 目标回到前方 > `max(goal_tolerance, min_path_length)` 时交回
  路径规划器（`close_hysteresis` 只在"进入"方向上作为额外保护）；
- 交回时补发 3 次零速（单帧 Twist 丢了底盘会保持上一次角速度），并重置
  `_last_send` 让路径立刻重发；
- `close_rotate_enable:=false` 可完全退回纯 Nav2 模式（原有行为，作为对照/保底）。

> 因为近了只转头不走，稳态间距会落在 `standoff … standoff + 0.12 m` 之间（≈1.0–1.12 m）。
> 想贴得更近就调小 `standoff_distance`，不要小于 0.8 m。

### 跟丢→重新识别：立刻换目标，不等旧 goal 跑完

跟踪器重新给出位置的那一刻（`_clear_lost_state`）不只清 `_sent`，还会置
`_replan_now`，下一帧直接**取消开往冻结点的旧 goal 并把新路径接上**（新目标不值得
走时则取消后原地保持）。

> 之前只清 `_sent`：只要旧 goal 还活着，重规划分支就进不去（`_sent is None`），
> 机器人会一直执行"开往最后目标点"的旧路径，看起来就是"认回人了却站着不动"，
> 直到人走进 `close_distance`（PID 模式会取消 goal）才"突然醒过来"。

另外加了 **action 看门狗**：`FollowPath` 卡在 `SENDING`/`CANCELLING` 超过
`action_watchdog_seconds`（默认 5 s）时丢弃该 goal 并重新规划，避免控制器
不回应导致永久冻结。`~/status` 里可以看到 `action_state`、`action_state_age_s`、
`target_age_s`、`replan_pending`。

```bash
# 默认：1.2 m 内 PID 转向
ros2 launch aid_person_follow person_path_follower.launch.py
# 转向更猛 / 更柔
ros2 launch aid_person_follow person_path_follower.launch.py rot_kp:=2.5 rot_max_angular:=1.5
ros2 launch aid_person_follow person_path_follower.launch.py rot_kp:=1.2 rot_max_angular:=0.8
# 关掉 PID，完全交给 Nav2
ros2 launch aid_person_follow person_path_follower.launch.py close_rotate_enable:=false
```

| 参数 | 默认 | 说明 |
|---|---|---|
| `close_rotate_enable` | `true` | 近距离 PID 转向总开关 |
| `close_distance` | `0.0` | `0` = 自动 `standoff + 2·goal_tolerance`；现在主要用于"进 PID"的距离上限，是否驱动以 standoff 目标间隙为准 |
| `close_hysteresis` | `0.15` | 进入 PID 时额外的距离余量（m） |
| `action_watchdog_seconds` | `5.0` | `FollowPath` 卡在 SENDING/CANCELLING 超过该时长就丢弃重规划（0 = 关闭） |
| `cmd_vel_topic` | `/cmd_vel_remote_ctrl` | PID 输出的 Twist 话题 |
| `rot_rate` | `20.0` | PID 回路频率（Hz） |
| `rot_kp` / `rot_ki` / `rot_kd` | `1.8` / `0.4` / `0.08` | 偏航 PID 增益 |
| `rot_i_clamp` | `0.6` | 积分项贡献上限（rad/s），抗饱和 |
| `rot_d_filter` | `0.7` | 微分低通系数 |
| `rot_max_angular` | `1.2` | 角速度限幅（rad/s） |
| `rot_tolerance` | `0.05` | 认为"已面对人"的误差（rad） |

#### 跟丢之后：继续驶向最后的目标点

跟踪器一旦没有目标框就停止发布 `target_position`（短暂遮挡、被人挡住、或者真的丢了）。
以前规划器在 `target_timeout`（0.7 s）后就取消 `FollowPath` 原地停下；现在**默认继续走**：

1. 判定跟丢的那一刻，用**最后一次看到的人的位置**算出 standoff 目标并**冻结**；
2. 一直朝这个冻结目标重规划（人再出现就恢复正常跟随，目标随之更新）；
3. 到达冻结目标（`goal_tolerance` + `align_threshold` 内）后原地保持，
   `status` 里 `state: lost_hold`、`lost_goal_reached: true`。

`/person_tracker/stop`（或 `/person_path_planner/stop`）仍然会立刻取消目标停车，
所以"用户主动停止"和"跟丢"是两条不同的路径。

| 参数 | 默认 | 说明 |
|---|---|---|
| `keep_last_goal_on_lost` | `true` | 跟丢后是否继续驶向最后的目标点；`false` 恢复旧行为（跟丢即停） |
| `lost_give_up_seconds` | `0.0` | 跟丢后最多坚持多久（s），`0` = 一直走到目标点为止 |
| `lost_retry_limit` | `3` | 期间 `FollowPath` 被 abort/拒绝几次后放弃（`0` = 无限重试） |

`status` 里对应字段：`lost`、`lost_seconds`、`lost_goal_reached`、`lost_retries`、
`goal_distance`（机器人到冻结目标的距离）。`state` 多出 `lost_driving` / `lost_hold`。

```bash
# 默认：跟丢继续走到最后目标点
ros2 launch aid_person_follow person_path_follower.launch.py
# 恢复旧行为：跟丢立刻停
ros2 launch aid_person_follow person_path_follower.launch.py keep_last_goal_on_lost:=false
# 跟丢后最多再走 10 s，之后放弃
ros2 launch aid_person_follow person_path_follower.launch.py lost_give_up_seconds:=10.0
```

```bash
# 前置：导航栈已运行（controller_server active），先跑 person_tracker.launch.py
ros2 launch aid_person_follow person_path_follower.launch.py
# 保持 1.5 m、更积极重规划
ros2 launch aid_person_follow person_path_follower.launch.py \
  standoff_distance:=1.5 replan_distance:=0.15 replan_period:=1.0
# 先不跟，用服务开启
ros2 launch aid_person_follow person_path_follower.launch.py enable:=false
ros2 service call /person_path_planner/enable std_srvs/srv/SetBool "{data: true}"
```

| 话题/服务 | 说明 |
|---|---|
| `/person_path_planner/path` | `nav_msgs/Path`，规划出的直线（rviz 里看） |
| `/person_path_planner/status` | JSON：目标点、距离、路径长度、朝向误差、`mode`（`path`/`close_rotate`）、PID 的 `rot_wz`、action 计数 |
| `/person_path_planner/enable` | `std_srvs/SetBool` 开关 |
| `/cmd_vel_remote_ctrl` | 仅 `close_rotate` 模式下的 `geometry_msgs/Twist`（只有 `angular.z`） |

> ⚠️ **不要同时运行 `person_follower.launch.py`（PD 直连版）**，两者都会驱动底盘。
> 本规划器需要 Nav2 栈，但**不需要** `bt_navigator`：没有全局规划步骤，直线就是规划结果。
> 路径发布在 `odom`（本地代价地图的 global_frame，且跟踪器本来就在 odom 下输出）。
>
> 参数 `controller_id` 默认 `FollowPath`（对应 `controller_plugins: ["FollowPath"]`），
> `goal_checker_id` 默认为空——与生产用的行为树节点一致（它同样留空，由控制器选默认）。

### 跟随速度上限：谁在限速

跟随时感觉"机器人走得慢"，限速一共有 4 层，逐层叠加（`cmd_vel` 链路上谁更小谁生效）：

| # | 位置 | 参数 | 原值 | 效果 |
|---|---|---|---|---|
| 1 | `collision_monitor` SafetyZone | `time_before_collision` | **2.0 s** | **跟人时的真凶**：人被自己当成障碍物，`v ≤ (人距 − 0.23)/2.0` → 人在 1 m 时只允许 **0.385 m/s**，越近越小 |
| 2 | `controller_server` FollowPath | `pp_desired_linear_vel` | **0.35 m/s** | 跟人路径大多 < 1.2 m，插件全程处于纯跟踪段，**峰值恒为 0.350** |
| 3 | `controller_server` FollowPath | `vx_max` / `pp_max_linear_accel` | 0.60 / 0.5 | 路径 > 2 m 才可能到 0.6；起步 0→0.5 要 1 s / 0.25 m |
| 4 | 底盘 `differential_drive_node` | `remote_linear_x_limit` | 0.50 m/s | **物理天花板**，`/cmd_vel_remote_ctrl_safe` 之上的值一律裁掉 |

`velocity_smoother`（`max_velocity 0.6`、`max_accel 0.5`）不是瓶颈。

collision_monitor 的 approach 模型（Nav2 源码 `processApproach`）：先按当前速度模拟前进，
求障碍点落进 SafetyZone 圆的碰撞时间 `t`，再整体缩放 `v_out = v_in · t / time_before_collision`，
因此等效限速就是 `(障碍物距离 − radius) / time_before_collision`。沙箱实测（`cmd_in 0.5`、
人正前方、5 点激光簇）：

| 人距 | 2.0 s（原） | 1.0 s（现） |
|---|---|---|
| 1.0 m | 0.375 | **0.500**（不再限速） |
| 0.6 m | 0.175 | 0.350 |
| 0.3 m | 0.025 | 0.050 |

**已调整**：

- `src/robot_bringup/param/collision_monitor_params.yaml`：`SafetyZone.time_before_collision`
  **2.0 → 1.0**（仍保留 1 s 碰撞时间窗，硬停半径还是 0.23 m）；
- `src/aid_navigation2/param/nav2_params.yaml`：`pp_desired_linear_vel` **0.35 → 0.50**
  （= 底盘 `remote_linear_x_limit`，再高也会被底盘裁掉）。

实测（假里程计闭环，路径 0.35/0.6/0.9/1.2/2/3/5 m）：峰值从 **0.350 全部提升到 0.500 m/s**。

> 改这两个文件后要重新 `colcon build --merge-install --packages-select aid_navigation2 robot_bringup`
> 并重启导航/底盘（`sudo systemctl restart ros_launch`），运行中的节点不会重读 YAML。
> 想在运行中临时验证：`ros2 param set /collision_monitor SafetyZone.time_before_collision 1.0`。
> 想让机器人跟得更快只调 `time_before_collision` 就够；超过 0.5 m/s 必须同时放宽
> `remote_linear_x_limit`（底盘）与 `vx_max` / `max_velocity`（Nav2）。

实测（真机 Nav2 栈、假 action server 做协议验证）：路径 22 个点、末端距人
**1.000 m**、起点与机器人位姿重合、偏离直线 **0.00 mm**；人走 0.8 m →
1 次取消 + 1 次新目标；人贴近到 0.4 m → 只发原地转向路径（位移 0.000 m）；
人离开视野 → 取消 goal。抖动 5 cm → **0** 次换目标（心跳只修正原地朝向）。

闭环仿真（真 `controller_server` + 积分式假里程计，5 个场景全部通过，
`test_planner_sim.py`；近距离已由 PID 接管，见下表）：

| 场景 | 人的位置 | 结果 |
|---|---|---|
| A | 正前方 1.6 m（> 1.2 m，走路径） | 前进，`|vx|` 峰值 0.50 m/s（限速修复前 0.35），停在 0.58 m 处 |
| B | 0.35 m、+70° | PID 原地转（`|vx|=0`），朝向误差 **1.3°** |
| C | 0.30 m、正后方 | PID 转 178°，朝向误差 **1.9°** |
| D | 0.95 m、+60°（近距离区间） | PID 转，朝向误差 **1.8°**（Nav2 时代 3.3°，修复前 65.6°） |
| E | 1.05 m、+60°（只差朝向） | PID 转正，误差 1.9° |

PID 单独测试（`test_close_rotate.py`，4 项离线阶跃 + 4 项实机握手）：

| 项 | 内容 | 结果 |
|---|---|---|
| 1 | 60° 阶跃 | 残差 −1.85°，1.65 s 收敛，`|wz|` 峰值 1.20 |
| 2 | 180° 阶跃 | 角速度正确饱和在 `rot_max_angular`=1.20 |
| 3 | 15° 死区底盘 | 靠积分项仍然收敛，残差 +0.07° |
| 4 | 10 s 持续饱和后再反向 | 积分不累积（0.000），反向指令 −0.16 rad/s |
| 5/6 | 人 0.9 m、±60° | 纯旋转 Twist（`|vx|=0`），左偏→CCW、右偏→CW，且**不发** `/follow_path` |
| 7 | 人走到 3.0 m | 交回 Nav2：1 个 goal 被接受，此后 `cmd_vel` **0** 条 |
| 8 | 人回到 0.95 m、45° | 模式回到 `close_rotate`，纯转向恢复 |

## PD 跟随控制（person_follower）

`person_follower_node.py` 订阅跟踪节点的 `/person_tracker/target_position`
（`PoseStamped`，默认已经是 `odom` 坐标系），在 odom 下成为固定目标点，
再用两个 PD 环驱动底盘：

| 环 | 误差 | 输出 |
|---|---|---|
| 角度 | 机器人当前位置→目标点连线的方位角（odom）− 机器人当前朝向 | `wz = kp_ang·e_yaw + kd_ang·d(e_yaw)/dt` |
| 位置 | 当前距离 − `follow_distance`（默认 **1 m**） | `vx = kp_lin·e_dist + kd_lin·d(e_dist)/dt` |

安全策略：

- `target_timeout`（默认 0.7 s）内无目标、或 TF 不可用 → 输出 0 并复位 D 项；
- `min_alignment`（默认 0.5 ≈ 60°）以下**只转不走**，线速度按对齐程度平滑缩放，
  避免差速底盘朝错误方向冲出去；
- `allow_reverse` 默认 `false`：目标比 1 m 更近时只停不退；
- 输出限幅 `max_linear` / `max_angular`；D 项做 EMA 滤波（`derivative_filter`）抑制视觉抖动；
- `~/enable`（`std_srvs/SetBool`）可随时暂停/恢复，不影响进程。

```bash
# 1) 先起跟踪节点
ros2 launch aid_person_follow person_tracker.launch.py
# 2) 再起跟随节点
ros2 launch aid_person_follow person_follower.launch.py
# 调参
ros2 launch aid_person_follow person_follower.launch.py follow_distance:=1.5 max_linear:=0.25
# 暂停跟随
ros2 service call /person_follower/enable std_srvs/srv/SetBool "{data: false}"
```

`~/status`（JSON）输出 `distance / range_error / yaw_error / alignment / vx / wz /
target_odom / robot_odom / target_age`。

> ⚠️ 输出默认发到 `/cmd_vel_remote_ctrl`，经 `collision_monitor` 转成
> `/cmd_vel_remote_ctrl_safe` 再给底盘（因此自带避障）。启动前请**停掉旧的
> `/body_tracker`**（`aid_robot_py`），否则两个节点会抢底盘。

常用参数：

```bash
ros2 run aid_person_follow person_tracker_node --ros-args \
  -p image_topic:=/header_camera/image_raw/compressed \
  -p image_type:=compressed \
  -p fps:=15.0 \
  -p initial_select_seconds:=2.0 \
  -p reselect_after_lost_seconds:=30.0 \
  -p flip_vertical:=true \
  -p flip_horizontal:=true \
  -p process_fps:=15.0 \
  -p debug_fps:=5.0 \
  -p publish_debug_image:=true \
  -p pointcloud_enable:=true \
  -p pointcloud_topic:=/merged_points \
  -p pointcloud_min_points:=8 \
  -p pointcloud_box_scale:=0.9 \
  -p pointcloud_depth_window:=1.0 \
  -p pointcloud_sync:=true \
  -p pointcloud_sync_tolerance:=0.08 \
  -p pointcloud_sync_wait:=0.15 \
  -p pointcloud_motion_compensate:=true \
  -p sync_frame:=odom \
  -p ankle_enable:=true \
  -p ankle_scan_topic:=/scan \
  -p ankle_bottom_fraction:=0.5 \
  -p ankle_mean_shift_radius:=0.5 \
  -p ankle_use_for_position:=true \
  -p pointcloud_priority:=true \
  -p pointcloud_drop_lidar_ring:=true \
  -p pointcloud_lidar_ring_tolerance:=0.03 \
  -p ankle_debug_when_cloud:=false \
  -p head_track_enable:=true \
  -p head_track_target:=down \
  -p head_track_margin:=0.02 \
  -p head_hold_tolerance:=0.06 \
  -p head_command_interval:=0.3 \
  -p camera_info_topic:=/header_camera/camera_info \
  -p camera_hfov_deg:=60.0 \
  -p camera_frame:=head_camer_Link \
  -p camera_rpy_deg:='0 -90 90' \
  -p camera_offset_deg:='0 -19 0' \
  -p debug_project_cloud:=true \
  -p debug_cloud_max_range:=15.0 \
  -p target_frame:=odom \
  -p event_logs:=false
```

> `fps` 必须等于话题的实际帧率；`flip_*` 只对倒装/镜像的相机（如 R04M）才需要打开。

## CPU 优化（重要）

QNN 的 `invoke()` 在 CPU 上是**忙等**的（实测 `cpu/wall ≈ 95–98%`，且
**voluntary context switch = 0 次/调用**，即线程从不阻塞睡眠，而是在用户态
自旋轮询 DSP 完成标志）。**计算本身在 DSP 上**：同一个 yolov8s 640×640 模型
用 onnxruntime CPU 跑是 **337.8 ms**，QNN 只要 **6.7 ms**。

单帧 CPU 开销与图像分辨率无关（输入固定 letterbox 到 640×640），只与
**处理帧率**和**每次调用的主机侧开销**有关。

### 已实现的优化

| 措施 | 效果 |
|---|---|
| `process_fps`（默认 15，0=不限） | 按相机帧率的**整数抽帧**降低处理帧率；30→15 即隔帧处理 |
| `debug_fps`（默认 5）+ 无订阅者时不生成 | 省去标注 + JPEG 编码（约 3 ms/帧） |
| **NHWC + 复用预分配缓冲** | QNN 输入直接构造成连续的 NHWC 并跨帧复用，`set_input_tensor` 时 `ascontiguousarray` 变成零拷贝；避免每帧 4.9 MB 的分配与 strided 转换 |
| `publish_debug_image:=false` | 完全关闭调试流 |

单帧 QNN（检测 + ReID）实测 A/B，8 核板端：

| | wall | cpu |
|---|---|---|
| 优化前（NCHW + 每次 `astype`） | 28.8 ms | 29.8 ms |
| 优化后（NHWC + 复用缓冲） | **18.0 ms** | **19.8 ms** |
| 节省 | **−37%** | **−33%** |

输出与优化前**逐位一致**（`max|Δ| = 0.0`），目标框误差 0 px。

### 整机实测（1 个核的占用率，640×480，无调试订阅者）

| 配置 | CPU | 处理帧率 |
|---|---|---|
| `process_fps:=0 publish_debug_image:=false`（原始行为，每帧处理） | **88%** | 30 fps |
| `process_fps:=15`（默认） | **~37%** | 15 fps |
| `process_fps:=10` | **~30%** | 10 fps |

`process_fps` 会换算成相机帧率的整数抽帧倍数（30 fps 相机 / 15 = 隔 1 帧取 1 帧），
所以实际处理帧率是均匀的、可预测的。它同时决定身份状态机的时间基准，因此改成 15 后
`initial_select_seconds` / `reselect_after_lost_seconds` 等秒级行为保持不变。

### aidlite 侧已试过、**无效**的开关

`qnn_shared_buffer=1`、`number_of_threads=1`、`remote_timeout=5000` 均无变化
（共享缓冲始终 `Init sharebuffer IOTensor fail`，所以数据必须来回拷贝）；
`ImplementType.TYPE_FAST` 直接报 `Failed to get output tensor`。因此主机侧自旋
等待无法消除，只能减少调用次数与每次的主机侧开销。

### 已修复的两个 CPU 陷阱（曾导致 380% CPU）

**1. numpy 的 OpenBLAS 线程池忙等**

板端 numpy 链接的是 OpenBLAS。身份跟踪会对 512 维特征做**大量极小矩阵乘法**
（`_appearance_similarity`、`TargetIdentity.similarity`），OpenBLAS 会因此唤醒
**7 个 worker 线程**（= nproc−1）并在其间**忙等**，实测仅
`(3×512)@(512×3)` 反复相乘就能把 CPU 推到 **217%**。

修复：在 **import numpy 之前**把 BLAS/OMP 线程数固定为 1（`person_tracker_node.py`
顶部 + launch 的 `additional_env`）。单线程后线程数 22 → 15，CPU 380% → ~55%。

> 这个坑很隐蔽：摄像头前没人时（无检测 → 不触发矩阵乘法）CPU 只有 ~37%，
> 一旦画面里出现人就会飙到 300%+。

**2. `nms_xyxy` 的 O(n²) 纯 Python 循环**

旧实现每个框对都用 Python 调一次 `box_iou`。忙碌场景下 conf=0.10 会留下
几百个低分人体框：**n=500 时耗时 1090 ms/帧**，直接导致 `latency_ms` 104、
`node_fps` 掉到 5。

修复：内层改为向量化 numpy，并加 `max_candidates=300` 上限。
**n=500 时 7.65 ms（快 142×）**，60 组随机用例与旧实现结果完全一致。

### 修复前后对比（真实场景，15 fps）

| 指标 | 修复前 | 修复后 |
|---|---|---|
| 进程 CPU | **383%**（7 线程各 ~50%） | **56%**（单线程） |
| 线程数 | 22 | 15 |
| `model_ms` | 53.8 | 26.0 |
| `latency_ms` | 104.7 | 26.3 |
| `node_fps` | 5.27 | 14.9 |

> `fps` 必须和相机帧率一致：它是身份状态机的时间基准，同时决定抽帧倍数
> （`stride = round(fps / process_fps)`）。相机若跑 15 fps，`fps` 也要给 15，
> 否则会被多抽一帧变成 7.5 fps。



行为与视频版一致：开始时画面中**最大且连续存在 `initial_select_seconds` 秒**的
干净人体自动成为目标；目标丢失后保留身份 `reselect_after_lost_seconds` 秒，
超时才重新选人。`state` 取值：`WAITING` / `TRACKING` / `LOST` / `CONFIRMING`。

## 板端环境约束（重要）

- 板端 Python 里**没有** `torch` / `boxmot` / `ultralytics`：
  多目标关联由 `simple_tracker.py`（NumPy）完成。
- `aidlite`（AidLux SDK，`pyaidlite`）提供 QNN DSP 推理。
  QNN 输出张量是**只读**缓冲，就地归一化前必须先拷贝
  （`run_qnn_model` 中已用 `np.array(..., copy=True)`）。
- `usb_cam` 的发布者/取流是**惰性**的：只有 `image_raw` 上出现订阅者
  才会开始取帧，因此单独 `ros2 topic list` 看不到话题是正常的。
- QNN ReID 为固定 batch（默认 5），因此每帧最多送入 5 个检测框。

## 研发机（ONNX / CUDA）视频推理

以下流程在带 CUDA 的研发机上运行，需要 `onnx onnxruntime-gpu onnxslim`，
以及 `torch boxmot ultralytics`。

## 依赖

如果环境里还没有 ONNX Runtime，先装：

```bash
/mnt/lihui/anaconda3/envs/bot/bin/python -m pip install onnx onnxruntime-gpu onnxslim
```

导出模型：

```bash
cd /mnt/lihui/qw/project/BoT-SORT
/mnt/lihui/anaconda3/envs/bot/bin/python aid_person_follow/export_models.py
```

跑视频：

```bash
cd /mnt/lihui/qw/project/BoT-SORT
bash aid_person_follow/run_onnx_video.sh \
  --source camera_normal1.mp4 \
  --output aid_person_follow/outputs/demo \
  --initial-select-seconds 2 \
  --device 0
```

视频开始时，最大且连续存在满两秒的干净人体轨迹会自动成为目标。原目标丢失后，默认保留其 ReID 身份记忆 30 秒；这段时间不会改选其他人。超过 30 秒仍未找回，才重新执行“最大人物连续两秒”的选人逻辑。可用 `--reselect-after-lost-seconds 30` 调整。导出视频和 `frames.jsonl` 会记录离开方向 `LEFT` 或 `RIGHT`。

状态事件日志默认关闭。需要在终端打印“人物已被锁定”、丢失方向、回归和 30 秒超时时，加 `--event-logs`。

`run_onnx_video.sh` 会设置 PyTorch pip 包里自带的 CUDA/cuDNN 库路径。缺少这一步时，ONNX Runtime 可能会因为找不到 `libcudnn.so.9` 回退到 CPU。

## QNN 接口

`qnn_backends.py` 提供检测（`QNNDetectorBackend`）与 ReID（`QNNReIDBackend`）
两个 QNN 适配器，已在本板验证可用：

- 检测输出 `float32 [1,84,8400]`（YOLOv8，person=class 0）
- ReID 输入 `float32 [5,3,256,128]`，输出 `float32 [5,512]`

板端节点默认使用 QNN：模型为 `models/*.aidem`，由 `model_paths.py` 解析
（优先 `install/share/aid_person_follow/models`，回退源码树 `models/`）。

```bash
python -m pip install -r aid_person_follow/requirements_qnn.txt
```

`aidlite` 由 AidLux/QNN 板端 SDK 提供，不在 PyPI requirements 内；视频导出还需要
系统安装 `ffmpeg`。

QNN 模式下由 `qnn_person_tracker.QNNPersonTracker` 组装：裁剪、letterbox、
补零、L2 归一化都在跟踪代码里完成，不写进 `qnn_backends.py`。

检查 ONNX Runtime 是否真的加载 GPU：

```bash
cd /mnt/lihui/qw/project/BoT-SORT
BOT_ENV=/mnt/lihui/anaconda3/envs/bot
NVIDIA_LIB_BASE="$BOT_ENV/lib/python3.10/site-packages/nvidia"
export CUDA_VISIBLE_DEVICES=2
export LD_LIBRARY_PATH="$NVIDIA_LIB_BASE/cuda_runtime/lib:$NVIDIA_LIB_BASE/cudnn/lib:$NVIDIA_LIB_BASE/cublas/lib:$NVIDIA_LIB_BASE/cufft/lib:$NVIDIA_LIB_BASE/curand/lib:$NVIDIA_LIB_BASE/cusolver/lib:$NVIDIA_LIB_BASE/cusparse/lib:$NVIDIA_LIB_BASE/nccl/lib:$NVIDIA_LIB_BASE/nvjitlink/lib:$NVIDIA_LIB_BASE/nvtx/lib:${LD_LIBRARY_PATH:-}"
$BOT_ENV/bin/python aid_person_follow/check_onnxruntime_gpu.py
```

输出视频：

```text
/mnt/lihui/qw/project/BoT-SORT/aid_person_follow/outputs/demo/annotated.mp4
```

## 测试

测试分三层，详细说明见 `test/README.md`：

```bash
# 1) 单元测试（不需要机器人/模型），47 个用例
source /opt/ros/humble/setup.bash && source install/setup.bash
python3 -m pytest src/aid_person_follow/test -v
# 也可以通过 colcon：colcon test --packages-select aid_person_follow

# 2) 运行态契约测试（栈已启动，非侵入：不会使能跟踪/跟随）
AID_FOLLOW_ROS_TESTS=1 python3 -m pytest \
  src/aid_person_follow/test/test_follow_integration.py -v

# 3) 现场人工验收清单（真机 + 有人走动）见 test/README.md 第 3 节
```

| 测试文件 | 覆盖 |
|---|---|
| `test_geometry_utils.py` | 角度归一化、四元数转旋转矩阵/偏航、点变换、clamp |
| `test_target_identity.py` | 入册、保持目标、丢失、陌生人抢不走、`confirm_frames` 后重认、reset、IoU |
| `test_simple_tracker.py` | track id 跨帧稳定、新目标新 id、低置信度恢复、`max_lost` 淘汰 |
| `test_box_selection.py` | 交互式框选：坐标归一化、按帧超时、过小框拒绝、IoU 匹配与中心兜底 |
| `test_path_planner.py` | standoff 目标几何、直线路径、**跟丢后续行到最后目标**、超时/重试上限 |
| `test_follow_integration.py` | 服务存在性、非法框被拒且不使能、status 字段契约、planner `lost*` 字段 |
