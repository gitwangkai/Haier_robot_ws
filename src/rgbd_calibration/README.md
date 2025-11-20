# 上RGBD外参标定
## 1. 接口总览

| 类型                | 名称                   | 说明                  |
| ----------------- | -------------------- | ------------------- |
| Service           | `/calibrate_up_rgbd` | 触发 RGBD 标定（Trigger） |
| Topic (publish)   | `/rgbd_calib_status` | 发布标定状态码             |

---

## 2. 调用标定服务（/calibrate_up_rgbd）

### 服务名称

```
/calibrate_up_rgbd
```

### 服务类型

```
std_srvs/Trigger
```

### WebSocket 服务调用格式

请求：

```json
{
  "op": "call_service",
  "service": "/calibrate_up_rgbd",
  "args": {}
}
```

响应（来自 rosbridge）：

```json
{
  "op": "service_response",
  "service": "/calibrate_up_rgbd",
  "values": {
    "success": true,
    "message": "calibration start"
  }
}
```

---

## 3. 订阅标定状态（/rgbd_calib_status）

### 话题名称

```
/rgbd_calib_status
```

### 消息类型

```
std_msgs/UInt8
```

### WebSocket 订阅格式

订阅：

```json
{
  "op": "subscribe",
  "topic": "/rgbd_calib_status"
}
```

接收的消息格式：

```json
{
  "op": "publish",
  "topic": "/rgbd_calib_status",
  "msg": {
    "data": 2
  }
}
```

---

## 4. 标定状态码说明

| 数值 | 定义                             | 含义              |
| -- | ------------------------------ | --------------- |
| 0  | CALIB_STATE_NORMAL             | 空闲状态，未进行标定      |
| 1  | CALIB_STATE_RUN                | 正在进行标定（平面拟合中）   |
| 2  | CALIB_STATE_RGBD_SUCCESS       | 标定成功并写入配置       |
| 3  | CALIB_STATE_RGBD_FAILED        | 标定失败（通常为平面提取失败） |
| 4  | CALIB_STATE_NO_RGBD_POINTCLOUD | 未收到点云，无法开始标定    |

---

## 5. 使用流程说明
1. **前置条件**
   将机器人放到一个平整地面前，并保持静止

2. **订阅 `/rgbd_calib_status`**
   用于实时获取标定状态。

3. **调用 `/calibrate_up_rgbd` 服务**
   触发标定流程。

4. **标定过程**
   系统持续发布 `/rgbd_calib_status`

   * 1：正在标定
   * 2：标定成功
   * 3 或 4：标定失败

---


# 下RGBD标定

## 1. 接口总览

| 类型                | 名称                   | 说明                  |
| ----------------- | -------------------- | ------------------- |
| Service           | `/calibrate_down_rgbd` | 触发 RGBD 标定（Trigger） |

---

## 2. 调用标定服务（/calibrate_up_rgbd）

### 服务名称

```
/calibrate_down_rgbd
```

### 服务类型

```
std_srvs/Trigger
```

### WebSocket 服务调用格式

请求：

```json
{
  "op": "call_service",
  "service": "/calibrate_down_rgbd",
  "args": {}
}
```

响应（来自 rosbridge）：

```json
{
  "op": "service_response",
  "service": "/calibrate_down_rgbd",
  "values": {
    "success": true,  # 这里直接返回标定结果，false 表示标定失败
    "message": "Done."
  }
}


```

## 3. 使用流程说明
1. **前置条件**
   - 上RGBD要首先标定好
   - 需要有个标定工装，0.6m*0.6m的薄板放置在两rgbd中间，机器人前方0.3米位置

2. **调用 `/calibrate_down_rgbd` 服务**
   触发标定并返回标定结果。

---
