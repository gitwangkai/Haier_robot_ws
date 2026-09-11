# S01 Simulation Local Browser Monitoring Dashboard

The `s01_sim` package provides a lightweight, local browser-based monitoring dashboard for inspecting real-time simulation status, camera visual feeds, point clouds, odometry, and Nav2 navigation states.

---

## 1. Overview & Architecture

- **Node**: `s01_sim/scripts/dashboard.py` (`browser_dashboard`)
- **Launch File**: `s01_sim/launch/dashboard.launch.py`
- **Default Port**: `8080` (configurable via launch argument `port`)
- **Frontend**: Pure HTML5/CSS3/Vanilla JavaScript single-page application embedded directly in the node with zero external CDN dependencies.
- **REST & Media Endpoints**:
  - `GET /` — Responsive web monitoring interface.
  - `GET /api/telemetry` — Live JSON telemetry snapshot covering all sensors, topics, and Nav2 state.
  - `GET /image/head` — Latest frame from head camera (JPEG or explicit SVG status placeholder).
  - `GET /image/wrist` — Latest frame from wrist camera (JPEG or explicit SVG status placeholder).

---

## 2. Monitored Topics & Telemetry Contract

The dashboard monitors the standard simulation sensor topics:

| Component | ROS 2 Topic | Type | Description |
| :--- | :--- | :--- | :--- |
| **Head Camera** | `/camera/head/image_raw` | `sensor_msgs/msg/Image` | Visual camera mounted on head |
| **Wrist Camera** | `/camera/wrist/image_raw` | `sensor_msgs/msg/Image` | Manipulation visual camera on right wrist |
| **2D LiDAR** | `/scan` | `sensor_msgs/msg/LaserScan` | Base planar laser scan (range min/max, valid count) |
| **Down RGBD Points** | `/camera/depth_down/points` | `sensor_msgs/msg/PointCloud2` | Ground obstacle avoidance point cloud |
| **Up RGBD Points** | `/camera/depth_up/points` | `sensor_msgs/msg/PointCloud2` | Upper obstacle/ceiling point cloud |
| **Ultrasonic** | `/ultrasonic/range` | `sensor_msgs/msg/Range` | Sonar distance to nearest obstacle |
| **Odometry** | `/odom` | `nav_msgs/msg/Odometry` | Robot pose `(x, y, z, yaw)` and velocities |
| **Nav2 Action** | `/navigate_to_pose/_action/status`<br>`/navigate_through_poses/_action/status` | `action_msgs/msg/GoalStatusArray` | Active goal state (`NAVIGATING` vs `IDLE`) |

### Strict Truthfulness Contract (No Invented Data)
- **Unavailable**: When a topic has not published any message, the status is explicitly `"unavailable"` and sensor values report `null`/`None`.
- **Stale Detection**: If a message was received but no new messages arrive within `stale_timeout_s` (default `3.0s`), the status transitions to `"stale"` and calculates `age_seconds`.
- **Camera Fallbacks**: When image data is unavailable or stale, the image endpoints return an SVG badge (`image/svg+xml`) displaying `"STATUS: UNAVAILABLE"` or `"STATUS: STALE"` along with the elapsed frame age.

---

## 3. Launching the Dashboard

### 3.1 Standard Simulation + Dashboard
```bash
# Inside the Humble simulation container
ros2 launch s01_sim dashboard.launch.py port:=8080 backend:=mock
```

### 3.2 Simulation + Nav2 + Dashboard
```bash
# Launches simulation, Nav2 navigation stack, and the dashboard
ros2 launch s01_sim dashboard.launch.py port:=8080 enable_nav2:=true backend:=fortress
```
The dashboard inside the container binds to `0.0.0.0:8080` by default (configurable via the `host` parameter). Host-level exposure security is managed at the container boundary via `run.sh`'s `BIND_ADDR` (default `127.0.0.1`; use `ssh -L 8080:127.0.0.1:8080 USER@SERVER` for remote viewing).

---

## 4. Runtime ROS 2 Requirements

> [!IMPORTANT]
> **Live Browser Views Require Runtime ROS Messages:**
> Live video feeds and dynamic sensor updates require an active ROS 2 Humble environment with simulation nodes actively publishing messages (e.g., via `sim.launch.py` or Gazebo Fortress).
> If ROS 2 messages are not being published, the browser will display `"UNAVAILABLE - Waiting for ROS Topic"` across all monitors. This is expected behavior and strictly reflects real topic health.

---

## 5. Security & Isolation Guardrails

- **No Authentication Bypasses**: The dashboard operates as a read-only monitoring interface bound to local network interfaces without backdoor credentials or authentication bypasses.
- **Fail-Closed Boundaries**: All external targets and topic payloads are validated and scoped exclusively to `src/s01_sim`.
