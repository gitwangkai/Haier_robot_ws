# localization_confidence — 算法原理说明

基于激光扫描与占据栅格地图匹配的定位可信度评估模块。

---

## 整体流程

```
LaserScan 一帧数据
    ↓
遍历每条激光线（按 angular_step 跳采样）
    ↓
计算该线的角度：angle = angle_min + i × angle_increment
    ↓
极坐标 → 笛卡尔坐标：(lx, ly) = (r·cosθ, r·sinθ)
    ↓
激光坐标系 → 地图坐标系：2D 刚体旋转 + 平移
    ↓
世界坐标 → 栅格索引
    ↓
3×3 邻域搜索：是否有栅格值 > occupied_threshold（占据）
    ↓
hit_count / total_count = 原始匹配得分（raw_score）
    ↓
TrimmedMeanFilter 平滑 → smooth_score → 阈值判定 → TRUSTED / NOT_TRUSTED
```

---

## 1. 从 TF 四元数提取 yaw 角

```cpp
const auto & q = tf.transform.rotation;
const auto & t = tf.transform.translation;
double yaw = std::atan2(
    2.0 * (q.w * q.z + q.x * q.y),
    1.0 - 2.0 * (q.y * q.y + q.z * q.z));
double cos_yaw = std::cos(yaw);
double sin_yaw = std::sin(yaw);
double tx = t.x;
double ty = t.y;
```

**作用：** 从 TF 变换 `map → laser` 中提取机器人的偏航角 $\theta$ 和平移量 $(t_x, t_y)$。

四元数 $\to$ yaw 的转换公式：

$$\text{yaw} = \text{atan2}\Big(2(wz + xy),\ 1 - 2(y^2 + z^2)\Big)$$

TF 查的是 `map_frame → scan.header.frame_id`（即 `map → laser`），返回的 `(tx, ty, q)` 直接就是激光系到地图系的变换参数。

---

## 2. 激光点的角度计算

```cpp
double angle = scan.angle_min +
               static_cast<double>(i) * scan.angle_increment;
```

| 参数 | 含义 | 示例值 |
|------|------|--------|
| `angle_min` | 该帧扫描的起始角度（弧度） | -2.356 rad（-135°） |
| `angle_increment` | 相邻激光线之间的角度间隔（弧度） | 0.00436 rad（0.25°） |
| `i` | 第 i 条激光线 | 0, 1, 2, ... |

第 $i$ 条激光线的角度：

$$\text{angle}_i = \text{angle\_min} + i \times \text{angle\_increment}$$

`ranges[i]` 只存距离不存角度，角度通过此公式计算。然后由角度和距离得到激光点坐标：

```cpp
double lx = r * std::cos(angle);  // 激光坐标系 x
double ly = r * std::sin(angle);  // 激光坐标系 y
```

---

## 3. 坐标变换：激光系 → 地图系

### 变量下标约定

| 符号 | 坐标系 | 含义 |
|------|--------|------|
| $\vec{p}^{\,\text{laser}} = \begin{bmatrix} l_x \\ l_y \end{bmatrix}$ | 激光系 | 激光点相对激光雷达中心的位置 |
| $\vec{p}^{\,\text{map}} = \begin{bmatrix} m_x \\ m_y \end{bmatrix}$ | 地图系 | 激光点在地图坐标系下的位置 |
| $\vec{t}^{\,\text{map}} = \begin{bmatrix} t_x \\ t_y \end{bmatrix}$ | 地图系 | 激光系原点在地图系下的位置（TF 的 translation） |
| $\theta$ | — | 激光系相对地图系的旋转角（yaw） |

### 旋转 + 平移形式

$$
\boxed{
\begin{bmatrix} m_x \\ m_y \end{bmatrix}_{\text{map}}
=
\begin{bmatrix}
\cos\theta & -\sin\theta \\[4pt]
\sin\theta &  \cos\theta
\end{bmatrix}
\cdot
\begin{bmatrix} l_x \\ l_y \end{bmatrix}_{\text{laser}}
+
\begin{bmatrix} t_x \\ t_y \end{bmatrix}_{\text{map}}
}
$$

### 齐次坐标形式

$$
\boxed{
\begin{bmatrix} m_x \\ m_y \\ 1 \end{bmatrix}_{\text{map}}
=
\underbrace{\begin{bmatrix}
\cos\theta & -\sin\theta & t_x \\[4pt]
\sin\theta &  \cos\theta & t_y \\[4pt]
0          &  0          & 1
\end{bmatrix}}_{\displaystyle
\mathbf{T}_{\text{map} \leftarrow \text{laser}}}
\cdot
\begin{bmatrix} l_x \\ l_y \\ 1 \end{bmatrix}_{\text{laser}}
}
$$

### TF 链合成

TF 树中实际是两步合成，但 `lookupTransform` 已自动完成：

$$
\mathbf{T}_{\text{map} \leftarrow \text{laser}}
=
\mathbf{T}_{\text{map} \leftarrow \text{base\_link}}
\;\cdot\;
\mathbf{T}_{\text{base\_link} \leftarrow \text{laser}}
$$

### 数值例子

机器人在地图坐标 $(2,3)$，朝向 $\theta = 90° = \frac{\pi}{2}$，激光正前方 2m 处有障碍物（激光系下 $(2, 0)$）：

$$
\begin{bmatrix} m_x \\ m_y \end{bmatrix}
=
\begin{bmatrix} 0 & -1 \\ 1 & 0 \end{bmatrix}
\begin{bmatrix} 2 \\ 0 \end{bmatrix}
+
\begin{bmatrix} 2 \\ 3 \end{bmatrix}
=
\begin{bmatrix} 0 \\ 2 \end{bmatrix}
+
\begin{bmatrix} 2 \\ 3 \end{bmatrix}
=
\boxed{\begin{bmatrix} 2 \\ 5 \end{bmatrix}_{\text{map}}}
$$

障碍物在地图坐标系下位于 $(2, 5)$。

---

## 4. 栅格地图查询

```cpp
return static_cast<int>(
    map_->data[static_cast<size_t>(row) * info.width + static_cast<size_t>(col)]);
```

OccupancyGrid 的 `data` 是一个一维数组，按行优先存储整个二维栅格：

|   | col=0 | col=1 | col=2 | ... | col=W-1 |
|---|-------|-------|-------|-----|---------|
| **row=0** | [0] | [1] | [2] | ... | [W-1] |
| **row=1** | [W] | [W+1] | [W+2] | ... | [2W-1] |
| **row=2** | [2W] | [2W+1] | [2W+2] | ... | [3W-1] |

索引公式：

$$\text{index} = \text{row} \times \text{width} + \text{col}$$

栅格值含义（ROS OccupancyGrid 规范）：

| 值 | 含义 |
|----|------|
| 0 | 完全空闲 |
| 1~99 | 概率占据（数值越大越可能被占据） |
| 100 | 完全占据 |
| -1 | 未知区域 |

---

## 5. 3×3 邻域搜索

```cpp
for (int dr = -1; dr <= 1 && !is_hit; ++dr) {
    for (int dc = -1; dc <= 1 && !is_hit; ++dc) {
        if (getGridValueByCell(cell_col + dc, cell_row + dr) > occ_thresh) {
            is_hit = true;
        }
    }
}
```

### 目的

检查激光点落到的栅格及其周围 3×3 邻域内，是否有任意一个栅格是"占据"状态。

```
        col-1   col   col+1
row-1:  [  ]   [  ]   [  ]
row  :  [  ]   [◎]   [  ]    ← ◎ 是激光点投影到的栅格
row+1:  [  ]   [  ]   [  ]
```

- `dc`（delta column）：列偏移量，取 -1, 0, +1
- `dr`（delta row）：行偏移量，取 -1, 0, +1
- 共遍历 9 个栅格
- `!is_hit` 短路优化：一旦找到占据栅格立即停止搜索

### 为什么用 3×3 邻域？

容忍 1 个栅格（取决于分辨率，通常约 5cm）的定位/地图量化误差。激光点可能因定位漂移或栅格离散化落在障碍物相邻栅格，邻域搜索能吸收这种小偏差。

---

## 6. 占据阈值（occupied_threshold）

```cpp
const int occ_thresh = static_cast<int>(std::lround(occupied_threshold_));
```

默认值：`occupied_threshold_ = 65.0`，四舍五入后 `occ_thresh = 65`。

**作用：** 栅格值 $> 65$ 才认为是"占据"（有障碍物命中）。这是一个偏保守的阈值——要求障碍物概率 $> 65\%$ 才算命中，过滤掉低概率的弱障碍物噪声。

---

## 7. 状态判定

### 单帧评估（evaluateScan）

$$\text{raw\_score} = \frac{\text{hit\_count}}{\text{total\_count}}$$

- `hit_count`：3×3 邻域内命中占据栅格的激光点数
- `total_count`：量程范围内的有效激光点总数
- 越界/未知栅格算未命中

### 分数平滑（TrimmedMeanFilter）

原始分数逐帧送入 TrimmedMeanFilter（去极值平均滤波器），窗口大小默认 10：

$$\text{smooth\_score} = \text{TrimmedMean}(\text{raw\_score}_1, \dots, \text{raw\_score}_{10})$$

样本数不足 `min_filter_samples`（默认 3）时直接返回原始分数，避免滤波器初期偏置。

### 状态判定（determineState）

```mermaid
flowchart TD
    A[输入 smooth_score] --> B{样本数 >= min_filter_samples?}
    B -->|否| C[STATE_NOT_EVALUABLE]
    B -->|是| D{smooth_score >= trusted_high_threshold?}
    D -->|是| E[STATE_TRUSTED]
    D -->|否| F[STATE_NOT_TRUSTED]
```

单阈值判定：`smooth_score >= 0.45` → TRUSTED，否则 NOT_TRUSTED。
