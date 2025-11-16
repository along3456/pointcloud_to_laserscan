# pointcloud_to_laserscan (ROS 1 Noetic)

## 致谢

本包基于 [`ros-perception/pointcloud_to_laserscan`](https://github.com/ros-perception/pointcloud_to_laserscan) 实现。

---

## 我做了什么改动

- **填补 ROS 1-noetic 维护空档**：
  - 原作者仓库只有ROS 2和 ROS 1 分支且只维护到较早的发行版。
  - 本仓库以 ROS 2 代码为基础，针对 **ROS 1 Noetic** 重新实现 node/nodelet 版本。
- **相对于原 ROS 1 版本的功能增强**：
  - 在原有 **PointCloud2 → LaserScan** nodelet 的基础上：
    - 增加了对称的 **LaserScan → PointCloud2** nodelet 和独立节点。
    - 增加了可选的 **稀疏点过滤（Sparse Point Filter）**，在激光平面上直接过滤孤立噪声点。
  - 保留并强化了 **懒订阅、TF2 支持、角度/高度/距离过滤** 等核心行为。
- **集成了地面过滤（Patchwork++）**：
  -  `cloud_to_scan_g1.launch`：
    - 从 FAST-LIO 的 `/cloud_registered_body_1` 开始，启动 Patchwork++ 做 **地面分割**，得到 `/ground_segmentation/nonground`。
    - 再用本包将非地面点投影成 `/scan`，形成“3D LiDAR → 地面过滤 → 2D LaserScan”的闭环。
  - 将 `config/params_mid360.yaml` ：根据Mid-360 特性调整了Patchwork++的参数。
- **实现层优化**：使用 C++14 与标准库（`std::shared_ptr`、`std::mutex` 等），替换旧式实现。

![pointcloud_to_laserscan demo](./config/pointcloud_to_laserscan.gif)

> 绿色：地面；     红色：分割掉地面后的剩余部分；    蓝色：2d-laserscan

---

## 功能概览

- **PointCloudToLaserScanNodelet**
  - 订阅：`cloud_in` (`sensor_msgs/PointCloud2`)
  - 发布：`scan` (`sensor_msgs/LaserScan`)
  - 特性：
    - 高度过滤：`min_height` / `max_height`
    - 角度范围与分辨率：`angle_min` / `angle_max` / `angle_increment`
    - 距离范围：`range_min` / `range_max`（近距离噪声剔除 + 远距离截断）
    - TF 支持：`target_frame` / `transform_tolerance`
    - 懒订阅：只有当 `scan` 有订阅者时才真正订阅 `cloud_in` 并处理点云
    - **可选稀疏点过滤**：`enable_sparse_filter` 等参数，用邻居一致性检测清理孤立尖刺
  - 典型处理流程：
    1. 根据高度区间过滤点云（只保留感兴趣高度的障碍物）。
    2. 在 XY 平面上计算距离和方位角。
    3. 将点落入对应的角度 bin，并保留每个 bin 上最近的距离（模拟 2D 激光雷达）。
    4. （可选）对 `ranges` 进行稀疏点过滤：没有足够“邻居”的点会被视为噪声并置为无效。

- **LaserScanToPointCloudNodelet**
  - 订阅：`scan_in` (`sensor_msgs/LaserScan`)
  - 发布：`cloud` (`sensor_msgs/PointCloud2`)
  - 使用 `laser_geometry` 完成激光扫描到点云的投影，并可选 TF 变换到目标坐标系。

- **独立节点封装**
  - `pointcloud_to_laserscan_node`：将 PointCloudToLaserScan nodelet 作为独立进程运行。
  - `laserscan_to_pointcloud_node`：将 LaserScanToPointCloud nodelet 作为独立进程运行。
  - 便于在不搭建 nodelet manager 或调试时直接使用 `rosrun`。

- **与地面分割联动（Patchwork++ 集成）**
  - 在 launch 层面提供了与 Patchwork++ 的深度集成：
    - Patchwork++ 使用 `config/params_mid360.yaml` 对 Livox Mid-360 做地面分割。
    - 本包默认从 `/ground_segmentation/nonground` 订阅非地面点云，并输出 `/scan`。
  - 适合直接接在“Livox Mid-360 + FAST-LIO + Patchwork++”链路后作为 2D 导航前端。

---

## 依赖与编译

### 依赖

1. 安装本包运行所需的 ROS 依赖：

```bash
sudo apt-get install \
  ros-noetic-laser-geometry \
  ros-noetic-tf2-sensor-msgs \
  ros-noetic-message-filters \
  ros-noetic-nodelet
```

2. 克隆并编译 Patchwork++ ROS 包（用于地面过滤）：

```bash
cd ~/catkin_ws/src
git clone https://github.com/url-kaist/patchwork-plusplus-ros patchwork-plusplus-ros
```

Patchwork++ 源仓库见：[`url-kaist/patchwork-plusplus-ros`](https://github.com/url-kaist/patchwork-plusplus-ros)。

### 编译

假设工作空间为 `~/catkin_ws`：

```bash
cd ~/catkin_ws/src
# 将本包放到 src 下（例如 clone 或直接拷贝）

cd ~/catkin_ws
catkin_make
# 或使用 catkin build
catkin build pointcloud_to_laserscan

source devel/setup.bash   # 或对应的工作空间环境
```

---

## 快速使用

### 1. 仅点云 → 激光（示例）

使用内置的 dummy 点云发布器和 nodelet 管理器：

```bash
roslaunch pointcloud_to_laserscan sample_pointcloud_to_laserscan.launch
```

关键话题：

- 输入：`/scanner/cloud` (`sensor_msgs/PointCloud2`)
- 输出：`/scanner/scan` (`sensor_msgs/LaserScan`)

可以在 RViz 中同时添加 `PointCloud2` 和 `LaserScan` 显示，观察投影效果。

### 2. 激光 → 点云（可视化）

```bash
roslaunch pointcloud_to_laserscan sample_laserscan_to_pointcloud.launch
```

- 输入：`/scanner/scan`
- 输出：`/scanner/cloud`

适合将二维激光转换为三维点云在 RViz 中查看。

### 3. Livox Mid-360 + FAST-LIO + Patchwork++ + 本包（完整链路）

本包提供了 `cloud_to_scan_g1.launch`，用于把 Patchwork++ 的非地面点投影为 2D 激光。  
假设外部已经启动了 Livox + FAST-LIO，并输出 `/cloud_registered_body_1`：

```bash
roslaunch pointcloud_to_laserscan cloud_to_scan_g1.launch
```

该 launch 会自动：

- 启动 Patchwork++：
  - 使用 `config/params_mid360.yaml`（已移入本包）
  - 订阅：`/cloud_registered_body_1`
  - 发布：`/ground_segmentation/nonground`
- 启动 `pointcloud_to_laserscan` nodelet 或独立节点：
  - 输入：`/ground_segmentation/nonground`
  - 输出：`/scan`

常用可调参数（`cloud_to_scan_g1.launch` 中的 `<arg>`）：

- `use_manager`：是否使用 nodelet manager（推荐 `true`）
- `target_frame`：目标坐标系（例如 `body`）
- `min_height` / `max_height`：投影高度窗口
- `angle_min` / `angle_max` / `angle_increment`：激光扫描角度与分辨率
- `range_min` / `range_max`：最小/最大测距
- `enable_sparse_filter` 及相关 3 个参数：控制稀疏点过滤强度

---

## 主要参数一览（PointCloudToLaserScan）

| 参数名 | 类型 | 默认值 | 说明 |
|--------|------|--------|------|
| `min_height` | double | -DBL_MIN | 点云高度过滤最小值（米） |
| `max_height` | double | DBL_MAX | 点云高度过滤最大值（米） |
| `angle_min` | double | -π | 扫描角度最小值（弧度） |
| `angle_max` | double | π | 扫描角度最大值（弧度） |
| `angle_increment` | double | π/180 | 激光束角度分辨率（弧度） |
| `scan_time` | double | 1.0/30.0 | 扫描周期（秒） |
| `range_min` | double | 0.0 | 测距最小值（米） |
| `range_max` | double | DBL_MAX | 测距最大值（米） |
| `target_frame` | string | "" | 目标坐标系（为空则使用输入点云 frame） |
| `transform_tolerance` | double | 0.01 | 坐标变换时间容差（秒） |
| `use_inf` | bool | true | 是否用 +inf 表示无障碍物 |
| `inf_epsilon` | double | 1.0 | 不用 inf 时的“无障碍值”：`range_max + inf_epsilon` |
| `queue_size` | int | 10 | 输入消息队列大小 |
| `enable_sparse_filter` | bool | false | 是否启用稀疏点过滤 |
| `sparse_filter_window` | int | 2 | 邻居检测窗口大小（左右各 N 束） |
| `sparse_filter_min_neighbors` | int | 1 | 最小有效邻居数 |
| `sparse_filter_max_range_diff` | double | 0.5 | 有效邻居的最大允许距离差（米） |

LaserScanToPointCloud 的主要参数：

| 参数名 | 类型 | 默认值 | 说明 |
|--------|------|--------|------|
| `target_frame` | string | "" | 目标坐标系（为空则用原始 scan frame） |
| `transform_tolerance` | double | 0.01 | 坐标变换时间容差（秒） |
| `queue_size` | int | 10 | 输入 LaserScan 队列大小 |

---

## 调试与排错

- 确保输出话题有订阅者（懒订阅机制）：
  - 例如先 `rostopic echo /scan` 再观察 nodelet 是否开始订阅 `cloud_in`。
- 检查 TF：
  - 使用 `rosrun tf2_tools view_frames.py` 或 RViz 中查看 TF 树。
- 检查输入点云质量：
  - `rostopic echo /ground_segmentation/nonground`（或你的输入话题）。
- 如怀疑稀疏点过滤过强，可暂时关闭：

```bash
roslaunch pointcloud_to_laserscan cloud_to_scan_g1.launch enable_sparse_filter:=false
```

---

## 许可证

本包遵循 BSD License，与上游项目保持一致。详见 `LICENSE` 文件。 
