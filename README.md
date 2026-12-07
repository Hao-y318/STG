# STG 激光雷达重定位

基于 Scan Context、TEASER++ 和 small_gicp 的激光雷达重定位模块，可在**无初始位姿输入**的情况下，在已有的 PCD 点云地图中定位。

本仓库为初始版本，**尚未接入 Super-LIO**，目前直接订阅 Livox 原始点云并累计成查询帧。

## 算法流程

1. **建库**：读取全局 PCD 地图与候选中心文件（每行 `x y z`），对每个候选中心按 Scan Context 的最大半径（80 m，XY 平面）裁剪局部地图，计算 Scan Context 描述子并缓存。
2. **查询帧构建**：订阅 `/livox/lidar`，累计 `scans_per_query` 帧 Livox 点云拼成一帧查询点云。
3. **Scan Context 检索**：计算查询帧的 Scan Context 描述子，与所有候选描述子比较环向距离，按距离排序取前 `max_candidates` 个候选。
4. **TEASER++ 全局配准**：对查询帧和候选局部地图做体素降采样、法向量与 FPFH 特征，以 FPFH 匹配对为输入，由 TEASER++ 求解候选局部坐标系下的 6-DoF 位姿。
5. **small_gicp 精配准**：以 TEASER++ 结果为初值，用 GICP 精配准。
6. **几何验收**：把精配准结果变换到地图坐标系，用最近邻距离、内点数量、重叠率和 RMSE 验收，从所有候选中选最优，发布位姿与配准后的点云。

## 依赖

- Ubuntu + ROS 2 Humble（`rclcpp`）
- PCL、Eigen3、OpenCV（`cv_bridge`、`pcl_conversions`）
- livox_ros_driver2（提供 `livox_ros_driver2::msg::CustomMsg`）
- 第三方库（仓库不包含，需自行 clone 到 `src/`）：
  - [scancontext](https://github.com/gisbi-kim/scancontext) —— 仅使用 `cpp/module/Scancontext`，源码直接编进本节点，不被 colcon 单独构建
  - [TEASER-plusplus](https://github.com/MIT-SPARK/TEASER-plusplus) —— 提供 `teaserpp`
  - [small_gicp](https://github.com/koide3/small_gicp) —— 提供 `small_gicp`
  - [fast_gicp](https://github.com/koide3/fast_gicp) —— 当前 CMake 中已注释，未使用

## 目录结构

```
STG/
├── README.md
├── .gitignore
└── src/
    └── relocation_stg/
        ├── CMakeLists.txt
        ├── package.xml
        ├── LICENSE
        ├── config/relocation_stg.yaml
        └── src/relocation_stg_node.cpp
```

## 编译

以仓库根目录作为 colcon 工作空间：

```bash
mkdir -p ~/STG_ws/src
git clone https://github.com/Hao-y318/STG.git ~/STG_ws
cd ~/STG_ws/src
git clone https://github.com/gisbi-kim/scancontext.git
git clone https://github.com/MIT-SPARK/TEASER-plusplus.git
git clone https://github.com/koide3/small_gicp.git

cd ~/STG_ws
colcon build --symlink-install
source install/setup.bash
```

> `livox_ros_driver2` 需提前编译并 source。若 colcon 未构建 TEASER++ / small_gicp，可先单独 `cmake && make install`，再重新构建本包。

## 运行

1. 修改 `src/relocation_stg/config/relocation_stg.yaml`，至少填好：
   - `scan_context.map_pcd_path`：全局地图 PCD 路径（PointXYZI）
   - `scan_context.candidate_centers_path`：候选雷达中心文件路径，每行 `x y z`，与 PCD 同一坐标系
2. 启动：

```bash
ros2 run relocation_stg relocation_stg_node --ros-args \
  --params-file src/relocation_stg/config/relocation_stg.yaml
```

### 话题

| 方向 | 话题 | 类型 | 说明 |
| --- | --- | --- | --- |
| 订阅 | `/livox/lidar` | `livox_ros_driver2/msg/CustomMsg` | Livox 原始点云 |
| 发布 | `/relocation/pose_lidar` | `geometry_msgs/msg/PoseStamped` | 雷达到地图坐标系的位姿 |
| 发布 | `/relocation/aligned_query` | `sensor_msgs/msg/PointCloud2` | 变换到地图系后的查询点云 |
| 发布 | `/relocation/global_map` | `sensor_msgs/msg/PointCloud2` | 降采样后的全局地图（transient_local，供 RViz 显示） |

### 主要参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `scan_context.scans_per_query` | 10 | 累计多少帧 Livox 点云做一次检索 |
| `scan_context.max_distance` | 2.0 | Scan Context 距离阈值，目前基本不筛除 |
| `scan_context.max_candidates` | 3 | 进入配准的候选数量 |
| `teaserpp.voxel_leaf_size` | 0.5 | 降采样体素边长 (m) |
| `teaserpp.normal_radius` | 1.0 | 法向量估计半径 (m) |
| `teaserpp.fpfh_radius` | 2.5 | FPFH 估计半径 (m) |
| `teaserpp.noise_bound` | 1.0 | TEASER++ 噪声界 (m) |
| `gicp.max_correspondence_distance` | 2.0 | GICP 对应点距离上限 (m) |
| `gicp.max_iterations` | 30 | GICP 最大迭代次数 |
| `gicp.min_inliers` / `gicp.min_overlap` | 30 / 0.2 | GICP 结果验收门槛 |
| `gicp.max_geometric_distance` | 1.0 | 几何验收最近邻距离上限 (m) |
| `gicp.min_geometric_inliers` / `gicp.min_geometric_overlap` / `gicp.max_geometric_rmse` | 30 / 0.5 / 0.5 | 几何验收门槛 |

完整参数说明见 `src/relocation_stg/config/relocation_stg.yaml`。

## 已知限制 / TODO

- 暂未接入 Super-LIO 的里程计与地图输出，当前直接使用 Livox 原始点云累计。
- Scan Context 的 ring/sector/最大半径/雷达高度硬编码在 `Scancontext.h`（20 × 60、80 m、2.0 m），需按传感器与场景调整。
- 需要预先准备全局 PCD 地图和候选中心列表。
- `package.xml` 中仍保留 `fast_gicp` 依赖，但 CMake 中未启用。
