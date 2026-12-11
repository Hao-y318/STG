# STG 激光雷达重定位

基于 Scan Context、TEASER++ 和 small_gicp 的激光雷达重定位模块，可在**无初始位姿输入**的情况下，在已有的 PCD 点云地图中完成全局定位。

本节点既可独立运行输出定位结果与对齐点云，也可接入激光惯性里程计（LIO）系统，提供 `map` 坐标系下的 IMU 初始位姿与先验协方差，并通过状态话题握手完成位姿初始化。

## 算法流程

1. **建库**：读取全局 PCD 地图与候选中心文件（每行 `x y z`），按 `SCManager::PC_MAX_RADIUS`（XY 平面）裁剪局部地图，计算 Scan Context 描述子并缓存；可选发布降采样全局地图供 RViz2 查看。
2. **查询帧构建**：订阅 `/livox/lidar`，累计 `scans_per_query` 帧 Livox 点云拼成一帧查询点云。
3. **Scan Context 检索**：计算查询帧的 Scan Context 描述子，与所有候选描述子比较环向距离，按距离排序取前 `max_candidates` 个候选。
4. **TEASER++ 全局配准**：对查询帧和候选局部地图做体素降采样、法向量与 FPFH 特征提取及双向匹配，由 TEASER++ 求解候选局部坐标系下的 6-DoF 刚体变换。
5. **small_gicp 精配准**：以 TEASER++ 结果为初值，使用 `small_gicp`（GICP）进行精配准并校验内点数与重叠率。
6. **几何验收与初始化输出**：将位姿变换回全局地图坐标系得到 `T_map_lidar`，以最近邻距离、内点数、重叠率与 RMSE 验收并择优；随后按 `relocation.extrinsic.lidar_imu` 换算为 IMU 位姿 `T_map_imu`，附带配置先验协方差发布到 `/relocation/pose_imu`，供外部里程计完成位姿初始化。

## 依赖

- Ubuntu + ROS 2 Humble（`rclcpp`、`launch`、`launch_ros`、`rviz2`）
- PCL、Eigen3、OpenCV（`cv_bridge`、`pcl_conversions`）
- `livox_ros_driver2`（提供 `livox_ros_driver2::msg::CustomMsg`）
- 第三方库（仓库不包含，需自行 clone 到 `src/`）：
  - [scancontext](https://github.com/gisbi-kim/scancontext) —— 仅使用 `cpp/module/Scancontext`，源码直接编进本节点，不被 colcon 单独构建
  - [TEASER-plusplus](https://github.com/MIT-SPARK/TEASER-plusplus) —— 提供 `teaserpp`
  - [small_gicp](https://github.com/koide3/small_gicp) —— 提供 `small_gicp`
  - [fast_gicp](https://github.com/koide3/fast_gicp) —— 当前 CMake 中已注释，未使用

## 目录结构

```text
STG/
├── README.md
├── .gitignore
└── src/
    └── relocation_stg/
        ├── CMakeLists.txt
        ├── package.xml
        ├── LICENSE
        ├── config/relocation_stg.yaml
        ├── launch/relocation_stg.launch.py
        ├── rviz/relocation_stg.rviz
        └── src/relocation_stg_node.cpp
```

## 编译

以工作区根目录作为 colcon 工作空间：

```bash
mkdir -p ~/STG_ws/src
git clone https://github.com/Hao-y318/STG.git ~/STG_ws
cd ~/STG_ws/src
git clone https://github.com/gisbi-kim/scancontext.git
git clone https://github.com/MIT-SPARK/TEASER-plusplus.git
git clone https://github.com/koide3/small_gicp.git

cd ~/STG_ws
source /opt/ros/humble/setup.bash
# 如已提前编译 livox_ros_driver2，请先 source 其 install/setup.bash
colcon build --symlink-install --cmake-args -DENABLE_DIAGNOSTIC_PRINT=OFF
source install/setup.bash
```

> 说明：`-DENABLE_DIAGNOSTIC_PRINT=OFF` 用于关闭 `TEASER-plusplus` 默认的求解器诊断打印，使终端日志更精简；若仅修改了 `relocation_stg`，可运行 `colcon build --packages-select relocation_stg --symlink-install`。

## 运行

1. 编辑 `src/relocation_stg/config/relocation_stg.yaml`：
   - `scan_context.map_pcd_path`：全局地图 PCD 绝对路径（`PointXYZI`）
   - `scan_context.candidate_centers_path`：候选雷达中心文件绝对路径，每行 `x y z`，与 PCD 同坐标系
   - `relocation.extrinsic.lidar_imu`：LiDAR → IMU 外参（与接入的里程计一致，格式 `[tx, ty, tz, R列优先9个数]`）
   - `rviz.enable`：`true` 时随 Launch 启动 RViz2 对比地图与对齐点云，`false` 时不启动

2. 启动（推荐通过 Launch 启动，自动加载默认配置并按 `rviz.enable` 控制 RViz2）：

```bash
ros2 launch relocation_stg relocation_stg.launch.py
```

常用可选参数：

```bash
# 回放 rosbag 时开启仿真时钟
ros2 launch relocation_stg relocation_stg.launch.py use_sim_time:=true

# 指定其他参数文件
ros2 launch relocation_stg relocation_stg.launch.py params_file:=/path/to/your_params.yaml
```

如需单独以节点方式启动：

```bash
ros2 run relocation_stg relocation_stg_node --ros-args \
  --params-file src/relocation_stg/config/relocation_stg.yaml
```

### 话题与里程计初始化握手

| 方向 | 话题 | 类型 | 说明 |
| --- | --- | --- | --- |
| 订阅 | `/livox/lidar` | `livox_ros_driver2/msg/CustomMsg` | Livox 原始点云 |
| 订阅 | `/lio/localization_status` | `std_msgs/msg/UInt8` | 可选，外部里程计状态（`reliable`、`transient_local`） |
| 发布 | `/relocation/pose_imu` | `geometry_msgs/msg/PoseWithCovarianceStamped` | `map` 系下的 IMU 初始位姿与先验协方差（未接管前每秒重发） |
| 发布 | `/relocation/aligned_query` | `sensor_msgs/msg/PointCloud2` | 变换到地图系后的查询点云（`reliable`、`transient_local`） |
| 发布 | `/relocation/global_map` | `sensor_msgs/msg/PointCloud2` | 降采样后的全局地图（`reliable`、`transient_local`，供 RViz2 显示） |

与外部里程计配合进行位姿初始化时的状态约定（`/lio/localization_status`）：
- `0`：里程计等待外部初始位姿（若此前已完成接管，收到新的 `0` 会重置并重新检索）；
- `1`：里程计已接收位姿，正在进行静止初始化；
- `2`：里程计初始化完成并接管，重定位节点停止检索与位姿重发；
- `3`：里程计拒绝该初始位姿（如静止或重力校验未通过），重定位节点清空缓存并重新采集查询。

不启动外部里程计时，节点也能独立完成一次重定位并持续重发 `/relocation/pose_imu`、在终端输出最终位置、角度制 `yaw` 与几何误差指标。

### 主要参数

| 参数 | 说明 |
| --- | --- |
| `relocation.extrinsic.lidar_imu` | LiDAR → IMU 外参，用于把配准得到的雷达位姿换算为 IMU 位姿 |
| `relocation.initial_pose.position_stddev` / `rotation_stddev_deg` | 发布在 `/relocation/pose_imu` 中的初始化先验标准差（米 / 度） |
| `rviz.enable` | `launch` 启动时是否自动拉起 RViz2（`true` / `false`） |
| `scan_context.scans_per_query` | 累计多少帧 Livox 点云拼接一次查询 |
| `scan_context.max_distance` / `scan_context.max_candidates` | Scan Context 距离上限与进入精配准的候选数量 |
| `teaserpp.voxel_leaf_size` / `normal_radius` / `fpfh_radius` | 降采样体素边长与特征半径（建议 `voxel_leaf_size >= 地图保存分辨率`） |
| `teaserpp.noise_bound` | TEASER++ 噪声界 (m) |
| `gicp.max_correspondence_distance` / `gicp.max_iterations` | GICP 对应点距离上限与最大迭代次数 |
| `gicp.min_inliers` / `gicp.min_overlap` | GICP 内部有效对应点门槛 |
| `gicp.max_geometric_distance` / `min_geometric_inliers` / `min_geometric_overlap` / `max_geometric_rmse` | 最终几何验收门槛 |

完整参数与默认值见 `src/relocation_stg/config/relocation_stg.yaml`。

## 注意事项与限制

- 多帧累计查询点云目前未做运动补偿，重定位采集期间及外部里程计初始化完成前需保持载具静止。
- Scan Context 的 `PC_NUM_RING`、`PC_NUM_SECTOR`、`PC_MAX_RADIUS`、`LIDAR_HEIGHT` 为 `Scancontext.h` 中的编译期常量，修改后需重新编译 `relocation_stg`。
- 需要预先准备全局 PCD 地图和每行 `x y z` 的候选中心文件。
- `package.xml` 中仍保留 `fast_gicp` 依赖，但 `CMakeLists.txt` 中未启用。
