#include<memory>
#include<functional>
#include<cmath>
#include<stdexcept>
#include<string>
#include<vector>
#include<fstream>
#include<limits>
#include<utility>
#include<algorithm>
#include<array>
#include<chrono>

#include"rclcpp/rclcpp.hpp"
#include"livox_ros_driver2/msg/custom_msg.hpp"
#include<pcl/point_types.h>
#include<pcl/point_cloud.h>
#include<pcl/io/pcd_io.h>
#include<pcl/filters/voxel_grid.h>
#include<pcl/features/normal_3d_omp.h>
#include<pcl/features/fpfh_omp.h>
#include<pcl/search/kdtree.h>
#include<pcl/registration/correspondence_estimation.h>
#include<pcl/common/transforms.h>
#include<pcl_conversions/pcl_conversions.h>


#include "sensor_msgs/msg/point_cloud2.hpp"

#include <Eigen/Geometry>
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "std_msgs/msg/u_int8.hpp"

// 先包含系统 FLANN，避免 Scancontext 引入的 OpenCV FLANN 宏影响其容器选择。
#include<small_gicp/pcl/pcl_registration.hpp>

#include"Scancontext.h"

#include<teaser/registration.h>



class RelocationStgNode : public rclcpp::Node
{
public:
    RelocationStgNode() : Node("relocation_stg_node")
    {
      RCLCPP_INFO(this->get_logger(), "RelocationStgNode has been started.");
      //雷达点云订阅
      cloud_sub_ = this->create_subscription<livox_ros_driver2::msg::CustomMsg>(
        "/livox/lidar",
        rclcpp::SensorDataQoS(),
        std::bind(&RelocationStgNode::cloud_callback, this, std::placeholders::_1));

      //最终配准后的位姿发布
      pose_pub_ = this->create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
        "/relocation/pose_imu", rclcpp::QoS(1).reliable());
      // 0=等待位姿，1=初始化中，2=已接管，3=拒绝并请求重新检索。
      localization_status_sub_ = this->create_subscription<std_msgs::msg::UInt8>(
        "/lio/localization_status", rclcpp::QoS(1).reliable().transient_local(),
        [this](std_msgs::msg::UInt8::ConstSharedPtr status) {
          if (status->data == 2) {
            localization_complete_ = true;
            waiting_for_initialization_ = false;
          } else if (status->data == 3 ||
                     (status->data == 0 && localization_complete_)) {
            localization_complete_ = false;
            waiting_for_initialization_ = false;
            accumulated_cloud_->clear();
            accumulated_msgs_ = 0;
          }
        });
      // 未收到接管确认前重发同一结果；保留原时间戳，不伪装成新的测量。
      initial_pose_timer_ = this->create_wall_timer(std::chrono::seconds(1), [this]() {
        if (waiting_for_initialization_ && !localization_complete_) {
          pose_pub_->publish(pending_pose_msg_);
        }
      });
      
      //最终配准后的点云发布（transient_local 便于后启动的 RViz 查看最近一次对齐结果）
      aligned_cloud_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
        "/relocation/aligned_query",
        rclcpp::QoS(1).reliable().transient_local());
                                                       
      //全局地图点云发布
      map_cloud_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
        "/relocation/global_map", rclcpp::QoS(1).reliable().transient_local());
      
      //加载全局地图
      const auto map_pcd_path=this->declare_parameter<std::string>("scan_context.map_pcd_path", "");

      //加载局部地图候选中心点路径
      const auto centers_path =this->declare_parameter<std::string>("scan_context.candidate_centers_path", "");

      scans_per_query_ = this->declare_parameter<int>("scan_context.scans_per_query", 10);//需要扫描的点云消息条数,10条点云消息拼起来才算一次需要查询的点云
      sc_max_distance_ = this->declare_parameter<double>("scan_context.max_distance", 2.0);
      sc_max_candidates_ = this->declare_parameter<int>("scan_context.max_candidates", 3);//最多候选局部地图数量，3个

      //全局地图的TF名字，为map
      map_frame_id_ =this->declare_parameter<std::string>("scan_context.map_frame_id", "map");
      if (map_frame_id_.empty()) {
        throw std::runtime_error("scan_context.map_frame_id must not be empty");
      }
      publish_map_for_rviz_ = this->declare_parameter<bool>(
        "scan_context.publish_map_for_rviz", false); 

      // 与 Super-LIO 完全相同：[tx,ty,tz,R列0,R列1,R列2]，LiDAR -> IMU。
      const auto extrinsic_lidar_imu = this->declare_parameter<std::vector<double>>(
        "relocation.extrinsic.lidar_imu",
        {0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0});
      if (extrinsic_lidar_imu.size() != 12) {
        throw std::runtime_error("relocation.extrinsic.lidar_imu requires 12 values");
      }
      T_imu_lidar_.translation() = Eigen::Vector3d(
        extrinsic_lidar_imu[0], extrinsic_lidar_imu[1], extrinsic_lidar_imu[2]);
      T_imu_lidar_.linear() = Eigen::Map<const Eigen::Matrix<double, 3, 3, Eigen::ColMajor>>(
        extrinsic_lidar_imu.data() + 3);
      if (!T_imu_lidar_.matrix().allFinite() ||
          !(T_imu_lidar_.linear().transpose() * T_imu_lidar_.linear()).isApprox(
            Eigen::Matrix3d::Identity(), 1e-5) ||
          std::abs(T_imu_lidar_.linear().determinant() - 1.0) > 1e-5) {
        throw std::runtime_error("relocation.extrinsic.lidar_imu must be a rigid transform");
      }
      const auto position_stddev = this->declare_parameter<std::vector<double>>(
        "relocation.initial_pose.position_stddev", {0.5, 0.5, 0.5});
      const auto rotation_stddev_deg = this->declare_parameter<std::vector<double>>(
        "relocation.initial_pose.rotation_stddev_deg", {5.0, 5.0, 5.0});
      if (position_stddev.size() != 3 || rotation_stddev_deg.size() != 3) {
        throw std::runtime_error("Initial pose standard deviations require three values each");
      }
      for (std::size_t i = 0; i < 3; ++i) {
        const double position_sigma = position_stddev[i];
        const double rotation_sigma = rotation_stddev_deg[i] * std::acos(-1.0) / 180.0;
        if (!std::isfinite(position_sigma) || position_sigma <= 0.0 ||
            !std::isfinite(rotation_sigma) || rotation_sigma <= 0.0) {
          throw std::runtime_error("Initial pose standard deviations must be finite and positive");
        }
        initial_pose_covariance_[i * 7] = position_sigma * position_sigma;
        initial_pose_covariance_[(i + 3) * 7] = rotation_sigma * rotation_sigma;
      }
      
      voxel_leaf_size_ = this->declare_parameter<double>("teaserpp.voxel_leaf_size", 0.5);
      normal_radius_ = this->declare_parameter<double>("teaserpp.normal_radius", 1.0);
      fpfh_radius_ = this->declare_parameter<double>("teaserpp.fpfh_radius", 2.5);
      min_feature_points_ = this->declare_parameter<int>("teaserpp.min_feature_points", 10);
      min_correspondences_ = this->declare_parameter<int>("teaserpp.min_correspondences", 10);
      teaser_noise_bound_ = this->declare_parameter<double>("teaserpp.noise_bound", 1.0);

      gicp_num_threads_ = this->declare_parameter<int>("gicp.num_threads", 4);
      gicp_correspondence_randomness_ = this->declare_parameter<int>("gicp.correspondence_randomness", 20);
      gicp_max_correspondence_distance_ = this->declare_parameter<double>("gicp.max_correspondence_distance", 2.0);
      gicp_max_iterations_ = this->declare_parameter<int>("gicp.max_iterations", 30);
      gicp_min_inliers_ = this->declare_parameter<int>("gicp.min_inliers", 30);
      gicp_min_overlap_ = this->declare_parameter<double>("gicp.min_overlap", 0.2);
      gicp_max_geometric_distance_ = this->declare_parameter<double>("gicp.max_geometric_distance", 1.0);
      gicp_min_geometric_inliers_ = this->declare_parameter<int>("gicp.min_geometric_inliers", 30);
      gicp_min_geometric_overlap_ = this->declare_parameter<double>("gicp.min_geometric_overlap", 0.5);
      gicp_max_geometric_rmse_ = this->declare_parameter<double>("gicp.max_geometric_rmse", 0.5);

      const auto require_positive = [](double value, const char * name) {
        if (!std::isfinite(value) || value <= 0.0) {
          throw std::runtime_error(std::string(name) + " must be finite and > 0");
        }
      };
      const auto require_positive_int = [](int value, const char * name) {
        if (value < 1) {
          throw std::runtime_error(std::string(name) + " must be >= 1");
        }
      };
      const auto require_overlap = [](double value, const char * name) {
        if (!std::isfinite(value) || value <= 0.0 || value > 1.0) {
          throw std::runtime_error(std::string(name) + " must be in (0, 1]");
        }
      };

      
      //全局pcd地图和候选位置文件路径不为空时，加载全局地图和候选位置
      if (!map_pcd_path.empty()) {
        if (pcl::io::loadPCDFile<pcl::PointXYZI>(
            map_pcd_path, *global_map_) != 0) {
            throw std::runtime_error("Failed to load map PCD: " + map_pcd_path);
        }
        if (publish_map_for_rviz_ && !global_map_->empty()) {
          auto visual_map = downsample_cloud(global_map_);    //全局地图降采样
          sensor_msgs::msg::PointCloud2 map_msg;    //全局地图消息
          pcl::toROSMsg(*visual_map, map_msg);    //把全局点云地图转为ROS2消息
          map_msg.header.frame_id = map_frame_id_;
          map_msg.header.stamp = this->now();
          map_cloud_pub_->publish(map_msg);   //发布rviz可视化用的降采样后的全局地图
        }
      }

      //候选中心路径非空，打开轨迹文件并读取候选位置
      if (!centers_path.empty()) {
        if (global_map_->empty()) {
          throw std::runtime_error("Load the global map before building candidates");
        }

        //打开候选位置文件，普通文本文件，每行一个雷达位置，xyz,与全局pcd地图同属同一个坐标系（地图坐标系）
        std::ifstream centers_file(centers_path);
        if (!centers_file) {
          throw std::runtime_error("Failed to open: " + centers_path);
        }

        float x, y, z;
        while (centers_file >> x >> y >> z) {
          auto local_map = crop_local_map(x, y, z);
          if (local_map->empty()) {
            continue;
          }
          //候选地图存入数组中
          map_candidates_.push_back({x,y,z,sc_manager_.makeScancontext(*local_map)});
        }

        //空候选地图或者候选地图文件非法
        if (!centers_file.eof() || map_candidates_.empty()) {
          throw std::runtime_error("Invalid or empty candidate centers file");
        }
      }
    }


    //点云回调函数
    void cloud_callback(livox_ros_driver2::msg::CustomMsg::ConstSharedPtr msg)
    {
      if (waiting_for_initialization_ || localization_complete_) {
        return;
      }
      // 将livox_ros_driver2::msg::CustomMsg类型的点云消息转换为pcl::PointCloud<pcl::PointXYZI>类型
      pcl::PointCloud<pcl::PointXYZI>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZI>());
      cloud->points.reserve(msg->points.size());

      for(const auto & point : msg->points)
      {
        if(!std::isfinite(point.x) ||
           !std::isfinite(point.y) ||
           !std::isfinite(point.z))
        {
          continue;
        }

        pcl::PointXYZI pcl_point;
        pcl_point.x = point.x;
        pcl_point.y = point.y;
        pcl_point.z = point.z;
        pcl_point.intensity = static_cast<float>(point.reflectivity);
        cloud->points.push_back(pcl_point);
      }

      cloud->width = static_cast<std::uint32_t>(cloud->points.size());
      cloud->height = 1;
      cloud->is_dense = true;

      if(cloud->empty()){
        return;
      }
      
      //累加点云消息
      *accumulated_cloud_ += *cloud;
      ++accumulated_msgs_;

      if (accumulated_msgs_ < scans_per_query_) {
        return;
      }

      //累计的点云消息作为局部查询点云
      std::swap(query_cloud_, accumulated_cloud_);
      accumulated_cloud_->clear();
      accumulated_msgs_ = 0;

      //把查询点云转换为描述子
      query_desc_ = sc_manager_.makeScancontext(*query_cloud_);

      //清空之前最优匹配的局部点云
      sc_matches_.clear();

      //把查询点云和所有局部候选地图做匹配，计算距离，距离小于阈值的候选局部地图存入sc_matches_数组中
      for (std::size_t i = 0; i < map_candidates_.size(); ++i) {
        auto result = sc_manager_.distanceBtnScanContext(query_desc_, map_candidates_[i].desc);

        if (!std::isfinite(result.first) || result.first > sc_max_distance_) {
          continue;
        }

        sc_matches_.push_back({static_cast<int>(i), result.first, result.second});
      }

      //匹配点云数组内部，按照距离从小到大排序
      std::sort(sc_matches_.begin(), sc_matches_.end(),
        [](const ScMatch & a, const ScMatch & b) {
          return a.distance < b.distance;
        });

      if (sc_matches_.size() > static_cast<std::size_t>(sc_max_candidates_)) {
        sc_matches_.resize(static_cast<std::size_t>(sc_max_candidates_));
      }

      best_candidate_index_ = -1;
      best_sc_distance_ = std::numeric_limits<double>::infinity();
      best_yaw_shift_ = 0;

      if (sc_matches_.empty()) {
        return;
      }

      std::string candidate_indices;
      for (std::size_t i = 0; i < sc_matches_.size(); ++i) {
        if (i > 0) {
          candidate_indices += ", ";
        }
        candidate_indices += std::to_string(sc_matches_[i].index);
      }
      RCLCPP_INFO(
        this->get_logger(),
        "ScanContext candidates=[%s]",
        candidate_indices.c_str());

      //索引为0的点云为最优
      best_candidate_index_ = sc_matches_[0].index;
      best_sc_distance_ = sc_matches_[0].distance;
      best_yaw_shift_ = sc_matches_[0].yaw_shift;

      //查询点云降采样，后续用于计算法向量和FPFH
      auto query_downsampled = downsample_cloud(query_cloud_);
      if (query_downsampled->empty()) {
        return;
      }
      //计算查询点云的FPFH特征
      auto query_features = compute_fpfh(query_downsampled);
      if (query_features->size() != query_downsampled->size()) {
        return;
      }

      int tg_select_index = -1;      //最终初选的候选地图编号
      double selected_mean_error = std::numeric_limits<double>::infinity();     //当前最优候选的平均配准误差
      double selected_overlap = 0.0;      //当前最优候选的对应点比例
      double selected_geometric_overlap = 0.0;
      double selected_geometric_rmse = std::numeric_limits<double>::infinity();
      Eigen::Matrix4f selected_T_map_lidar = Eigen::Matrix4f::Identity();     //当前最优的雷达到全局地图的 4×4 位姿矩阵

      //遍历候选局部地图数组
      for (const auto & match : sc_matches_) {
        const auto & candidate =map_candidates_.at(static_cast<std::size_t>(match.index));

        auto target_cloud =crop_local_map(candidate.x, candidate.y, candidate.z);
        if(target_cloud->empty()){
          continue;
        }

        //目标位置点云降采样，后续用于计算法向量和FPFH
        auto target_downsampled = downsample_cloud(target_cloud);
        if (target_downsampled->empty()) {
          continue;
        }

        //计算目标位置点云的FPFH特征
        auto target_features = compute_fpfh(target_downsampled);
        if (target_features->size() != target_downsampled->size()) {
          continue;
        }

        //匹配查询点云和目标点云的FPFH特征，返回匹配索引对
        auto correspondences = match_fpfh(query_features, target_features);
        if (correspondences.size() < static_cast<std::size_t>(min_correspondences_)) {
          continue;
        }

        //使用TEASER算法进行点云配准，得到查询点云和目标点云之间的刚体变换
        teaser::PointCloud src_cloud;
        teaser::PointCloud dst_cloud;
        src_cloud.reserve(query_downsampled->size());
        dst_cloud.reserve(target_downsampled->size());

        for (const auto & p : query_downsampled->points) {
          src_cloud.push_back({p.x, p.y, p.z});
        }
        for (const auto & p : target_downsampled->points) {
          dst_cloud.push_back({p.x, p.y, p.z});
        }

        //teaser的参数对象
        teaser::RobustRegistrationSolver::Params params;
        params.noise_bound = teaser_noise_bound_;
        params.estimate_scaling = false; // 雷达点云之间不估计尺度

        teaser::RobustRegistrationSolver solver(params);
        const auto solution = solver.solve(src_cloud, dst_cloud, correspondences);

        if (!solution.valid ||
            !solution.rotation.allFinite() ||
            !solution.translation.allFinite()) {
          continue;
        }

          Eigen::Matrix4f T_local_lidar = Eigen::Matrix4f::Identity();
          T_local_lidar.block<3, 3>(0, 0) = solution.rotation.cast<float>();
          T_local_lidar.block<3, 1>(0, 3) = solution.translation.cast<float>();

          //small_gicp的对象
          small_gicp::RegistrationPCL<pcl::PointXYZI, pcl::PointXYZI> reg;
          reg.setRegistrationType("GICP");
          reg.setNumThreads(gicp_num_threads_);
          reg.setCorrespondenceRandomness(gicp_correspondence_randomness_);
          reg.setMaxCorrespondenceDistance(gicp_max_correspondence_distance_);
          reg.setMaximumIterations(gicp_max_iterations_);

          reg.setInputSource(query_downsampled);
          reg.setInputTarget(target_downsampled);

          pcl::PointCloud<pcl::PointXYZI> aligned;
          reg.align(aligned, T_local_lidar);

          if (!reg.hasConverged()) {
            continue;
          }

          T_local_lidar = reg.getFinalTransformation();
          if (!T_local_lidar.allFinite()) {
            continue;
          }

          Eigen::Matrix4f T_map_lidar = T_local_lidar;
          T_map_lidar.block<3, 1>(0, 3) +=
            Eigen::Vector3f(candidate.x, candidate.y, candidate.z);

          const auto & result = reg.getRegistrationResult();      //small_gicp配准的结果
          const double overlap =static_cast<double>(result.num_inliers) / query_downsampled->size();      //result.num_inliers查询点云里有多少个点找到了符合当前距离限制的地图对应点，overlap是有效对应点占查询点云的比例
          
          if (result.num_inliers < static_cast<std::size_t>(gicp_min_inliers_) ||
              overlap < gicp_min_overlap_ ||
              !std::isfinite(result.error)) {
            continue;
          }

          const double mean_error = result.error / result.num_inliers;      //result.error是 GICP优化目标的总误差，mean_error是把总误差除以对应点数，得到每个有效对应点的平均误差
          if (!std::isfinite(mean_error)) {
            continue;
          }

          // 用最终位姿把查询点变换到候选局部地图坐标系，再找最近的地图点
          pcl::search::KdTree<pcl::PointXYZI> target_tree;
          target_tree.setInputCloud(target_downsampled);

          std::size_t geometric_inliers = 0;    //有多少个查询点在地图中找到了指定距离内的最近点
          double squared_error_sum = 0.0;   //把这些有效点到地图最近点的距离平方累加起来
          std::vector<int> nearest_index(1);    //存放找到的地图点的索引，长度为1，因为只找最近的一个点
          std::vector<float> nearest_squared_distance(1);   //存放这个最近点的距离平方，长度同样为1

          //遍历降采样查询点云的每个点，找它在地图中最近的点
          for (const auto & source_point : query_downsampled->points) {
            //把查询点变换到候选局部地图坐标系
            const Eigen::Vector4f source_xyz(
              source_point.x, source_point.y, source_point.z, 1.0f);
            const Eigen::Vector4f transformed_xyz = T_local_lidar * source_xyz;

            //另存转换后的点云坐标
            pcl::PointXYZI transformed_point;
            transformed_point.x = transformed_xyz.x();
            transformed_point.y = transformed_xyz.y();
            transformed_point.z = transformed_xyz.z();

            //在候选局部地图中找这个点最近的点，并计算距离平方
            if (target_tree.nearestKSearch(
                  transformed_point, 1, nearest_index, nearest_squared_distance) > 0 &&
                nearest_squared_distance[0] <=
                  gicp_max_geometric_distance_ * gicp_max_geometric_distance_) {
              ++geometric_inliers;
              squared_error_sum += nearest_squared_distance[0];
            }
          }

          const double geometric_overlap =static_cast<double>(geometric_inliers) / query_downsampled->size();   //多少查询点能在地图中找到指定距离内的点

          if (geometric_inliers < static_cast<std::size_t>(gicp_min_geometric_inliers_) ||
              geometric_overlap < gicp_min_geometric_overlap_) {
            continue;
          }

          const double geometric_rmse =std::sqrt(squared_error_sum / geometric_inliers);    //这些点的平均几何距离

          if (!std::isfinite(geometric_rmse) ||
              geometric_rmse > gicp_max_geometric_rmse_) {
            continue;
          }

          //如果当前候选的平均误差更小，就用它的编号、比例和全局位姿覆盖之前记录的结果
          if (mean_error < selected_mean_error) {
            selected_geometric_overlap = geometric_overlap;
            selected_geometric_rmse = geometric_rmse;
            tg_select_index = match.index;
            selected_mean_error = mean_error;
            selected_overlap = overlap;
            selected_T_map_lidar = T_map_lidar;
          }
      }

      if (tg_select_index < 0) {
        return;  // 本轮没有通过初步筛选的候选
      }

      const double yaw_deg = std::atan2(
        static_cast<double>(selected_T_map_lidar(1, 0)),
        static_cast<double>(selected_T_map_lidar(0, 0))) * 180.0 / std::acos(-1.0);

      RCLCPP_INFO(
        this->get_logger(),
        "Selected candidate=%d, position=(%.4f, %.4f, %.4f), yaw=%.2f deg, "
        "overlap=%.2f, mean_error=%.3f, geometric_overlap=%.2f, geometric_rmse=%.3f",
        tg_select_index,
        selected_T_map_lidar(0, 3),
        selected_T_map_lidar(1, 3),
        selected_T_map_lidar(2, 3),
        yaw_deg,
        selected_overlap,
        selected_mean_error,
        selected_geometric_overlap,
        selected_geometric_rmse);

      // 静止初始化：用最后一条扫描的结束时间作为查询参考时刻。
      // 多帧仍未做运动补偿，接管完成前必须保持车辆静止。
      uint32_t max_offset_time = 0;
      for (const auto & point : msg->points) {
        max_offset_time = std::max(max_offset_time, point.offset_time);
      }
      Eigen::Isometry3d T_map_lidar = Eigen::Isometry3d::Identity();
      T_map_lidar.matrix() = selected_T_map_lidar.cast<double>();
      const Eigen::Isometry3d T_map_imu = T_map_lidar * T_imu_lidar_.inverse();
      geometry_msgs::msg::PoseWithCovarianceStamped pose_msg;
      pose_msg.header.stamp = rclcpp::Time(msg->header.stamp) +
        rclcpp::Duration::from_nanoseconds(max_offset_time);
      pose_msg.header.frame_id = map_frame_id_;

      pose_msg.pose.pose.position.x = T_map_imu.translation().x();
      pose_msg.pose.pose.position.y = T_map_imu.translation().y();
      pose_msg.pose.pose.position.z = T_map_imu.translation().z();

      Eigen::Quaterniond q(T_map_imu.linear());
      q.normalize();
      pose_msg.pose.pose.orientation.x = q.x();
      pose_msg.pose.pose.orientation.y = q.y();
      pose_msg.pose.pose.orientation.z = q.z();
      pose_msg.pose.pose.orientation.w = q.w();
      // 配置给出的 IMU 位姿先验，不是 GICP 估计的协方差。
      pose_msg.pose.covariance = initial_pose_covariance_;

      pending_pose_msg_ = pose_msg;
      waiting_for_initialization_ = true;
      pose_pub_->publish(pose_msg);

      pcl::PointCloud<pcl::PointXYZI> aligned_query;    //变换后的查询点云
      pcl::transformPointCloud(*query_downsampled, aligned_query, selected_T_map_lidar);    //把降采样查询点云变换到全局地图坐标系下

      sensor_msgs::msg::PointCloud2 aligned_msg;    //变换后的ROS的查询点云消息
      pcl::toROSMsg(aligned_query, aligned_msg);    //把变换后的查询点云转换为ROS消息
      aligned_msg.header.frame_id = map_frame_id_;    
      aligned_msg.header = pose_msg.header;   
      aligned_cloud_pub_->publish(aligned_msg);   //发布最终变换后的查询点云消息
    }
private:
    rclcpp::Subscription<livox_ros_driver2::msg::CustomMsg>::SharedPtr cloud_sub_;    //点云消息订阅者
    rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pose_pub_;
    rclcpp::Subscription<std_msgs::msg::UInt8>::SharedPtr localization_status_sub_;
    rclcpp::TimerBase::SharedPtr initial_pose_timer_;
    Eigen::Isometry3d T_imu_lidar_{Eigen::Isometry3d::Identity()};
    std::array<double, 36> initial_pose_covariance_{};
    geometry_msgs::msg::PoseWithCovarianceStamped pending_pose_msg_;
    bool waiting_for_initialization_{false};
    bool localization_complete_{false};
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr aligned_cloud_pub_;    //配准后的点云发布者
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr map_cloud_pub_;    //RViz 全局地图发布者

    //全局地图坐标系id
    std::string map_frame_id_{"map"};
    
    //是否发布全局地图给RViz
    bool publish_map_for_rviz_{true};

    // Scancontext管理器
    SCManager sc_manager_;
    Eigen::MatrixXd query_desc_;

    //全局地图变量
    pcl::PointCloud<pcl::PointXYZI>::Ptr global_map_{new pcl::PointCloud<pcl::PointXYZI>()};
    
    //局部地图结构体
    struct MapCandidate {
      float x;
      float y;
      float z;
      Eigen::MatrixXd desc;
    };

    //描述子结构体
    struct ScMatch{
      int index;
      double distance;
      int yaw_shift;
    };

    //局部地图特征结构体
    struct FilteredFpfh {
      pcl::PointCloud<pcl::FPFHSignature33>::Ptr features{new pcl::PointCloud<pcl::FPFHSignature33>()};
      std::vector<int> original_indices;
    };

    //匹配描述子数组，用来存结果最优的三个局部描述子
    std::vector<ScMatch> sc_matches_;

    //局部地图数组
    std::vector<MapCandidate> map_candidates_;

    //最近一次检索结果
    int best_candidate_index_{-1};        //最佳匹配度的局部地图索引
    double best_sc_distance_{std::numeric_limits<double>::infinity()};
    int best_yaw_shift_{0};         //最佳的描述子列偏移数

    pcl::PointCloud<pcl::PointXYZI>::Ptr accumulated_cloud_{new pcl::PointCloud<pcl::PointXYZI>()};   //中途缓存累加的点云
    pcl::PointCloud<pcl::PointXYZI>::Ptr query_cloud_{new pcl::PointCloud<pcl::PointXYZI>()};   //最终的局部查询点云

    int accumulated_msgs_{0};     //已经累计的点云消息数
    int scans_per_query_{10};     //需要累计的点云消息条数

    double sc_max_distance_{2.0};
    int sc_max_candidates_{3};

    double voxel_leaf_size_{0.5};
    double normal_radius_{1.0};
    double fpfh_radius_{2.5};
    int min_feature_points_{10};
    int min_correspondences_{10};
    double teaser_noise_bound_{1.0};

    int gicp_num_threads_{4};
    int gicp_correspondence_randomness_{20};
    double gicp_max_correspondence_distance_{2.0};
    int gicp_max_iterations_{30};
    int gicp_min_inliers_{30};
    double gicp_min_overlap_{0.2};
    double gicp_max_geometric_distance_{1.0};
    int gicp_min_geometric_inliers_{30};
    double gicp_min_geometric_overlap_{0.5};
    double gicp_max_geometric_rmse_{0.5};



    //裁剪全局地图函数，得到局部候选地图
    pcl::PointCloud<pcl::PointXYZI>::Ptr crop_local_map(float center_x, float center_y, float center_z){
      auto local_map = pcl::PointCloud<pcl::PointXYZI>::Ptr(new pcl::PointCloud<pcl::PointXYZI>());

      const double radius = sc_manager_.PC_MAX_RADIUS;
      const double radius_sq = radius * radius;

      for (const auto & point : global_map_->points) {
        if (!std::isfinite(point.x) ||
            !std::isfinite(point.y) ||
            !std::isfinite(point.z)) 
        {
          continue;
        }

        const double dx = point.x - center_x;
        const double dy = point.y - center_y;
        if (dx * dx + dy * dy > radius_sq) {
          continue;
        }

        pcl::PointXYZI local_point = point;
        local_point.x = static_cast<float>(dx);
        local_point.y = static_cast<float>(dy);
        local_point.z = point.z - center_z;
        local_map->points.push_back(local_point);
      }

      local_map->width = static_cast<std::uint32_t>(local_map->points.size());
      local_map->height = 1;
      local_map->is_dense = true;
      return local_map;
  }

  //点云降采样函数，后续计算法向量和FPFH用
  pcl::PointCloud<pcl::PointXYZI>::Ptr downsample_cloud(const pcl::PointCloud<pcl::PointXYZI>::ConstPtr & input){
    auto output = pcl::PointCloud<pcl::PointXYZI>::Ptr(new pcl::PointCloud<pcl::PointXYZI>());

    pcl::VoxelGrid<pcl::PointXYZI> voxel;
    voxel.setInputCloud(input);
    const float leaf_size = static_cast<float>(voxel_leaf_size_);
    voxel.setLeafSize(leaf_size, leaf_size, leaf_size);
    voxel.filter(*output);
    return output;
  }

  //特征计算函数，计算FPFH特征
  pcl::PointCloud<pcl::FPFHSignature33>::Ptr compute_fpfh(
    const pcl::PointCloud<pcl::PointXYZI>::ConstPtr & input)
  {
    auto normals = pcl::PointCloud<pcl::Normal>::Ptr(new pcl::PointCloud<pcl::Normal>());
    auto features = pcl::PointCloud<pcl::FPFHSignature33>::Ptr(new pcl::PointCloud<pcl::FPFHSignature33>());

    pcl::NormalEstimationOMP<pcl::PointXYZI, pcl::Normal> normal_estimation;
    normal_estimation.setInputCloud(input);
    normal_estimation.setSearchMethod(
      pcl::search::KdTree<pcl::PointXYZI>::Ptr(
        new pcl::search::KdTree<pcl::PointXYZI>()));
    normal_estimation.setRadiusSearch(normal_radius_);
    normal_estimation.compute(*normals);

    pcl::FPFHEstimationOMP<
      pcl::PointXYZI, pcl::Normal, pcl::FPFHSignature33> fpfh_estimation;
    fpfh_estimation.setInputCloud(input);
    fpfh_estimation.setInputNormals(normals);
    fpfh_estimation.setSearchMethod(
      pcl::search::KdTree<pcl::PointXYZI>::Ptr(
        new pcl::search::KdTree<pcl::PointXYZI>()));
    fpfh_estimation.setRadiusSearch(fpfh_radius_);
    fpfh_estimation.compute(*features);

    return features;
  }

  //fpfh合法性滤波
  FilteredFpfh filter_valid_fpfh(const pcl::PointCloud<pcl::FPFHSignature33>::ConstPtr & input){
    FilteredFpfh output;

    //input是Fpfh特征类型，里面有很多点，每个点有33维的特征值，遍历每个点的33维特征值，检查是否有非有限值，如果有则跳过该点
    for (std::size_t i = 0; i < input->size(); ++i) {
      bool valid = true;
      //检查特征的每个点的合法性
      for (float value : input->points[i].histogram) {
        if (!std::isfinite(value)) {
          valid = false;
          break;
        }
      }
      if (!valid) {
        continue;
      }

      output.features->push_back(input->points[i]);
      output.original_indices.push_back(static_cast<int>(i));
    }
    return output;
  }

  //匹配FPFH特征函数，返回查询点云和目标点云的匹配索引对
  std::vector<std::pair<int, int>> match_fpfh(
    const pcl::PointCloud<pcl::FPFHSignature33>::ConstPtr & query_features,
    const pcl::PointCloud<pcl::FPFHSignature33>::ConstPtr & target_features)
  {
    //FPFH滤波
    auto query_valid = filter_valid_fpfh(query_features);
    auto target_valid = filter_valid_fpfh(target_features);
    std::vector<std::pair<int, int>> matches;

    if (query_valid.features->size() < static_cast<std::size_t>(min_feature_points_) ||
        target_valid.features->size() < static_cast<std::size_t>(min_feature_points_)) {
      return matches;
    }

    //特征匹配器
    pcl::registration::CorrespondenceEstimation<
      pcl::FPFHSignature33, pcl::FPFHSignature33> estimation;
    estimation.setInputSource(query_valid.features);
    estimation.setInputTarget(target_valid.features);

    pcl::Correspondences reciprocal;
    estimation.determineReciprocalCorrespondences(reciprocal);

    for (const auto & pair : reciprocal) {
      matches.emplace_back(
        query_valid.original_indices.at(pair.index_query),
        target_valid.original_indices.at(pair.index_match));
    }
    return matches;
  }
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<RelocationStgNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
