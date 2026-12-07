/***********************************************************
 *                                                         *
 * Copyright (c) 2023                                      *
 *                                                         *
 * The Verifiable & Control-Theoretic Robotics (VECTR) Lab *
 * University of California, Los Angeles                   *
 *                                                         *
 * Authors: Kenny J. Chen, Ryan Nemiroff, Brett T. Lopez   *
 * Contact: {kennyjchen, ryguyn, btlopez}@ucla.edu         *
 *                                                         *
 ***********************************************************/

#pragma once

#include "vectr_slam/vectr_slam.h"

// ROS
#include "rclcpp/rclcpp.hpp"
#include <std_msgs/msg/float64_multi_array.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <geometry_msgs/msg/polygon_stamped.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose_array.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/static_transform_broadcaster.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

// BOOST
#include <boost/format.hpp>
#include <boost/circular_buffer.hpp>
#include <boost/algorithm/string.hpp>
#include <boost/range/adaptor/indexed.hpp>
#include <boost/range/adaptor/adjacent_filtered.hpp>

// PCL
#include <pcl/filters/crop_box.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/filters/statistical_outlier_removal.h>
#include <pcl/io/pcd_io.h>
#include <pcl/surface/concave_hull.h>
#include <pcl/surface/convex_hull.h>
#include <pcl_conversions/pcl_conversions.h>

// GTSAM
#include <gtsam/geometry/Pose3.h>
#include <gtsam/geometry/Rot3.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/ISAM2.h>
#include <gtsam/nonlinear/Values.h>
#include <gtsam/slam/PriorFactor.h>
#include <gtsam/slam/BetweenFactor.h>
#include <gtsam_unstable/nonlinear/IncrementalFixedLagSmoother.h>

// VECTR_SLAM
#include <nano_gicp/nano_gicp.h>
#include <imu_est/AccelFactor.h>
#include <imu_est/GravityFactor.h>
#include <imu_est/YawFactor.h>
#include "vectr_slam/msg/vectr_slam.hpp"
#include "vectr_slam/msg/odom2_map.hpp"
#include "vectr_slam/msg/map2_odom.hpp"
#include "vectr_slam/srv/save_pcd.hpp"

class vectr_slam::MapNode: public rclcpp::Node {

public:

  MapNode();
  ~MapNode();

  void start();

private:

  void getParams();

  void publishPose(const geometry_msgs::msg::PoseStamped& odom_pose);
  void publishToROS();
  void publishKeyframes();
  void publishPoseGraph();
  void publishMap();
  void publishTransform();

  void publishMap2Odom();

  double getFitnessScore();

  void callbackOdomPose(const geometry_msgs::msg::PoseStamped& pose);
  void callbackOdom2Map(const vectr_slam::msg::Odom2Map& data);

  void initializePoseGraph();

  void updatePoseGraph();
  void updateKeyframes();
  void updateMap();

  void savePcd(std::shared_ptr<vectr_slam::srv::SavePCD::Request> req,
               std::shared_ptr<vectr_slam::srv::SavePCD::Response> res);
  
  rclcpp::CallbackGroup::SharedPtr pose_cb_group;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr pose_sub;
  rclcpp::CallbackGroup::SharedPtr odom2map_cb_group;
  rclcpp::Subscription<vectr_slam::msg::Odom2Map>::SharedPtr odom2map_sub;

  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_pub;
  rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr kf_pose_pub;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr connectivity_pub;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr loopclosures_pub;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr map_pub;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr loopcloud_pub;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr cov_pub;

  rclcpp::Publisher<vectr_slam::msg::Map2Odom>::SharedPtr map2odom_pub;

  rclcpp::CallbackGroup::SharedPtr save_pcd_cb_group;
  rclcpp::Service<vectr_slam::srv::SavePCD>::SharedPtr save_pcd_srv;

  // TF
  std::unique_ptr<tf2_ros::StaticTransformBroadcaster> br;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener;

  // Preprocessing
  pcl::VoxelGrid<PointType> voxel;
  pcl::VoxelGrid<PointType> voxel_viz;

  rclcpp::Time current_time;
  pcl::PointCloud<PointType>::Ptr current_map;
  pcl::PointCloud<PointType>::ConstPtr current_scan;

  std::vector<std::pair<std::pair<Eigen::Vector3f, Eigen::Quaternionf>,
                        pcl::PointCloud<PointType>::ConstPtr>> keyframes;
  std::vector<std::shared_ptr<const nano_gicp::CovarianceList>> keyframe_normals;
  std::vector<std::pair<Eigen::Vector3d, Eigen::Quaterniond>> keyframes_eig;
  std::vector<std::pair<Eigen::Vector3f, Eigen::Quaternionf>> sent_kf_poses;

  Eigen::Matrix3d kf_pos_cov;
  std::vector<int> kf_submap_indices;

  gtsam::Unit3Smooth grav;
  gtsam::Matrix2 grav_cov;
  int last_grav_factor;

  Eigen::MatrixXf connectivity;
  std::vector<std::pair<int, int>> connections;
  std::vector<std::pair<int, int>> loop_clouds;
  std::vector<std::pair<int, int>> loop_closures;

  struct Pose {
    Eigen::Vector3f p;
    Eigen::Quaternionf q;
  };

  Pose pose_offset;

  Eigen::Vector3f gravity;

  // GICP
  nano_gicp::NanoGICP<PointType, PointType> gicp;

  // Pose Graph Optimization
  struct PGO {
    gtsam::NonlinearFactorGraph *graph;
    gtsam::FactorIndices removeFactorIndices;
    gtsam::ISAM2 opt;
    gtsam::Values values;
    gtsam::Values result;
  }; PGO pgo;

  bool loop_closed;
  bool keyframes_moved;
  double last_loop_time;

  // Parameters
  std::string map_frame;
  std::string odom_frame;

  bool enable_loop_closures_;
  bool estimate_grav_online_;

  bool voxelize_;
  double vf_res_;
  double vf_viz_res_;

  double noise_loop_lower_;
  double noise_loop_upper_;

  int max_between_factors_;
  int grav_factor_interval_;
  double grav_cov_scaling_;
  bool connectivity_use_;
  double connectivity_strength_;
  int num_threads_;
  bool publish_full_map_;

  double loop_window_;
  double loop_radius_;
  double loop_timeout_;
  double loop_thresh_;
  int gicp_min_num_points_;
  int gicp_k_correspondences_;
  double gicp_max_corr_dist_;
  int gicp_max_iter_;
  double gicp_transformation_ep_;
  double gicp_rotation_ep_;
  double gicp_init_lambda_factor_;

  double degen_cov_scale_;

};
