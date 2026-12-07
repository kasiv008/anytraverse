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

#include "vectr_slam/odom.h"
#include "vectr_slam/utils.h"

#include <queue>
#include "rclcpp/qos.hpp"

vectr_slam::OdomNode::OdomNode() : Node("vectr_slam_odom_node") {

  this->getParams();

  this->vectr_slam_initialized = false;
  this->first_valid_scan = false;
  this->first_imu_received = false;
  if (this->imu_calibrate_) {this->imu_calibrated = false;}
  else {this->imu_calibrated = true;}
  this->deskew_status = false;
  this->deskew_size = 0;

  // Subscribers
  this->lidar_cb_group = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  auto lidar_sub_opt = rclcpp::SubscriptionOptions();
  lidar_sub_opt.callback_group = this->lidar_cb_group;
  this->lidar_sub = this->create_subscription<sensor_msgs::msg::PointCloud2>(
    "pointcloud", 
    1,
    std::bind(&vectr_slam::OdomNode::callbackPointCloud, this, std::placeholders::_1), 
    lidar_sub_opt
  );

  this->imu_cb_group = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  auto imu_sub_opt = rclcpp::SubscriptionOptions();
  imu_sub_opt.callback_group = this->imu_cb_group;
  this->imu_sub = this->create_subscription<sensor_msgs::msg::Imu>(
    "imu", 
    1000,
    std::bind(&vectr_slam::OdomNode::callbackImu, this, std::placeholders::_1), \
    imu_sub_opt
  );

  this->map2odom_cb_group = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  auto map2odom_sub_opt = rclcpp::SubscriptionOptions();
  map2odom_sub_opt.callback_group = this->map2odom_cb_group;
  this->map2odom_sub = this->create_subscription<vectr_slam::msg::Map2Odom>(
    "map2odom", 
    1000,
    std::bind(&vectr_slam::OdomNode::callbackMap2Odom, this, std::placeholders::_1), 
    map2odom_sub_opt
  );

  // Publishers
  this->vectr_slam_pub    = this->create_publisher<vectr_slam::msg::VectrSlam>("vectr_slam", 1000);
  this->odom_pub     = this->create_publisher<nav_msgs::msg::Odometry>("odom", 1000);
  this->pose_pub     = this->create_publisher<geometry_msgs::msg::PoseStamped>("pose", 1000);
  this->path_pub     = this->create_publisher<nav_msgs::msg::Path>("path", 1000);
  this->submap_pub   = this->create_publisher<visualization_msgs::msg::MarkerArray>("submap", 1000);
  this->kf_pose_pub  = this->create_publisher<geometry_msgs::msg::PoseArray>("keyframes", 1000);
  this->deskewed_pub = this->create_publisher<sensor_msgs::msg::PointCloud2>("deskewed_cloud", 1000);
  this->odom2map_pub = this->create_publisher<vectr_slam::msg::Odom2Map>("odom2map", 1000);

  this->br = std::make_shared<tf2_ros::TransformBroadcaster>(*this);

  this->publish_timer = this->create_wall_timer(std::chrono::duration<double>(0.01), 
      std::bind(&vectr_slam::OdomNode::publishPose, this));

  this->T = Eigen::Matrix4f::Identity();
  this->T_prior = Eigen::Matrix4f::Identity();
  this->T_corr = Eigen::Matrix4f::Identity();

  this->odom_origin = Eigen::Vector3f(0., 0., 0.);
  this->map_origin = Eigen::Vector3f(0., 0., 0.);
  this->num_loop_closures = 0;

  this->state.p = Eigen::Vector3f(0., 0., 0.);
  this->state.q = Eigen::Quaternionf(1., 0., 0., 0.);
  this->state.v.lin.b = Eigen::Vector3f(0., 0., 0.);
  this->state.v.lin.w = Eigen::Vector3f(0., 0., 0.);
  this->state.a_lin_w = Eigen::Vector3f(0., 0., 0.);
  this->state.v.ang.b = Eigen::Vector3f(0., 0., 0.);
  this->state.v.ang.w = Eigen::Vector3f(0., 0., 0.);
  this->state_baselink = this->state;

  this->lidarPose.p = Eigen::Vector3f(0., 0., 0.);
  this->lidarPose.q = Eigen::Quaternionf(1., 0., 0., 0.);
  this->lidarPosePrev.p = Eigen::Vector3f(0., 0., 0.);
  this->lidarPosePrev.q = Eigen::Quaternionf(1., 0., 0., 0.);
  this->lidar_cov_pos = Eigen::Matrix3d::Identity()*(1./pow(this->degen_cov_scale_, 2));

  this->imu_header_seq = 0;

  this->imu_meas.id = 0;
  this->imu_meas.stamp = 0.;
  this->imu_meas.ang_vel[0] = 0.;
  this->imu_meas.ang_vel[1] = 0.;
  this->imu_meas.ang_vel[2] = 0.;
  this->imu_meas.lin_accel[0] = 0.;
  this->imu_meas.lin_accel[1] = 0.;
  this->imu_meas.lin_accel[2] = 0.;

  this->imu_buffer.set_capacity(this->imu_buffer_size_);
  this->first_imu_stamp = 0.;
  this->prev_imu_stamp = 0.;

  this->original_scan = std::make_shared<const pcl::PointCloud<PointType>>();
  this->deskewed_scan = std::make_shared<const pcl::PointCloud<PointType>>();
  this->current_scan = std::make_shared<const pcl::PointCloud<PointType>>();
  this->submap_cloud = std::make_shared<const pcl::PointCloud<PointType>>();

  this->num_processed_keyframes = 0;
  this->num_published_keyframes = 0;

  this->submap_hasChanged = true;
  this->submap_kf_idx_prev.clear();

  this->first_scan_stamp = 0.;
  this->elapsed_time = 0.;
  this->length_traversed;

  this->gicp.setCorrespondenceRandomness(this->gicp_k_correspondences_);
  this->gicp.setMaxCorrespondenceDistance(this->gicp_max_corr_dist_);
  this->gicp.setMaximumIterations(this->gicp_max_iter_);
  this->gicp.setTransformationEpsilon(this->gicp_transformation_ep_);
  this->gicp.setRotationEpsilon(this->gicp_rotation_ep_);
  this->gicp.setInitialLambdaFactor(this->gicp_init_lambda_factor_);

  this->gicp_temp.setCorrespondenceRandomness(this->gicp_k_correspondences_);
  this->gicp_temp.setMaxCorrespondenceDistance(this->gicp_max_corr_dist_);
  this->gicp_temp.setMaximumIterations(this->gicp_max_iter_);
  this->gicp_temp.setTransformationEpsilon(this->gicp_transformation_ep_);
  this->gicp_temp.setRotationEpsilon(this->gicp_rotation_ep_);
  this->gicp_temp.setInitialLambdaFactor(this->gicp_init_lambda_factor_);

  pcl::Registration<PointType, PointType>::KdTreeReciprocalPtr temp;
  this->gicp.setSearchMethodSource(temp, true);
  this->gicp.setSearchMethodTarget(temp, true);
  this->gicp_temp.setSearchMethodSource(temp, true);
  this->gicp_temp.setSearchMethodTarget(temp, true);

  this->geo.first_opt_done = false;
  this->geo.prev_vel = Eigen::Vector3f(0., 0., 0.);

  pcl::console::setVerbosityLevel(pcl::console::L_ERROR);

  this->crop.setNegative(true);
  this->crop.setMin(Eigen::Vector4f(-this->crop_size_, -this->crop_size_, -this->crop_size_, 1.0));
  this->crop.setMax(Eigen::Vector4f(this->crop_size_, this->crop_size_, this->crop_size_, 1.0));

  this->pass.setFilterFieldName("x");
  this->pass.setFilterLimits(-1e5, 1e5);

  this->voxel.setLeafSize(this->vf_res_, this->vf_res_, this->vf_res_);

  gtsam::ISAM2Params isam2_params;
  isam2_params.relinearizeThreshold = 0.0; // Set the relin threshold to zero such that the batch estimate is recovered
  isam2_params.relinearizeSkip = 1;        // Relinearize every time
  this->accel_factor_graph.smoother = gtsam::IncrementalFixedLagSmoother(this->imu_est_lag_ + this->imu_est_marginalize_interval_, isam2_params);

  this->metrics.spaciousness.push_back(0.);
  this->metrics.density.push_back(this->gicp_max_corr_dist_);
  this->metrics.degeneracy.translation.push_back(0.);
  this->metrics.keyframes.closest_keyframe_idx = -1;
  this->metrics.keyframes.closest_keyframe_sq_dist = std::numeric_limits<float>::infinity();
  this->metrics.keyframes.degeneracy_near_keyframe = std::numeric_limits<float>::infinity();
  this->metrics.overlap.clear();
  this->metrics.connectivity = Eigen::MatrixXf::Zero(0,0);

  // CPU Specs
  char CPUBrandString[0x40];
  memset(CPUBrandString, 0, sizeof(CPUBrandString));

  this->cpu_type = "";

  #ifdef HAS_CPUID
  unsigned int CPUInfo[4] = {0,0,0,0};
  __cpuid(0x80000000, CPUInfo[0], CPUInfo[1], CPUInfo[2], CPUInfo[3]);
  unsigned int nExIds = CPUInfo[0];
  for (unsigned int i = 0x80000000; i <= nExIds; ++i) {
    __cpuid(i, CPUInfo[0], CPUInfo[1], CPUInfo[2], CPUInfo[3]);
    if (i == 0x80000002)
      memcpy(CPUBrandString, CPUInfo, sizeof(CPUInfo));
    else if (i == 0x80000003)
      memcpy(CPUBrandString + 16, CPUInfo, sizeof(CPUInfo));
    else if (i == 0x80000004)
      memcpy(CPUBrandString + 32, CPUInfo, sizeof(CPUInfo));
  }
  this->cpu_type = CPUBrandString;
  boost::trim(this->cpu_type);
  #endif

  FILE* file;
  struct tms timeSample;
  char line[128];

  this->lastCPU = times(&timeSample);
  this->lastSysCPU = timeSample.tms_stime;
  this->lastUserCPU = timeSample.tms_utime;

  file = fopen("/proc/cpuinfo", "r");
  this->numProcessors = 0;
  while(fgets(line, 128, file) != nullptr) {
      if (strncmp(line, "processor", 9) == 0) this->numProcessors++;
  }
  fclose(file);

}

vectr_slam::OdomNode::~OdomNode() {}

void vectr_slam::OdomNode::getParams() {

  // Version
  vectr_slam::declare_param(this, "version", this->version_, "0.0.0");

  // Verbosity
  vectr_slam::declare_param(this, "verbose", this->verbose_, true);

  // Number of threads to run with
  vectr_slam::declare_param(this, "num_threads", this->num_threads_, omp_get_max_threads());

  // Frames
  vectr_slam::declare_param(this, "frames/map", this->map_frame, "map");
  vectr_slam::declare_param(this, "frames/odom", this->odom_frame, "odom");
  vectr_slam::declare_param(this, "frames/baselink", this->baselink_frame, "base_link");
  vectr_slam::declare_param(this, "frames/lidar", this->lidar_frame, "lidar");
  vectr_slam::declare_param(this, "frames/imu", this->imu_frame, "imu");

  // Deskew FLag
  vectr_slam::declare_param(this, "pointcloud/deskew", this->deskew_, true);

  // Gravity
  vectr_slam::declare_param(this, "gravity", this->gravity_, 9.80665);
  this->state.grav = Eigen::Vector3f(0.f, 0.f, this->gravity_);

  // Keyframe Threshold
  vectr_slam::declare_param(this, "odom/keyframe/threshD", this->keyframe_thresh_dist_, 0.1);
  vectr_slam::declare_param(this, "odom/keyframe/threshR", this->keyframe_thresh_rot_, 1.0);

  // Submap
  vectr_slam::declare_param(this, "odom/submap/maxKeyframes", this->submap_max_keyframes_, 100);
  vectr_slam::declare_param(this, "odom/submap/overlapThresh", this->submap_overlap_thresh_, 0.5);

  // Crop Box Filter
  vectr_slam::declare_param(this, "odom/preprocessing/crop", this->crop_size_, 1.0);

  // Voxel Grid Filter
  vectr_slam::declare_param(this, "pointcloud/voxelize", this->voxelize_, true);
  vectr_slam::declare_param(this, "odom/preprocessing/voxelize", this->vf_res_, 0.1);

  // Adaptive Parameters
  vectr_slam::declare_param(this, "adaptive", this->adaptive_params_, true);

  // Metrics Distance Threshold
  vectr_slam::declare_param(this, "odom/metrics/threshD", this->metrics_thresh_dist_, 200.0);

  // Degeneracy Parameters
  vectr_slam::declare_param(this, "odom/degeneracy/threshold", this->degen_thresh_, 0.01);
  vectr_slam::declare_param(this, "odom/degeneracy/cov_scale", this->degen_cov_scale_, 1.0);

  // Extrinsics
  std::vector<double> t_default{0., 0., 0.};
  std::vector<double> R_default{1., 0., 0., 0., 1., 0., 0., 0., 1.};

  // center of gravity to imu
  std::vector<double> baselink2imu_t, baselink2imu_R;
  vectr_slam::declare_param(this, "extrinsics/baselink2imu/t", baselink2imu_t, t_default);
  vectr_slam::declare_param(this, "extrinsics/baselink2imu/R", baselink2imu_R, R_default);
  this->extrinsics.baselink2imu.t =
    Eigen::Vector3f(baselink2imu_t[0], baselink2imu_t[1], baselink2imu_t[2]);
  this->extrinsics.baselink2imu.R =
    Eigen::Map<const Eigen::Matrix<float, -1, -1, Eigen::RowMajor>>(
      std::vector<float>(baselink2imu_R.begin(), 
      baselink2imu_R.end()).data(), 
      3, 3
    );

  // center of gravity to lidar
  std::vector<double> baselink2lidar_t, baselink2lidar_R;
  vectr_slam::declare_param(this, "extrinsics/baselink2lidar/t", baselink2lidar_t, t_default);
  vectr_slam::declare_param(this, "extrinsics/baselink2lidar/R", baselink2lidar_R, R_default);

  this->extrinsics.baselink2lidar.t =
    Eigen::Vector3f(baselink2lidar_t[0], baselink2lidar_t[1], baselink2lidar_t[2]);
  this->extrinsics.baselink2lidar.R =
    Eigen::Map<const Eigen::Matrix<float, -1, -1, Eigen::RowMajor>>(
      std::vector<float>(baselink2lidar_R.begin(), 
      baselink2lidar_R.end()).data(), 
      3, 3
    );

  this->extrinsics.baselink2lidar_T = Eigen::Matrix4f::Identity();
  this->extrinsics.baselink2lidar_T.block(0, 3, 3, 1) = this->extrinsics.baselink2lidar.t;
  this->extrinsics.baselink2lidar_T.block(0, 0, 3, 3) = this->extrinsics.baselink2lidar.R;

  // baselink2lidar_T actually translates to IMU frame, so that we don't have to translate IMU measurements
  Eigen::Matrix4f baselink2imu_t_T = Eigen::Matrix4f::Identity();
  baselink2imu_t_T.block(0, 3, 3, 1) = this->extrinsics.baselink2imu.t;
  this->extrinsics.baselink2lidar_T = baselink2imu_t_T.inverse() * this->extrinsics.baselink2lidar_T;

  // IMU
  vectr_slam::declare_param(this, "odom/imu/calibration/accel", this->calibrate_accel_, true);
  vectr_slam::declare_param(this, "odom/imu/calibration/gyro", this->calibrate_gyro_, true);
  vectr_slam::declare_param(this, "odom/imu/calibration/time", this->imu_calib_time_, 3.0);
  vectr_slam::declare_param(this, "odom/imu/bufferSize", this->imu_buffer_size_, 2000);

  std::vector<double> accel_default{0., 0., 0.}; 
  std::vector<double> prior_accel_bias;
  std::vector<double> gyro_default{0., 0., 0.}; 
  std::vector<double> prior_gyro_bias;

  vectr_slam::declare_param(this, "odom/imu/gravityAlign", this->gravity_align_, true);
  vectr_slam::declare_param(this, "imu/calibration", this->imu_calibrate_, true);
  vectr_slam::declare_param(this, "imu/estimate_grav_online", this->estimate_grav_online_, true);
  vectr_slam::declare_param(this, "imu/intrinsics/accel/bias", prior_accel_bias, accel_default);
  vectr_slam::declare_param(this, "imu/intrinsics/gyro/bias", prior_gyro_bias, gyro_default);

  // scale-misalignment matrix
  std::vector<double> imu_sm_default{1., 0., 0., 0., 1., 0., 0., 0., 1.};
  std::vector<double> imu_sm;

  vectr_slam::declare_param(this, "imu/intrinsics/accel/sm", imu_sm, imu_sm_default);

  if (!this->imu_calibrate_) {
    this->state.b.accel[0] = prior_accel_bias[0];
    this->state.b.accel[1] = prior_accel_bias[1];
    this->state.b.accel[2] = prior_accel_bias[2];
    this->state.b.gyro[0] = prior_gyro_bias[0];
    this->state.b.gyro[1] = prior_gyro_bias[1];
    this->state.b.gyro[2] = prior_gyro_bias[2];
    this->state.s.accel = Eigen::Map<const Eigen::Matrix<float, -1, -1, Eigen::RowMajor>>(
      std::vector<float>(imu_sm.begin(), imu_sm.end()).data(), 3, 3
    );
  } else {
    this->state.b.accel = Eigen::Vector3f(0., 0., 0.);
    this->state.b.gyro = Eigen::Vector3f(0., 0., 0.);
    this->state.s.accel = Eigen::Matrix3f::Identity();
  }

  // Initial Position
  vectr_slam::declare_param(this, "odom/initialPose/use", this->initial_pose_use_, false);

  double px, py, pz, qx, qy, qz, qw;
  vectr_slam::declare_param(this, "odom/initialPose/position/x", px, 0.0);
  vectr_slam::declare_param(this, "odom/initialPose/position/y", py, 0.0);
  vectr_slam::declare_param(this, "odom/initialPose/position/z", pz, 0.0);
  vectr_slam::declare_param(this, "odom/initialPose/orientation/w", qw, 1.0);
  vectr_slam::declare_param(this, "odom/initialPose/orientation/x", qx, 0.0);
  vectr_slam::declare_param(this, "odom/initialPose/orientation/y", qy, 0.0);
  vectr_slam::declare_param(this, "odom/initialPose/orientation/z", qz, 0.0);
  this->initial_position_ = Eigen::Vector3f(px, py, pz);
  this->initial_orientation_ = Eigen::Quaternionf(qw, qx, qy, qz);

  // GICP
  vectr_slam::declare_param(this, "odom/gicp/minNumPoints", this->gicp_min_num_points_, 100);
  vectr_slam::declare_param(this, "odom/gicp/kCorrespondences", this->gicp_k_correspondences_, 20);
  vectr_slam::declare_param(this, "odom/gicp/maxCorrespondenceDistance", this->gicp_max_corr_dist_,
      std::sqrt(std::numeric_limits<double>::max()));
  vectr_slam::declare_param(this, "odom/gicp/maxIterations", this->gicp_max_iter_, 64);
  vectr_slam::declare_param(this, "odom/gicp/transformationEpsilon", this->gicp_transformation_ep_, 0.0005);
  vectr_slam::declare_param(this, "odom/gicp/rotationEpsilon", this->gicp_rotation_ep_, 0.0005);
  vectr_slam::declare_param(this, "odom/gicp/initLambdaFactor", this->gicp_init_lambda_factor_, 1e-9);

  // Geometric Observer
  vectr_slam::declare_param(this, "odom/geo/Kp", this->geo_Kp_, 1.0);
  vectr_slam::declare_param(this, "odom/geo/Kv", this->geo_Kv_, 1.0);
  vectr_slam::declare_param(this, "odom/geo/Kq", this->geo_Kq_, 1.0);
  vectr_slam::declare_param(this, "odom/geo/Kab", this->geo_Kab_, 1.0);
  vectr_slam::declare_param(this, "odom/geo/Kgb", this->geo_Kgb_, 1.0);
  vectr_slam::declare_param(this, "odom/geo/abias_max", this->geo_abias_max_, 1.0);
  vectr_slam::declare_param(this, "odom/geo/gbias_max", this->geo_gbias_max_, 1.0);

  // IMU Intrinsic & Gravity Estimation
  vectr_slam::declare_param(this, "odom/imu_est/lag", this->imu_est_lag_, 10.0);
  vectr_slam::declare_param(this, "odom/imu_est/marginalize_interval", this->imu_est_marginalize_interval_, 1.0);
  vectr_slam::declare_param(this, "odom/imu_est/estimate_interval", this->imu_est_estimate_interval_, 10);
  vectr_slam::declare_param(this, "odom/imu_est/scale_prior_sigma", this->imu_est_scale_prior_sigma_, 0.1);
  vectr_slam::declare_param(this, "odom/imu_est/bias_prior_sigma", this->imu_est_bias_prior_sigma_, 1.0);
  vectr_slam::declare_param(this, "odom/imu_est/gravity_prior_sigma", this->imu_est_gravity_prior_sigma_, 1.0);
  vectr_slam::declare_param(this, "odom/imu_est/scale_walk_sigma", this->imu_est_scale_walk_sigma_, 0.001);
  vectr_slam::declare_param(this, "odom/imu_est/bias_walk_sigma", this->imu_est_bias_walk_sigma_, 0.01);
  vectr_slam::declare_param(this, "odom/imu_est/gravity_walk_sigma", this->imu_est_gravity_walk_sigma_, 0.01);
  vectr_slam::declare_param(this, "odom/imu_est/accel_sigma", this->imu_est_accel_sigma_, 0.1);

}

void vectr_slam::OdomNode::start() {

  if (this->verbose_) {
    printf("\033[2J\033[1;1H");
      std::cout << std::endl
                << "+-------------------------------------------------------------------+" << std::endl;
      std::cout << "|         Direct LiDAR-Inertial Odometry and Mapping v" << this->version_  << "         |"
                << std::endl;
      std::cout << "+-------------------------------------------------------------------+" << std::endl;
  }
}

void vectr_slam::OdomNode::publishPose() {

  if (!this->vectr_slam_initialized) { return; }

  // nav_msgs::msg::Odometry
  nav_msgs::msg::Odometry odom_ros;
  odom_ros.header.stamp = this->imu_stamp;
  odom_ros.header.frame_id = this->odom_frame;
  odom_ros.child_frame_id = this->baselink_frame;

  odom_ros.pose.pose.position.x = this->state_baselink.p[0];
  odom_ros.pose.pose.position.y = this->state_baselink.p[1];
  odom_ros.pose.pose.position.z = this->state_baselink.p[2];

  odom_ros.pose.pose.orientation.w = this->state_baselink.q.w();
  odom_ros.pose.pose.orientation.x = this->state_baselink.q.x();
  odom_ros.pose.pose.orientation.y = this->state_baselink.q.y();
  odom_ros.pose.pose.orientation.z = this->state_baselink.q.z();
  // Mistake here - odometry message velocity needs to be specified in the child frame

//  odom_ros.twist.twist.linear.x = this->state_baselink.v.lin.w[0];
//  odom_ros.twist.twist.linear.y = this->state_baselink.v.lin.w[1];
//  odom_ros.twist.twist.linear.z = this->state_baselink.v.lin.w[2];
  odom_ros.twist.twist.linear.x = this->state_baselink.v.lin.b[0];
  odom_ros.twist.twist.linear.y = this->state_baselink.v.lin.b[1];
  odom_ros.twist.twist.linear.z = this->state_baselink.v.lin.b[2];

  odom_ros.twist.twist.angular.x = this->state_baselink.v.ang.b[0];
  odom_ros.twist.twist.angular.y = this->state_baselink.v.ang.b[1];
  odom_ros.twist.twist.angular.z = this->state_baselink.v.ang.b[2];

  this->odom_pub->publish(odom_ros);

  // geometry_msgs::msg::PoseStamped
  geometry_msgs::msg::PoseStamped pose_ros;
  pose_ros.header.stamp = this->imu_stamp;
  pose_ros.header.frame_id = this->odom_frame;

  pose_ros.pose.position.x = this->state_baselink.p[0];
  pose_ros.pose.position.y = this->state_baselink.p[1];
  pose_ros.pose.position.z = this->state_baselink.p[2];

  pose_ros.pose.orientation.w = this->state_baselink.q.w();
  pose_ros.pose.orientation.x = this->state_baselink.q.x();
  pose_ros.pose.orientation.y = this->state_baselink.q.y();
  pose_ros.pose.orientation.z = this->state_baselink.q.z();

  this->pose_pub->publish(pose_ros);

}

void vectr_slam::OdomNode::publishToROS(
    pcl::PointCloud<PointType>::ConstPtr deskewed_cloud, Eigen::Matrix4f T_cloud,
    pcl::PointCloud<PointType>::ConstPtr filtered_cloud, Pose pose,
    std::vector<std::pair<std::pair<Eigen::Vector3f, Eigen::Quaternionf>,
    pcl::PointCloud<PointType>::ConstPtr>> current_keyframes
) {

  this->publishCloud(deskewed_cloud, T_cloud);
  this->publishPath();
  this->publishKeyframes(current_keyframes);
  this->publishTransforms();

}

void vectr_slam::OdomNode::publishPath() {

  // Check if current pose is different enough from the previous pose
  if (this->path_ros.poses.size() != 0) {
    auto previous_pose = this->path_ros.poses.back().pose.position;
    Eigen::Vector3f last_pose(previous_pose.x, previous_pose.y, previous_pose.z);
    if ((last_pose - this->state_baselink.p).norm() < 0.25) {
      return;
    }
  }

  // Keep the most recent N poses in the path
  // This filter uses a hard-coded visualization threshold. If needed, make a param
  if (this->path_ros.poses.size() >= 10000) {
    this->path_ros.poses.erase(this->path_ros.poses.begin());
  }

  // nav_msgs::msg::Path
  this->path_ros.header.stamp = this->imu_stamp;
  this->path_ros.header.frame_id = this->odom_frame;

  geometry_msgs::msg::PoseStamped p;
  p.header.stamp = this->imu_stamp;
  p.header.frame_id = this->odom_frame;
  p.pose.position.x = this->state_baselink.p[0];
  p.pose.position.y = this->state_baselink.p[1];
  p.pose.position.z = this->state_baselink.p[2];
  p.pose.orientation.w = this->state_baselink.q.w();
  p.pose.orientation.x = this->state_baselink.q.x();
  p.pose.orientation.y = this->state_baselink.q.y();
  p.pose.orientation.z = this->state_baselink.q.z();

  this->path_ros.poses.push_back(p);
  this->path_pub->publish(this->path_ros);

}

void vectr_slam::OdomNode::publishTransforms() {

  geometry_msgs::msg::TransformStamped transformStamped;

  // transform: odom to baselink
  transformStamped.header.stamp = this->imu_stamp;
  transformStamped.header.frame_id = this->odom_frame;
  transformStamped.child_frame_id = this->baselink_frame;

  transformStamped.transform.translation.x = this->state_baselink.p[0];
  transformStamped.transform.translation.y = this->state_baselink.p[1];
  transformStamped.transform.translation.z = this->state_baselink.p[2];

  transformStamped.transform.rotation.w = this->state_baselink.q.w();
  transformStamped.transform.rotation.x = this->state_baselink.q.x();
  transformStamped.transform.rotation.y = this->state_baselink.q.y();
  transformStamped.transform.rotation.z = this->state_baselink.q.z();

  br->sendTransform(transformStamped);
}

void vectr_slam::OdomNode::publishCloud(pcl::PointCloud<PointType>::ConstPtr deskewed_cloud, Eigen::Matrix4f T_cloud) {

  // wait until the robot is moving to publish dense map
  if (this->length_traversed < 0.1) { return; }

  pcl::PointCloud<PointType>::Ptr deskewed_scan_t_ = std::make_shared<pcl::PointCloud<PointType>>();

  pcl::transformPointCloud (*deskewed_cloud, *deskewed_scan_t_, T_cloud);

  // published deskewed cloud
  sensor_msgs::msg::PointCloud2 deskewed_ros;
  pcl::toROSMsg(*deskewed_scan_t_, deskewed_ros);
  deskewed_ros.header.stamp = this->scan_header_stamp;
  deskewed_ros.header.frame_id = this->odom_frame;
  this->deskewed_pub->publish(deskewed_ros);

}

void vectr_slam::OdomNode::publishSubmap() {

  visualization_msgs::msg::MarkerArray mArray;

  visualization_msgs::msg::Marker node;
  node.header.frame_id = this->odom_frame;
  node.header.stamp = this->imu_stamp;
  node.action = visualization_msgs::msg::Marker::ADD;
  node.type = visualization_msgs::msg::Marker::SPHERE_LIST;
  node.ns = "nodes";
  node.id = 0;
  node.pose.orientation.w = 1;
  node.scale.x = 1; node.scale.y = 1; node.scale.z = 1;
  node.color.r = 0; node.color.g = 1; node.color.b = 0;
  node.color.a = 0.75;
  node.lifetime = rclcpp::Duration(0, 0);

  visualization_msgs::msg::Marker edge;
  edge.header.frame_id = this->odom_frame;
  edge.header.stamp = this->imu_stamp;
  edge.action = visualization_msgs::msg::Marker::ADD;
  edge.type = visualization_msgs::msg::Marker::LINE_LIST;
  edge.ns = "edges";
  edge.id = 1;
  edge.pose.orientation.w = 1;
  edge.scale.x = 0.1; edge.scale.y = 0.1; edge.scale.z = 0.1;
  edge.color.r = 1; edge.color.g = 0; edge.color.b = 0;
  edge.color.a = 0.75;
  edge.lifetime = rclcpp::Duration(0, 0);

  for (int e=0; e < this->submap_kf_idx_curr.size(); ++e) {
    geometry_msgs::msg::Point from;
    from.x = this->state.p[0];
    from.y = this->state.p[1];
    from.z = this->state.p[2];
    edge.points.push_back(from);

    geometry_msgs::msg::Point to;
    int to_idx = this->submap_kf_idx_curr[e];
    to.x = this->keyframes[to_idx].first.first[0];
    to.y = this->keyframes[to_idx].first.first[1];
    to.z = this->keyframes[to_idx].first.first[2];
    edge.points.push_back(to);
    node.points.push_back(to);
  }

  mArray.markers.push_back(edge);
  mArray.markers.push_back(node);

  this->submap_pub->publish(mArray);

}

void vectr_slam::OdomNode::publishKeyframes(
    std::vector<std::pair<std::pair<Eigen::Vector3f, Eigen::Quaternionf>,
    pcl::PointCloud<PointType>::ConstPtr>> current_keyframes
) {

  // Publish keyframe pose
  geometry_msgs::msg::PoseArray pa;

  for (int k=0; k < current_keyframes.size(); ++k) {

    geometry_msgs::msg::Pose p;
    p.position.x = current_keyframes[k].first.first[0];
    p.position.y = current_keyframes[k].first.first[1];
    p.position.z = current_keyframes[k].first.first[2];
    p.orientation.w = current_keyframes[k].first.second.w();
    p.orientation.x = current_keyframes[k].first.second.x();
    p.orientation.y = current_keyframes[k].first.second.y();
    p.orientation.z = current_keyframes[k].first.second.z();

    pa.poses.push_back(p);

  }

  pa.header.stamp = this->imu_stamp;
  pa.header.frame_id = this->odom_frame;

  this->kf_pose_pub->publish(pa);

}

void vectr_slam::OdomNode::publishOdom2Map(
    std::pair<std::pair<Eigen::Vector3f, Eigen::Quaternionf>,
    pcl::PointCloud<PointType>::ConstPtr> kf,
    pcl::PointCloud<PointType>::ConstPtr kf_raw,
    Eigen::Matrix3d kf_pos_cov,
    std::vector<int> kf_submap_indices,
    rclcpp::Time timestamp,
    Eigen::MatrixXf conn_mat_full, int dim
) {

  // Publish keyframe data
  vectr_slam::msg::Odom2Map kf_data;
  kf_data.header.stamp = this->imu_stamp;
  kf_data.header.frame_id = this->odom_frame;

  // Connectivity matrix
  std_msgs::msg::Float64MultiArray a;

  // define dimensions of matrix
  std_msgs::msg::MultiArrayDimension h;
  h.label="height";
  h.size=dim;
  a.layout.dim.push_back(h);

  std_msgs::msg::MultiArrayDimension w;
  w.label="width";
  w.size=dim;
  a.layout.dim.push_back(w);

  // flatten matrix (this defaults to COLUMN MAJOR)
  Eigen::MatrixXf conn_mat = conn_mat_full.block(0, 0, dim, dim);
  a.data.clear();
  a.data.insert(a.data.end(), conn_mat.data(), conn_mat.data() + conn_mat.size());

  kf_data.connectivity = a;

  // Keyframe pose
  geometry_msgs::msg::Pose p;
  p.position.x = kf.first.first[0];
  p.position.y = kf.first.first[1];
  p.position.z = kf.first.first[2];
  p.orientation.w = kf.first.second.w();
  p.orientation.x = kf.first.second.x();
  p.orientation.y = kf.first.second.y();
  p.orientation.z = kf.first.second.z();

  kf_data.header.stamp = timestamp;
  kf_data.header.frame_id = this->odom_frame;
  kf_data.pose.pose = p;

  // Keyframe covariance
  std::copy_n(kf_pos_cov.data(), kf_pos_cov.size(), kf_data.kf_pos_cov.begin());

  // Keyframe submap indices
  kf_data.submap_indices.clear();
  kf_data.submap_indices.insert(kf_data.submap_indices.end(), kf_submap_indices.begin(), kf_submap_indices.end());

  // Keyframe cloud
  // need to publish untransformed scan for the map node
  Eigen::Matrix4f T = Eigen::Matrix4f::Identity();
  T.block(0, 3, 3, 1) = kf.first.first;
  T.block(0, 0, 3, 3) = kf.first.second.toRotationMatrix();

  pcl::PointCloud<PointType>::Ptr kf_untransformed_ = std::make_shared<pcl::PointCloud<PointType>>();
  pcl::transformPointCloud (*kf_raw, *kf_untransformed_, T.inverse());

  sensor_msgs::msg::PointCloud2 keyframe_cloud_ros;
  pcl::toROSMsg(*kf_untransformed_, keyframe_cloud_ros);
  keyframe_cloud_ros.header.stamp = timestamp;
  keyframe_cloud_ros.header.frame_id = this->odom_frame;

  kf_data.cloud = keyframe_cloud_ros;

  if (this->estimate_grav_online_) {
    std::unique_lock<decltype(this->imu_est_state.mutex)> lock(this->imu_est_state.mutex);

    Eigen::Vector3d grav_dir = this->imu_est_state.grav_dir.unitVector();
    kf_data.grav.x = grav_dir[0];
    kf_data.grav.y = grav_dir[1];
    kf_data.grav.z = grav_dir[2];

    const gtsam::Matrix2& grav_cov = this->imu_est_state.grav_cov;
    std::copy_n(grav_cov.data(), grav_cov.size(), kf_data.grav_cov.begin());
  }

  // Publish
  this->odom2map_pub->publish(kf_data);

}

void vectr_slam::OdomNode::getScanFromROS(const sensor_msgs::msg::PointCloud2::SharedPtr& pc) {

  pcl::PointCloud<PointType>::Ptr original_scan_ = std::make_shared<pcl::PointCloud<PointType>>();
  pcl::fromROSMsg(*pc, *original_scan_);

  // Remove NaNs
  std::vector<int> idx;
  original_scan_->is_dense = false;
  pcl::removeNaNFromPointCloud(*original_scan_, *original_scan_, idx);

  // Crop Box Filter
  this->crop.setInputCloud(original_scan_);
  this->crop.filter(*original_scan_);

  // automatically detect sensor type
  this->sensor = vectr_slam::SensorType::UNKNOWN;
  for (auto &field : pc->fields) {
    if (field.name == "t") {
      this->sensor = vectr_slam::SensorType::OUSTER;
      break;
    } else if (field.name == "time") {
      this->sensor = vectr_slam::SensorType::VELODYNE;
      break;
    } else if (field.name == "timestamp") {
      this->sensor = vectr_slam::SensorType::HESAI;
      break;
    }
  }

  if (this->sensor == vectr_slam::SensorType::UNKNOWN) {
    RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 30000,
        "No time stamp PointField in Cloud! SLAM is degraded!");
    this->deskew_ = false;
  }

  this->scan_header_stamp = pc->header.stamp;
  this->original_scan = original_scan_;

}

int vectr_slam::OdomNode::getNearestKeyframe() {

    this->keyframes_mutex.lock();
    auto kf = this->keyframes;
    this->keyframes_mutex.unlock();

    auto num_keyframes = kf.size();
    int nearest;
    double nearest_d = std::numeric_limits<float>::infinity();
    for (int k=0; k < num_keyframes; k++) {

      // calculate distance between current pose and pose in keyframes
      float d = sqrt( pow(this->state.p[0] - kf[k].first.first[0], 2) +
                      pow(this->state.p[1] - kf[k].first.first[1], 2) +
                      pow(this->state.p[2] - kf[k].first.first[2], 2) );

      // get index
      if (d < nearest_d) {
        nearest = k;
        nearest_d = d;
      }
    }

  return nearest;

}

double vectr_slam::OdomNode::getFitnessScore() {
  return this->gicp.getFinalError() / this->gicp.num_correspondences;
}

void vectr_slam::OdomNode::preprocessPoints() {

  // Deskew the original vectr_slam-type scan
  if (this->deskew_) {

    this->deskewPointcloud();

    if (!this->first_valid_scan) {
      return;
    }

  } else {

    this->scan_stamp = rclcpp::Time(this->scan_header_stamp).seconds();

    // don't process scans until IMU data is present
    if (!this->first_valid_scan) {

      if (this->imu_buffer.empty() || this->scan_stamp <= this->imu_buffer.back().first.stamp) {
        return;
      }

      this->first_valid_scan = true;
      this->T_prior = this->T; // assume no motion for the first scan

    } else {

      // IMU prior for second scan onwards
      TransformList frames = this->integrateImu(this->prev_scan_stamp, this->lidarPose.q, this->lidarPose.p,
                                                this->geo.prev_vel.cast<float>(), {this->scan_stamp}).first;

      if (frames.size() > 0) {
        this->T_prior = frames.back();
      } else {
        RCLCPP_FATAL(this->get_logger(), "Bad time sync between LiDAR and IMU!");
        this->T_prior = this->T;
      }

    }

    pcl::PointCloud<PointType>::Ptr deskewed_scan_ = std::make_shared<pcl::PointCloud<PointType>>();
    pcl::transformPointCloud (*this->original_scan, *deskewed_scan_,
                              this->T_prior * this->extrinsics.baselink2lidar_T);
    this->deskewed_scan = deskewed_scan_;
    this->deskew_status = false;
  }

  // Pass Through Filter for very large but non NaN/Inf points
  pcl::PointCloud<PointType>::Ptr current_scan_ = std::make_shared<pcl::PointCloud<PointType>>(*this->deskewed_scan);
  this->pass.setInputCloud(current_scan_);
  this->pass.filter(*current_scan_);

  // Voxel Grid Filter
  if (this->voxelize_) {
    this->voxel.setInputCloud(current_scan_);
    this->voxel.filter(*current_scan_);
  }
  this->current_scan = current_scan_;
}

void vectr_slam::OdomNode::deskewPointcloud() {

  // Step 1: Construct inter-scan coordinate frames
  // Step 2: Associate each point to a coordinate frame
  // Step 3: Deskew the point

  // pcl::PointCloud<PointType>::Ptr deskewed_scan_ = std::make_shared<pcl::PointCloud<PointType>>();
  // deskewed_scan_->points.resize(this->original_scan->points.size());
  pcl::PointCloud<PointType>::Ptr deskewed_scan_ = std::make_shared<pcl::PointCloud<PointType>>(1, this->original_scan->points.size());

  // individual point timestamps should be relative to this time
  double sweep_ref_time = rclcpp::Time(this->scan_header_stamp).seconds();

  // sort points by timestamp and build list of timestamps
  std::function<bool(const PointType&, const PointType&)> point_time_cmp;
  std::function<bool(boost::range::index_value<PointType&, long>,
                     boost::range::index_value<PointType&, long>)> point_time_neq;
  std::function<double(boost::range::index_value<PointType&, long>)> extract_point_time;

  if (this->sensor == vectr_slam::SensorType::OUSTER) {

    point_time_cmp = [](const PointType& p1, const PointType& p2)
      { return p1.t < p2.t; };
    point_time_neq = [](boost::range::index_value<PointType&, long> p1,
                        boost::range::index_value<PointType&, long> p2)
      { return p1.value().t != p2.value().t; };
    extract_point_time = [&sweep_ref_time](boost::range::index_value<PointType&, long> pt)
      { return sweep_ref_time + pt.value().t * 1e-9f; };

  } else if (this->sensor == vectr_slam::SensorType::VELODYNE) {

    point_time_cmp = [](const PointType& p1, const PointType& p2)
      { return p1.time < p2.time; };
    point_time_neq = [](boost::range::index_value<PointType&, long> p1,
                        boost::range::index_value<PointType&, long> p2)
      { return p1.value().time != p2.value().time; };
    extract_point_time = [&sweep_ref_time](boost::range::index_value<PointType&, long> pt)
      { return sweep_ref_time + pt.value().time; };

  } else if (this->sensor == vectr_slam::SensorType::HESAI) {

    point_time_cmp = [](const PointType& p1, const PointType& p2)
      { return p1.timestamp < p2.timestamp; };
    point_time_neq = [](boost::range::index_value<PointType&, long> p1,
                        boost::range::index_value<PointType&, long> p2)
      { return p1.value().timestamp != p2.value().timestamp; };
    extract_point_time = [&sweep_ref_time](boost::range::index_value<PointType&, long> pt)
      { return pt.value().timestamp; };

  }

  // copy points into deskewed_scan_ in order of timestamp
  std::partial_sort_copy(this->original_scan->points.begin(), this->original_scan->points.end(),
                         deskewed_scan_->points.begin(), deskewed_scan_->points.end(), point_time_cmp);

  // filter unique timestamps
  auto points_unique_timestamps = deskewed_scan_->points
                                  | boost::adaptors::indexed()
                                  | boost::adaptors::adjacent_filtered(point_time_neq);

  // extract timestamps from points and put them in their own list
  std::vector<double> timestamps;
  std::vector<int> unique_time_indices;
  for (auto it = points_unique_timestamps.begin(); it != points_unique_timestamps.end(); it++) {
    timestamps.push_back(extract_point_time(*it));
    unique_time_indices.push_back(it->index());
  }
  unique_time_indices.push_back(deskewed_scan_->points.size());

  int scan_pt_index = timestamps.size()/2;
  this->scan_stamp = timestamps[scan_pt_index];

  // don't process scans until IMU data is present
  if (!this->first_valid_scan) {
    if (this->imu_buffer.empty() || this->scan_stamp <= this->imu_buffer.back().first.stamp) {
      return;
    }

    this->first_valid_scan = true;
    this->T_prior = this->T; // assume no motion for the first scan
    pcl::transformPointCloud (*deskewed_scan_, *deskewed_scan_, this->T_prior * this->extrinsics.baselink2lidar_T);
    this->deskewed_scan = deskewed_scan_;
    this->deskew_status = true;
    return;
  }

  // IMU prior & deskewing for second scan onwards
  TransformList frames = this->integrateImu(this->prev_scan_stamp, this->lidarPose.q, this->lidarPose.p,
                                            this->geo.prev_vel.cast<float>(), timestamps).first;
  this->deskew_size = frames.size(); // if integration successful, equal to timestamps.size()

  // if there are no frames between the start and end of the sweep
  // that probably means that there's a sync issue
  if (frames.size() != timestamps.size()) {
    RCLCPP_FATAL(this->get_logger(),"Bad time sync between LiDAR and IMU!");

    this->T_prior = this->T;
    pcl::transformPointCloud (*deskewed_scan_, *deskewed_scan_, this->T_prior * this->extrinsics.baselink2lidar_T);
    this->deskewed_scan = deskewed_scan_;
    this->deskew_status = false;
    return;
  }

  // update prior to be the estimated pose at the median time of the scan (corresponds to this->scan_stamp)
  this->T_prior = frames[scan_pt_index];

#pragma omp parallel for num_threads(this->num_threads_)
  for (int i = 0; i < timestamps.size(); i++) {

    Eigen::Matrix4f T = frames[i] * this->extrinsics.baselink2lidar_T;

    for (int k = unique_time_indices[i]; k < unique_time_indices[i+1]; k++) {
      // transform point to world frame
      auto &pt = deskewed_scan_->points[k];
      pt.getVector4fMap()[3] = 1.;
      pt.getVector4fMap() = T * pt.getVector4fMap();
    }
  }

  this->deskewed_scan = deskewed_scan_;
  this->deskew_status = true;

}

void vectr_slam::OdomNode::initializeVECTR_SLAM() {

  // Wait for IMU
  if (!this->first_imu_received || !this->imu_calibrated) {
    return;
  }

  // Use initial known pose
  if (this->initial_pose_use_) {
    std::cout << "Setting known initial pose... "; std::cout.flush();

    // set known position
    this->state.p = this->initial_position_;
    this->T.block(0,3,3,1) = this->state.p;
    this->lidarPose.p = this->state.p;
    this->lidarPosePrev.p = this->state.p;

    if (!this->gravity_align_) {
      // set known orientation
      this->state.q = this->initial_orientation_;
      this->T.block(0,0,3,3) = this->state.q.toRotationMatrix();
      this->lidarPose.q = this->state.q;
      this->lidarPosePrev.q = this->state.q;
    }

    std::cout << "done" << std::endl << std::endl;
  }

  // Shift initial IMU position so that baselink is at the origin
  Eigen::Vector3f baselink2imu_W = this->state.q._transformVector(this->extrinsics.baselink2imu.t);
  this->state.p -= baselink2imu_W;
  this->lidarPose.p -= baselink2imu_W;
  this->T.block(0, 3, 3, 1) -= baselink2imu_W;

  // Setup iSAM2
  gtsam::Vector9 scale_prior_mean = (gtsam::Vector9() << 1, 0, 0, /**/ 0, 1, 0, /**/ 0, 0, 1).finished();
  gtsam::noiseModel::Isotropic::shared_ptr scale_prior_noise = gtsam::noiseModel::Isotropic::Sigma(9, this->imu_est_scale_prior_sigma_);
  gtsam::Key scale_prior_key = 0 | 0x00;

  gtsam::Vector3 bias_prior_mean(0, 0, 0);
  gtsam::noiseModel::Isotropic::shared_ptr bias_prior_noise = gtsam::noiseModel::Isotropic::Sigma(3, this->imu_est_bias_prior_sigma_);
  gtsam::Key bias_prior_key = 0 | 0x01;

  gtsam::Unit3Smooth gravity_prior_mean(0, 0, 1);
  gtsam::noiseModel::Isotropic::shared_ptr gravity_prior_noise = gtsam::noiseModel::Isotropic::Sigma(2, this->imu_est_gravity_prior_sigma_);
  gtsam::Key gravity_prior_key = 0 | 0x02;

  this->accel_factor_graph.new_factors.addPrior(scale_prior_key, scale_prior_mean, scale_prior_noise);
  this->accel_factor_graph.new_factors.addPrior(bias_prior_key, bias_prior_mean, bias_prior_noise);
  this->accel_factor_graph.new_factors.addPrior(gravity_prior_key, gravity_prior_mean, gravity_prior_noise);

  this->accel_factor_graph.new_values.insert(scale_prior_key, scale_prior_mean);
  this->accel_factor_graph.new_values.insert(bias_prior_key, bias_prior_mean);
  this->accel_factor_graph.new_values.insert(gravity_prior_key, gravity_prior_mean);

  this->accel_factor_graph.new_timestamps[scale_prior_key] = this->first_scan_stamp;
  this->accel_factor_graph.new_timestamps[bias_prior_key] = this->first_scan_stamp;
  this->accel_factor_graph.new_timestamps[gravity_prior_key] = this->first_scan_stamp;

  this->imu_est_state.last_keyframes_count = 1;
  this->imu_est_state.scans_since_update = 0;
  this->imu_est_state.gtsam_key = 0;
  this->updateImuEstimates();

  this->imu_est_state.prev.lidar_cov2 = Eigen::Matrix3d::Zero();

  this->vectr_slam_initialized = true;
  std::cout << std::endl << " VECTR_SLAM initialized!" << std::endl;

}

void vectr_slam::OdomNode::initializeInputTarget() {

  this->prev_scan_stamp = this->scan_stamp;

  // initialize first keyframe
  this->keyframes.push_back(std::make_pair(std::make_pair(this->lidarPose.p, this->lidarPose.q), this->current_scan));
  this->keyframes_dirty.push_back(std::make_pair(false, false));
  this->keyframes_raw.push_back(this->deskewed_scan);
  this->keyframes_untransformed.push_back(std::make_pair(this->current_scan, this->gicp.getSourceCovariances()));
  this->keyframe_timestamps.push_back(this->scan_header_stamp);
  this->keyframe_normals.push_back(this->gicp.getSourceCovariances());
  this->keyframe_pos_covs.push_back(this->lidar_cov_pos);
  this->keyframe_submap_indices.push_back(this->registered_submap_indices);

  this->voxel_map_mtx.lock();
  this->keyframe_voxel_maps.push_back(nullptr);
  this->voxel_map_mtx.unlock();

  this->keyframe_transformations.push_back(this->T_corr);
  this->keyframe_priors.push_back(this->T_prior);

}

void vectr_slam::OdomNode::setInputSource() {
  this->gicp.setInputSource(this->current_scan);
  this->gicp.calculateSourceCovariances();

  this->current_normals = this->gicp.source_covs_;
}

void vectr_slam::OdomNode::callbackPointCloud(const sensor_msgs::msg::PointCloud2::SharedPtr pc) {

  std::unique_lock<decltype(this->main_loop_running_mutex)> lock(main_loop_running_mutex);
  this->main_loop_running = true;
  lock.unlock();

  double then = this->now().seconds();

  if (this->first_scan_stamp == 0.) {
    this->first_scan_stamp = rclcpp::Time(pc->header.stamp).seconds();
  }

  // VECTR_SLAM Initialization procedures (IMU calib, gravity align)
  if (!this->vectr_slam_initialized) {
    this->initializeVECTR_SLAM();
  }

  // Convert incoming scan into VECTR_SLAM format
  this->getScanFromROS(pc);

  // Preprocess points
  this->preprocessPoints();

  if (!this->first_valid_scan) {
    return;
  }

  if (this->current_scan->points.size() <= this->gicp_min_num_points_) {
    RCLCPP_FATAL(this->get_logger(), "Low number of points (%zu) in the cloud!", this->current_scan->points.size());
    RCLCPP_FATAL_STREAM(this->get_logger(), " First Pt "<< this->current_scan->points[0].x<<" "<<this->current_scan->points[0].y<<" "<<this->current_scan->points[0].z);
    this->get_node_base_interface()->get_context()->shutdown(
        "Degenerate input cloud");
    return;
  }

  // Set new frame as input source
  this->setInputSource();

  // Compute Metrics
  this->computeMetrics();

  // Set Adaptive Parameters
  if (this->adaptive_params_) {
    this->setAdaptiveParams();
  }

  // Set initial frame as first keyframe
  if (this->keyframes.size() == 0) {
    this->initializeInputTarget();
    this->main_loop_running = false;
    this->submap_future =
      std::async( std::launch::async, &vectr_slam::OdomNode::buildKeyframesAndSubmap, this, this->state );
    this->submap_future.wait(); // wait until completion
    return;
  }

  // Get the next pose via IMU + S2M + GEO
  this->getNextPose();

  // Update current keyframe poses and map
  this->updateKeyframes();

  // Build keyframe normals and submap if needed (and if we're not already waiting)
  if (this->new_submap_is_ready) {
    this->main_loop_running = false;
    this->submap_future =
      std::async( std::launch::async, &vectr_slam::OdomNode::buildKeyframesAndSubmap, this, this->state );
  } else {
    lock.lock();
    this->main_loop_running = false;
    lock.unlock();
    this->submap_build_cv.notify_one();
  }

  this->updateBaselinkState();

  // Update trajectory
  this->trajectory.push_back( std::make_pair(this->state_baselink.p, this->state_baselink.q) );

  // Update time stamps
  this->lidar_rates.push_back( 1. / (this->scan_stamp - this->prev_scan_stamp) );
  this->prev_scan_stamp = this->scan_stamp;
  this->elapsed_time = this->scan_stamp - this->first_scan_stamp;

  // Publish stuff to ROS
  // this->publish_thread = std::thread( &vectr_slam::OdomNode::publishToROS, this,
  //                                     this->deskewed_scan, this->T_corr, this->current_scan,
  //                                     this->lidarPose, this->keyframes);
  // this->publish_thread.detach();
  this->publishToROS(this->deskewed_scan, this->T_corr, this->current_scan, this->lidarPose, this->keyframes);

  // Update some statistics
  this->comp_times.push_back(this->now().seconds() - then);

  // Debug statements and publish custom VECTR_SLAM message
  this->debug_thread = std::thread( &vectr_slam::OdomNode::debug, this );
  this->debug_thread.detach();

  if (!this->geo.first_opt_done) { this->geo.first_opt_done = true; }

}

void vectr_slam::OdomNode::callbackImu(const sensor_msgs::msg::Imu::SharedPtr imu_raw) {

  this->first_imu_received = true;

  this->imu_header_seq += 1;
  // std::cout << "imu header seq: " << this->imu_header_seq << std::endl;

  sensor_msgs::msg::Imu::SharedPtr imu = this->transformImu( imu_raw );
  this->imu_stamp = imu->header.stamp;
  double imu_stamp_secs = rclcpp::Time(imu->header.stamp).seconds();

  Eigen::Vector3f lin_accel;
  Eigen::Vector3f ang_vel;

  // Get IMU samples
  ang_vel[0] = imu->angular_velocity.x;
  ang_vel[1] = imu->angular_velocity.y;
  ang_vel[2] = imu->angular_velocity.z;

  lin_accel[0] = imu->linear_acceleration.x;
  lin_accel[1] = imu->linear_acceleration.y;
  lin_accel[2] = imu->linear_acceleration.z;

  if (this->first_imu_stamp == 0.) {
    this->first_imu_stamp = imu_stamp_secs;
  }

  // IMU calibration procedure - do for three seconds
  if (!this->imu_calibrated) {

    static int num_samples = 0;
    static Eigen::Vector3f gyro_avg (0., 0., 0.);
    static Eigen::Vector3f accel_avg (0., 0., 0.);
    static bool print = true;

    if ((imu_stamp_secs - this->first_imu_stamp) < this->imu_calib_time_) {

      num_samples++;

      gyro_avg[0] += ang_vel[0];
      gyro_avg[1] += ang_vel[1];
      gyro_avg[2] += ang_vel[2];

      accel_avg[0] += lin_accel[0];
      accel_avg[1] += lin_accel[1];
      accel_avg[2] += lin_accel[2];

      if(print) {
        std::cout << std::endl << " Calibrating IMU for " << this->imu_calib_time_ << " seconds... ";
        std::cout.flush();
        print = false;
      }

    } else {

      std::cout << "done" << std::endl << std::endl;

      gyro_avg /= num_samples;
      accel_avg /= num_samples;

      Eigen::Vector3f grav_vec (0., 0., this->gravity_);

      if (this->gravity_align_) {

        // Estimate gravity vector - Only approximate if biases have not been pre-calibrated
        grav_vec = (accel_avg - this->state.b.accel).normalized() * abs(this->gravity_);
        Eigen::Quaternionf grav_q =
          Eigen::Quaternionf::FromTwoVectors(grav_vec, Eigen::Vector3f(0., 0., this->gravity_));

        // set gravity aligned orientation
        this->state.q = grav_q;
        this->T.block(0,0,3,3) = this->state.q.toRotationMatrix();
        this->lidarPose.q = this->state.q;

        // rpy
        auto euler = grav_q.toRotationMatrix().eulerAngles(2, 1, 0);
        double yaw = euler[0] * (180.0/M_PI);
        double pitch = euler[1] * (180.0/M_PI);
        double roll = euler[2] * (180.0/M_PI);

        // use alternate representation if the yaw is smaller
        if (abs(remainder(yaw + 180.0, 360.0)) < abs(yaw)) {
          yaw   = remainder(yaw + 180.0,   360.0);
          pitch = remainder(180.0 - pitch, 360.0);
          roll  = remainder(roll + 180.0,  360.0);
        }
        std::cout << " Estimated initial attitude:" << std::endl;
        std::cout << "   Roll  [deg]: " << to_string_with_precision(roll, 4) << std::endl;
        std::cout << "   Pitch [deg]: " << to_string_with_precision(pitch, 4) << std::endl;
        std::cout << "   Yaw   [deg]: " << to_string_with_precision(yaw, 4) << std::endl;
        std::cout << std::endl;
      }

      if (this->calibrate_accel_) {

        // subtract gravity from avg accel to get bias
        this->state.b.accel = accel_avg - grav_vec;

        std::cout << " Accel biases [xyz]: " << to_string_with_precision(this->state.b.accel[0], 8) << ", "
                                             << to_string_with_precision(this->state.b.accel[1], 8) << ", "
                                             << to_string_with_precision(this->state.b.accel[2], 8) << std::endl;
      }

      if (this->calibrate_gyro_) {

        this->state.b.gyro = gyro_avg;

        std::cout << " Gyro biases  [xyz]: " << to_string_with_precision(this->state.b.gyro[0], 8) << ", "
                                             << to_string_with_precision(this->state.b.gyro[1], 8) << ", "
                                             << to_string_with_precision(this->state.b.gyro[2], 8) << std::endl;
      }

      this->imu_calibrated = true;
      this->prev_imu_stamp = imu_stamp_secs;

    }

  } else {

    double dt = imu_stamp_secs - this->prev_imu_stamp;
    this->imu_rates.push_back( 1./dt );
    if (dt == 0) { return; }

    // Apply the calibrated bias to the new IMU measurements
    // this->imu_meas.id = imu->header.seq;
    this->imu_meas.id = this->imu_header_seq;
    this->imu_meas.stamp = imu_stamp_secs;
    this->imu_meas.dt = dt;
    this->prev_imu_stamp = this->imu_meas.stamp;

    Eigen::Vector3f ang_vel_corrected = ang_vel - this->state.b.gyro;

    this->imu_meas.lin_accel = lin_accel;
    this->imu_meas.ang_vel = ang_vel_corrected;

    // Geometric Observer: Propagate State
    this->propagateState();

  }

}

void vectr_slam::OdomNode::callbackMap2Odom(const vectr_slam::msg::Map2Odom& data) {

  std::unique_lock<decltype(this->keyframes_mutex)> lock(this->keyframes_mutex);

#pragma omp parallel for num_threads(this->num_threads_)
  for (int k=0; k < data.keyframes.poses.size(); ++k) {

    // grab new keyframe poses
    Eigen::Vector3f new_p = Eigen::Vector3f::Zero();
    new_p[0] = data.keyframes.poses[k].position.x;
    new_p[1] = data.keyframes.poses[k].position.y;
    new_p[2] = data.keyframes.poses[k].position.z;

    Eigen::Quaternionf new_q = Eigen::Quaternionf::Identity();
    new_q.w() = data.keyframes.poses[k].orientation.w;
    new_q.x() = data.keyframes.poses[k].orientation.x;
    new_q.y() = data.keyframes.poses[k].orientation.y;
    new_q.z() = data.keyframes.poses[k].orientation.z;

    Eigen::Matrix4f T = Eigen::Matrix4f::Identity();
    T.block(0, 3, 3, 1) = new_p;
    T.block(0, 0, 3, 3) = new_q.toRotationMatrix();
    T = T * this->keyframe_priors[k].inverse();

    // update keyframe poses
    this->keyframes[k].first.first = new_p;
    this->keyframes[k].first.second = new_q;
    this->keyframe_transformations[k] = T;
    this->keyframes_dirty[k] = std::make_pair(true, true);

  }

  // update map origin
  this->map_origin = this->keyframes[0].first.first;
  this->num_loop_closures += 1;

  // transform all keyframes, but allow buildSubmap() to transform the ones it needs on demand
  this->kf_update_thread = std::thread( &vectr_slam::OdomNode::updateDirtyKeyframes, this );
  this->kf_update_thread.detach();

}

void vectr_slam::OdomNode::updateDirtyKeyframes() {

  for (int k=0; k < this->num_processed_keyframes; k++) {

    std::unique_lock<decltype(this->keyframes_mutex)> lock(this->keyframes_mutex);

    if (this->keyframes_dirty[k].first) {

      Eigen::Matrix4f T = this->keyframe_transformations[k];
      Eigen::Matrix4d Td = T.cast<double>();

      // transform keyframe point clouds according to pose graph correction
      pcl::PointCloud<PointType>::Ptr updated_keyframe_cloud = std::make_shared<pcl::PointCloud<PointType>>();
      pcl::transformPointCloud (*this->keyframes_untransformed[k].first, *updated_keyframe_cloud, T);
      this->keyframes[k].second = updated_keyframe_cloud;

      // transform keyframe normals according to pose graph correction
      std::shared_ptr<nano_gicp::CovarianceList> updated_keyframe_normals = std::make_shared<nano_gicp::CovarianceList>(this->keyframes_untransformed[k].second->size());

      std::transform(this->keyframes_untransformed[k].second->begin(),
                     this->keyframes_untransformed[k].second->end(), updated_keyframe_normals->begin(),
                     [&Td](Eigen::Matrix4d cov) { return Td * cov * Td.transpose(); });

      this->keyframe_normals[k] = updated_keyframe_normals;

      std::shared_ptr<std::unordered_map<uint64_t, int>> voxel_map =
          std::make_shared<std::unordered_map<uint64_t, int>>();

      for (const auto& point : updated_keyframe_cloud->points) {
        (*voxel_map)[pointToHash(point)]++;
      }

      this->voxel_map_mtx.lock();
      this->keyframe_voxel_maps[k] = voxel_map;
      this->voxel_map_mtx.unlock();

      this->keyframes_dirty[k].first = false;

    }
  }

}

void vectr_slam::OdomNode::getNextPose() {

  //
  // FRAME-TO-SUBMAP
  //

  this->new_submap_is_ready = (this->submap_future.wait_for(std::chrono::seconds(0)) == std::future_status::ready);

  if (this->new_submap_is_ready && this->submap_hasChanged) {

    this->registered_submap_indices = this->submap_kf_idx_curr;

    // Set the current global submap as the target cloud
    this->gicp.registerInputTarget(this->submap_cloud);

    // Set submap kdtree
    this->gicp.target_kdtree_ = this->submap_kdtree;

    // Set target cloud's normals as submap normals
    this->gicp.setTargetCovariances(this->submap_normals);

    this->submap_hasChanged = false;
  }

  // Align with current submap with global IMU transformation as initial guess
  pcl::PointCloud<PointType>::Ptr aligned = std::make_shared<pcl::PointCloud<PointType>>();
  this->gicp.align(*aligned);

  // Get final transformation in global frame
  this->T_corr = this->gicp.getFinalTransformation(); // "correction" transformation
  this->T = this->T_corr * this->T_prior;

  // Update next global pose
  // Both source and target clouds are in the global frame now, so tranformation is global
  this->propagateGICP();

  // error between prior and GICP
  this->computeImuDeviation();

  this->computeDegeneracy();

  // online estimation of accelerometer bias and gravity
  if (this->estimate_grav_online_) {
    this->updateImuFactorGraphs();
  }

  //
  // GEOMETRIC OBSERVER: UPDATE STATE
  //

  this->updateState();

  // Detect deviation between DLO and GEO and reset graph if over threshold
  this->computeGeoDeviation();

  // this->testInertialTracking();

}

void vectr_slam::OdomNode::updateBaselinkState() {
  this->lidarPose_baselink = this->lidarPose;
  this->state_baselink = this->state;

  this->lidarPose_baselink.p += this->lidarPose_baselink.q._transformVector(this->extrinsics.baselink2imu.t);
  Eigen::Vector3f baselink2imu_W = this->state_baselink.q._transformVector(this->extrinsics.baselink2imu.t);
  this->state_baselink.p += baselink2imu_W;
  this->state_baselink.v.lin.w += this->state_baselink.v.ang.w.cross(-baselink2imu_W);
  this->state_baselink.v.lin.b = this->state_baselink.q.conjugate()._transformVector(this->state_baselink.v.lin.w);
}

Eigen::Vector3f vectr_slam::OdomNode::correctAccel(Eigen::Vector3f a_raw, Eigen::Quaternionf q) {
  return q._transformVector(this->state.s.accel * a_raw - this->state.b.accel) - this->state.grav;
}

sensor_msgs::msg::Imu::SharedPtr vectr_slam::OdomNode::transformImu(const sensor_msgs::msg::Imu::SharedPtr& imu_raw) {

  auto imu = std::make_shared<sensor_msgs::msg::Imu>();

  // Copy header
  imu->header = imu_raw->header;

  double imu_stamp_secs = rclcpp::Time(imu->header.stamp).seconds();
  static double prev_stamp = imu_stamp_secs;
  double dt = imu_stamp_secs - prev_stamp;
  prev_stamp = imu_stamp_secs;

  if (dt == 0) { dt = 1.0/200.0; }

  // Rotate angular velocity
  Eigen::Vector3f ang_vel(imu_raw->angular_velocity.x,
                          imu_raw->angular_velocity.y,
                          imu_raw->angular_velocity.z);

  ang_vel = this->extrinsics.baselink2imu.R * ang_vel;

  imu->angular_velocity.x = ang_vel[0];
  imu->angular_velocity.y = ang_vel[1];
  imu->angular_velocity.z = ang_vel[2];

  // Rotate linear acceleration
  Eigen::Vector3f lin_accel(imu_raw->linear_acceleration.x,
                            imu_raw->linear_acceleration.y,
                            imu_raw->linear_acceleration.z);

  lin_accel = this->extrinsics.baselink2imu.R * lin_accel;

  imu->linear_acceleration.x = lin_accel[0];
  imu->linear_acceleration.y = lin_accel[1];
  imu->linear_acceleration.z = lin_accel[2];

  return imu;

}

bool vectr_slam::OdomNode::imuMeasFromTimeRange(double start_time, double end_time,
                                           ImuMeasIter& begin_imu_it, ImuMeasIter& end_imu_it) {

  if (this->imu_buffer.empty() || this->imu_buffer.front().first.stamp < end_time) {
    if (end_time - this->imu_buffer.front().first.stamp > 1.0) {
      // LiDAR and IMU timestamps are too far apart. Return false so we're not stuck waiting.
      return false;
    }

    // Wait for the latest IMU data
    std::unique_lock<decltype(this->mtx_imu)> lock(this->mtx_imu);
    this->cv_imu_stamp.wait(lock, [this, &end_time]{ return this->imu_buffer.front().first.stamp >= end_time; });
  }

  auto imu_it = this->imu_buffer.begin();

  auto last_imu_it = imu_it;
  imu_it++;
  while (imu_it != this->imu_buffer.end() && imu_it->first.stamp >= end_time) {
    last_imu_it = imu_it;
    imu_it++;
  }

  while (imu_it != this->imu_buffer.end() && imu_it->first.stamp >= start_time) {
    imu_it++;
  }

  if (imu_it == this->imu_buffer.end()) {
    // not enough IMU measurements, return false
    return false;
  }
  imu_it++;

  // Set reverse iterators (to iterate forward in time)
  end_imu_it = ImuMeasIter(last_imu_it);
  begin_imu_it = ImuMeasIter(imu_it);

  return true;
}

std::pair<vectr_slam::OdomNode::TransformList, std::vector<Eigen::Vector3f>>
vectr_slam::OdomNode::integrateImu(double start_time, Eigen::Quaternionf q_init, Eigen::Vector3f p_init,
                              Eigen::Vector3f v_init, const std::vector<double>& sorted_timestamps) {

  const std::pair<TransformList, std::vector<Eigen::Vector3f>> empty;

  if (sorted_timestamps.empty() || start_time > sorted_timestamps.front()) {
    // invalid input, return empty vector
    return empty;
  }

  ImuMeasIter begin_imu_it;
  ImuMeasIter end_imu_it;
  if (this->imuMeasFromTimeRange(start_time, sorted_timestamps.back(), begin_imu_it, end_imu_it) == false) {
    // not enough IMU measurements, return empty vector
    return empty;
  }

  return this->integrateImuFromTime(start_time, q_init, p_init, v_init, sorted_timestamps, begin_imu_it, end_imu_it);
}

std::pair<vectr_slam::OdomNode::TransformList, std::vector<Eigen::Vector3f>>
vectr_slam::OdomNode::integrateImuFromTime(double start_time, Eigen::Quaternionf q_init, Eigen::Vector3f p_init, Eigen::Vector3f v_init,
                                      const std::vector<double>& sorted_timestamps, ImuMeasIter begin_imu_it, ImuMeasIter end_imu_it) {

  // Backwards integration to find pose at first IMU sample
  const ImuMeas& f1 = begin_imu_it->first;
  const ImuMeas& f2 = (begin_imu_it+1)->first;

  // Time between first two IMU samples
  double dt = f2.dt;

  // Time between first IMU sample and start_time
  double idt = start_time - f1.stamp;

  // Angular acceleration between first two IMU samples
  Eigen::Vector3f alpha_dt = f2.ang_vel - f1.ang_vel;
  Eigen::Vector3f alpha = alpha_dt / dt;

  // Average angular velocity (reversed) between first IMU sample and start_time
  Eigen::Vector3f omega_i = -(f1.ang_vel + 0.5*alpha*idt);

  // Set q_init to orientation at first IMU sample
  q_init = Eigen::Quaternionf (
    q_init.w() - 0.5*( q_init.x()*omega_i[0] + q_init.y()*omega_i[1] + q_init.z()*omega_i[2] ) * idt,
    q_init.x() + 0.5*( q_init.w()*omega_i[0] - q_init.z()*omega_i[1] + q_init.y()*omega_i[2] ) * idt,
    q_init.y() + 0.5*( q_init.z()*omega_i[0] + q_init.w()*omega_i[1] - q_init.x()*omega_i[2] ) * idt,
    q_init.z() + 0.5*( q_init.x()*omega_i[1] - q_init.y()*omega_i[0] + q_init.w()*omega_i[2] ) * idt
  );
  q_init.normalize();

  // Average angular velocity between first two IMU samples
  Eigen::Vector3f omega = f1.ang_vel + 0.5*alpha_dt;

  // Orientation at second IMU sample
  Eigen::Quaternionf q2 (
    q_init.w() - 0.5*( q_init.x()*omega[0] + q_init.y()*omega[1] + q_init.z()*omega[2] ) * dt,
    q_init.x() + 0.5*( q_init.w()*omega[0] - q_init.z()*omega[1] + q_init.y()*omega[2] ) * dt,
    q_init.y() + 0.5*( q_init.z()*omega[0] + q_init.w()*omega[1] - q_init.x()*omega[2] ) * dt,
    q_init.z() + 0.5*( q_init.x()*omega[1] - q_init.y()*omega[0] + q_init.w()*omega[2] ) * dt
  );
  q2.normalize();

  // Acceleration at first IMU sample
  Eigen::Vector3f a1 = this->correctAccel(f1.lin_accel, q_init);

  // Acceleration at second IMU sample
  Eigen::Vector3f a2 = this->correctAccel(f2.lin_accel, q2);

  // Jerk between first two IMU samples
  Eigen::Vector3f j = (a2 - a1) / dt;

  // Set v_init to velocity at first IMU sample (go backwards from start_time)
  v_init -= a1*idt + 0.5*j*idt*idt;

  // Set p_init to position at first IMU sample (go backwards from start_time)
  p_init -= v_init*idt + 0.5*a1*idt*idt + (1/6.)*j*idt*idt*idt;

  return this->integrateImuFromMeas(q_init, p_init, v_init, sorted_timestamps, begin_imu_it, end_imu_it);
}

std::pair<vectr_slam::OdomNode::TransformList, std::vector<Eigen::Vector3f>>
vectr_slam::OdomNode::integrateImuFromMeas(Eigen::Quaternionf q_init, Eigen::Vector3f p_init, Eigen::Vector3f v_init,
                                      const std::vector<double>& sorted_timestamps, ImuMeasIter begin_imu_it, ImuMeasIter end_imu_it) {

  std::pair<TransformList, std::vector<Eigen::Vector3f>> frames;

  // Initialization
  Eigen::Quaternionf q = q_init;
  Eigen::Vector3f p = p_init;
  Eigen::Vector3f v = v_init;
  Eigen::Vector3f a = this->correctAccel(begin_imu_it->first.lin_accel, q);

  // Iterate over IMU measurements and timestamps
  auto prev_imu_it = begin_imu_it;
  auto imu_it = prev_imu_it + 1;

  auto stamp_it = sorted_timestamps.begin();

  for (; imu_it != end_imu_it; imu_it++) {

    const ImuMeas& f0 = prev_imu_it->first;
    const ImuMeas& f = imu_it->first;

    // Time between IMU samples
    double dt = f.dt;

    // Angular acceleration
    Eigen::Vector3f alpha_dt = f.ang_vel - f0.ang_vel;
    Eigen::Vector3f alpha = alpha_dt / dt;

    // Average angular velocity
    Eigen::Vector3f omega = f0.ang_vel + 0.5*alpha_dt;

    // Orientation
    Eigen::Quaternionf q0 = q;
    q = Eigen::Quaternionf (
      q.w() - 0.5*( q.x()*omega[0] + q.y()*omega[1] + q.z()*omega[2] ) * dt,
      q.x() + 0.5*( q.w()*omega[0] - q.z()*omega[1] + q.y()*omega[2] ) * dt,
      q.y() + 0.5*( q.z()*omega[0] + q.w()*omega[1] - q.x()*omega[2] ) * dt,
      q.z() + 0.5*( q.x()*omega[1] - q.y()*omega[0] + q.w()*omega[2] ) * dt
    );
    q.normalize();

    // Acceleration
    Eigen::Vector3f a0 = a;
    a = this->correctAccel(f.lin_accel, q);

    // Jerk
    Eigen::Vector3f j_dt = a - a0;
    Eigen::Vector3f j = j_dt / dt;

    // Interpolate for given timestamps
    while (stamp_it != sorted_timestamps.end() && *stamp_it <= f.stamp) {

      // Time between previous IMU sample and given timestamp
      double idt = *stamp_it - f0.stamp;

      // Average angular velocity
      Eigen::Vector3f omega_i = f0.ang_vel + 0.5*alpha*idt;

      // Orientation
      Eigen::Quaternionf q_i (
        q0.w() - 0.5*( q0.x()*omega_i[0] + q0.y()*omega_i[1] + q0.z()*omega_i[2] ) * idt,
        q0.x() + 0.5*( q0.w()*omega_i[0] - q0.z()*omega_i[1] + q0.y()*omega_i[2] ) * idt,
        q0.y() + 0.5*( q0.z()*omega_i[0] + q0.w()*omega_i[1] - q0.x()*omega_i[2] ) * idt,
        q0.z() + 0.5*( q0.x()*omega_i[1] - q0.y()*omega_i[0] + q0.w()*omega_i[2] ) * idt
      );
      q_i.normalize();

      // Position
      Eigen::Vector3f p_i = p + v*idt + 0.5*a0*idt*idt + (1/6.)*j*idt*idt*idt;

      // Velocity
      Eigen::Vector3f v_i = v + a0*idt + 0.5*j*idt*idt;

      // Transformation
      Eigen::Matrix4f T = Eigen::Matrix4f::Identity();
      T.block(0, 0, 3, 3) = q_i.toRotationMatrix();
      T.block(0, 3, 3, 1) = p_i;

      frames.first.push_back(T);
      frames.second.push_back(v_i);

      stamp_it++;
    }

    // Position
    p += v*dt + 0.5*a0*dt*dt + (1/6.)*j_dt*dt*dt;

    // Velocity
    v += a0*dt + 0.5*j_dt*dt;

    prev_imu_it = imu_it;

  }

  return frames;

}

void vectr_slam::OdomNode::testInertialTracking() {
  if (this->lidarPoses.size() == 5) {
    std::tuple<Pose, Eigen::Vector3f, double, State> lp = this->lidarPoses.front();
    this->lidarPoses.pop();

    // use imu instrinsics that were known at the time of start scan
    std::unique_lock<std::mutex> lock( this->geo.mtx );
    State current_state = this->state;
    this->state = std::get<3>(lp);

    TransformList frames = this->integrateImu(std::get<2>(lp), std::get<0>(lp).q, std::get<0>(lp).p,
                                              std::get<1>(lp), {this->scan_stamp}).first;

    this->state = current_state;
    lock.unlock();

    if (!frames.empty()) {
      Pose predictedPose;
      predictedPose.p = frames.back().block(0, 3, 3, 1);
      predictedPose.q = Eigen::Quaternionf(Eigen::Matrix3f(frames.back().block(0, 0, 3, 3)));

      Eigen::Vector3f p_diff = predictedPose.p - this->lidarPose.p;
      Eigen::Quaternionf q_diff = predictedPose.q * this->lidarPose.q.inverse();

      this->vectr_slam.metrics.imu_diff_pos = p_diff.norm();
      this->vectr_slam.metrics.imu_diff_rot = 2 * atan2(q_diff.vec().norm(), abs(q_diff.w()));

      // std::cout << "Diff: " << this->vectr_slam.metrics.imu_diff_pos << "m, " << this->vectr_slam.metrics.imu_diff_rot << " rad" << std::endl;
      // std::cout << "vel: " << std::get<1>(lp).transpose().norm() << std::endl;
    } else {
      this->vectr_slam.metrics.imu_diff_pos = -1.0;
      this->vectr_slam.metrics.imu_diff_rot = -1.0;
    }
  }

  this->lidarPoses.push(std::make_tuple(this->lidarPose, this->geo.prev_vel.cast<float>(), this->scan_stamp, this->state));
}

void vectr_slam::OdomNode::integrateAccelMeasSymbolic(const ImuMeas& f1, const ImuMeas& f2, Eigen::Quaternionf q1, Eigen::Quaternionf q2, AccelIntSym& dp_sym, AccelIntSym& v_sym, double t_start, double t_end) {
  AccelIntSym a1 (f1.lin_accel.cast<double>(), q1, f1.id);
  AccelIntSym a2 (f2.lin_accel.cast<double>(), q2, f2.id);

  // Integrate between IMU timestamps by default
  AccelIntSym a_start (a1);
  AccelIntSym a_end (a2);

  // Linearly interpolate to find a_start and a_end if needed
  if (t_start >= 0) {
    double t_start_rel = (t_start - f1.stamp) / f2.dt;
    a_start = a1 * (1 - t_start_rel) + a2 * t_start_rel;
  } else {
    t_start = f1.stamp;
  }

  if (t_end >= 0) {
    double t_end_rel = (t_end - f1.stamp) / f2.dt;
    a_end = a1 * (1 - t_end_rel) + a2 * t_end_rel;
  } else {
    t_end = f2.stamp;
  }

  double dt = t_end - t_start;

  dp_sym += v_sym*dt + (a_start + a_end*0.5) * ((1/3.)*dt*dt);
  v_sym += (a_start + a_end) * (0.5*dt);
}

std::pair<vectr_slam::OdomNode::AccelIntSym, vectr_slam::OdomNode::AccelIntSym>
vectr_slam::OdomNode::integrateAccelSymbolic(double t_a, double t_b, Eigen::Quaternionf q_a) {

  ImuMeasIter begin_imu_it;
  ImuMeasIter end_imu_it;
  if (this->imuMeasFromTimeRange(t_a, t_b, begin_imu_it, end_imu_it) == false) {
    // not enough IMU measurements, return zero
    return std::make_pair(AccelIntSym(), AccelIntSym());
  }

  // Backwards integration to find orientation at first IMU sample
  const ImuMeas& f1 = begin_imu_it->first;
  const ImuMeas& f2 = (begin_imu_it+1)->first;

  // Time between first two IMU samples
  double dt = f2.dt;

  // Time between first IMU sample and t_a
  double idt = t_a - f1.stamp;

  // Angular acceleration between first two IMU samples
  Eigen::Vector3f alpha = (f2.ang_vel - f1.ang_vel) / dt;

  // Average angular velocity (reversed) between first IMU sample and t_a
  Eigen::Vector3f omega_i = -(f1.ang_vel + 0.5*alpha*idt);

  // Initialize q to orientation at first IMU sample
  Eigen::Quaternionf q (
    q_a.w() - 0.5*( q_a.x()*omega_i[0] + q_a.y()*omega_i[1] + q_a.z()*omega_i[2] ) * idt,
    q_a.x() + 0.5*( q_a.w()*omega_i[0] - q_a.z()*omega_i[1] + q_a.y()*omega_i[2] ) * idt,
    q_a.y() + 0.5*( q_a.z()*omega_i[0] + q_a.w()*omega_i[1] - q_a.x()*omega_i[2] ) * idt,
    q_a.z() + 0.5*( q_a.x()*omega_i[1] - q_a.y()*omega_i[0] + q_a.w()*omega_i[2] ) * idt
  );
  q.normalize();

  // Initialization
  AccelIntSym dp_sym;
  AccelIntSym v_sym(true);

  // Iterate over remaining IMU measurements
  auto prev_imu_it = begin_imu_it;
  auto imu_it = prev_imu_it + 1;

  for (; imu_it != end_imu_it; imu_it++) {

    const ImuMeas& f0 = prev_imu_it->first;
    const ImuMeas& f = imu_it->first;

    // Time between IMU samples
    double dt = f.dt;

    // Angular acceleration
    Eigen::Vector3f alpha_dt = f.ang_vel - f0.ang_vel;

    // Average angular velocity
    Eigen::Vector3f omega = f0.ang_vel + 0.5*alpha_dt;

    // Orientation
    Eigen::Quaternionf q0 = q;
    q = Eigen::Quaternionf (
      q.w() - 0.5*( q.x()*omega[0] + q.y()*omega[1] + q.z()*omega[2] ) * dt,
      q.x() + 0.5*( q.w()*omega[0] - q.z()*omega[1] + q.y()*omega[2] ) * dt,
      q.y() + 0.5*( q.z()*omega[0] + q.w()*omega[1] - q.x()*omega[2] ) * dt,
      q.z() + 0.5*( q.x()*omega[1] - q.y()*omega[0] + q.w()*omega[2] ) * dt
    );
    q.normalize();

    // Integrate between IMU timestamps by default
    double t_start = -1;
    double t_end = -1;

    if (prev_imu_it == begin_imu_it) {
      t_start = t_a;
    }
    if (imu_it == end_imu_it - 1) {
      t_end = t_b;
    }

    this->integrateAccelMeasSymbolic(f0, f, q0, q, dp_sym, v_sym, t_start, t_end);

    prev_imu_it = imu_it;

  }

  return std::make_pair(dp_sym, v_sym);
}

void vectr_slam::OdomNode::updateImuFactorGraphs() {
  std::pair<AccelIntSym, AccelIntSym> dp_and_v_sym = this->integrateAccelSymbolic(this->prev_scan_stamp, this->scan_stamp, this->lidarPosePrev.q);
  const AccelIntSym& dp_sym = dp_and_v_sym.first;
  const AccelIntSym& v_sym = dp_and_v_sym.second;
  Eigen::Vector3d dp_lidar = (this->lidarPose.p - this->lidarPosePrev.p).cast<double>();

  if (this->imu_est_state.prev.v_sym.v_init_coeff != 0.0 && v_sym.v_init_coeff != 0.0) {

    // Sum the displacements of the previous and current intervals
    AccelIntSym summed_dp_sym = dp_sym;
    const double v_init_coeff = summed_dp_sym.v_init_coeff; // save v_init_coeff for current interval
    summed_dp_sym.v_init_coeff = 0; // zero out v_init_coeff (to be replaced by next term)
    summed_dp_sym += this->imu_est_state.prev.v_sym * v_init_coeff; // express dp of current interval in terms of the initial velocity at the start of the previous interval
    summed_dp_sym += this->imu_est_state.prev.dp_sym; // add dp of previous interval
    Eigen::Vector3d summed_dp_lidar = this->imu_est_state.prev.dp_lidar + dp_lidar;

    // Create a combo of the summed dp and the previous dp such that v_init_coeff is 0
    AccelIntSym combo_dp_sym = summed_dp_sym / summed_dp_sym.v_init_coeff + (this->imu_est_state.prev.dp_sym / this->imu_est_state.prev.dp_sym.v_init_coeff) * -1;
    Eigen::Vector3d combo_dp_lidar = summed_dp_lidar / summed_dp_sym.v_init_coeff - this->imu_est_state.prev.dp_lidar / this->imu_est_state.prev.dp_sym.v_init_coeff;
    Eigen::Vector3d p_coeffs = Eigen::Vector3d(-1, 0, 1) / summed_dp_sym.v_init_coeff - Eigen::Vector3d(-1, 1, 0) / this->imu_est_state.prev.dp_sym.v_init_coeff;

    double accel_var_scale = std::inner_product(combo_dp_sym.a_coeffs.begin(), combo_dp_sym.a_coeffs.end(), combo_dp_sym.a_coeffs.begin(), 0.0);
    double accel_var = accel_var_scale * (this->imu_est_accel_sigma_ * this->imu_est_accel_sigma_);

    gtsam::Matrix3 lidar_cov = gtsam::Matrix3::Zero();
    lidar_cov += p_coeffs[0]*p_coeffs[0] * this->imu_est_state.prev.lidar_cov1;
    lidar_cov += p_coeffs[1]*p_coeffs[1] * this->imu_est_state.prev.lidar_cov2;
    lidar_cov += p_coeffs[2]*p_coeffs[2] * this->lidar_cov_pos;

    gtsam::Matrix3 factor_cov = accel_var * gtsam::Matrix3::Identity() + lidar_cov;

    // Add data to factor graph
    std::unique_lock<decltype(this->imu_est_state.mutex)> graph_lock(this->imu_est_state.mutex);

    gtsam::Key key = gtsam::Key((this->scan_stamp - this->first_scan_stamp) / this->imu_est_marginalize_interval_) << 8;

    gtsam::Key scale_key = key | 0x00;
    gtsam::Key bias_key = key | 0x01;
    gtsam::Key gravity_key = key | 0x02;

    if (key > this->imu_est_state.gtsam_key) {
      gtsam::Key prev_scale_key = this->imu_est_state.gtsam_key | 0x00;
      gtsam::Key prev_bias_key = this->imu_est_state.gtsam_key | 0x01;
      gtsam::Key prev_gravity_key = this->imu_est_state.gtsam_key | 0x02;

      // between factors for random walk
      static double scale_walk_var = (this->imu_est_scale_walk_sigma_ * this->imu_est_scale_walk_sigma_) * this->imu_est_marginalize_interval_;
      static double bias_walk_var = (this->imu_est_bias_walk_sigma_ * this->imu_est_bias_walk_sigma_) * this->imu_est_marginalize_interval_;
      double gravity_walk_var = (this->imu_est_gravity_walk_sigma_ * this->imu_est_gravity_walk_sigma_) * (this->num_processed_keyframes - this->imu_est_state.last_keyframes_count);
      static gtsam::noiseModel::Isotropic::shared_ptr scale_between_noise = gtsam::noiseModel::Isotropic::Variance(9, scale_walk_var);
      static gtsam::noiseModel::Isotropic::shared_ptr bias_between_noise = gtsam::noiseModel::Isotropic::Variance(3, bias_walk_var);
      gtsam::noiseModel::Constrained::shared_ptr gravity_between_noise = gtsam::noiseModel::Constrained::MixedVariances(gtsam::Vector2::Ones() * gravity_walk_var);
      this->accel_factor_graph.new_factors.push_back(gtsam::BetweenFactor<gtsam::Vector9>(prev_scale_key, scale_key, gtsam::Vector9::Zero(), scale_between_noise));
      this->accel_factor_graph.new_factors.push_back(gtsam::BetweenFactor<gtsam::Vector3>(prev_bias_key, bias_key, gtsam::Vector3::Zero(), bias_between_noise));
      this->accel_factor_graph.new_factors.push_back(gtsam::BetweenFactor<gtsam::Unit3Smooth>(prev_gravity_key, gravity_key, gtsam::Unit3Smooth::identity(), gravity_between_noise));

      // keep scale and bias near zero
      static gtsam::Vector9 scale_prior_mean = (gtsam::Vector9() << 1, 0, 0, /**/ 0, 1, 0, /**/ 0, 0, 1).finished();
      static gtsam::Vector3 bias_prior_mean = gtsam::Vector3::Zero();
      static gtsam::noiseModel::Isotropic::shared_ptr scale_prior_noise = gtsam::noiseModel::Isotropic::Sigma(9, this->imu_est_scale_prior_sigma_ * 10);
      static gtsam::noiseModel::Isotropic::shared_ptr bias_prior_noise = gtsam::noiseModel::Isotropic::Sigma(3, this->imu_est_bias_prior_sigma_ * 10);
      this->accel_factor_graph.new_factors.addPrior(scale_key, scale_prior_mean, scale_prior_noise);
      this->accel_factor_graph.new_factors.addPrior(bias_key, bias_prior_mean, bias_prior_noise);

      this->accel_factor_graph.new_values.insert(scale_key, this->imu_est_state.scale);
      this->accel_factor_graph.new_values.insert(bias_key, this->imu_est_state.bias);
      this->accel_factor_graph.new_values.insert(gravity_key, this->imu_est_state.grav_dir);

      this->accel_factor_graph.new_timestamps[scale_key] = this->scan_stamp;
      this->accel_factor_graph.new_timestamps[bias_key] = this->scan_stamp;
      this->accel_factor_graph.new_timestamps[gravity_key] = this->scan_stamp;

      this->imu_est_state.last_keyframes_count = this->num_processed_keyframes;
      this->imu_est_state.gtsam_key = key;
    }

    gtsam::Matrix39 A_S = combo_dp_sym.scale_coeff;
    gtsam::Matrix33 A_b = combo_dp_sym.bias_coeff;
    gtsam::Matrix33 A_g = this->gravity_ * combo_dp_sym.gravity_coeff;

    this->accel_factor_graph.new_factors.push_back(gtsam::AccelFactor(scale_key, bias_key, gravity_key, A_S, A_b, A_g, combo_dp_lidar, gtsam::noiseModel::Gaussian::Covariance(factor_cov)));
    this->imu_est_state.scans_since_update++;

    // update estimates on an interval
    if (this->imu_est_state.scans_since_update >= this->imu_est_estimate_interval_) {
      this->imu_est_state.scans_since_update = 0;
      std::thread update_imu_estimates_thread( &vectr_slam::OdomNode::updateImuEstimates, this);
      update_imu_estimates_thread.detach();
    }

    // update state (do it in the main thread to avoid threading issues)
    std::lock_guard<std::mutex> lock( this->geo.mtx );
    Eigen::Matrix<float, 9, 1> scale = this->imu_est_state.scale.cast<float>();
    this->state.s.accel = Eigen::Map<const Eigen::Matrix<float, 3, 3, Eigen::RowMajor>>(scale.data());
    this->state.b.accel = this->imu_est_state.bias.cast<float>();
    this->state.grav = this->gravity_ * this->imu_est_state.grav_dir.unitVector().cast<float>();
  }

  this->imu_est_state.prev.dp_sym = dp_sym;
  this->imu_est_state.prev.v_sym = v_sym;
  this->imu_est_state.prev.dp_lidar = dp_lidar;
  this->imu_est_state.prev.lidar_cov1 = this->imu_est_state.prev.lidar_cov2;
  this->imu_est_state.prev.lidar_cov2 = this->lidar_cov_pos;
}

void vectr_slam::OdomNode::updateImuEstimates() {

  std::unique_lock<decltype(this->imu_est_state.mutex)> graph_lock(this->imu_est_state.mutex);

  // double t1 = ros::Time::now().toSec();

  gtsam::Key scale_key = this->imu_est_state.gtsam_key | 0x00;
  gtsam::Key bias_key = this->imu_est_state.gtsam_key | 0x01;
  gtsam::Key gravity_key = this->imu_est_state.gtsam_key | 0x02;

  gtsam::NonlinearFactorGraph new_factors = this->accel_factor_graph.new_factors;
  gtsam::Values new_values = this->accel_factor_graph.new_values;
  gtsam::FixedLagSmoother::KeyTimestampMap new_timestamps = this->accel_factor_graph.new_timestamps;

  graph_lock.unlock();

  this->accel_factor_graph.smoother.update(new_factors, new_values, new_timestamps);

  // double t2 = ros::Time::now().toSec();

  gtsam::Vector9 scale = this->accel_factor_graph.smoother.calculateEstimate<gtsam::Vector9>(scale_key);
  gtsam::Vector3 bias = this->accel_factor_graph.smoother.calculateEstimate<gtsam::Vector3>(bias_key);
  gtsam::Unit3Smooth grav_dir = this->accel_factor_graph.smoother.calculateEstimate<gtsam::Unit3Smooth>(gravity_key);
  gtsam::Matrix2 grav_cov = this->accel_factor_graph.smoother.marginalCovariance(gravity_key);

  // double t3 = ros::Time::now().toSec();

  graph_lock.lock();

  this->imu_est_state.scale = scale;
  this->imu_est_state.bias = bias;
  this->imu_est_state.grav_dir = grav_dir;
  this->imu_est_state.grav_cov = grav_cov;

  this->accel_factor_graph.new_factors.resize(0);
  this->accel_factor_graph.new_values.clear();
  this->accel_factor_graph.new_timestamps.clear();

  // static int count = 0;
  // static double avg_time = 0;
  // if ((this->imu_est_state.gtsam_key >> 8) * this->imu_est_marginalize_interval_ > this->imu_est_lag_) {
  //   avg_time = (avg_time * count + (t3 - t1)) / (count + 1);
  //   count++;
  // }

  // std::cout << "update time (ms): " << ((t2 - t1) * 1e3) << std::endl;
  // std::cout << "calculate time (ms): " << ((t3 - t2) * 1e3) << std::endl;
  // std::cout << "total time (ms): " << ((t3 - t1) * 1e3) << std::endl;
  // std::cout << "avg time (ms): " << (avg_time * 1e3) << std::endl;
  // std::cout << (this->imu_est_state.gtsam_key >> 8) << std::endl;
  // std::cout << "scale: " << this->state.s.accel << std::endl;
  // std::cout << "bias: " << this->state.b.accel.transpose() << std::endl;
  // std::cout << "gravity: " << gtsam::Unit3Smooth::Logmap(this->imu_est_state.grav_dir).transpose() * 180 / 3.14159265 << std::endl;
  // std::cout << "grav_cov: " << this->imu_est_state.grav_cov << std::endl << std::endl;
}

void vectr_slam::OdomNode::propagateGICP() {

  this->lidarPosePrev = this->lidarPose;

  this->lidarPose.p << this->T(0,3), this->T(1,3), this->T(2,3);

  Eigen::Matrix3f rotSO3;
  rotSO3 << this->T(0,0), this->T(0,1), this->T(0,2),
            this->T(1,0), this->T(1,1), this->T(1,2),
            this->T(2,0), this->T(2,1), this->T(2,2);

  Eigen::Quaternionf q(rotSO3);

  // Normalize quaternion
  double norm = sqrt(q.w()*q.w() + q.x()*q.x() + q.y()*q.y() + q.z()*q.z());
  q.w() /= norm; q.x() /= norm; q.y() /= norm; q.z() /= norm;
  this->lidarPose.q = q;

}

void vectr_slam::OdomNode::propagateState() {

  if (!this->vectr_slam_initialized) { return; }

  // Lock thread to prevent state from being accessed by UpdateState
  std::lock_guard<std::mutex> lock( this->geo.mtx );

  double dt = this->imu_meas.dt;

  // Gyro propogation
  Eigen::Quaternionf omega;
  omega.w() = 0;
  omega.vec() = 0.5 * (this->state.v.ang.b + this->imu_meas.ang_vel);
  Eigen::Quaternionf tmp = this->state.q * omega;
  this->state.q.coeffs() += 0.5 * dt * tmp.coeffs();

  // Ensure quaternion is properly normalized
  this->state.q.normalize();

  this->state.v.ang.b = this->imu_meas.ang_vel;
  this->state.v.ang.w = this->state.q._transformVector(this->state.v.ang.b);
  
  // Accel propogation
  Eigen::Vector3f world_accel;

  // Transform accel from body to world frame
  world_accel = this->correctAccel(this->imu_meas.lin_accel, this->state.q);
  Eigen::Vector3f j_dt = world_accel - this->state.a_lin_w;

  this->state.p += this->state.v.lin.w*dt + 0.5*this->state.a_lin_w*dt*dt + (1/6.)*j_dt*dt*dt;

  this->state.v.lin.w += this->state.a_lin_w*dt + 0.5*j_dt*dt;
  this->state.v.lin.b = this->state.q.conjugate()._transformVector(this->state.v.lin.w);
  this->state.a_lin_w = world_accel;

  // Store IMU measurements into imu buffer for integration later, along with state
  this->mtx_imu.lock();
  this->imu_buffer.push_front(std::make_pair(this->imu_meas, this->state));
  this->mtx_imu.unlock();

  // Notify the callbackPointCloud thread that IMU data exists for this time
  this->cv_imu_stamp.notify_one();
}

void vectr_slam::OdomNode::updateState() {

  ImuMeasIter begin_imu_it;
  ImuMeasIter end_imu_it;
  std::pair<TransformList, std::vector<Eigen::Vector3f>> frames;

  bool can_interpolate = this->imuMeasFromTimeRange(this->scan_stamp, this->scan_stamp, begin_imu_it, end_imu_it);

  // Lock thread to prevent state from being accessed by PropagateState
  std::lock_guard<std::mutex> lock( this->geo.mtx );

  Eigen::Vector3f pin = this->lidarPose.p;
  Eigen::Quaternionf qin = this->lidarPose.q;
  double dt = this->scan_stamp - this->prev_scan_stamp;

  Eigen::Vector3f p_hat = this->state.p;
  Eigen::Quaternionf q_hat = this->state.q;
  Eigen::Vector3f v_hat = this->state.v.lin.w;

  if (can_interpolate) {
    // Propagate state to current scan time
    frames = this->integrateImuFromMeas(begin_imu_it->second.q, begin_imu_it->second.p, begin_imu_it->second.v.lin.w,
                                        {this->scan_stamp}, begin_imu_it, end_imu_it);

    p_hat = frames.first.back().block<3,1>(0,3);
    q_hat = Eigen::Quaternionf(frames.first.back().block<3,3>(0,0));
    v_hat = frames.second.back();
  }

  Eigen::Quaternionf qe, qcorr;

  // Constuct error quaternion
  qe = q_hat.conjugate() * qin;

  double sgn = 1.;
  if (qe.w() < 0) {
    sgn = -1;
  }

  // Construct quaternion correction
  qcorr.w() = 1 - abs(qe.w());
  qcorr.vec() = sgn * qe.vec();
  qcorr = q_hat * qcorr;

  Eigen::Vector3f err = pin - p_hat;
  Eigen::Vector3f err_body;

  err_body = q_hat.conjugate()._transformVector(err);

  double abias_max = this->geo_abias_max_;
  double gbias_max = this->geo_gbias_max_;

  if (!this->estimate_grav_online_) {
    this->state.b.accel -= dt * this->geo_Kab_ * err_body;
    this->state.b.accel = this->state.b.accel.array().min(abias_max).max(-abias_max);
  }

  // Update gyro bias
  this->state.b.gyro[0] -= dt * this->geo_Kgb_ * qe.w() * qe.x();
  this->state.b.gyro[1] -= dt * this->geo_Kgb_ * qe.w() * qe.y();
  this->state.b.gyro[2] -= dt * this->geo_Kgb_ * qe.w() * qe.z();
  this->state.b.gyro = this->state.b.gyro.array().min(gbias_max).max(-gbias_max);

  // Update state
  p_hat += dt * this->geo_Kp_ * err;
  v_hat += dt * this->geo_Kv_ * err;

  q_hat.w() += dt * this->geo_Kq_ * qcorr.w();
  q_hat.x() += dt * this->geo_Kq_ * qcorr.x();
  q_hat.y() += dt * this->geo_Kq_ * qcorr.y();
  q_hat.z() += dt * this->geo_Kq_ * qcorr.z();
  q_hat.normalize();

  if (can_interpolate) {
    // Update the states after the scan timestamp until the latest IMU timestamp
    std::vector<double> imu_timestamps(this->imu_buffer.rend() - (begin_imu_it+1));
    std::transform(begin_imu_it+1, this->imu_buffer.rend(), imu_timestamps.begin(),
                   [](const std::pair<ImuMeas, State>& meas) { return meas.first.stamp; });

    frames = this->integrateImuFromTime(this->scan_stamp, q_hat, p_hat, v_hat,
                                        imu_timestamps, begin_imu_it, this->imu_buffer.rend());

    int i = 0;
    for (ImuMeasIter imu_it = begin_imu_it+1; imu_it != this->imu_buffer.rend(); imu_it++) {
      // Only update parts of the state which are used by the geometric observer
      imu_it->second.p = frames.first[i].block<3,1>(0,3);
      imu_it->second.q = Eigen::Quaternionf(frames.first[i].block<3,3>(0,0));
      imu_it->second.v.lin.w = frames.second[i];
      i++;
    }

    this->state.p = this->imu_buffer.front().second.p;
    this->state.q = this->imu_buffer.front().second.q;
    this->state.v.lin.w = this->imu_buffer.front().second.v.lin.w;
    this->state.a_lin_w = this->correctAccel(this->imu_buffer.front().first.lin_accel, this->state.q);
  } else {
    this->state.p = p_hat;
    this->state.q = q_hat;
    this->state.v.lin.w = v_hat;
  }

  // store previous pose, orientation, and velocity
  this->geo.prev_p = p_hat;
  this->geo.prev_q = q_hat;
  this->geo.prev_vel = v_hat;

}

void vectr_slam::OdomNode::updateKeyframes() {

  // calculate difference in pose and rotation to all poses in trajectory
  float closest_d = std::numeric_limits<float>::infinity();
  int closest_idx = 0;
  int keyframes_idx = 0;

  for (const auto& k : this->keyframes) {

    // calculate distance between current pose and pose in keyframes
    float delta_d = sqrt( pow(this->state.p[0] - k.first.first[0], 2) +
                          pow(this->state.p[1] - k.first.first[1], 2) +
                          pow(this->state.p[2] - k.first.first[2], 2) );

    // store into variable
    if (delta_d < closest_d) {
      closest_d = delta_d;
      closest_idx = keyframes_idx;
    }

    keyframes_idx++;

  }

  // get closest pose and corresponding rotation
  Eigen::Vector3f closest_pose = this->keyframes[closest_idx].first.first;
  Eigen::Quaternionf closest_pose_r = this->keyframes[closest_idx].first.second;

  // calculate difference in orientation using SLERP
  Eigen::Quaternionf dq;

  if (this->state.q.dot(closest_pose_r) < 0.) {
    Eigen::Quaternionf lq = closest_pose_r;
    lq.w() *= -1.; lq.x() *= -1.; lq.y() *= -1.; lq.z() *= -1.;
    dq = this->state.q * lq.inverse();
  } else {
    dq = this->state.q * closest_pose_r.inverse();
  }

  double theta_rad = 2. * atan2(sqrt( pow(dq.x(), 2) + pow(dq.y(), 2) + pow(dq.z(), 2) ), dq.w());
  double theta_deg = theta_rad * (180.0/M_PI);

  // update keyframes
  bool newKeyframe = false;

  if (abs(closest_d) > this->keyframe_thresh_dist_ || abs(theta_deg) > this->keyframe_thresh_rot_) {

    // threshold keyframing via spaciousness
    newKeyframe = true;

  } else if (this->metrics.degeneracy.translation.back() - this->metrics.keyframes.degeneracy_near_keyframe >= this->degen_thresh_
      && closest_d >= 0.1 && this->adaptive_params_) {

    // degeneracy keyframing - threshold between current degeneracy and degeneracy of closest keyframe
    // only check if we didn't place a threshold keyframe
    newKeyframe = true;

  }

  if (newKeyframe) {

    // update keyframe vector
    std::unique_lock<decltype(this->keyframes_mutex)> lock(this->keyframes_mutex);
    this->keyframes.push_back(std::make_pair(std::make_pair(this->lidarPose.p, this->lidarPose.q),this->current_scan));
    this->keyframes_dirty.push_back(std::make_pair(false, false));
    this->keyframes_raw.push_back(this->deskewed_scan);
    this->keyframes_untransformed.push_back(std::make_pair(this->current_scan, this->gicp.getSourceCovariances()));
    this->keyframe_timestamps.push_back(this->scan_header_stamp);
    this->keyframe_normals.push_back(this->gicp.getSourceCovariances());
    this->keyframe_pos_covs.push_back(this->lidar_cov_pos);
    this->keyframe_submap_indices.push_back(this->registered_submap_indices);

    this->voxel_map_mtx.lock();
    this->keyframe_voxel_maps.push_back(nullptr);
    this->voxel_map_mtx.unlock();

    this->keyframe_transformations.push_back(this->T_corr);
    this->keyframe_priors.push_back(this->T_prior);
    lock.unlock();

  }

}

void vectr_slam::OdomNode::computeImuDeviation() {

  Eigen::Vector3f p;
  p << this->T_prior(0,3), this->T_prior(1,3), this->T_prior(2,3);

  Eigen::Matrix3f rotSO3;
  rotSO3 << this->T_prior(0,0), this->T_prior(0,1), this->T_prior(0,2),
            this->T_prior(1,0), this->T_prior(1,1), this->T_prior(1,2),
            this->T_prior(2,0), this->T_prior(2,1), this->T_prior(2,2);

  Eigen::Quaternionf q(rotSO3);
  double norm = sqrt(q.w()*q.w() + q.x()*q.x() + q.y()*q.y() + q.z()*q.z());
  q.w() /= norm; q.x() /= norm; q.y() /= norm; q.z() /= norm;

  this->imuPose.p = p + q._transformVector(this->extrinsics.baselink2imu.t); // output in baselink
  this->imuPose.q = q;

  // difference in position
  this->imu_dp = sqrt( pow(p[0] - this->lidarPose.p[0], 2) +
                       pow(p[1] - this->lidarPose.p[1], 2) +
                       pow(p[2] - this->lidarPose.p[2], 2) );

  // difference in rotation using SLERP for shortest angle

  Eigen::Quaternionf dq;

  if (q.dot(this->lidarPose.q) < 0.) {
    Eigen::Quaternionf lq = this->lidarPose.q;
    lq.w() *= -1.; lq.x() *= -1.; lq.y() *= -1.; lq.z() *= -1.;
    dq = q * lq.inverse();
  } else {
    dq = q * this->lidarPose.q.inverse();
  }

  double dq_rad = 2. * atan2(sqrt( pow(dq.x(), 2) + pow(dq.y(), 2) + pow(dq.z(), 2) ), dq.w());
  double dq_deg = dq_rad * (180.0/M_PI);
  this->imu_dq_deg = abs(dq_deg);

}

void vectr_slam::OdomNode::computeGeoDeviation() {

  // difference in position
  this->geo.dp = sqrt( pow(this->lidarPose.p[0] - this->geo.prev_p[0], 2) +
                       pow(this->lidarPose.p[1] - this->geo.prev_p[1], 2) +
                       pow(this->lidarPose.p[2] - this->geo.prev_p[2], 2) );

  // difference in rotation using SLERP for shortest angle
  Eigen::Quaternionf dq;

  if (this->lidarPose.q.dot(this->geo.prev_q) < 0.) {
    Eigen::Quaternionf lq = this->geo.prev_q;
    lq.w() *= -1.; lq.x() *= -1.; lq.y() *= -1.; lq.z() *= -1.;
    dq = this->lidarPose.q * lq.inverse();
  } else {
    dq = this->lidarPose.q * this->geo.prev_q.inverse();
  }

  double dq_rad = 2. * atan2(sqrt( pow(dq.x(), 2) + pow(dq.y(), 2) + pow(dq.z(), 2) ), dq.w());
  double dq_deg = dq_rad * (180.0/M_PI);
  this->geo.dq_deg = abs(dq_deg);

}

void vectr_slam::OdomNode::computeMetrics() {
  this->computeSpaciousness();
  this->computeDensity();
}

void vectr_slam::OdomNode::computeSpaciousness() {

  // compute range of points
  std::vector<float> ds;

  for (int i = 0; i <= this->original_scan->points.size(); i++) {
    float d = std::sqrt(pow(this->original_scan->points[i].x, 2) +
                        pow(this->original_scan->points[i].y, 2));
    ds.push_back(d);
  }

  // median
  std::nth_element(ds.begin(), ds.begin() + ds.size()/2, ds.end());
  float median_curr = ds[ds.size()/2];
  static float median_prev = median_curr;
  float median_lpf = 0.9*median_prev + 0.1*median_curr;
  median_prev = median_lpf;

  // push
  this->metrics.spaciousness.push_back( median_lpf );

}

void vectr_slam::OdomNode::computeDensity() {

  float density;

  if (!this->geo.first_opt_done) {
    density = 0.;
  } else {
    density = this->gicp.source_density_;
  }

  static float density_prev = density;
  float density_lpf = 0.9*density_prev + 0.1*density;
  density_prev = density_lpf;

  this->metrics.density.push_back( density_lpf );

}

void vectr_slam::OdomNode::computeDegeneracy() {
  // grab Hessian
  Eigen::Matrix<double, 6, 6> H = this->gicp.getFinalHessian();

  // extract hessian components
  Eigen::Matrix3d Att = H.block(3,3,6,6);

  // compute eigenvalues for translation submatrix
  Eigen::JacobiSVD<Eigen::Matrix3d> svd(Att, Eigen::ComputeFullU);

  Eigen::Vector3d degen_components_tt = pow(this->metrics.spaciousness.back(), 2)
                                      * (svd.singularValues() * sqrt(this->gicp.source_density_)).cwiseInverse();
  
  this->lidar_cov_pos = svd.matrixU() * degen_components_tt.asDiagonal() * svd.matrixU().transpose();

  double max_degen_tt = degen_components_tt.maxCoeff();
  double sqrt_max_degen_tt = sqrt(max_degen_tt);
  this->metrics.degeneracy.translation.push_back( sqrt_max_degen_tt );

  // keep track of the degeneracy from the closest approach to the currently closest keframe
  int closest_keyframe_idx = -1;
  float closest_keyframe_sq_dist = std::numeric_limits<float>::infinity();
  for (int k : this->registered_submap_indices) {
    float sq_dist = (this->state.p - this->keyframes[k].first.first).squaredNorm();
    if (sq_dist < closest_keyframe_sq_dist) {
      closest_keyframe_idx = k;
      closest_keyframe_sq_dist = sq_dist;
    }
  }

  if (closest_keyframe_idx != this->metrics.keyframes.closest_keyframe_idx) {
    this->metrics.keyframes.closest_keyframe_idx = closest_keyframe_idx;
    this->metrics.keyframes.closest_keyframe_sq_dist = std::numeric_limits<float>::infinity();
  }

  if (closest_keyframe_sq_dist < this->metrics.keyframes.closest_keyframe_sq_dist) {
    this->metrics.keyframes.closest_keyframe_sq_dist = closest_keyframe_sq_dist;
    this->metrics.keyframes.degeneracy_near_keyframe = this->metrics.degeneracy.translation.back();
  }

}

void vectr_slam::OdomNode::computeOverlap() {
  this->voxel_map_mtx.lock();
  auto voxel_maps = this->keyframe_voxel_maps;
  this->voxel_map_mtx.unlock();

  this->keyframes_mutex.lock();
  auto kf = this->keyframes;
  this->keyframes_mutex.unlock();

  pcl::PointCloud<PointType>::Ptr current_scan_ = std::make_shared<pcl::PointCloud<PointType>>(*this->current_scan);
  int num_scan_pts = current_scan_->points.size();

  int num_keyframes = this->num_processed_keyframes;
  this->metrics.overlap.clear();
  this->metrics.overlap.resize(num_keyframes);
  auto overlap = this->metrics.overlap;

  // only use keyframes within distance threshold
  std::vector<int> relevant_keyframes;
  for (int k = 0; k < num_keyframes; k++) {
    float dist = sqrt(pow(this->state.p[0]-kf[k].first.first[0],2)     // dx
                      + pow(this->state.p[1]-kf[k].first.first[1],2)   // dy
                      + pow(this->state.p[2]-kf[k].first.first[2],2)); // dz

    if (dist <= this->metrics_thresh_dist_) {
      relevant_keyframes.push_back(k);
    }
    else { overlap[k] = 0; }
  }

  // calculate num_correspondences between current scan and all relevant keyframes
  int num_correspondences[relevant_keyframes.size()] = {0};
  std::vector<int> k_indices;
  std::vector<float> k_sq_dists;

  #pragma omp parallel for num_threads(this->num_threads_) collapse(2) private(k_indices, k_sq_dists)
  for (int x=0; x < relevant_keyframes.size(); x++) {
    for (int i = 0; i < num_scan_pts; i++) {

      PointType pt;
      pt.getVector4fMap() = current_scan_->at(i).getVector4fMap();

      auto& map = voxel_maps[relevant_keyframes[x]];

      auto it = map->find(pointToHash(pt));
      if (it != map->end()) {
#pragma omp atomic
        ++num_correspondences[x];
      }
    }
  }

  // update connectivity matrix if current scan is a keyframe
  for (int x=0; x < relevant_keyframes.size(); x++) {
    int k = relevant_keyframes[x];

    int overlap_pts = num_correspondences[x];
    auto num_kf_pts = kf[k].second->points.size();

    int total = (num_scan_pts - overlap_pts) + (num_kf_pts - overlap_pts) + overlap_pts;
    double intersection_over_union = static_cast<double>(overlap_pts) / static_cast<double>(total);

    overlap[k] = intersection_over_union;
  }

  this->metrics.overlap = overlap;

  // grab only overlapping keyframes
  std::vector<double> overlapping_keyframes;
  std::vector<int> overlapping_keyframes_idx;
  for (int i=0; i < num_keyframes; i++) {
    if (this->metrics.overlap[i] > this->submap_overlap_thresh_) {
      overlapping_keyframes.push_back(this->metrics.overlap[i]);
      overlapping_keyframes_idx.push_back(i);
    }
  }

  // get only keyframes greater or equal to the kth largest overlap
  sort(this->metrics.overlap.begin(), this->metrics.overlap.end());
  double kth_element;
  if (this->metrics.overlap.size() < this->submap_max_keyframes_) {
    kth_element = this->metrics.overlap.front();
  } else {
    kth_element = this->metrics.overlap[this->metrics.overlap.size() - this->submap_max_keyframes_];
  }

  for (int i = 0; i < overlapping_keyframes.size(); ++i) {
    if (overlapping_keyframes[i] >= kth_element)
      this->submap_kf_idx_curr.push_back(overlapping_keyframes_idx[i]);
  }

  // guarantee that at least the nearest keyframe is added to the submap
  int nearest = this->getNearestKeyframe();
  this->submap_kf_idx_curr.push_back(nearest);

  // unique keyframes
  auto vec = this->submap_kf_idx_curr;
  std::sort( vec.begin(), vec.end() );
  vec.erase( std::unique( vec.begin(), vec.end() ), vec.end() );
  this->submap_kf_idx_curr = vec;

  // number of overlapping
  this->metrics.num_overlap = this->submap_kf_idx_curr.size();

}

void vectr_slam::OdomNode::computeConnectivity() {

  auto kf = this->keyframes;
  auto voxel_maps = this->keyframe_voxel_maps;

  int num_keyframes = this->num_processed_keyframes;
  pcl::PointCloud<PointType>::ConstPtr keyframe_scan = kf[num_keyframes-1].second;

  int num_scan_pts = keyframe_scan->points.size();

  // expand connectivity matrix
  this->metrics.connectivity.conservativeResizeLike(Eigen::MatrixXf::Zero(num_keyframes, num_keyframes));
  auto conn_mat = this->metrics.connectivity;

  // only use keyframes within distance threshold
  std::vector<int> relevant_keyframes;
  for (int k = 0; k < num_keyframes; k++) {
    float dist = sqrt(pow(this->state.p[0]-kf[k].first.first[0],2)     // dx
                      + pow(this->state.p[1]-kf[k].first.first[1],2)   // dy
                      + pow(this->state.p[2]-kf[k].first.first[2],2)); // dz

    if (dist <= this->metrics_thresh_dist_) {
      relevant_keyframes.push_back(k);
    }
  }

  // calculate num_correspondences between keyframe and all relevant keyframes
  int num_correspondences[relevant_keyframes.size()] = {0};
  std::vector<int> k_indices;
  std::vector<float> k_sq_dists;

#pragma omp parallel for num_threads(this->num_threads_) collapse(2) private(k_indices, k_sq_dists)
  for (int x=0; x < relevant_keyframes.size(); x++) {
    for (int i = 0; i < num_scan_pts; i++) {

      PointType pt;
      pt.getVector4fMap() = keyframe_scan->at(i).getVector4fMap();

      auto& map = voxel_maps[relevant_keyframes[x]];

      auto it = map->find(pointToHash(pt));
      if (it != map->end()) {
#pragma omp atomic
        ++num_correspondences[x];
      }
    }
  }

  // update connectivity matrix if current scan is a keyframe
  for (int x=0; x < relevant_keyframes.size(); x++) {
    int k = relevant_keyframes[x];

    int overlap_pts = num_correspondences[x];
    auto num_kf_pts = kf[k].second->points.size();

    int total = (num_scan_pts - overlap_pts) + (num_kf_pts - overlap_pts) + overlap_pts;
    double intersection_over_union = static_cast<double>(overlap_pts) / static_cast<double>(total);

    conn_mat(num_keyframes-1, k) = intersection_over_union;
  }

  this->metrics.connectivity = conn_mat;

}

void vectr_slam::OdomNode::setAdaptiveParams() {

  // Spaciousness
  float sp = this->metrics.spaciousness.back();

  if (sp < 0.5) { sp = 0.5; }
  if (sp > 5.0) { sp = 5.0; }

  this->keyframe_thresh_dist_ = sp;

  // Density
  float den = sqrt(this->metrics.density.back()) * 5;

  if (den < 0.5*this->gicp_max_corr_dist_) { den = 0.5*this->gicp_max_corr_dist_; }
  if (den > 2.0*this->gicp_max_corr_dist_) { den = 2.0*this->gicp_max_corr_dist_; }

  if (sp < 5.0) { den = 0.5*this->gicp_max_corr_dist_; };
  if (sp > 5.0) { den = 2.0*this->gicp_max_corr_dist_; };

  this->gicp.setMaxCorrespondenceDistance(den);

}

void vectr_slam::OdomNode::buildSubmap(State vehicle_state) {

  // clear vector of keyframe indices to use for submap
  this->submap_kf_idx_curr.clear();

  // compute overlap with map
  this->computeOverlap();

  bool submap_dirty = false;

  this->keyframes_mutex.lock();
  for (auto k : this->submap_kf_idx_curr) {
    if (this->keyframes_dirty[k].second) {
      submap_dirty = true;
      break;
    }
  }
  this->keyframes_mutex.unlock();

  // check if submap has changed from previous iteration
  if (this->submap_kf_idx_curr != this->submap_kf_idx_prev || submap_dirty) {

    this->submap_hasChanged = true;

    // Pause to prevent stealing resources from the main loop if it is running.
    this->pauseSubmapBuildIfNeeded();

    // reinitialize submap cloud and normals
    pcl::PointCloud<PointType>::Ptr submap_cloud_ = std::make_shared<pcl::PointCloud<PointType>>();
    std::shared_ptr<nano_gicp::CovarianceList> submap_normals_ (std::make_shared<nano_gicp::CovarianceList>());

    // build submap
    for (auto k : this->submap_kf_idx_curr) {

      std::unique_lock<decltype(this->keyframes_mutex)> lock(this->keyframes_mutex);

      if (this->keyframes_dirty[k].first) {

        Eigen::Matrix4f T = this->keyframe_transformations[k];
        Eigen::Matrix4d Td = T.cast<double>();

        // transform keyframe point clouds according to pose graph correction
        pcl::PointCloud<PointType>::Ptr updated_keyframe_cloud = std::make_shared<pcl::PointCloud<PointType>>();
        pcl::transformPointCloud (*this->keyframes_untransformed[k].first, *updated_keyframe_cloud, T);
        this->keyframes[k].second = updated_keyframe_cloud;

        // transform keyframe normals according to pose graph correction
        std::shared_ptr<nano_gicp::CovarianceList> updated_keyframe_normals
          (std::make_shared<nano_gicp::CovarianceList>(this->keyframes_untransformed[k].second->size()));
        std::transform(this->keyframes_untransformed[k].second->begin(), this->keyframes_untransformed[k].second->end(), updated_keyframe_normals->begin(),
                      [&Td](Eigen::Matrix4d cov) { return Td * cov * Td.transpose(); });
        this->keyframe_normals[k] = updated_keyframe_normals;

        std::shared_ptr<std::unordered_map<uint64_t, int>> voxel_map =
            std::make_shared<std::unordered_map<uint64_t, int>>();

        for (const auto& point : updated_keyframe_cloud->points) {
          (*voxel_map)[pointToHash(point)]++;
        }

        this->voxel_map_mtx.lock();
        this->keyframe_voxel_maps[k] = voxel_map;
        this->voxel_map_mtx.unlock();

        this->keyframes_dirty[k].first = false;

      }

      this->keyframes_dirty[k].second = false;

      // create current submap cloud
      *submap_cloud_ += *this->keyframes[k].second;

      // grab corresponding submap cloud's normals
      submap_normals_->insert( std::end(*submap_normals_),
          std::begin(*(this->keyframe_normals[k])), std::end(*(this->keyframe_normals[k])) );
    }

    this->submap_cloud = submap_cloud_;
    this->submap_normals = submap_normals_;

    // Pause to prevent stealing resources from the main loop if it is running.
    this->pauseSubmapBuildIfNeeded();

    this->gicp_temp.setInputTarget(this->submap_cloud);
    this->submap_kdtree = this->gicp_temp.target_kdtree_;

    this->submap_kf_idx_prev = this->submap_kf_idx_curr;
  }

  this->publishSubmap();

}

void vectr_slam::OdomNode::buildKeyframesAndSubmap(State vehicle_state) {

  // transform the new keyframe(s) and associated covariance list(s)
  std::unique_lock<decltype(this->keyframes_mutex)> lock(this->keyframes_mutex);

  for (int i = this->num_processed_keyframes; i < this->keyframes.size(); i++) {

    pcl::PointCloud<PointType>::ConstPtr raw_keyframe = this->keyframes[i].second;
    std::shared_ptr<const nano_gicp::CovarianceList> raw_covariances = this->keyframe_normals[i];
    Eigen::Matrix4f T = this->keyframe_transformations[i];
    lock.unlock();

    Eigen::Matrix4d Td = T.cast<double>();

    pcl::PointCloud<PointType>::Ptr transformed_keyframe = std::make_shared<pcl::PointCloud<PointType>>();
    pcl::transformPointCloud (*raw_keyframe, *transformed_keyframe, T);

    std::shared_ptr<nano_gicp::CovarianceList> transformed_covariances
      (std::make_shared<nano_gicp::CovarianceList>(raw_covariances->size()));
    std::transform(raw_covariances->begin(), raw_covariances->end(), transformed_covariances->begin(),
                   [&Td](Eigen::Matrix4d cov) { return Td * cov * Td.transpose(); });

    ++this->num_processed_keyframes;

    std::shared_ptr<std::unordered_map<uint64_t, int>> voxel_map =
        std::make_shared<std::unordered_map<uint64_t, int>>();

    for (const auto& point : transformed_keyframe->points) {
      (*voxel_map)[pointToHash(point)]++;
    }

    this->voxel_map_mtx.lock();
    this->keyframe_voxel_maps[i] = voxel_map;
    this->voxel_map_mtx.unlock();

    lock.lock();
    this->keyframes[i].second = transformed_keyframe;
    this->keyframe_normals[i] = transformed_covariances;

    this->computeConnectivity();

  }

  lock.unlock();

  // Send keyframe pose, keyframe cloud, and connectivity matrix to map node if keyframe
  int conn_size = this->metrics.connectivity.rows();
  for (int i = this->num_published_keyframes; i < conn_size; i++) {

    lock.lock();

    // this->publish_keyframe_data_thread =
    //   std::thread( &vectr_slam::OdomNode::publishOdom2Map, this,
    //       this->keyframes[i], this->keyframes_raw[i], this->keyframe_pos_covs[i], this->keyframe_submap_indices[i],
    //       this->keyframe_timestamps[i], this->metrics.connectivity, i+1);
    // this->publish_keyframe_data_thread.detach();
    this->publishOdom2Map(this->keyframes[i], this->keyframes_raw[i], this->keyframe_pos_covs[i], this->keyframe_submap_indices[i],
                          this->keyframe_timestamps[i], this->metrics.connectivity, i+1);

    lock.unlock();

    ++this->num_published_keyframes;

  }

  // Pause to prevent stealing resources from the main loop if it is running.
  this->pauseSubmapBuildIfNeeded();

  // Build submap for scan-to-map matching
  this->buildSubmap(vehicle_state);

}

void vectr_slam::OdomNode::pauseSubmapBuildIfNeeded() {
  std::unique_lock<decltype(this->main_loop_running_mutex)> lock(this->main_loop_running_mutex);
  this->submap_build_cv.wait(lock, [this]{ return !this->main_loop_running; });
}

void vectr_slam::OdomNode::debug() {

  // Total length traversed
  double length_traversed = 0.;
  Eigen::Vector3f p_curr = Eigen::Vector3f(0., 0., 0.);
  Eigen::Vector3f p_prev = Eigen::Vector3f(0., 0., 0.);
  for (const auto& t : this->trajectory) {
    if (p_prev == Eigen::Vector3f(0., 0., 0.)) {
      p_prev = t.first;
      continue;
    }
    p_curr = t.first;
    double l = sqrt(pow(p_curr[0] - p_prev[0], 2) + pow(p_curr[1] - p_prev[1], 2) + pow(p_curr[2] - p_prev[2], 2));

    if (l >= 0.1) {
      length_traversed += l;
      p_prev = p_curr;
    }
  }
  this->length_traversed = length_traversed;

  // Average computation time
  double avg_comp_time =
    std::accumulate(this->comp_times.begin(), this->comp_times.end(), 0.0) / this->comp_times.size();

  // Average sensor rates
  int win_size = 100;
  double avg_imu_rate;
  double avg_lidar_rate;
  if (this->imu_rates.size() < win_size) {
    avg_imu_rate =
      std::accumulate(this->imu_rates.begin(), this->imu_rates.end(), 0.0) / this->imu_rates.size();
  } else {
    avg_imu_rate =
      std::accumulate(this->imu_rates.end()-win_size, this->imu_rates.end(), 0.0) / win_size;
  }
  if (this->lidar_rates.size() < win_size) {
    avg_lidar_rate =
      std::accumulate(this->lidar_rates.begin(), this->lidar_rates.end(), 0.0) / this->lidar_rates.size();
  } else {
    avg_lidar_rate =
      std::accumulate(this->lidar_rates.end()-win_size, this->lidar_rates.end(), 0.0) / win_size;
  }

  // RAM Usage
  double vm_usage = 0.0;
  double resident_set = 0.0;
  std::ifstream stat_stream("/proc/self/stat", std::ios_base::in); //get info from proc directory
  std::string pid, comm, state, ppid, pgrp, session, tty_nr;
  std::string tpgid, flags, minflt, cminflt, majflt, cmajflt;
  std::string utime, stime, cutime, cstime, priority, nice;
  std::string num_threads, itrealvalue, starttime;
  unsigned long vsize;
  long rss;
  stat_stream >> pid >> comm >> state >> ppid >> pgrp >> session >> tty_nr
              >> tpgid >> flags >> minflt >> cminflt >> majflt >> cmajflt
              >> utime >> stime >> cutime >> cstime >> priority >> nice
              >> num_threads >> itrealvalue >> starttime >> vsize >> rss; // don't care about the rest
  stat_stream.close();
  long page_size_kb = sysconf(_SC_PAGE_SIZE) / 1024; // for x86-64 is configured to use 2MB pages
  vm_usage = vsize / 1024.0;
  resident_set = rss * page_size_kb;

  // CPU Usage
  struct tms timeSample;
  clock_t now;
  double cpu_percent;
  now = times(&timeSample);
  if (now <= this->lastCPU || timeSample.tms_stime < this->lastSysCPU ||
      timeSample.tms_utime < this->lastUserCPU) {
      cpu_percent = -1.0;
  } else {
      cpu_percent = (timeSample.tms_stime - this->lastSysCPU) + (timeSample.tms_utime - this->lastUserCPU);
      cpu_percent /= (now - this->lastCPU);
      cpu_percent /= this->numProcessors;
      cpu_percent *= 100.;
  }
  this->lastCPU = now;
  this->lastSysCPU = timeSample.tms_stime;
  this->lastUserCPU = timeSample.tms_utime;
  this->cpu_percents.push_back(cpu_percent);
  double avg_cpu_usage =
    std::accumulate(this->cpu_percents.begin(), this->cpu_percents.end(), 0.0) / this->cpu_percents.size();

  // Publish to ROS
  this->vectr_slam.info.header.stamp = this->imu_stamp;
  this->vectr_slam.info.header.frame_id = this->odom_frame;
  this->vectr_slam.info.version = this->version_;
  this->vectr_slam.info.cpu_info = this->cpu_type + " x " + std::to_string(this->numProcessors);

  Eigen::Vector3f grav_vec = this->imuPose.q.inverse()._transformVector(this->state.grav);
  this->vectr_slam.sensor.imu.angular_velocity.x = this->imu_meas.ang_vel[0];
  this->vectr_slam.sensor.imu.angular_velocity.y = this->imu_meas.ang_vel[1];
  this->vectr_slam.sensor.imu.angular_velocity.z = this->imu_meas.ang_vel[2];
  this->vectr_slam.sensor.imu.linear_acceleration.x = this->imu_meas.lin_accel[0] - this->state.b.accel[0] - grav_vec[0];
  this->vectr_slam.sensor.imu.linear_acceleration.y = this->imu_meas.lin_accel[1] - this->state.b.accel[1] - grav_vec[1];
  this->vectr_slam.sensor.imu.linear_acceleration.z = this->imu_meas.lin_accel[2] - this->state.b.accel[2] - grav_vec[2];
  this->vectr_slam.sensor.imu_pose.position.x = this->imuPose.p[0];
  this->vectr_slam.sensor.imu_pose.position.y = this->imuPose.p[1];
  this->vectr_slam.sensor.imu_pose.position.z = this->imuPose.p[2];
  this->vectr_slam.sensor.imu_pose.orientation.w = this->imuPose.q.w();
  this->vectr_slam.sensor.imu_pose.orientation.x = this->imuPose.q.x();
  this->vectr_slam.sensor.imu_pose.orientation.y = this->imuPose.q.y();
  this->vectr_slam.sensor.imu_pose.orientation.z = this->imuPose.q.z();
  this->vectr_slam.sensor.lidar_pose.position.x = this->lidarPose_baselink.p[0];
  this->vectr_slam.sensor.lidar_pose.position.y = this->lidarPose_baselink.p[1];
  this->vectr_slam.sensor.lidar_pose.position.z = this->lidarPose_baselink.p[2];
  this->vectr_slam.sensor.lidar_pose.orientation.w = this->lidarPose_baselink.q.w();
  this->vectr_slam.sensor.lidar_pose.orientation.x = this->lidarPose_baselink.q.x();
  this->vectr_slam.sensor.lidar_pose.orientation.y = this->lidarPose_baselink.q.y();
  this->vectr_slam.sensor.lidar_pose.orientation.z = this->lidarPose_baselink.q.z();

  this->vectr_slam.state.pose.position.x = this->state_baselink.p[0];
  this->vectr_slam.state.pose.position.y = this->state_baselink.p[1];
  this->vectr_slam.state.pose.position.z = this->state_baselink.p[2];
  this->vectr_slam.state.pose.orientation.w = this->state_baselink.q.w();
  this->vectr_slam.state.pose.orientation.x = this->state_baselink.q.x();
  this->vectr_slam.state.pose.orientation.y = this->state_baselink.q.y();
  this->vectr_slam.state.pose.orientation.z = this->state_baselink.q.z();
  this->vectr_slam.state.twist_body.linear.x = this->state_baselink.v.lin.b[0];
  this->vectr_slam.state.twist_body.linear.y = this->state_baselink.v.lin.b[1];
  this->vectr_slam.state.twist_body.linear.z = this->state_baselink.v.lin.b[2];
  this->vectr_slam.state.twist_body.angular.x = this->state_baselink.v.ang.b[0];
  this->vectr_slam.state.twist_body.angular.y = this->state_baselink.v.ang.b[1];
  this->vectr_slam.state.twist_body.angular.z = this->state_baselink.v.ang.b[2];
  this->vectr_slam.state.twist_world.linear.x = this->state_baselink.v.lin.w[0];
  this->vectr_slam.state.twist_world.linear.y = this->state_baselink.v.lin.w[1];
  this->vectr_slam.state.twist_world.linear.z = this->state_baselink.v.lin.w[2];
  this->vectr_slam.state.twist_world.angular.x = this->state_baselink.v.ang.w[0];
  this->vectr_slam.state.twist_world.angular.y = this->state_baselink.v.ang.w[1];
  this->vectr_slam.state.twist_world.angular.z = this->state_baselink.v.ang.w[2];
  this->vectr_slam.state.gravity.x = this->state_baselink.grav[0];
  this->vectr_slam.state.gravity.y = this->state_baselink.grav[1];
  this->vectr_slam.state.gravity.z = this->state_baselink.grav[2];
  this->vectr_slam.state.accel_scale_x.x = this->state_baselink.s.accel(0,0);
  this->vectr_slam.state.accel_scale_x.y = this->state_baselink.s.accel(0,1);
  this->vectr_slam.state.accel_scale_x.z = this->state_baselink.s.accel(0,2);
  this->vectr_slam.state.accel_scale_y.x = this->state_baselink.s.accel(1,0);
  this->vectr_slam.state.accel_scale_y.y = this->state_baselink.s.accel(1,1);
  this->vectr_slam.state.accel_scale_y.z = this->state_baselink.s.accel(1,2);
  this->vectr_slam.state.accel_scale_z.x = this->state_baselink.s.accel(2,0);
  this->vectr_slam.state.accel_scale_z.y = this->state_baselink.s.accel(2,1);
  this->vectr_slam.state.accel_scale_z.z = this->state_baselink.s.accel(2,2);
  this->vectr_slam.state.accel_bias.x = this->state_baselink.b.accel[0];
  this->vectr_slam.state.accel_bias.y = this->state_baselink.b.accel[1];
  this->vectr_slam.state.accel_bias.z = this->state_baselink.b.accel[2];
  this->vectr_slam.state.gyro_bias.x = this->state_baselink.b.gyro[0];
  this->vectr_slam.state.gyro_bias.y = this->state_baselink.b.gyro[1];
  this->vectr_slam.state.gyro_bias.z = this->state_baselink.b.gyro[2];

  this->vectr_slam.metrics.elapsed_time = this->elapsed_time;
  this->vectr_slam.metrics.lidar_rate = avg_lidar_rate;
  this->vectr_slam.metrics.imu_rate = avg_imu_rate;
  this->vectr_slam.metrics.num_submap = this->submap_kf_idx_curr.size();
  this->vectr_slam.metrics.num_keyframes = this->keyframes.size();
  this->vectr_slam.metrics.num_loop_closures = this->num_loop_closures;
  this->vectr_slam.metrics.deskew_size = this->deskew_size;
  this->vectr_slam.metrics.prior_dp = this->imu_dp;
  this->vectr_slam.metrics.prior_dq = this->imu_dq_deg;
  this->vectr_slam.metrics.geo_dp = this->geo.dp;
  this->vectr_slam.metrics.geo_dq = this->geo.dq_deg;
  this->vectr_slam.metrics.distance_traveled = length_traversed;
  this->vectr_slam.metrics.distance_to_origin = sqrt(pow(this->state_baselink.p[0],2) +
                                                pow(this->state_baselink.p[1],2) +
                                                pow(this->state_baselink.p[2],2));
  this->vectr_slam.metrics.spaciousness = this->metrics.spaciousness.back();
  this->vectr_slam.metrics.density = this->metrics.density.back();
  this->vectr_slam.metrics.degeneracy = this->metrics.degeneracy.translation.back();
  this->vectr_slam.metrics.degeneracy_diff = abs(this->metrics.degeneracy.translation.back()
                                      - this->metrics.keyframes.degeneracy_near_keyframe)*1e3;
  
  this->vectr_slam.statistics.comp_time = this->comp_times.back()*1000.;
  this->vectr_slam.statistics.comp_time_avg = avg_comp_time*1000.;
  this->vectr_slam.statistics.comp_time_max = *std::max_element(this->comp_times.begin(), this->comp_times.end())*1000.;
  this->vectr_slam.statistics.cpu_load = cpu_percent;
  this->vectr_slam.statistics.cpu_load_avg = avg_cpu_usage;
  this->vectr_slam.statistics.cpu_load_max = *std::max_element(this->cpu_percents.begin(), this->cpu_percents.end());
  this->vectr_slam.statistics.num_cores = (cpu_percent/100.)*this->numProcessors;
  this->vectr_slam.statistics.num_cores_avg = (avg_cpu_usage/100.)*this->numProcessors;
  this->vectr_slam.statistics.num_cores_max = (*std::max_element(this->cpu_percents.begin(),
                                        this->cpu_percents.end())/100.) * this->numProcessors;
  this->vectr_slam.statistics.ram_allocation = resident_set/1000.;
  this->vectr_slam.statistics.virtual_memory = vm_usage/1000.;
  this->vectr_slam_pub->publish(this->vectr_slam);

  if (this->verbose_) {
    // Print to terminal
    printf("\033[2J\033[1;1H");

    std::cout << std::endl
              << "+-------------------------------------------------------------------+" << std::endl;
    std::cout << "|         Direct LiDAR-Inertial Odometry and Mapping v" << this->version_  << "         |"
              << std::endl;
    std::cout << "+-------------------------------------------------------------------+" << std::endl;

    std::time_t curr_time = this->scan_stamp;
    std::string asc_time = std::asctime(std::localtime(&curr_time)); asc_time.pop_back();
    std::cout << "| " << std::left << asc_time;
    std::cout << std::right << std::setfill(' ') << std::setw(42)
      << "Elapsed Time: " + to_string_with_precision(this->elapsed_time, 2) + " seconds "
      << "|" << std::endl;

    if ( !this->cpu_type.empty() ) {
      std::cout << "| " << std::left << std::setfill(' ') << std::setw(66)
        << this->cpu_type + " x " + std::to_string(this->numProcessors)
        << "|" << std::endl;
    }

    if (this->sensor == vectr_slam::SensorType::OUSTER) {
      std::cout << "| " << std::left << std::setfill(' ') << std::setw(66)
        << "Sensor Rates: Ouster @ " + to_string_with_precision(avg_lidar_rate, 2)
                                    + " Hz, IMU @ " + to_string_with_precision(avg_imu_rate, 2) + " Hz"
        << "|" << std::endl;
    } else if (this->sensor == vectr_slam::SensorType::VELODYNE) {
      std::cout << "| " << std::left << std::setfill(' ') << std::setw(66)
        << "Sensor Rates: Velodyne @ " + to_string_with_precision(avg_lidar_rate, 2)
                                      + " Hz, IMU @ " + to_string_with_precision(avg_imu_rate, 2) + " Hz"
        << "|" << std::endl;
    } else if (this->sensor == vectr_slam::SensorType::HESAI) {
      std::cout << "| " << std::left << std::setfill(' ') << std::setw(66)
        << "Sensor Rates: Hesai @ " + to_string_with_precision(avg_lidar_rate, 2)
                                      + " Hz, IMU @ " + to_string_with_precision(avg_imu_rate, 2) + " Hz"
        << "|" << std::endl;
    } else {
      std::cout << "| " << std::left << std::setfill(' ') << std::setw(66)
        << "Sensor Rates: LiDAR @ " + to_string_with_precision(avg_lidar_rate, 2)
                                    + " Hz, IMU @ " + to_string_with_precision(avg_imu_rate, 2) + " Hz"
        << "|" << std::endl;
    }

    std::cout << "|===================================================================|" << std::endl;

    std::cout << "| " << std::left << std::setfill(' ') << std::setw(66)
      << "Position     {W}  [xyz] :: " + to_string_with_precision(this->state_baselink.p[0], 4) + " "
                                  + to_string_with_precision(this->state_baselink.p[1], 4) + " "
                                  + to_string_with_precision(this->state_baselink.p[2], 4)
      << "|" << std::endl;
    std::cout << "| " << std::left << std::setfill(' ') << std::setw(66)
      << "Orientation  {W} [wxyz] :: " + to_string_with_precision(this->state_baselink.q.w(), 4) + " "
                                  + to_string_with_precision(this->state_baselink.q.x(), 4) + " "
                                  + to_string_with_precision(this->state_baselink.q.y(), 4) + " "
                                  + to_string_with_precision(this->state_baselink.q.z(), 4)
      << "|" << std::endl;
    std::cout << "| " << std::left << std::setfill(' ') << std::setw(66)
      << "Lin Velocity {R}  [xyz] :: " + to_string_with_precision(this->state_baselink.v.lin.b[0], 4) + " "
                                  + to_string_with_precision(this->state_baselink.v.lin.b[1], 4) + " "
                                  + to_string_with_precision(this->state_baselink.v.lin.b[2], 4)
      << "|" << std::endl;
    std::cout << "| " << std::left << std::setfill(' ') << std::setw(66)
      << "Ang Velocity {R}  [xyz] :: " + to_string_with_precision(this->state_baselink.v.ang.b[0], 4) + " "
                                  + to_string_with_precision(this->state_baselink.v.ang.b[1], 4) + " "
                                  + to_string_with_precision(this->state_baselink.v.ang.b[2], 4)
      << "|" << std::endl;
    std::cout << "| " << std::left << std::setfill(' ') << std::setw(66)
      << "Gravity      {W}  [xyz] :: " + to_string_with_precision(this->state_baselink.grav[0], 4) + " "
                                  + to_string_with_precision(this->state_baselink.grav[1], 4) + " "
                                  + to_string_with_precision(this->state_baselink.grav[2], 4)
      << "|" << std::endl;
    std::cout << "| " << std::left << std::setfill(' ') << std::setw(66)
      << "Accel Bias   {R}  [xyz] :: " + to_string_with_precision(this->state_baselink.b.accel[0], 8) + " "
                                  + to_string_with_precision(this->state_baselink.b.accel[1], 8) + " "
                                  + to_string_with_precision(this->state_baselink.b.accel[2], 8)
      << "|" << std::endl;
    std::cout << "| " << std::left << std::setfill(' ') << std::setw(66)
      << "Gyro Bias    {R}  [xyz] :: " + to_string_with_precision(this->state_baselink.b.gyro[0], 8) + " "
                                  + to_string_with_precision(this->state_baselink.b.gyro[1], 8) + " "
                                  + to_string_with_precision(this->state_baselink.b.gyro[2], 8)
      << "|" << std::endl;

    std::cout << "|                                                                   |" << std::endl;

    std::cout << "| " << std::left << std::setfill(' ') << std::setw(66)
      << "Distance Traveled  :: " + to_string_with_precision(length_traversed, 4) + "m"
      << "|" << std::endl;
    std::cout << "| " << std::left << std::setfill(' ') << std::setw(66)
      << "Distance to Origin :: [odom] "
        + to_string_with_precision( sqrt(pow(this->state_baselink.p[0]-this->odom_origin[0],2) +
                                        pow(this->state_baselink.p[1]-this->odom_origin[1],2) +
                                        pow(this->state_baselink.p[2]-this->odom_origin[2],2)), 4) + "m / "
        + "[map] " 
        + to_string_with_precision( sqrt(pow(this->state_baselink.p[0]-this->map_origin[0],2) +
                                        pow(this->state_baselink.p[1]-this->map_origin[1],2) +
                                        pow(this->state_baselink.p[2]-this->map_origin[2],2)), 4) + "m"
      << "|" << std::endl;

    std::cout << "|                                                                   |" << std::endl;

    double dgn = abs(this->metrics.degeneracy.translation.back() - this->metrics.keyframes.degeneracy_near_keyframe)*1e3;
    std::cout << "| " << std::left << std::setfill(' ') << std::setw(67)
      << "Registration :: kfs: " + std::to_string(this->metrics.num_overlap) + "/"
                                + std::to_string(this->keyframes.size()) + " / "
                                + "dskw: " + std::to_string(this->deskew_size) + " / "
                                + "corr: " + to_string_with_precision(this->imu_dp, 2) + "m, "
                                            + to_string_with_precision(this->imu_dq_deg, 2) + "°"
      << "|" << std::endl;
    std::cout << "| " << std::left << std::setfill(' ') << std::setw(66)
      << "Metrics      :: sp: " + to_string_with_precision(this->metrics.spaciousness.back(), 2) + "m / "
                    + "dn: " + to_string_with_precision(this->metrics.density.back(), 2) + "m / "
                    + "dgn: " + to_string_with_precision(dgn, 2) + "mm / "
                    + "lcs: " + std::to_string(this->num_loop_closures)
      << "|" << std::endl;

    std::cout << "|                                                                   |" << std::endl;

    std::cout << std::right << std::setprecision(2) << std::fixed;
    std::cout << "| Computation Time :: "
      << std::setfill(' ') << std::setw(6) << this->comp_times.back()*1000. << " ms    // Avg: "
      << std::setw(6) << avg_comp_time*1000. << " / Max: "
      << std::setw(6) << *std::max_element(this->comp_times.begin(), this->comp_times.end())*1000.
      << "     |" << std::endl;
    std::cout << "| Cores Utilized   :: "
      << std::setfill(' ') << std::setw(6) << (cpu_percent/100.) * this->numProcessors << " cores // Avg: "
      << std::setw(6) << (avg_cpu_usage/100.) * this->numProcessors << " / Max: "
      << std::setw(6) << (*std::max_element(this->cpu_percents.begin(), this->cpu_percents.end()) / 100.)
                        * this->numProcessors
      << "     |" << std::endl;
    std::cout << "| CPU Load         :: "
      << std::setfill(' ') << std::setw(6) << cpu_percent << " %     // Avg: "
      << std::setw(6) << avg_cpu_usage << " / Max: "
      << std::setw(6) << *std::max_element(this->cpu_percents.begin(), this->cpu_percents.end())
      << "     |" << std::endl;
    std::cout << "| " << std::left << std::setfill(' ') << std::setw(66)
      << "RAM Allocation   :: " + to_string_with_precision(resident_set/1000., 2) + " MB"
      << "|" << std::endl;

    std::cout << "+-------------------------------------------------------------------+" << std::endl;
  }

}

uint64_t vectr_slam::OdomNode::pointToHash(PointType point) const {
  int x = static_cast<int>(point.x / (this->gicp_max_corr_dist_ * 2.));
  int y = static_cast<int>(point.y / (this->gicp_max_corr_dist_ * 2.));
  int z = static_cast<int>(point.z / (this->gicp_max_corr_dist_ * 2.));

  // Pack x, y, z into 64 bits.
  // Assume coordinates fit into 21 bits each (±1 million range).
  uint64_t ux = static_cast<uint64_t>(x & 0x1FFFFF);  // 21 bits
  uint64_t uy = static_cast<uint64_t>(y & 0x1FFFFF);  // 21 bits
  uint64_t uz = static_cast<uint64_t>(z & 0x1FFFFF);  // 21 bits

  return (ux << 42) | (uy << 21) | uz;
}