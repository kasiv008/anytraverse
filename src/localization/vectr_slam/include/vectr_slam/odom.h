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

#include <queue>

// ROS
#include "rclcpp/rclcpp.hpp"
#include <std_msgs/msg/float64_multi_array.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose_array.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/static_transform_broadcaster.h>

// BOOST
#include <boost/format.hpp>
#include <boost/circular_buffer.hpp>
#include <boost/algorithm/string.hpp>
#include <boost/range/adaptor/indexed.hpp>
#include <boost/range/adaptor/adjacent_filtered.hpp>

// GTSAM
#include <gtsam/geometry/Pose3.h>
#include <gtsam/geometry/Rot3.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/ISAM2.h>
#include <gtsam/nonlinear/Values.h>
#include <gtsam/slam/PriorFactor.h>
#include <gtsam/slam/BetweenFactor.h>
#include <gtsam_unstable/nonlinear/IncrementalFixedLagSmoother.h>

// PCL
#include <pcl/filters/crop_box.h>
#include <pcl/filters/passthrough.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/filters/statistical_outlier_removal.h>
#include <pcl/io/pcd_io.h>
#include <pcl/surface/concave_hull.h>
#include <pcl/surface/convex_hull.h>
#include <pcl_conversions/pcl_conversions.h>

// VECTR_SLAM
#include <nano_gicp/nano_gicp.h>
#include <imu_est/AccelFactor.h>
#include <imu_est/GravityFactor.h>
#include <imu_est/YawFactor.h>
#include "vectr_slam/msg/vectr_slam.hpp"
#include "vectr_slam/msg/odom2_map.hpp"
#include "vectr_slam/msg/map2_odom.hpp"
#include "vectr_slam/srv/save_pcd.hpp"


class vectr_slam::OdomNode: public rclcpp::Node {

public:

  OdomNode();
  ~OdomNode();

  void start();

private:

  struct Pose;
  struct State;
  struct ImuMeas;
  struct AccelIntSym;

  typedef boost::circular_buffer<std::pair<ImuMeas, State>>::reverse_iterator ImuMeasIter;
  typedef std::vector<Eigen::Matrix4f, Eigen::aligned_allocator<Eigen::Matrix4f>> TransformList;

  void getParams();

  void publishPose();
  void publishToROS(pcl::PointCloud<PointType>::ConstPtr deskewed_cloud, Eigen::Matrix4f T_cloud,
                    pcl::PointCloud<PointType>::ConstPtr filtered_cloud, Pose pose,
                    std::vector<std::pair<std::pair<Eigen::Vector3f, Eigen::Quaternionf>,
                    pcl::PointCloud<PointType>::ConstPtr>> current_keyframes);
  void publishCloud(pcl::PointCloud<PointType>::ConstPtr deskewed_cloud, Eigen::Matrix4f T_cloud);
  void publishPath();
  void publishTransforms();
  void publishSubmap();
  void publishKeyframes(std::vector<std::pair<std::pair<Eigen::Vector3f, Eigen::Quaternionf>,
                        pcl::PointCloud<PointType>::ConstPtr>> current_keyframes);

  void publishOdom2Map(std::pair<std::pair<Eigen::Vector3f, Eigen::Quaternionf>,
                       pcl::PointCloud<PointType>::ConstPtr> kf,
                       pcl::PointCloud<PointType>::ConstPtr kf_raw,
                       Eigen::Matrix3d kf_pos_cov,
                       std::vector<int> kf_submap_indices,
                       rclcpp::Time timestamp,
                       Eigen::MatrixXf conn_mat, int dim);

  void getScanFromROS(const sensor_msgs::msg::PointCloud2::SharedPtr& pc);
  int getNearestKeyframe();
  double getFitnessScore();

  void preprocessPoints();
  void deskewPointcloud();

  void initializeVECTR_SLAM();
  void initializeInputTarget();

  void setInputSource();

  void callbackPointCloud(const sensor_msgs::msg::PointCloud2::SharedPtr pc);
  void callbackImu(const sensor_msgs::msg::Imu::SharedPtr imu);
  void callbackMap2Odom(const vectr_slam::msg::Map2Odom& data);

  void updateDirtyKeyframes();

  void getNextPose();

  void updateBaselinkState();

  Eigen::Vector3f correctAccel(Eigen::Vector3f a_raw, Eigen::Quaternionf q);
  sensor_msgs::msg::Imu::SharedPtr transformImu(const sensor_msgs::msg::Imu::SharedPtr& imu);
  bool imuMeasFromTimeRange(double start_time, double end_time,
                            ImuMeasIter& begin_imu_it, ImuMeasIter& end_imu_it);
  std::pair<TransformList, std::vector<Eigen::Vector3f>>
    integrateImu(double start_time, Eigen::Quaternionf q_init, Eigen::Vector3f p_init, Eigen::Vector3f v_init,
                 const std::vector<double>& sorted_timestamps);
  std::pair<TransformList, std::vector<Eigen::Vector3f>>
    integrateImuFromTime(double start_time, Eigen::Quaternionf q_init, Eigen::Vector3f p_init, Eigen::Vector3f v_init,
                         const std::vector<double>& sorted_timestamps, ImuMeasIter begin_imu_it, ImuMeasIter end_imu_it);
  std::pair<TransformList, std::vector<Eigen::Vector3f>>
    integrateImuFromMeas(Eigen::Quaternionf q_init, Eigen::Vector3f p_init, Eigen::Vector3f v_init,
                         const std::vector<double>& sorted_timestamps, ImuMeasIter begin_imu_it, ImuMeasIter end_imu_it);

  void testInertialTracking();

  void integrateAccelMeasSymbolic(const ImuMeas& f1, const ImuMeas& f2, Eigen::Quaternionf q1, Eigen::Quaternionf q2, AccelIntSym& dp_sym, AccelIntSym& v_sym, double t_start, double t_end);
  std::pair<AccelIntSym, AccelIntSym> integrateAccelSymbolic(double t_a, double t_b, Eigen::Quaternionf q_a);
  void updateImuFactorGraphs();
  void updateImuEstimates();

  void propagateGICP();
  void propagateState();
  void updateState();
  void updateKeyframes();

  void computeImuDeviation();
  void computeGeoDeviation();

  void computeMetrics();
  void computeSpaciousness();
  void computeDensity();
  void computeDegeneracy();
  void computeOverlap();
  void computeConnectivity();

  void setAdaptiveParams();

  void buildSubmap(State vehicle_state);
  void buildKeyframesAndSubmap(State vehicle_state);
  void pauseSubmapBuildIfNeeded();

  uint64_t pointToHash(PointType point) const;

  void debug();

  rclcpp::TimerBase::SharedPtr publish_timer;

  // Subscribers
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr lidar_sub;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub;
  rclcpp::CallbackGroup::SharedPtr lidar_cb_group, imu_cb_group;

  rclcpp::Subscription<vectr_slam::msg::Map2Odom>::SharedPtr map2odom_sub;
  rclcpp::CallbackGroup::SharedPtr map2odom_cb_group;

  // Publishers
  rclcpp::Publisher<vectr_slam::msg::VectrSlam>::SharedPtr vectr_slam_pub;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_pub;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr submap_pub;
  rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr kf_pose_pub;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr deskewed_pub;

  rclcpp::Publisher<vectr_slam::msg::Odom2Map>::SharedPtr odom2map_pub;

  // TF
  std::shared_ptr<tf2_ros::TransformBroadcaster> br;

  // ROS Msgs
  vectr_slam::msg::VectrSlam vectr_slam;
  nav_msgs::msg::Path path_ros;

  // Flags
  std::atomic<bool> vectr_slam_initialized;
  std::atomic<bool> first_valid_scan;
  std::atomic<bool> first_imu_received;
  std::atomic<bool> imu_calibrated;
  std::atomic<bool> submap_hasChanged;
  std::atomic<bool> deskew_status;
  std::atomic<int> deskew_size;

  // Threads
  std::thread kf_update_thread;
  std::thread publish_thread;
  std::thread publish_keyframe_data_thread;
  std::thread metrics_thread;
  std::thread debug_thread;

  // Trajectory
  std::vector<std::pair<Eigen::Vector3f, Eigen::Quaternionf>> trajectory;
  double length_traversed;

  // Keyframes
  std::vector<std::pair<std::pair<Eigen::Vector3f, Eigen::Quaternionf>,
                        pcl::PointCloud<PointType>::ConstPtr>> keyframes;
  std::vector<std::pair<bool, bool>> keyframes_dirty; // (keyframe dirty, submap dirty)
  std::vector<pcl::PointCloud<PointType>::ConstPtr> keyframes_raw;
  std::vector<std::pair<pcl::PointCloud<PointType>::ConstPtr, std::shared_ptr<const nano_gicp::CovarianceList>>> keyframes_untransformed;
  std::vector<rclcpp::Time> keyframe_timestamps;
  std::vector<std::shared_ptr<const nano_gicp::CovarianceList>> keyframe_normals;
  std::vector<std::shared_ptr<std::unordered_map<uint64_t, int>>>
      keyframe_voxel_maps;
  TransformList keyframe_transformations;
  TransformList keyframe_priors;
  std::vector<Eigen::Matrix3d> keyframe_pos_covs;
  std::vector<std::vector<int>> keyframe_submap_indices;
  std::mutex keyframes_mutex;
  std::mutex voxel_map_mtx;

  // Sensor Type
  vectr_slam::SensorType sensor;

  // Frames
  std::string map_frame;
  std::string odom_frame;
  std::string baselink_frame;
  std::string lidar_frame;
  std::string imu_frame;

  // Preprocessing
  pcl::CropBox<PointType> crop;
  pcl::PassThrough<PointType> pass;
  pcl::VoxelGrid<PointType> voxel;

  // Point Clouds
  pcl::PointCloud<PointType>::ConstPtr original_scan;
  pcl::PointCloud<PointType>::ConstPtr deskewed_scan;
  pcl::PointCloud<PointType>::ConstPtr current_scan;
  std::shared_ptr<const nano_gicp::CovarianceList> current_normals;

  // Keyframes
  pcl::PointCloud<PointType>::ConstPtr keyframe_cloud;
  std::atomic<int> num_processed_keyframes;
  int num_published_keyframes;

  // Submap
  pcl::PointCloud<PointType>::ConstPtr submap_cloud;
  std::shared_ptr<const nano_gicp::CovarianceList> submap_normals;
  std::shared_ptr<const nanoflann::KdTreeFLANN<PointType>> submap_kdtree;

  std::vector<int> submap_kf_idx_curr;
  std::vector<int> submap_kf_idx_prev;
  std::vector<int> registered_submap_indices;

  bool new_submap_is_ready;
  std::future<void> submap_future;
  std::condition_variable submap_build_cv;
  bool main_loop_running;
  std::mutex main_loop_running_mutex;

  // Timestamps
  rclcpp::Time scan_header_stamp;
  double scan_stamp;
  double prev_scan_stamp;
  double scan_dt;
  std::vector<double> comp_times;
  std::vector<double> imu_rates;
  std::vector<double> lidar_rates;

  double first_scan_stamp;
  double elapsed_time;

  // GICP
  nano_gicp::NanoGICP<PointType, PointType> gicp;
  nano_gicp::NanoGICP<PointType, PointType> gicp_temp;

  // Transformations
  Eigen::Matrix4f T, T_prior, T_corr;
  Eigen::Quaternionf q_final;

  Eigen::Vector3f odom_origin;
  Eigen::Vector3f map_origin;

  int num_loop_closures;

  struct Extrinsics {
    struct SE3 {
      Eigen::Vector3f t;
      Eigen::Matrix3f R;
    };
    SE3 baselink2imu;
    SE3 baselink2lidar;
    Eigen::Matrix4f baselink2lidar_T;
  }; Extrinsics extrinsics;

  // IMU
  rclcpp::Time imu_stamp;
  double first_imu_stamp;
  double prev_imu_stamp;
  double imu_dp, imu_dq_deg;

  struct ImuMeas {
    uint32_t id;
    double stamp;
    double dt; // defined as the difference between the current and the previous measurement
    Eigen::Vector3f ang_vel;
    Eigen::Vector3f lin_accel;
  }; ImuMeas imu_meas;

  boost::circular_buffer<std::pair<ImuMeas, State>> imu_buffer;
  std::mutex mtx_imu;
  std::condition_variable cv_imu_stamp;

  static bool comparatorImu(ImuMeas m1, ImuMeas m2) {
    return (m1.stamp < m2.stamp);
  };

  // Geometric Observer
  struct Geo {
    bool first_opt_done;
    std::mutex mtx;
    double dp;
    double dq_deg;
    Eigen::Vector3f prev_p;
    Eigen::Quaternionf prev_q;
    Eigen::Vector3f prev_vel;
  }; Geo geo;

  // State Vector
  struct ImuBias {
    Eigen::Vector3f gyro;
    Eigen::Vector3f accel;
  };

  struct ImuScale {
    Eigen::Matrix3f accel;
  };

  struct Frames {
    Eigen::Vector3f b;
    Eigen::Vector3f w;
  };

  struct Velocity {
    Frames lin;
    Frames ang;
  };

  struct State {
    Eigen::Vector3f p; // position in world frame
    Eigen::Quaternionf q; // orientation in world frame
    Velocity v;
    Eigen::Vector3f a_lin_w;
    ImuBias b; // imu biases in body frame
    ImuScale s; // imu scale in body frame
    Eigen::Vector3f grav;
  }; State state;

  struct Pose {
    Eigen::Vector3f p; // position in world frame
    Eigen::Quaternionf q; // orientation in world frame
  };
  Pose lidarPose;
  Pose lidarPosePrev;
  Pose imuPose;

  State state_baselink;
  Pose lidarPose_baselink;

  std::queue<std::tuple<Pose, Eigen::Vector3f, double, State>> lidarPoses;

  Eigen::Matrix3d lidar_cov_pos;

  // IMU Header sequence number has been deprecated in ROS2
  // So instead of directly getting this sequence number from imu msg header,
  //    we now manually keep track of it. This is not a good practice
  //    but as of now it is the easiest work around
  uint32_t imu_header_seq;

  // IMU intrinsic & gravity estimation
  struct AccelIntSym {
    AccelIntSym(bool include_v_init = false) {
      scale_coeff = Eigen::Matrix<double, 3, 9>::Zero();
      bias_coeff = Eigen::Matrix<double, 3, 3>::Zero();
      gravity_coeff = Eigen::Matrix<double, 3, 3>::Zero();
      v_init_coeff = include_v_init ? 1.0 : 0.0;

      idx_offset = -1;
    }

    AccelIntSym(Eigen::Vector3d a_meas, Eigen::Quaternionf q, int idx) {
      Eigen::Matrix3d rot (q.toRotationMatrix().cast<double>());
      scale_coeff = Eigen::Matrix<double, 3, 9>::Zero();
      scale_coeff.block<1, 3>(0, 0) = a_meas;
      scale_coeff.block<1, 3>(1, 3) = a_meas;
      scale_coeff.block<1, 3>(2, 6) = a_meas;
      scale_coeff = rot * scale_coeff;
      bias_coeff = -rot;
      gravity_coeff = -Eigen::Matrix3d::Identity();
      v_init_coeff = 0.0;

      idx_offset = idx;
      a_coeffs.push_back(1.0);
    }

    AccelIntSym& operator+=(const AccelIntSym& rhs) {
      scale_coeff += rhs.scale_coeff;
      bias_coeff += rhs.bias_coeff;
      gravity_coeff += rhs.gravity_coeff;
      v_init_coeff += rhs.v_init_coeff;

      if (idx_offset == -1) {
        idx_offset = rhs.idx_offset;
        a_coeffs = rhs.a_coeffs;
      } else if (rhs.idx_offset != -1) {
        if (rhs.idx_offset + rhs.a_coeffs.size() > idx_offset + a_coeffs.size()) {
          a_coeffs.insert(a_coeffs.end(), (rhs.idx_offset + rhs.a_coeffs.size()) - (idx_offset + a_coeffs.size()), 0.0);
        }
        if (rhs.idx_offset < idx_offset) {
          a_coeffs.insert(a_coeffs.begin(), idx_offset - rhs.idx_offset, 0.0);
          idx_offset = rhs.idx_offset;
        }
        for (int i = 0; i < rhs.a_coeffs.size(); i++) {
          a_coeffs[rhs.idx_offset + i - idx_offset] += rhs.a_coeffs[i];
        }
      }

      return *this;
    }

    AccelIntSym operator+(const AccelIntSym& rhs) {
      AccelIntSym result(*this);
      result += rhs;
      return result;
    }

    AccelIntSym& operator*=(double rhs) {
      scale_coeff *= rhs;
      bias_coeff *= rhs;
      gravity_coeff *= rhs;
      v_init_coeff *= rhs;
      std::transform(a_coeffs.begin(), a_coeffs.end(), a_coeffs.begin(), std::bind(std::multiplies<double>(), std::placeholders::_1, rhs));
      return *this;
    }

    AccelIntSym operator*(double rhs) {
      AccelIntSym result(*this);
      result *= rhs;
      return result;
    }

    AccelIntSym& operator/=(double rhs) {
      scale_coeff /= rhs;
      bias_coeff /= rhs;
      gravity_coeff /= rhs;
      v_init_coeff /= rhs;
      std::transform(a_coeffs.begin(), a_coeffs.end(), a_coeffs.begin(), std::bind(std::divides<double>(), std::placeholders::_1, rhs));
      return *this;
    }

    AccelIntSym operator/(double rhs) {
      AccelIntSym result(*this);
      result /= rhs;
      return result;
    }

    Eigen::Matrix<double, 3, 9> scale_coeff;
    Eigen::Matrix<double, 3, 3> bias_coeff;
    Eigen::Matrix<double, 3, 3> gravity_coeff;
    double v_init_coeff;

    int idx_offset;
    std::vector<double> a_coeffs;
  };

  struct ImuEstState {
    struct {
      AccelIntSym dp_sym; // delta position
      AccelIntSym v_sym; // velocity
      Eigen::Vector3d dp_lidar;
      Eigen::Matrix3d lidar_cov1;
      Eigen::Matrix3d lidar_cov2;
    } prev;

    gtsam::Key gtsam_key;
    gtsam::Vector9 scale;
    gtsam::Vector3 bias;
    gtsam::Unit3Smooth grav_dir;
    gtsam::Matrix2 grav_cov;

    int scans_since_update;
    int last_keyframes_count;
    std::mutex mutex;
  }; ImuEstState imu_est_state;

  struct {
    gtsam::IncrementalFixedLagSmoother smoother;
    gtsam::NonlinearFactorGraph new_factors;
    gtsam::Values new_values;
    gtsam::FixedLagSmoother::KeyTimestampMap new_timestamps;
  } accel_factor_graph;

  // Metrics
  struct Metrics {
    std::vector<float> spaciousness;
    std::vector<float> density;
    struct Degeneracy {
      std::vector<float> translation;
    }; Degeneracy degeneracy;
    struct Keyframes {
      int closest_keyframe_idx;
      float closest_keyframe_sq_dist;
      float degeneracy_near_keyframe;
    }; Keyframes keyframes;
    Eigen::MatrixXf connectivity;
    std::vector<double> overlap;
    int num_overlap;
  }; Metrics metrics;

  std::string cpu_type;
  std::vector<double> cpu_percents;
  clock_t lastCPU, lastSysCPU, lastUserCPU;
  int numProcessors;

  // Parameters
  std::string version_;
  int num_threads_;

  bool verbose_;

  bool deskew_;
  bool voxelize_;

  double gravity_;

  bool adaptive_params_;

  double metrics_thresh_dist_;

  double degen_thresh_;
  double degen_cov_scale_;

  double keyframe_thresh_dist_;
  double keyframe_thresh_rot_;

  int submap_max_keyframes_;
  double submap_overlap_thresh_;
  double submap_concave_alpha_;

  double crop_size_;
  double vf_res_;

  bool estimate_grav_online_;
  bool imu_calibrate_;
  bool calibrate_gyro_;
  bool calibrate_accel_;
  bool gravity_align_;
  double imu_calib_time_;
  int imu_buffer_size_;

  bool initial_pose_use_;
  Eigen::Vector3f initial_position_;
  Eigen::Quaternionf initial_orientation_;

  int gicp_min_num_points_;
  int gicp_k_correspondences_;
  double gicp_max_corr_dist_;
  int gicp_max_iter_;
  double gicp_transformation_ep_;
  double gicp_rotation_ep_;
  double gicp_init_lambda_factor_;

  double geo_Kp_;
  double geo_Kv_;
  double geo_Kq_;
  double geo_Kab_;
  double geo_Kgb_;
  double geo_abias_max_;
  double geo_gbias_max_;

  double imu_est_lag_;
  double imu_est_marginalize_interval_;
  int    imu_est_estimate_interval_;
  double imu_est_scale_prior_sigma_;
  double imu_est_bias_prior_sigma_;
  double imu_est_gravity_prior_sigma_;
  double imu_est_scale_walk_sigma_;
  double imu_est_bias_walk_sigma_;
  double imu_est_gravity_walk_sigma_;
  double imu_est_accel_sigma_;

};
