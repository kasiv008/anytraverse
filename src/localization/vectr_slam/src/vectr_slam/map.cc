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

#include "vectr_slam/map.h"

#include "rclcpp/qos.hpp"

vectr_slam::MapNode::MapNode(): Node("vectr_slam_map_node") {

  this->getParams();

  // Subscribers
  this->pose_cb_group = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  auto pose_sub_opt = rclcpp::SubscriptionOptions();
  pose_sub_opt.callback_group = this->pose_cb_group;
  this->pose_sub = this->create_subscription<geometry_msgs::msg::PoseStamped>(
    "odom_pose",
    1000,
    std::bind(&vectr_slam::MapNode::callbackOdomPose, this, std::placeholders::_1),
    pose_sub_opt
  );

  this->odom2map_cb_group = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  auto odom2map_sub_opt = rclcpp::SubscriptionOptions();
  odom2map_sub_opt.callback_group = this->odom2map_cb_group;
  this->odom2map_sub = this->create_subscription<vectr_slam::msg::Odom2Map>(
    "odom2map",
    1000,
    std::bind(&vectr_slam::MapNode::callbackOdom2Map, this, std::placeholders::_1),
    odom2map_sub_opt
  );

  this->br = std::make_unique<tf2_ros::StaticTransformBroadcaster>(*this);
  this->tf_buffer = std::make_unique<tf2_ros::Buffer>(this->get_clock());
  this->tf_listener = std::make_unique<tf2_ros::TransformListener>(*tf_buffer);

  // Publishers
  auto pose_QoS = rclcpp::QoS(rclcpp::KeepLast(1000));
  pose_QoS.transient_local();
  this->pose_pub = this->create_publisher<geometry_msgs::msg::PoseStamped>(
    "pose", pose_QoS
  );

  auto kf_pose_QoS = rclcpp::QoS(rclcpp::KeepLast(1000));
  kf_pose_QoS.transient_local();
  this->kf_pose_pub = this->create_publisher<geometry_msgs::msg::PoseArray>(
    "keyframes", kf_pose_QoS
  );

  this->connectivity_pub = this->create_publisher<visualization_msgs::msg::MarkerArray>(
    "connectivity", 1000
  );

  this->loopclosures_pub = this->create_publisher<visualization_msgs::msg::MarkerArray>(
    "loopclosures", 1000
  );

  auto map_QoS = rclcpp::QoS(rclcpp::KeepLast(1));
  map_QoS.transient_local();
  this->map_pub = this->create_publisher<sensor_msgs::msg::PointCloud2>(
    "map", map_QoS
  );

  this->loopcloud_pub = this->create_publisher<sensor_msgs::msg::PointCloud2>(
    "loopcloud", 1000
  );

  this->cov_pub = this->create_publisher<visualization_msgs::msg::MarkerArray>(
    "covariance", 1000
  );

  // Map2Odom
  auto map2odom_QoS = rclcpp::QoS(rclcpp::KeepLast(1000));
  map2odom_QoS.transient_local();
  this->map2odom_pub = this->create_publisher<vectr_slam::msg::Map2Odom>(
    "map2odom", map2odom_QoS
  );

  this->save_pcd_cb_group = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  this->save_pcd_srv = this->create_service<vectr_slam::srv::SavePCD>(
    "save_pcd",
    std::bind(&vectr_slam::MapNode::savePcd, this, std::placeholders::_1, std::placeholders::_2),
    rclcpp::ServicesQoS(),
    this->save_pcd_cb_group
  );

  pcl::console::setVerbosityLevel(pcl::console::L_ERROR);

  this->voxel.setLeafSize(this->vf_res_, this->vf_res_, this->vf_res_);
  this->voxel_viz.setLeafSize(this->vf_viz_res_, this->vf_viz_res_, this->vf_viz_res_);

  this->current_map = std::make_shared<pcl::PointCloud<PointType>>();

  this->pose_offset.p = Eigen::Vector3f(0., 0., 0.);
  this->pose_offset.q = Eigen::Quaternionf(1., 0., 0., 0.);

  this->last_loop_time = 0.;

  this->gravity = Eigen::Vector3f(0.f, 0.f, 9.80665);

  // initialize gicp parameters
  this->gicp.setCorrespondenceRandomness(this->gicp_k_correspondences_);
  this->gicp.setMaxCorrespondenceDistance(this->gicp_max_corr_dist_);
  this->gicp.setMaximumIterations(this->gicp_max_iter_);
  this->gicp.setTransformationEpsilon(this->gicp_transformation_ep_);
  this->gicp.setRotationEpsilon(this->gicp_rotation_ep_);
  this->gicp.setInitialLambdaFactor(this->gicp_init_lambda_factor_);
  pcl::Registration<PointType, PointType>::KdTreeReciprocalPtr temp;
  this->gicp.setSearchMethodSource(temp, true);
  this->gicp.setSearchMethodTarget(temp, true);

  this->loop_closed = false;
  this->keyframes_moved = false;

}

vectr_slam::MapNode::~MapNode() {}

void vectr_slam::MapNode::getParams() {

  // Frames
  this->declare_parameter<std::string>("frames/map", "map");
  this->get_parameter("frames/map", this->map_frame);
  this->declare_parameter<std::string>("frames/odom", "odom");
  this->get_parameter("frames/odom", this->odom_frame);

  // Number of threads to run with
  this->declare_parameter<int>("num_threads", omp_get_max_threads());
  this->get_parameter("num_threads", this->num_threads_);

  // Send updated keyframes to odom node
  this->declare_parameter<bool>("loop_closures", false);
  this->get_parameter("loop_closures", this->enable_loop_closures_);

  // Use gravity estimates
  this->declare_parameter<bool>("imu/estimate_grav_online", true);
  this->get_parameter("imu/estimate_grav_online", this->estimate_grav_online_);

  // Preprocessing
  this->declare_parameter<bool>("pointcloud/voxelize", true);
  this->get_parameter("pointcloud/voxelize", this->voxelize_);
  this->declare_parameter<double>("odom/preprocessing/voxelize", 0.1);
  this->get_parameter("odom/preprocessing/voxelize", this->vf_res_);
  this->declare_parameter<double>("map/preprocessing/voxelize", 0.1);
  this->get_parameter("map/preprocessing/voxelize", this->vf_viz_res_);

  // Connectivity threshold
  this->declare_parameter<double>("map/poseGraph/noise/loop/lower", 0.1);
  this->get_parameter("map/poseGraph/noise/loop/lower", this->noise_loop_lower_);
  this->declare_parameter<double>("map/poseGraph/noise/loop/upper", 10.0);
  this->get_parameter("map/poseGraph/noise/loop/upper", this->noise_loop_upper_);
  this->declare_parameter<bool>("map/poseGraph/connectivity/use", true);
  this->get_parameter("map/poseGraph/connectivity/use", this->connectivity_use_);
  this->declare_parameter<double>("map/poseGraph/connectivity/strength", 0.5);
  this->get_parameter("map/poseGraph/connectivity/strength", this->connectivity_strength_);

  this->declare_parameter<int>("map/poseGraph/maxBetweenFactors", 10);
  this->get_parameter("map/poseGraph/maxBetweenFactors", this->max_between_factors_);
  this->declare_parameter<int>("map/poseGraph/gravFactorInterval", 10);
  this->get_parameter("map/poseGraph/gravFactorInterval", this->grav_factor_interval_);
  this->declare_parameter<double>("map/poseGraph/gravCovScaling", 1.0);
  this->get_parameter("map/poseGraph/gravCovScaling", this->grav_cov_scaling_);


  // Covariance scaling
  this->declare_parameter<double>("odom/degeneracy/cov_scale", 1.0);
  this->get_parameter("odom/degeneracy/cov_scale", this->degen_cov_scale_);

  // Loop closure GICP
  this->declare_parameter<double>("map/loopClosures/window", 100.0);
  this->get_parameter("map/loopClosures/window", this->loop_window_);
  this->declare_parameter<double>("map/loopClosures/radius", 10.0);
  this->get_parameter("map/loopClosures/radius", this->loop_radius_);
  this->declare_parameter<double>("map/loopClosures/timeout", 5.0);
  this->get_parameter("map/loopClosures/timeout", this->loop_timeout_);
  this->declare_parameter<double>("map/loopClosures/thresh", 0.5);
  this->get_parameter("map/loopClosures/thresh", this->loop_thresh_);
  this->declare_parameter<int>("map/loopClosures/gicp/kCorrespondences", 20);
  this->get_parameter("map/loopClosures/gicp/kCorrespondences", this->gicp_k_correspondences_);
  this->declare_parameter<double>(
    "map/loopClosures/gicp/maxCorrespondenceDistance", 
    std::sqrt(std::numeric_limits<double>::max())
  );
  this->get_parameter("map/loopClosures/gicp/maxCorrespondenceDistance", this->gicp_max_corr_dist_);
  this->declare_parameter<int>("map/loopClosures/gicp/maxIterations", 64);
  this->get_parameter("map/loopClosures/gicp/maxIterations", this->gicp_max_iter_);
  this->declare_parameter<double>("map/loopClosures/gicp/transformationEpsilon", 0.0005);
  this->get_parameter("map/loopClosures/gicp/transformationEpsilon", this->gicp_transformation_ep_);
  this->declare_parameter<double>("map/loopClosures/gicp/rotationEpsilon", 0.0005);
  this->get_parameter("map/loopClosures/gicp/rotationEpsilon", this->gicp_rotation_ep_);
  this->declare_parameter<double>("map/loopClosures/gicp/initLambdaFactor", 1e-9);
  this->get_parameter("map/loopClosures/gicp/initLambdaFactor", this->gicp_init_lambda_factor_);

}

void vectr_slam::MapNode::start() {}

void vectr_slam::MapNode::publishPose(const geometry_msgs::msg::PoseStamped& odom_pose) {

  geometry_msgs::msg::PoseStamped pose = odom_pose;
  pose.header.frame_id = this->map_frame;

  // grab odom pose
  Eigen::Vector3f odom_p;
  odom_p[0] = odom_pose.pose.position.x;
  odom_p[1] = odom_pose.pose.position.y;
  odom_p[2] = odom_pose.pose.position.z;

  Eigen::Quaternionf odom_q;
  odom_q.w() = odom_pose.pose.orientation.w;
  odom_q.x() = odom_pose.pose.orientation.x;
  odom_q.y() = odom_pose.pose.orientation.y;
  odom_q.z() = odom_pose.pose.orientation.z;

  Eigen::Vector3f map_p = this->pose_offset.q._transformVector(odom_p) + this->pose_offset.p;
  Eigen::Quaternionf map_q = this->pose_offset.q * odom_q;

  pose.pose.position.x = map_p[0];
  pose.pose.position.y = map_p[1];
  pose.pose.position.z = map_p[2];

  pose.pose.orientation.w = map_q.w();
  pose.pose.orientation.x = map_q.x();
  pose.pose.orientation.y = map_q.y();
  pose.pose.orientation.z = map_q.z();

  this->pose_pub->publish(pose);

}

void vectr_slam::MapNode::publishToROS() {

  // publish keyframe array
  this->publishKeyframes();

  // publish pose graph
  this->publishPoseGraph();

  // publish map
  this->publishMap();

  // publish transform between map and odom frame
  this->publishTransform();

  // send to OdomNode
  if ((this->loop_closed || this->keyframes_moved) && this->enable_loop_closures_) {
    this->publishMap2Odom();
  }

}

void vectr_slam::MapNode::publishKeyframes() {

  // Publish keyframe poses
  geometry_msgs::msg::PoseArray pa;

  for (int k=0; k < this->keyframes.size(); ++k) {

    geometry_msgs::msg::Pose p;
    p.position.x = this->keyframes[k].first.first[0];
    p.position.y = this->keyframes[k].first.first[1];
    p.position.z = this->keyframes[k].first.first[2];
    p.orientation.w = this->keyframes[k].first.second.w();
    p.orientation.x = this->keyframes[k].first.second.x();
    p.orientation.y = this->keyframes[k].first.second.y();
    p.orientation.z = this->keyframes[k].first.second.z();

    pa.poses.push_back(p);
  }

  pa.header.stamp = this->current_time;
  pa.header.frame_id = this->map_frame;
  this->kf_pose_pub->publish(pa);

  // keyframe covariances
  visualization_msgs::msg::MarkerArray mArray_cov;
  if (this->keyframes_eig.size()) {

    for (int e=0; e < this->keyframes.size(); ++e) {

      visualization_msgs::msg::Marker node;
      node.header.frame_id = this->map_frame;
      node.header.stamp = this->current_time;
      node.action = visualization_msgs::msg::Marker::ADD;
      node.type = visualization_msgs::msg::Marker::SPHERE;
      node.ns = "covariance";
      node.id = e;
      node.color.r = 1; node.color.g = 0; node.color.b = 1;
      node.color.a = 0.5;
      node.lifetime = rclcpp::Duration(0, 0);

      node.scale.x = this->keyframes_eig[e].first[0];
      node.scale.y = this->keyframes_eig[e].first[1];
      node.scale.z = this->keyframes_eig[e].first[2];

      node.pose.position.x = this->keyframes[e].first.first[0];
      node.pose.position.y = this->keyframes[e].first.first[1];
      node.pose.position.z = this->keyframes[e].first.first[2];

      node.pose.orientation.w = this->keyframes_eig[e].second.w();
      node.pose.orientation.x = this->keyframes_eig[e].second.x();
      node.pose.orientation.y = this->keyframes_eig[e].second.y();
      node.pose.orientation.z = this->keyframes_eig[e].second.z();

      mArray_cov.markers.push_back(node);

    }

  }

  this->cov_pub->publish(mArray_cov);

}

void vectr_slam::MapNode::publishPoseGraph() {

  // connectivity
  visualization_msgs::msg::MarkerArray mArray_conn;

  if (this->connections.size()) {

    visualization_msgs::msg::Marker node;
    node.header.frame_id = this->map_frame;
    node.header.stamp = this->current_time;
    node.action = visualization_msgs::msg::Marker::ADD;
    node.type = visualization_msgs::msg::Marker::SPHERE_LIST;
    node.ns = "nodes";
    node.id = 0;
    node.pose.orientation.w = 1;
    node.scale.x = 0.5; node.scale.y = 0.5; node.scale.z = 0.5;
    node.color.r = 1; node.color.g = 1; node.color.b = 1;
    node.color.a = 1;
    node.lifetime = rclcpp::Duration(0, 0);

    visualization_msgs::msg::Marker edge;
    edge.header.frame_id = this->map_frame;
    edge.header.stamp = this->current_time;
    edge.action = visualization_msgs::msg::Marker::ADD;
    edge.type = visualization_msgs::msg::Marker::LINE_LIST;
    edge.ns = "edges";
    edge.id = 0;
    edge.pose.orientation.w = 1;
    edge.color.r = 0.15; edge.color.g = 0.45; edge.color.b = 0.68;
    edge.color.a = 0.75;
    edge.lifetime = rclcpp::Duration(0, 0);
    edge.scale.x = 0.1; edge.scale.y = 0.1; edge.scale.z = 0.1;

    for (int e=0; e < this->connections.size(); ++e) {

      int from_idx = this->connections[e].first;
      int to_idx = this->connections[e].second;

      // don't add loop closure connections
      bool skip = false;
      for (int l=0; l < this->loop_closures.size(); ++l) {
        int f = this->loop_closures[l].first;
        int t = this->loop_closures[l].second;
        if (f == from_idx && t == to_idx) { skip = true; }
      }
      if (skip) { continue; }

      geometry_msgs::msg::Point from;
      from.x = this->keyframes[from_idx].first.first[0];
      from.y = this->keyframes[from_idx].first.first[1];
      from.z = this->keyframes[from_idx].first.first[2];
      node.points.push_back(from);
      edge.points.push_back(from);

      geometry_msgs::msg::Point to;
      to.x = this->keyframes[to_idx].first.first[0];
      to.y = this->keyframes[to_idx].first.first[1];
      to.z = this->keyframes[to_idx].first.first[2];
      node.points.push_back(to);
      edge.points.push_back(to);

    }

    mArray_conn.markers.push_back(node);
    mArray_conn.markers.push_back(edge);

  }

  this->connectivity_pub->publish(mArray_conn);

  // loop_closures
  visualization_msgs::msg::MarkerArray mArray_lc;

  if (this->loop_closures.size()) {

    visualization_msgs::msg::Marker node;
    node.header.frame_id = this->map_frame;
    node.header.stamp = this->current_time;
    node.action = visualization_msgs::msg::Marker::ADD;
    node.type = visualization_msgs::msg::Marker::SPHERE_LIST;
    node.ns = "nodes";
    node.id = 2;
    node.pose.orientation.w = 1;
    node.scale.x = 0.5; node.scale.y = 0.5; node.scale.z = 0.5;
    node.color.r = 0; node.color.g = 1; node.color.b = 0;
    node.color.a = 1;
    node.lifetime = rclcpp::Duration(0, 0);

    visualization_msgs::msg::Marker edge;
    edge.header.frame_id = this->map_frame;
    edge.header.stamp = this->current_time;
    edge.action = visualization_msgs::msg::Marker::ADD;
    edge.type = visualization_msgs::msg::Marker::LINE_LIST;
    edge.ns = "edges";
    edge.id = 2;
    edge.pose.orientation.w = 1;
    edge.color.r = 0; edge.color.g = 1; edge.color.b = 0;
    edge.color.a = 1;
    edge.lifetime = rclcpp::Duration(0, 0);
    edge.scale.x = 0.1; edge.scale.y = 0.1; edge.scale.z = 0.1;

    for (int e=0; e < this->loop_closures.size(); ++e) {

      int from_idx = this->loop_closures[e].first;
      int to_idx = this->loop_closures[e].second;

      geometry_msgs::msg::Point from;
      from.x = this->keyframes[from_idx].first.first[0];
      from.y = this->keyframes[from_idx].first.first[1];
      from.z = this->keyframes[from_idx].first.first[2];
      node.points.push_back(from);
      edge.points.push_back(from);

      geometry_msgs::msg::Point to;
      to.x = this->keyframes[to_idx].first.first[0];
      to.y = this->keyframes[to_idx].first.first[1];
      to.z = this->keyframes[to_idx].first.first[2];
      node.points.push_back(to);
      edge.points.push_back(to);

    }

    mArray_lc.markers.push_back(node);
    mArray_lc.markers.push_back(edge);

  }

  this->loopclosures_pub->publish(mArray_lc);

}

void vectr_slam::MapNode::publishMap2Odom() {

  vectr_slam::msg::Map2Odom map2odom;

  // updated keyframes
  geometry_msgs::msg::PoseArray pa;

  for (int k=0; k < this->keyframes.size(); ++k) {

    Eigen::Vector3f odom_p = this->pose_offset.q.inverse()._transformVector(this->keyframes[k].first.first - this->pose_offset.p);
    Eigen::Quaternionf odom_q = this->pose_offset.q.inverse() * this->keyframes[k].first.second;

    geometry_msgs::msg::Pose pose;
    pose.position.x = odom_p[0];
    pose.position.y = odom_p[1];
    pose.position.z = odom_p[2];
    pose.orientation.w = odom_q.w();
    pose.orientation.x = odom_q.x();
    pose.orientation.y = odom_q.y();
    pose.orientation.z = odom_q.z();

    pa.poses.push_back(pose);

  }

  pa.header.stamp = this->current_time;
  pa.header.frame_id = this->map_frame;

  map2odom.keyframes = pa;
  map2odom.header.stamp = this->current_time;
  map2odom.header.frame_id = this->map_frame;

  this->map2odom_pub->publish(map2odom);

  for (int i = 0; i < this->keyframes.size(); i++) {
    this->sent_kf_poses[i] = this->keyframes[i].first;
  }
}

void vectr_slam::MapNode::publishMap() {

  if (this->current_map->points.size() == this->current_map->width * this->current_map->height) {
    sensor_msgs::msg::PointCloud2 map_ros;
    pcl::toROSMsg(*this->current_map, map_ros);
    map_ros.header.stamp = this->current_time;
    map_ros.header.frame_id = this->map_frame;
    this->map_pub->publish(map_ros);
  }

}

void vectr_slam::MapNode::publishTransform() {

  geometry_msgs::msg::TransformStamped transformStamped;

  // transform: map to odom
  transformStamped.header.stamp = this->current_time;
  transformStamped.header.frame_id = this->map_frame;
  transformStamped.child_frame_id = this->odom_frame;

  transformStamped.transform.translation.x = this->pose_offset.p[0];
  transformStamped.transform.translation.y = this->pose_offset.p[1];
  transformStamped.transform.translation.z = this->pose_offset.p[2];

  transformStamped.transform.rotation.w = this->pose_offset.q.w();
  transformStamped.transform.rotation.x = this->pose_offset.q.x();
  transformStamped.transform.rotation.y = this->pose_offset.q.y();
  transformStamped.transform.rotation.z = this->pose_offset.q.z();

  br->sendTransform(transformStamped);

}

double vectr_slam::MapNode::getFitnessScore() {
  return this->gicp.getFinalError() / this->gicp.num_correspondences;
}

void vectr_slam::MapNode::callbackOdomPose(const geometry_msgs::msg::PoseStamped& pose) {
  this->publishPose(pose);
}

void vectr_slam::MapNode::callbackOdom2Map(const vectr_slam::msg::Odom2Map& data) {

  this->current_time = data.header.stamp;

  // convert scan to pcl format
  pcl::PointCloud<PointType>::Ptr cloud = std::make_shared<pcl::PointCloud<PointType>>();
  pcl::fromROSMsg(data.cloud, *cloud);

  if (this->voxelize_) {
    this->voxel.setInputCloud(cloud);
    this->voxel.filter(*cloud);
  }

  // append to keyframe vector
  Eigen::Vector3f p;
  p[0] = data.pose.pose.position.x;
  p[1] = data.pose.pose.position.y;
  p[2] = data.pose.pose.position.z;

  Eigen::Quaternionf q;
  q.w() = data.pose.pose.orientation.w;
  q.x() = data.pose.pose.orientation.x;
  q.y() = data.pose.pose.orientation.y;
  q.z() = data.pose.pose.orientation.z;

  // get gravity vector in body frame with covariance
  if (this->estimate_grav_online_) {
    this->grav = gtsam::Unit3Smooth(data.grav.x, data.grav.y, data.grav.z);
    this->grav_cov = Eigen::Map<const gtsam::Matrix2>(data.grav_cov.data());
    gtsam::Matrix3 Rinv = q.conjugate().toRotationMatrix().cast<double>();
    gtsam::GravityFactor::TransformMeasurement(this->grav, this->grav_cov, Rinv);
  }

  Eigen::Vector3f pm = this->pose_offset.q._transformVector(p) + this->pose_offset.p;
  Eigen::Quaternionf qm = this->pose_offset.q * q;

  this->keyframes.push_back(std::make_pair(std::make_pair(pm, qm), cloud));
  this->sent_kf_poses.push_back(std::make_pair(pm, qm));

  this->kf_pos_cov = Eigen::Map<const Eigen::Matrix3d>(data.kf_pos_cov.data());

  Eigen::JacobiSVD<Eigen::Matrix3d> svd(this->kf_pos_cov, Eigen::ComputeFullU);
  Eigen::Vector3d eig = svd.singularValues().cwiseSqrt() * this->degen_cov_scale_;
  Eigen::Quaterniond eig_q(svd.matrixU()); eig_q.normalize();
  this->keyframes_eig.push_back(std::make_pair(eig, eig_q));

  this->kf_submap_indices.clear();
  this->kf_submap_indices.insert(this->kf_submap_indices.end(), data.submap_indices.begin(), data.submap_indices.end());

  // only solve pose graph and update keyframes if sending to odom
  if (this->enable_loop_closures_) {

    // construct and save normals
    this->gicp.setInputSource(cloud);
    this->gicp.calculateSourceCovariances();
    this->keyframe_normals.push_back(this->gicp.getSourceCovariances());

    // build connectivity matrix
    int hdim = data.connectivity.layout.dim[0].size;
    int wdim = data.connectivity.layout.dim[1].size;

    Eigen::MatrixXd conn_mat = Eigen::Map<const Eigen::MatrixXd>(data.connectivity.data.data(), hdim, wdim);
    this->connectivity = conn_mat.cast<float>();

    // update pose graph with new keyframe and connectivity matrix
    if (this->keyframes.size() == 1) {
      this->initializePoseGraph();
    } else {
      this->updatePoseGraph();
    }

    // update keyframe vector according to pose graph result
    this->updateKeyframes();

  }

  // update gravity
  this->gravity = Eigen::Vector3f(data.grav.x, data.grav.y, data.grav.z);

  // update map
  this->updateMap();

  // publish
  this->publishToROS();

}

void vectr_slam::MapNode::initializePoseGraph(){

  // create new factor graph
  this->pgo.graph = new gtsam::NonlinearFactorGraph();

  // create new optimizer
  gtsam::ISAM2Params optParams;
  optParams.factorization = gtsam::ISAM2Params::QR;
  this->pgo.opt = gtsam::ISAM2(optParams);

  // reset values
  gtsam::Values NewGraphValues;
  this->pgo.values = NewGraphValues;

  // add prior on first pose (same as first keyframe)
  Eigen::Vector3f first_kf_p = this->keyframes[0].first.first;
  Eigen::Quaternionf first_kf_q = this->keyframes[0].first.second;

  gtsam::Pose3 firstPose =
    gtsam::Pose3(gtsam::Rot3::Quaternion(first_kf_q.w(), first_kf_q.x(), first_kf_q.y(), first_kf_q.z()),
    gtsam::Point3(first_kf_p[0], first_kf_p[1], first_kf_p[2]));

  // constrain start position, but don't constrain orientation if estimating gravity
  double rn = this->estimate_grav_online_ ? 1000.0 : 0.0;
  gtsam::noiseModel::Constrained::shared_ptr prior_noise = gtsam::noiseModel::Constrained::MixedSigmas((gtsam::Vector(6) << rn, rn, rn, 0, 0, 0).finished());
  gtsam::PriorFactor<gtsam::Pose3> firstFactor(0, firstPose, prior_noise);
  this->pgo.graph->add(firstFactor);

  // constrain yaw
  if (this->estimate_grav_online_) {
    this->pgo.graph->add(gtsam::YawFactor(0, firstPose.rotation()));
  }

  // add a value for the first pose
  this->pgo.values.insert(0, firstPose);

  // optimize once
  this->pgo.opt.update(*this->pgo.graph, this->pgo.values, this->pgo.removeFactorIndices);
  this->pgo.result = this->pgo.opt.calculateEstimate();

  // reset
  this->pgo.graph->resize(0);
  this->pgo.removeFactorIndices.clear();
  this->pgo.values.clear();

}

void vectr_slam::MapNode::updatePoseGraph() {

  this->loop_closed = false;

  const auto& kf = this->keyframes;
  const auto& normals = this->keyframe_normals;
  const auto& conn_mat = this->connectivity;

  // add a value for current keyframe
  int curr = kf.size()-1;
  int prev = curr-1;

  Eigen::Vector3f curr_p = kf[curr].first.first;
  Eigen::Quaternionf curr_q = kf[curr].first.second;

  gtsam::Pose3 currPose =
    gtsam::Pose3(gtsam::Rot3::Quaternion(curr_q.w(), curr_q.x(), curr_q.y(), curr_q.z()),
    gtsam::Point3(curr_p[0], curr_p[1], curr_p[2]));

  this->pgo.values.insert(curr, currPose);

  // add gravity factor
  if (this->estimate_grav_online_) {
    if ((this->keyframes.size()-2) % this->grav_factor_interval_ != 0) {
      this->pgo.removeFactorIndices.push_back(this->last_grav_factor);
    }

    gtsam::noiseModel::Gaussian::shared_ptr grav_noise = gtsam::noiseModel::Gaussian::Covariance(this->grav_cov / this->grav_cov_scaling_);
    this->last_grav_factor = this->pgo.graph->size();
    this->pgo.graph->add(gtsam::GravityFactor(curr, this->grav, grav_noise));    
  }

  // add between factors to submap keyframes based on connectivity
  std::vector<int> connected_keyframes;
  double total_connectivity = 0.0;

  for (int past : this->kf_submap_indices) {
    // insert in decreasing order of connectivity
    connected_keyframes.insert(
        std::lower_bound(connected_keyframes.begin(), connected_keyframes.end(), past,
                         [&conn_mat, &curr](int a, int b){return conn_mat(curr, a) > conn_mat(curr, b);}),
        past);

    if (connected_keyframes.size() > this->max_between_factors_) {
      connected_keyframes.pop_back();
    }
  }

  for (int past : connected_keyframes) {
    total_connectivity += conn_mat(curr, past);
  }

  for (int past : connected_keyframes) {

    // get pose of keyframe in question
    Eigen::Vector3f past_kf_p = kf[past].first.first;
    Eigen::Quaternionf past_kf_q = kf[past].first.second;

    gtsam::Pose3 pastPose =
      gtsam::Pose3(gtsam::Rot3::Quaternion(past_kf_q.w(), past_kf_q.x(), past_kf_q.y(), past_kf_q.z()),
      gtsam::Point3(past_kf_p[0], past_kf_p[1], past_kf_p[2]));

    gtsam::Pose3 betweenPose = pastPose.between(currPose);

    double c = conn_mat(curr, past) / total_connectivity;
    if (total_connectivity <= 0) {
      c = 1.0 / connected_keyframes.size();
    }

    if (c > 0) {
      Eigen::Matrix<double, 6, 6> cov_mat = Eigen::Matrix<double, 6, 6>::Zero();
      cov_mat.block<3,3>(0,0) = (0.01*0.01 / c) * Eigen::Matrix3d::Identity();
      cov_mat.block<3,3>(3,3) = this->kf_pos_cov / c;
      auto noise = gtsam::noiseModel::Gaussian::Covariance(cov_mat);
      gtsam::BetweenFactor<gtsam::Pose3> connectivityFactor(past, curr, betweenPose, noise);

      this->pgo.graph->add(connectivityFactor);
      this->connections.push_back( std::make_pair(curr, past) );
    }

  }

  // look for potential loop closures
  std::vector<int> loop_keyframes;
  std::vector<std::pair<int, int>> potential_loop_closures;

  for (int past=0; past < curr; ++past) {

    bool look_for_loop = false;

    // get pose of keyframe in question
    Eigen::Vector3f past_kf_p = kf[past].first.first;
    Eigen::Quaternionf past_kf_q = kf[past].first.second;

    gtsam::Pose3 pastPose =
      gtsam::Pose3(gtsam::Rot3::Quaternion(past_kf_q.w(), past_kf_q.x(), past_kf_q.y(), past_kf_q.z()),
      gtsam::Point3(past_kf_p[0], past_kf_p[1], past_kf_p[2]));

    gtsam::Pose3 betweenPose = pastPose.between(currPose);

    // only use if connectivity is strong
    if (conn_mat(curr, past) >= (1.-this->connectivity_strength_) && this->connectivity_use_) {
      look_for_loop = true;
    }

    // look closure - radius
    double d = sqrt(pow(betweenPose.translation().x(),2) +
                    pow(betweenPose.translation().y(),2) +
                    pow(betweenPose.translation().z(),2));

    if (d <= this->loop_radius_) { look_for_loop = true; }

    // loop closure - window
    if (past > (curr - this->loop_window_)) { look_for_loop = false; }

    // append to vector of keyframes to loop with
    if (look_for_loop) {
      loop_keyframes.push_back(past);
      potential_loop_closures.push_back( std::make_pair(curr, past) );
    }

  }

  // find closest keyframe to loop and grab transform
  if (loop_keyframes.size()) {

    int closest_idx = -1;
    double closest_d = std::numeric_limits<float>::infinity();
    for (auto l : loop_keyframes) {

      Eigen::Vector3f loop_p = kf[l].first.first;
      double d = sqrt(pow(curr_p[0] - loop_p[0], 2) + pow(curr_p[1] - loop_p[1], 2) + pow(curr_p[2] - loop_p[2], 2));

      if (d < closest_d) {
        closest_d = d;
        closest_idx = l;
      }
    }

    Eigen::Matrix4f closest_T = Eigen::Matrix4f::Identity();
    closest_T.block(0, 3, 3, 1) = kf[closest_idx].first.first;
    closest_T.block(0, 0, 3, 3) = kf[closest_idx].first.second.toRotationMatrix();

    // construct loop map and normals
    pcl::PointCloud<PointType>::Ptr loop_cloud_ = std::make_shared<pcl::PointCloud<PointType>>();
    std::shared_ptr<nano_gicp::CovarianceList> loop_normals_ = std::make_shared<nano_gicp::CovarianceList>();

    bool loop_cloud_not_empty = false;
    for (auto l : loop_keyframes) {

      // map-frame transformation
      Eigen::Matrix4f loop_T = Eigen::Matrix4f::Identity();
      loop_T.block(0, 3, 3, 1) = kf[l].first.first;
      loop_T.block(0, 0, 3, 3) = kf[l].first.second.toRotationMatrix();

      // center transformation around closest keyframe and transform
      pcl::PointCloud<PointType>::Ptr keyframe_t_ = std::make_shared<pcl::PointCloud<PointType>>();
      pcl::transformPointCloud (*kf[l].second, *keyframe_t_, loop_T);
      pcl::transformPointCloud (*keyframe_t_, *keyframe_t_, closest_T.inverse());

      // add to cloud
      *loop_cloud_ += *keyframe_t_;

      // construct normals
      std::shared_ptr<const nano_gicp::CovarianceList> keyframe_normals = normals[l];
      std::shared_ptr<nano_gicp::CovarianceList> transformed_normals = std::make_shared<nano_gicp::CovarianceList>(keyframe_normals->size());

      Eigen::Matrix4d loop_Td = loop_T.cast<double>();

      std::transform(keyframe_normals->begin(), keyframe_normals->end(), transformed_normals->begin(),
                     [&loop_Td](Eigen::Matrix4d cov) { return loop_Td * cov * loop_Td.transpose(); });

      Eigen::Matrix4d closest_Td = closest_T.cast<double>();
      Eigen::Matrix4d closest_Td_inv = closest_Td.inverse();

      std::transform(transformed_normals->begin(), transformed_normals->end(), transformed_normals->begin(),
                     [&closest_Td_inv](Eigen::Matrix4d cov)
                     { return closest_Td_inv * cov * closest_Td_inv.transpose(); });

      loop_normals_->insert( std::end(*loop_normals_),
          std::begin(*(transformed_normals)), std::end(*(transformed_normals)) );

      loop_cloud_not_empty = true;

    }

    // publish
    if (loop_cloud_->points.size() == loop_cloud_->width * loop_cloud_->height) {
      sensor_msgs::msg::PointCloud2 loopcloud_ros;
      pcl::PointCloud<PointType>::Ptr loop_cloud_pub_ = std::make_shared<pcl::PointCloud<PointType>>();
      pcl::transformPointCloud (*loop_cloud_, *loop_cloud_pub_, closest_T);
      pcl::toROSMsg(*loop_cloud_pub_, loopcloud_ros);
      loopcloud_ros.header.stamp = this->current_time;
      loopcloud_ros.header.frame_id = this->map_frame;
      this->loopcloud_pub->publish(loopcloud_ros);
    }

    // don't search for loop closure if there was a recent loop closure
    bool loop_pause = false;
    if ((this->now().seconds() - this->last_loop_time) <= this->loop_timeout_) {
      loop_pause = true;
    }

    if (loop_cloud_not_empty && !loop_pause) {

      // construct prior between current keyframe and closest keyframe
      Eigen::Matrix4f curr_T = Eigen::Matrix4f::Identity();
      curr_T.block(0, 3, 3, 1) = curr_p;
      curr_T.block(0, 0, 3, 3) = curr_q.toRotationMatrix();

      // run gicp between current cloud and first cloud
      // prior is from current keyframe to closest keyframe in loop
      this->gicp.setInputTarget(loop_cloud_);
      this->gicp.setTargetCovariances(loop_normals_);

      pcl::PointCloud<PointType>::Ptr aligned = std::make_shared<pcl::PointCloud<PointType>>();
      Eigen::Matrix4f prior_T = closest_T.inverse() * curr_T;
      this->gicp.align(*aligned, prior_T);

      double n = sqrt(this->getFitnessScore()) / 20.0;

      if (n <= this->loop_thresh_) {

        Eigen::Matrix4f T_corr = this->gicp.getFinalTransformation();
        gtsam::Pose3 correctionPose(Eigen::Matrix4d(T_corr.cast<double>()));

        if (n < this->noise_loop_lower_) { n = this->noise_loop_lower_; }
        if (n > this->noise_loop_upper_) { n = this->noise_loop_upper_; }
        auto cn = gtsam::noiseModel::Diagonal::Sigmas((gtsam::Vector(6) << n, n, n, n, n, n).finished());

        gtsam::BetweenFactor<gtsam::Pose3> loopFactor(closest_idx, curr, correctionPose, cn);

        this->pgo.graph->add(loopFactor);

        for (int i=0; i < potential_loop_closures.size(); ++i) {
          int curr = potential_loop_closures[i].first;
          int past = potential_loop_closures[i].second;
          this->loop_clouds.push_back( std::make_pair(curr, past) );
        }

        this->loop_closures.push_back( std::make_pair(curr, closest_idx) );
        this->loop_closed = true;
        this->last_loop_time = this->now().seconds();

      }
    }

  }

  // optimize the graph after adding all the new factors
  gtsam::ISAM2Result update_result = this->pgo.opt.update(*this->pgo.graph, this->pgo.values, this->pgo.removeFactorIndices);
  this->pgo.result = this->pgo.opt.calculateEstimate();

  if (this->estimate_grav_online_) {
    this->last_grav_factor = update_result.newFactorsIndices[this->last_grav_factor];
  }

  // reset for next iteration
  this->pgo.graph->resize(0);
  this->pgo.removeFactorIndices.clear();
  this->pgo.values.clear();

}

void vectr_slam::MapNode::updateKeyframes() {

  const auto& result = this->pgo.result;
  auto& kf = this->keyframes;

  this->keyframes_moved = false;

  for (int k=0; k < kf.size(); ++k) {

    // get updated keyframe Pose3
    gtsam::Pose3 kf_opt = result.at<gtsam::Pose3>(k);

    // updated keyframe position
    Eigen::Vector3f updated_kf_position;
    updated_kf_position[0] = kf_opt.translation().x();
    updated_kf_position[1] = kf_opt.translation().y();
    updated_kf_position[2] = kf_opt.translation().z();

    // updated keyframe orientation
    Eigen::Quaternionf updated_kf_orientation;
    gtsam::Quaternion q = kf_opt.rotation().toQuaternion();
    updated_kf_orientation.w() = q.w();
    updated_kf_orientation.x() = q.x();
    updated_kf_orientation.y() = q.y();
    updated_kf_orientation.z() = q.z();

    Eigen::Vector3f p_shift = updated_kf_position - sent_kf_poses[k].first;
    Eigen::Quaternionf q_shift = updated_kf_orientation * sent_kf_poses[k].second.conjugate();

    // if position or orientation have changed by some threshold, publish to odom
    if (p_shift.norm() > this->vf_res_ || (2 * atan2(q_shift.vec().norm(), abs(q_shift.w()))) > 0.05) {
      this->keyframes_moved = true;
    }

    // update offset between map and odom frame using latest keyframe update
    if (k == kf.size()-1) {

      // calculate offset of last keyframe
      Eigen::Quaternionf offset_q = Eigen::Quaternionf::Identity();
      if (updated_kf_orientation.coeffs() != kf[k].first.second.coeffs()) {
        offset_q = updated_kf_orientation * kf[k].first.second.conjugate();
        this->pose_offset.q = (offset_q * this->pose_offset.q).normalized();
      }
      this->pose_offset.p = offset_q._transformVector(this->pose_offset.p - kf[k].first.first) + updated_kf_position;

    }

    // update keyframe
    kf[k].first.first = updated_kf_position;
    kf[k].first.second = updated_kf_orientation;

  }

}

void vectr_slam::MapNode::updateMap() {

  const auto& kf = this->keyframes;

  // update map
  pcl::PointCloud<PointType>::Ptr updated_map_ = std::make_shared<pcl::PointCloud<PointType>>();

  for (int k=0; k < kf.size(); ++k) {

    // make new transformation for keyframe
    Eigen::Matrix4f T = Eigen::Matrix4f::Identity();
    T.block(0, 3, 3, 1) = kf[k].first.first;
    T.block(0, 0, 3, 3) = kf[k].first.second.toRotationMatrix();

    // transform keyframe
    pcl::PointCloud<PointType>::Ptr keyframe_t_ = std::make_shared<pcl::PointCloud<PointType>>();
    pcl::transformPointCloud (*kf[k].second, *keyframe_t_, T);

    // add to map
    *updated_map_ += *keyframe_t_;

  }

  // voxelize map for visualization
  if (this->voxelize_) {
    this->voxel_viz.setInputCloud(updated_map_);
    this->voxel_viz.filter(*updated_map_);
  }

  this->current_map = updated_map_;

}

void vectr_slam::MapNode::savePcd(
    std::shared_ptr<vectr_slam::srv::SavePCD::Request> req,
    std::shared_ptr<vectr_slam::srv::SavePCD::Response> res
) {

  pcl::PointCloud<PointType>::Ptr m = std::make_shared<pcl::PointCloud<PointType>>(*this->current_map);

  float leaf_size = req->leaf_size;
  std::string p = req->save_path;

  std::cout << std::setprecision(2) << "Saving map to " << p + "/vectr_slam_map.pcd"
    << " with leaf size " << to_string_with_precision(leaf_size, 2) << "... "; std::cout.flush();

  // voxelize map
  pcl::VoxelGrid<PointType> vg;
  vg.setLeafSize(leaf_size, leaf_size, leaf_size);
  vg.setInputCloud(m);
  vg.filter(*m);

  // save map
  int ret = pcl::io::savePCDFileBinary(p + "/vectr_slam_map.pcd", *m);
  res->success = ret == 0;

  if (res->success) {
    std::cout << "done" << std::endl;
  } else {
    std::cout << "failed" << std::endl;
  }

}
