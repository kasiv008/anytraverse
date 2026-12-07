// Copyright 2024 US DEVCOM Army Research Laboratory
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <sstream>

#include <GeographicLib/Geocentric.hpp>
#include <GeographicLib/UTMUPS.hpp>
#include <gps_tf_parent/gps_tf_parent.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2/LinearMath/Transform.hpp>
#include <Eigen/Geometry>
#include <Eigen/Core>
#include <cmath>
#include <future>
#include <chrono>
#include <thread>

GpsTfParent::GpsTfParent()
    : Node("gps_tf_parent") {

    //RCLCPP_INFO(this->get_logger(),
    //            "GPS TF Parent node is created.");
    operation_state_description_ = "Node uninitialized";
    gps_data_received_ = false;
    gps_msg_used_ = false;
    path_length_curr_ = 0.0;
    stop_transform_ = false;
    manual_stop_transform_ = false;
    diagnostics = std::make_unique<diagnostic_updater::Updater>(this);
    diagnostics->setHardwareID("none");
    diagnostics->add("GPS TF PARENT status", this, &GpsTfParent::produce_diagnostics);
    last_accepted_covariance_det_= -1.0;
    last_rejected_covariance_det_= -1.0;
    last_accepted_measurement_time_ = now();
}

GpsTfParent::~GpsTfParent() {
    RCLCPP_INFO(this->get_logger(),
                "GPS TF Parent node is destroyed.");
}

void GpsTfParent::InitParams() {
    //RCLCPP_INFO(this->get_logger(), "Initialize the parameters");
    operation_state_description_ = "Initializing ROS2 parameters";

    dyncfg_node_ptr_ = std::make_shared<DynamicParameterManagerNode>(weak_from_this());
    //dyncfg_node_ptr_->declareParam(std::string("datum_easting"), datum_easting_, 166640.0, std::string("The easting in UTM coordinates (for local reference)"), 166640.0, 833360.0); //166640 is really the minimum UTM easting, since the false origin is 500km west of central meridian
    dyncfg_node_ptr_->declareParam(std::string("datum_easting"), datum_easting_, 0.0, std::string("The easting in UTM coordinates (for local reference)"), 0.0, 833360.0); // but it is probably more convenient for the default datum to be at this false origin
    dyncfg_node_ptr_->declareParam(std::string("datum_northing"), datum_northing_, 0.0, std::string("The northing in UTM coordinates (for local reference)"), 0.0, 9400000.0);
    dyncfg_node_ptr_->declareParam(std::string("northern_hemisphere_mode"), northern_hemisphere_mode_, true, std::string("Set to false to operate in southern hemsipehere"));
    dyncfg_node_ptr_->declareParam(std::string("min_displacement"), min_displacement_, 1.0, std::string("Minimum displacement to take new GPS sample for smoothing common reference"), 0.0, 100.0);
    dyncfg_node_ptr_->declareParam(std::string("window_size"), window_size_, 30, std::string("Length of the GPS measurement window to smooth over. less than 2 means no limit."), -1, 1000);
    dyncfg_node_ptr_->declareParam(std::string("best_instead_of_latest"), best_instead_of_latest_, false, std::string("Keep the best GPS over the window size instead of the latest (for going into deep woods)"));
    dyncfg_node_ptr_->declareParam(std::string("characteristic_displacement"), characteristic_displacement_, 100.0, std::string("How many meters of traversal before the goodness is scaled by .5 ish", 1.0, 999999.0));
    dyncfg_node_ptr_->declareParam(std::string("initial_orientation_yaw"), initial_orientation_yaw_, 0.0, std::string("Use this yaw angle (from east) until we get a 2 point gps maneuver. Degrees, to make LLMs happy", -180.0, 180.0));
    dyncfg_node_ptr_->declareParam(std::string("scale"), scale_, 100.0, std::string("How much to scale the quality reduction over path length", 1.0, 99999.0));
    dyncfg_node_ptr_->declareParam(std::string("utm_zone"), utm_zone_, 18, std::string("Which utm zone to publish utm->utm_18. Will override if input is navsatfix (needed for geofog)"), 1, 60);
    dyncfg_node_ptr_->declareParam(std::string("max_covariance_det"), max_covariance_det_, -1.0, std::string("Maximum determinant of the covariance on the GPS measurement - larger -> filter out"), -1.0, 99999.0);
    dyncfg_node_ptr_->declareParam(std::string("ignore_altitude_covariance"), ignore_altitude_covariance_, true, std::string("Ignore the altitude element of covariance when deciding to filter"));
    dyncfg_node_ptr_->declareParam(std::string("covar_factor"), covar_factor_, 1.0, std::string("Covariance multiplicative factor - for testing only!!! Leave at 1 unless you know what you are doing!!!"), 0.01, 99999.0);
    gps_odom_topic_ = this->declare_parameter<std::string>(
        "gps_odom_topic", "unused");
    navsat_topic_ = this->declare_parameter<std::string>(
        "navsat_topic", "unused");

    utm_zone_ = this->declare_parameter<int>(
        "gps_odom_utm_zone", -1);

    gps_odom_topic_ = this->get_parameter("gps_odom_topic").as_string();
    navsat_topic_ = this->get_parameter("navsat_topic").as_string();

    local_frame_ = this->declare_parameter<std::string>("local_frame", "ODOM_OR_MAP_PLEASE_SPECIFY_local_frame");
    local_frame_ = this->get_parameter("local_frame").as_string();

    global_frame_ = this->declare_parameter<std::string>("global_frame", "datum");
    global_frame_ = this->get_parameter("global_frame").as_string();

    utm_zone_ = this->get_parameter("gps_odom_utm_zone").as_int();
    max_covariance_det_ = this->get_parameter("max_covariance_det").as_double();
    InitROSEntities();
}

void GpsTfParent::InitROSEntities() {
    //RCLCPP_INFO(this->get_logger(), "Register the publishers & subscribers");
    operation_state_description_ = "Registering publishers and subscribers";

    // TF instances
    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
    tf2_create_timer_ros_ = std::make_shared<tf2_ros::CreateTimerROS>(this->get_node_base_interface(), this->get_node_timers_interface()); // Used for tf2 message filter
    tf_buffer_->setCreateTimerInterface(tf2_create_timer_ros_);
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    tf_broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(this);
    tf_static_broadcaster_ = std::make_shared<tf2_ros::StaticTransformBroadcaster>(this);

    marker_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>(
        "visualization_marker_array", 10);
    gps_filtered_pub_ = this->create_publisher<sensor_msgs::msg::NavSatFix>(
        "gps_fix_filtered", 10);
    stop_trans_srv_ = this->create_service<std_srvs::srv::SetBool>("stop_transform", 
        std::bind(&GpsTfParent::StopTransformCallback, this, std::placeholders::_1, std::placeholders::_2));
    set_initial_heading_srv_ = this->create_service<gps_tf_parent::srv::SetInitialHeading>("set_initial_heading", 
        std::bind(&GpsTfParent::SetInitialHeading, this, std::placeholders::_1, std::placeholders::_2));
     //TODO make this wait for a few seconds, or better, until SLAM reports ready

    std::future<void> wait_for_tf_data = std::async(std::launch::async, [this] () {
        RCLCPP_INFO(this->get_logger(), "TF_GPS_PARENT waiting for a few seconds for transforms to stabilize");
        std::this_thread::sleep_for(std::chrono::seconds(3));
        RCLCPP_INFO(this->get_logger(), "TF_GPS_PARENT Initializing - hopefully all transforms are ready");
    });
    operation_state_description_ = "Waiting a few seconds for TF buffers to populate";

    wait_for_tf_data.wait();

    timer_ = create_wall_timer(
        30ms, std::bind(&GpsTfParent::timer_callback, this));
    DeferredSubscriptionToFilterTopics();
    
}
bool GpsTfParent::SetInitialHeading(const gps_tf_parent::srv::SetInitialHeading::Request::SharedPtr req, gps_tf_parent::srv::SetInitialHeading::Response::SharedPtr rsp) {
    initial_orientation_yaw_= req->initial_heading_degrees;
    return true;
}

void GpsTfParent::produce_diagnostics(diagnostic_updater::DiagnosticStatusWrapper& stat) {
    rclcpp::Time curr_time = now();
    rclcpp::Duration accepted_measurement_latency = curr_time - last_accepted_measurement_time_;
    stat.summary(diagnostic_msgs::msg::DiagnosticStatus::OK, "GPS TF Parent operation condition");
    stat.add("Operation state", operation_state_description_);
    stat.addf("Accepted measurement latency", "Latency of last accepted GPS correction %f (s)", accepted_measurement_latency.seconds());
    stat.addf("Last accepted measurement determinant", "Determinant of last accepted GPS measurement: %f (m^3)", last_accepted_covariance_det_);
    stat.addf("Last rejected measurement determinant", "Determinant of last rejected GPS measurement: %f (m^3)", last_rejected_covariance_det_);

}

// Waiting to subscribe to the inputs until after the tf buffer has had a chance to get some stuff in it
void GpsTfParent::DeferredSubscriptionToFilterTopics() {
    //RCLCPP_INFO(this->get_logger(), "Activating -> Subscribing to GPS topics");
    operation_state_description_ = "Subscribing to sensor topics with tf message filters";
    std::chrono::duration<int> buffer_timeout(1);
    if (gps_odom_topic_ != "unused" && navsat_topic_ == "unused") {
        //Going in gps odom mode , for geofog type sensors
        gps_odom_sub_.subscribe(this, gps_odom_topic_);
        tf2_gps_odom_filter_ =
            std::make_shared<tf2_ros::MessageFilter<nav_msgs::msg::Odometry>>(
                gps_odom_sub_, *tf_buffer_, local_frame_, 100, this->get_node_logging_interface(),
                this->get_node_clock_interface(), buffer_timeout);
        tf2_gps_odom_filter_->registerCallback(&GpsTfParent::OdomCallback, this);
    } else if (gps_odom_topic_ == "unused" && navsat_topic_ != "unused") {
        // Going in navsat mode, for navsatfix messages. Note this is probably the only mode we need, can probably get rid of odom mode
        nsf_sub_.subscribe(this, navsat_topic_);
        tf2_gps_nsf_filter_ =
            std::make_shared<tf2_ros::MessageFilter<sensor_msgs::msg::NavSatFix>>(
                nsf_sub_, *tf_buffer_, local_frame_, 100, this->get_node_logging_interface(),
                this->get_node_clock_interface(), buffer_timeout);
        tf2_gps_nsf_filter_->registerCallback(&GpsTfParent::NSFCallback, this);
 
    } else {
        //Error
        RCLCPP_ERROR(this->get_logger(), "Invalid parameters for gps_odom_topic and navsat_topic. Only one can be specified at a time!");
        exit(1);
    }
    operation_state_description_ = "Awaiting first GPS data";

}

void GpsTfParent::StopTransformCallback(const std::shared_ptr<std_srvs::srv::SetBool::Request> req, std::shared_ptr<std_srvs::srv::SetBool::Response> res) {
    manual_stop_transform_ = req->data;
    res->success = true;
    
    if (manual_stop_transform_) {
        operation_state_description_ = "Transform publication paused by service request";
    } else {
        operation_state_description_ = "Sending GPS TF data";
    }
}

sensor_msgs::msg::NavSatFix UTMToNSF(const geometry_msgs::msg::Vector3& p, int zone, bool northp) {
    if (p.x < 0 || p.x > 1e6 || p.y < 0 || p.y > 1.1e7) {
        throw std::runtime_error("UTMToNSF: Invalid UTM input for GeographicLib. Zone is " + std::to_string(zone) + " and northp is " + std::to_string(northp) + " point " + std::to_string(p.x) + ", " + std::to_string(p.y));
    }

    double lat, lon;
    GeographicLib::UTMUPS::Reverse(zone, northp, p.x, p.y, lat, lon);
    sensor_msgs::msg::NavSatFix msg;
    msg.latitude = lat;
    msg.longitude = lon;
    msg.altitude = p.z;
    return msg;
}
double get_displacement (const geometry_msgs::msg::Vector3& a, const geometry_msgs::msg::Vector3& b) {
    return sqrt(pow(a.x - b.x, 2) + pow(a.y - b.y, 2) + pow(a.z - b.z, 2));
}
tf2::Transform umeyama_estimate_transform(const std::vector<std::pair<geometry_msgs::msg::Vector3, geometry_msgs::msg::Vector3>>& track) {
    Eigen::MatrixXf src(2, track.size());
    Eigen::MatrixXf dst(2, track.size());
    for (size_t i = 0; i < track.size(); i++) {
        src(0, i) = track[i].first.x;
        src(1, i) = track[i].first.y;
        dst(0, i) = track[i].second.x;
        dst(1, i) = track[i].second.y;
    }
    // Switching out to 2D estimate - faster locking and wont try to do barrel rolls during poor conditioning
    //Eigen::Matrix4f t = Eigen::umeyama(dst, src, false);
    //Eigen::Quaternionf q(t.block<3, 3>(0, 0));
    //tf2::Transform tf(tf2::Quaternion(q.x(), q.y(), q.z(), q.w()), tf2::Vector3(t(0, 3), t(1, 3), t(2, 3)));
    Eigen::Matrix3f t = Eigen::umeyama(dst, src, false);
    Eigen::Matrix3f r = t.block<3, 3>(0, 0);
    r(2, 0) = 0;
    r(2, 1) = 0;
    r(2, 2) = 1;
    r(0, 2) = 0;
    r(1, 2) = 0;
    Eigen::Quaternionf q(r);
    tf2::Transform tf(tf2::Quaternion(q.x(), q.y(), q.z(), q.w()), tf2::Vector3(t(0, 2), t(1, 2), 0.0));
    return tf;
}
geometry_msgs::msg::Point NSFToUTM(const sensor_msgs::msg::NavSatFix::SharedPtr& msg, int& zone, bool& northp) {
//    double lat, lon, h;
    double x, y, gamma, k;
    GeographicLib::UTMUPS::Forward(msg->latitude, msg->longitude, zone, northp, x, y, gamma, k);
    geometry_msgs::msg::Point p;
    p.x = x;
    p.y = y;
    p.z = msg->altitude;
    return p;
}
void GpsTfParent::OdomCallback(const nav_msgs::msg::Odometry::SharedPtr geofog_msg) {
    if (!manual_stop_transform_){
        operation_state_description_ = "Computing GPS alignment via odom message";
    }
    geometry_msgs::msg::Point utm = geofog_msg->pose.pose.position;
    double cov_det = geofog_msg->pose.covariance[0] * geofog_msg->pose.covariance[7];
    if (!ignore_altitude_covariance_) cov_det *=  geofog_msg->pose.covariance[14];
    if (max_covariance_det_ > 0.0) {
        if (cov_det > max_covariance_det_) {
            last_rejected_covariance_det_ = cov_det;
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "GPS covariance determinant is too high: %f > %f", cov_det, max_covariance_det_);
            stop_transform_ = true;
        }
        else if (cov_det < 0) {
            last_rejected_covariance_det_ = cov_det;
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "GPS covariance determinant is degenerate: %f", cov_det);
            stop_transform_ = true;
        } else {
            last_accepted_covariance_det_ = cov_det;
            last_accepted_measurement_time_ = now();
            stop_transform_ = false;
        }
    } else stop_transform_ = false;
    if (manual_stop_transform_) stop_transform_ = true; // Manual override to stop transform updates

    std_msgs::msg::Header tmp_header = geofog_msg->header;
    tmp_header.frame_id = geofog_msg->child_frame_id;
    HandleUTM(utm, tmp_header, cov_det);
}
void GpsTfParent::filter_best_n_points(std::vector<std::tuple<double, double, geometry_msgs::msg::Vector3, geometry_msgs::msg::Vector3>>& points, 
    double curr_displacement, double tau, double scale, int n) {
    if (points.size() <= n) return;
    std::sort(points.begin(), points.end(), [curr_displacement, tau, scale](const auto& a, const auto& b) {
        double disp_a = curr_displacement - std::get<1>(a);
        double disp_b = curr_displacement - std::get<1>(b);
        //badness_a = std::get<0>(a) * (1.0 + disp_a / 100.0);
        double badness_a = std::get<0>(a) * (1.0 + scale* std::tanh(disp_a / tau));
        double badness_b = std::get<0>(b) * (1.0 + scale* std::tanh(disp_b / tau));
        return badness_a < badness_b;
    });
//    for (auto & p : points) {
//        double disp_a = curr_displacement - std::get<1>(p);
//        //badness_a = std::get<0>(a) * (1.0 + disp_a / 100.0);
//        double badness_a = std::get<0>(p) * (1.0 + scale* std::tanh(disp_a / tau));
//         RCLCPP_INFO_STREAM(this->get_logger(), "Thinking about point with cov det " << std::get<0>(p) << " at displacement " << std::get<1>(p) << " this far back " << disp_a << " with badness " << badness_a);
//    }
    points.resize(n); // Keep only the best n points
}
void GpsTfParent::HandleUTM(const geometry_msgs::msg::Point& utm, const std_msgs::msg::Header& header, double cov_det) {
//    g_gps.setOrigin(tf2::Vector3(utm.x, utm.y, utm.z));
//    g_gps.setRotation(tf2::Quaternion(0, 0, 0, 1));
//    if (!gps_data_received_) {
//        map_origin_ = utm; // Iniitlaize the map origin when we get first gps message
//        utm_to_map_.setOrigin(tf2::Vector3(map_origin_.x, map_origin_.y, 0));
//        utm_to_map_.setRotation(tf2::Quaternion(0, 0, 0, 1));
//    }
    // Measurement of location in the map frame of the gps measurement
    gps_pt.x = utm.x - datum_easting_;
    gps_pt.y = utm.y - datum_northing_;
    gps_pt.z = utm.z;
    if (moved_enough_since_last_traj_raw_) {
        moved_enough_since_last_traj_raw_ = false;
        geometry_msgs::msg::Vector3 p;
        p.x = gps_pt.x; //utm.x - datum_easting_;
        p.y = gps_pt.y; //utm.y - datum_northing_;
        p.z = 0.0;
        raw_gps_trajectory_.push_back(p);
    }

    // Probalby want to 
    gps_msg_header_ = header;
    gps_data_received_ =true;
    try {
        // Grab the current local_frame -> gps antenna transform

        // Use longer timeout in sim mode
        tf2::Duration timeout = use_sim_delays_ ? tf2::Duration(2000ms) : tf2::Duration(500ms);

        geometry_msgs::msg::TransformStamped local_to_antenna_frame =
            tf_buffer_->lookupTransform(local_frame_, gps_msg_header_.frame_id,
                                        gps_msg_header_.stamp, timeout);

        if (current_track_points_.size() == 0 && gps_track_queue.size() == 0 && gps_track_history.size() == 0) { // in either mode, if we have no point history, initialize it with first point
            // Initialize the map to odom transform with 
            global_to_local_.setOrigin(tf2::Vector3(gps_pt.x, gps_pt.y, gps_pt.z));
            global_to_local_.setRotation(tf2::Quaternion(0, 0, 0, 1));
        }   
        if (current_track_points_.size() < 2 && gps_track_queue.size() < 2 && gps_track_history.size() < 2) { // in either mode, if we have no point history, initialize it with first point
            double yaw = initial_orientation_yaw_ * M_PI / 180.0;
            tf2::Quaternion q;
            q.setRPY(0, 0, yaw);
            global_to_local_.setRotation(q);
            SendVisualizationMarkers();
        }
        // Add the new samples to the track history
        if (best_instead_of_latest_) {
            double displacement = get_displacement(last_attempted_track_point_, local_to_antenna_frame.transform.translation);

            if (current_track_points_.size() ==0 || (displacement > min_displacement_ && !stop_transform_)) {
                moved_enough_since_last_traj_raw_ = true;
                moved_enough_since_last_traj_filtered_ = true;
                //if (gps_tracl_queue.size() != 0) path_length_curr_ += displacement;
                if (current_track_points_.size() != 0) path_length_curr_ += displacement;
                RCLCPP_DEBUG_STREAM(this->get_logger(), "Adding new point with cov det " << cov_det);
                //double badness = cov_det * (1.0 + path_length_curr_ / 100.0); // Penalize points more the further we are along the path
                double badness = cov_det * covar_factor_;
                current_track_points_.push_back(std::make_tuple(badness, path_length_curr_, gps_pt, local_to_antenna_frame.transform.translation));
                filter_best_n_points(current_track_points_, path_length_curr_, characteristic_displacement_, scale_, window_size_);
                if (current_track_points_.size() > 1) {
                    gps_track_history.clear();
                    for (const auto& t : current_track_points_) {
                        gps_track_history.push_back(std::make_pair(std::get<2>(t), std::get<3>(t)));
                    }
                    global_to_local_ = umeyama_estimate_transform(gps_track_history);
                }

                last_attempted_track_point_ = local_to_antenna_frame.transform.translation; // Save this so that we don't check but once per min_displacement_
                last_accepted_measurement_time_ = now(); // Should check to see that we kept this latest measurement...
                last_accepted_covariance_det_ = cov_det;
                SendVisualizationMarkers();
            }
        } else {
            if (gps_track_history.size() ==0 || (get_displacement(gps_track_history.back().second, local_to_antenna_frame.transform.translation) > min_displacement_ && !stop_transform_)) {
                moved_enough_since_last_traj_raw_ = true;
                moved_enough_since_last_traj_filtered_ = true;
                gps_track_history.push_back(std::make_pair(gps_pt, local_to_antenna_frame.transform.translation));

                while (gps_track_history.size() > window_size_ && window_size_ > 2) {
                    gps_track_history.erase(gps_track_history.begin()); // In latest mode, erase the earliest points to maintain window size
                }
                //Estimate the transform from the track history
                if (gps_track_history.size() > 1) {
                    global_to_local_ = umeyama_estimate_transform(gps_track_history);
                }
                last_accepted_measurement_time_ = now();
                last_accepted_covariance_det_ = cov_det;
                SendVisualizationMarkers();
            }
        }
    } catch (tf2::TransformException& ex) {
        RCLCPP_WARN(this->get_logger(), "Unable to send gps transforms : %s", ex.what());
    }
}

void GpsTfParent::NSFCallback(const sensor_msgs::msg::NavSatFix::SharedPtr gps_msg) {
    if (!manual_stop_transform_){
        operation_state_description_ = "Computing GPS alignment via navsatfix message";
    }
    double cov_det = gps_msg->position_covariance[0] * gps_msg->position_covariance[4];
    if (gps_msg->status.status < 0) {
        last_rejected_covariance_det_ = cov_det;
        RCLCPP_DEBUG(this->get_logger(), "No GPS fix");
        return;
    }
    if (!ignore_altitude_covariance_) cov_det *= gps_msg->position_covariance[8];
    if (max_covariance_det_ > 0.0) {
        if (cov_det > max_covariance_det_) {
            last_rejected_covariance_det_ = cov_det;
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "GPS covariance determinant is too high: %f > %f ", cov_det, max_covariance_det_);
            stop_transform_ = true;
        }
        else if (cov_det < 0) {
            last_rejected_covariance_det_ = cov_det;
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "GPS covariance determinant is degenerate: %f", cov_det);
            stop_transform_ = true;
        } else {
            stop_transform_ = false;
        }
    } else stop_transform_ = false;
    if (manual_stop_transform_) stop_transform_ = true; // Manual override to stop transform updates

    int zone; bool northp;
    geometry_msgs::msg::Point utm = NSFToUTM(gps_msg, zone, northp);
    utm_zone_ = zone;
    northern_hemisphere_mode_ = northp;
    HandleUTM(utm, gps_msg->header, cov_det);
}

void GpsTfParent::SendVisualizationMarkers() {
    visualization_msgs::msg::MarkerArray markers;
    // Send the GPS point
    visualization_msgs::msg::Marker utm_marker;
    utm_marker.header.frame_id = global_frame_;
    utm_marker.header.stamp = now();
    utm_marker.ns = "gps";
    utm_marker.id = 0;
    utm_marker.type = visualization_msgs::msg::Marker::SPHERE_LIST;
    utm_marker.action = visualization_msgs::msg::Marker::ADD;
    utm_marker.pose.orientation.x = 0;
    utm_marker.pose.orientation.y = 0;
    utm_marker.pose.orientation.z = 0;
    utm_marker.pose.orientation.w = 1;
    utm_marker.pose.position.x = 0;
    utm_marker.pose.position.y = 0;
    utm_marker.pose.position.z = 0;
    utm_marker.scale.x = 0.2;
    utm_marker.scale.y = 0.2;
    utm_marker.scale.z = 0.2;
    utm_marker.color.a = 1.0;
    utm_marker.color.r = 1.0;
    utm_marker.color.g = 0.0;
    utm_marker.color.b = 0.0;
    utm_marker.lifetime.sec = 0;
    utm_marker.frame_locked = true;
    visualization_msgs::msg::Marker odom_marker = utm_marker;
    visualization_msgs::msg::Marker raw_gps_traj_marker = utm_marker;
    odom_marker.color.g = 1.0;
    odom_marker.color.r = 0.0;
    odom_marker.header.frame_id = local_frame_;
    odom_marker.ns = "slam";
    for(int i = 0; i < gps_track_history.size(); i++) {
        geometry_msgs::msg::Vector3 gps_pt = gps_track_history[i].first;
        geometry_msgs::msg::Vector3 odom_pt = gps_track_history[i].second;
        geometry_msgs::msg::Point gps_p;
        gps_p.x = gps_pt.x;
        gps_p.y = gps_pt.y;
        gps_p.z = gps_pt.z;
        utm_marker.points.push_back(gps_p);

        geometry_msgs::msg::Point odom_p;
        odom_p.x = odom_pt.x;
        odom_p.y = odom_pt.y;
        odom_p.z = odom_pt.z;
        odom_marker.points.push_back(odom_p);
    }
    markers.markers.push_back(utm_marker);
    markers.markers.push_back(odom_marker);

    raw_gps_traj_marker.type = visualization_msgs::msg::Marker::LINE_STRIP;
    raw_gps_traj_marker.header.frame_id = "datum";
    raw_gps_traj_marker.ns = "raw_gps_traj";
    raw_gps_traj_marker.pose.position.x = 0;
    raw_gps_traj_marker.pose.position.y = 0;
    raw_gps_traj_marker.pose.position.z = 0;
    raw_gps_traj_marker.scale.x = 0.1;
    raw_gps_traj_marker.scale.y = 0.1;
    raw_gps_traj_marker.scale.z = 0.1;
    raw_gps_traj_marker.color.a = 0.75;
    raw_gps_traj_marker.color.r = 1.0;
    raw_gps_traj_marker.color.g = 0.0;
    raw_gps_traj_marker.color.b = 0.0;
    raw_gps_traj_marker.id = 0;
    visualization_msgs::msg::Marker filtered_gps_traj_marker = raw_gps_traj_marker;
    filtered_gps_traj_marker.color.r = 0.0;
    filtered_gps_traj_marker.color.g = 1.0;
    filtered_gps_traj_marker.color.b = 0.0;
    filtered_gps_traj_marker.ns = "filtered_gps_traj";
    for (int i = 0; i < raw_gps_trajectory_.size(); i++) {
        geometry_msgs::msg::Point p;
        p.x = raw_gps_trajectory_[i].x;
        p.y = raw_gps_trajectory_[i].y;
        p.z = raw_gps_trajectory_[i].z;
        raw_gps_traj_marker.points.push_back(p);
    }
    for (int i = 0; i < filtered_gps_trajectory_.size(); i++) {
        geometry_msgs::msg::Point p;
        p.x = filtered_gps_trajectory_[i].x;
        p.y = filtered_gps_trajectory_[i].y;
        p.z = filtered_gps_trajectory_[i].z;
        filtered_gps_traj_marker.points.push_back(p);
    }
    markers.markers.push_back(raw_gps_traj_marker);
    markers.markers.push_back(filtered_gps_traj_marker);

    marker_pub_->publish(markers);
}

void GpsTfParent::timer_callback() {
    if (!gps_data_received_) return;
    static bool static_transforms_sent = false;

    if (!static_transforms_sent) {
        geometry_msgs::msg::TransformStamped utm_to_utm_zone_msg;
        utm_to_utm_zone_msg.transform.translation.x = 0;
        utm_to_utm_zone_msg.transform.translation.y = 0;
        utm_to_utm_zone_msg.transform.translation.z = 0;
        utm_to_utm_zone_msg.transform.rotation.x = 0;
        utm_to_utm_zone_msg.transform.rotation.y = 0;
        utm_to_utm_zone_msg.transform.rotation.z = 0;
        utm_to_utm_zone_msg.transform.rotation.w = 1;
        utm_to_utm_zone_msg.child_frame_id = "utm";
        utm_to_utm_zone_msg.header.frame_id = "utm_" + std::to_string(utm_zone_);
        utm_to_utm_zone_msg.header.stamp = now();
        tf_static_broadcaster_->sendTransform(utm_to_utm_zone_msg);
        utm_to_global_ = tf2::Transform(tf2::Quaternion(0, 0, 0, 1), tf2::Vector3(datum_easting_, datum_northing_, 0));
        geometry_msgs::msg::TransformStamped utm_to_datum_msg;
        tf2::toMsg(utm_to_global_, utm_to_datum_msg.transform);
        utm_to_datum_msg.child_frame_id = "datum";
        utm_to_datum_msg.header.frame_id = "utm";
        utm_to_datum_msg.header.stamp = now();
        tf_static_broadcaster_->sendTransform(utm_to_datum_msg);
        static_transforms_sent = true;
    }

    try {
        //Compute the transforms which are sent on the timer
        geometry_msgs::msg::TransformStamped global_to_local_msg;
        tf2::toMsg(global_to_local_, global_to_local_msg.transform);
        global_to_local_msg.child_frame_id = local_frame_;
        global_to_local_msg.header.frame_id = global_frame_;
        global_to_local_msg.header.stamp = now();
        tf_broadcaster_->sendTransform(global_to_local_msg);
    } catch (tf2::TransformException& ex) {
        RCLCPP_WARN(this->get_logger(), "Unable to send gps transforms2 : %s", ex.what());
    }
    //Look up utm -> base_link transform that is most recent
 //   try {
        // Use longer timeout in sim mode
//        tf2::Duration timeout = use_sim_delays_ ? tf2::Duration(2000ms) : tf2::Duration(300ms);
        // Going to look up the transform at time 0 which should pull whatever the long ago gps to map frame was and 
        // concatenate it with the rest of the TF system
        //geometry_msgs::msg::TransformStamped utm_to_gps_msg =
        //    //tf_buffer_->lookupTransform("utm", gps_msg_header_.frame_id, now()-tf2::Duration(50ms), timeout);
        //    tf_buffer_->lookupTransform("utm", gps_msg_header_.frame_id, tf2::TimePointZero);
    try {
        geometry_msgs::msg::TransformStamped utm_to_gps_msg = 
            getMostRecentTF(gps_msg_header_.frame_id, "utm");
            //tf_buffer_->lookupTransform("utm", gps_msg_header_.frame_id, tf2::TimePointZero);
        sensor_msgs::msg::NavSatFix filtered_gps_msg = UTMToNSF(utm_to_gps_msg.transform.translation, utm_zone_, northern_hemisphere_mode_);
        filtered_gps_msg.header.stamp = utm_to_gps_msg.header.stamp;
        filtered_gps_msg.header.frame_id = gps_msg_header_.frame_id;
        filtered_gps_msg.position_covariance[0] = 0.1f;
        filtered_gps_msg.position_covariance[4] = 0.1f;
        filtered_gps_msg.position_covariance[8] = 0.1f; // So we can see them in rviz - note, we should use ceres instead of umeyama and use covariances and set here correctly
        filtered_gps_msg.position_covariance_type = sensor_msgs::msg::NavSatFix::COVARIANCE_TYPE_APPROXIMATED;
        filtered_gps_msg.status.status = sensor_msgs::msg::NavSatStatus::STATUS_FIX;
        filtered_gps_msg.status.service = sensor_msgs::msg::NavSatStatus::SERVICE_UNKNOWN;
        gps_filtered_pub_->publish(filtered_gps_msg); // Publish a SLAM augmented GPS message for display / TAK / whatever

        if (moved_enough_since_last_traj_filtered_) {
            moved_enough_since_last_traj_filtered_ = false;
            geometry_msgs::msg::Vector3 p;
            p.x = utm_to_gps_msg.transform.translation.x - datum_easting_;
            p.y = utm_to_gps_msg.transform.translation.y - datum_northing_;
            p.z = 0.0;
            filtered_gps_trajectory_.push_back(p);
        }
    }
    catch (const std::exception& ex) {
	    //TODO: Issue with math leading into UTMToNSF causing large numbers 
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 30000, "UTMToNSF failed: %s", ex.what());
    }
}
// This is a nifty idea - instead of using TimePointZero, which will go back to the most common time point on each frame, we will put it together by hand to get the most recent transforms
// no common time point.
geometry_msgs::msg::TransformStamped GpsTfParent::getMostRecentTF(const std::string& child_frame, const std::string& parent_frame) {
    tf2::Transform tf_out;
    tf_out.setIdentity();
    std::string current_parent;
    std::string current_child = child_frame;
    geometry_msgs::msg::TransformStamped tf_stamped;
    // Check parent and child frames are valid
    if (!tf_buffer_->_frameExists(child_frame)) {
        throw tf2::InvalidArgumentException("getMostRecentTF: Child frame " + child_frame + " does not exist in TF tree");
    }
    if (!tf_buffer_->_frameExists(parent_frame)) {
        throw tf2::InvalidArgumentException("getMostRecentTF: Parent frame " + parent_frame + " does not exist in TF tree");
    }
    tf_buffer_->_getParent(current_child, tf2::TimePointZero, current_parent);
    tf2::TimePoint mostRecentTime = tf2::TimePointZero;
    while (current_parent != "NO_PARENT") {
        geometry_msgs::msg::TransformStamped tf_tmp;
        tf_tmp = tf_buffer_->lookupTransform(current_parent, current_child, tf2::TimePointZero); // throws if transform not found between child and parent


        tf2::Stamped<tf2::Transform> tf_tmp_;
        tf2::fromMsg(tf_tmp, tf_tmp_);
        tf_out = tf_tmp_ * tf_out; // Compose the transforms
        if (tf_tmp_.stamp_ > mostRecentTime) mostRecentTime = tf_tmp_.stamp_; // Find the most up to date time - going to use this to output the time. We are assuming that the slower transforms are changing little
        if (current_parent == parent_frame) break; // Done when we reach the desired parent
        current_child = current_parent;
        tf_buffer_->_getParent(current_parent, tf2::TimePointZero, current_parent); // Walk the chain up to the parent. Note that this is going to work badly if we specify the frames backwards.
    }
    if (current_parent != parent_frame) {
        throw tf2::InvalidArgumentException("getMostRecentTF: Could not find a connection between child frame " + child_frame + " and parent frame " + parent_frame + " Make sure that these are specified to look up the tree");
    }
    tf2::Stamped<tf2::Transform> tf_out_stamped(tf_out, mostRecentTime, parent_frame);
    tf_stamped = tf2::toMsg(tf_out_stamped);
    tf_stamped.child_frame_id = child_frame;
    tf_stamped.header.frame_id = parent_frame;
    return tf_stamped;
}
