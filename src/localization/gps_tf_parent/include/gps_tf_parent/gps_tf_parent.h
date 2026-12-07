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

#ifndef GEOFOG_GPS_TO_ODOM_DIFFERENCE_H_
#define GEOFOG_GPS_TO_ODOM_DIFFERENCE_H_

#include <chrono>
#include <optional>

#include <rclcpp/rclcpp.hpp>

#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <nav_msgs/msg/odometry.hpp>

#include <tf2/LinearMath/Transform.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/static_transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/message_filter.h>
#include <tf2_ros/create_timer_ros.hpp>
#include <message_filters/subscriber.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <std_srvs/srv/set_bool.hpp>

#include <gps_tf_parent/util.h>
#include <phx_dyncfg_manager/phx_dyncfg_manager.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <queue>

#include <diagnostic_updater/diagnostic_updater.hpp>
#include <diagnostic_updater/publisher.hpp>

#include <std_msgs/msg/float64.hpp>
#include <gps_tf_parent/srv/set_initial_heading.hpp>

using namespace std;
namespace fs = std::filesystem;

///
/// @brief      This node looks at the TF tree and publishes new frames to maintain GPS reference
///             frame. It assumes that we want a hierarchy of the form 'utm' -> 'map' -> 'odom' -> base_link
///             where the map frame the location where the first GPS measurement was received and utm is 
///             the location of the current UTM zone origin on the equator.
///
///             Also consider other mode utm -> gps -> odom -> base_link where gps is provided as parameter, a local datum
///             We could make this take in navsatfix messages or other GPS data. Doing this first for navsat fix

template<typename T>
struct CompareTuplesDet {
    bool operator()(const std::tuple<double, T, T>& a, const std::tuple<double, T, T>& b) const {
        // Custom comparison: just use the first number in the tuple, which is the covariance determinant 
        return (std::get<0>(a) < std::get<0>(b));
    }
};

class GpsTfParent : public rclcpp::Node {

   public:
    explicit GpsTfParent();
    ~GpsTfParent();
    void InitParams();

   private:
    // initialization methods
    void InitROSEntities();
    void StartThreads();

    // Actually send the computed GPS transforms
    // once a GPS message is received
    void timer_callback();

    void NSFCallback(const sensor_msgs::msg::NavSatFix::SharedPtr gps_msg); // For ublox
    void OdomCallback(const nav_msgs::msg::Odometry::SharedPtr gps_msg); // For geofog
    void SendVisualizationMarkers();
    void HandleUTM(const geometry_msgs::msg::Point& utm, const std_msgs::msg::Header& header, double cov_det);
    void filter_best_n_points(std::vector<std::tuple<double, double, geometry_msgs::msg::Vector3, geometry_msgs::msg::Vector3>>& points,
            double curr_displacement, double tau, double scale, int n);
    geometry_msgs::msg::TransformStamped getMostRecentTF(const std::string& child_frame, const std::string& parent_frame);
    void StopTransformCallback(const std::shared_ptr<std_srvs::srv::SetBool::Request> req, std::shared_ptr<std_srvs::srv::SetBool::Response> res);
    void DeferredSubscriptionToFilterTopics();

    bool SetInitialHeading(const gps_tf_parent::srv::SetInitialHeading::Request::SharedPtr req, const gps_tf_parent::srv::SetInitialHeading::Response::SharedPtr rsp);



    ////// 
    // Diagnostics
    /////
    std::unique_ptr<diagnostic_updater::Updater> diagnostics;
    void produce_diagnostics(diagnostic_updater::DiagnosticStatusWrapper& stat);
    rclcpp::Time last_accepted_measurement_time_;
    double last_rejected_covariance_det_;
    double last_accepted_covariance_det_;
    string operation_state_description_;
    string initial_heading_source_description_;

    //////
    // Subscribers
    //////

    //rclcpp::Subscription<sensor_msgs::msg::NavSatFix>::SharedPtr
    message_filters::Subscriber<sensor_msgs::msg::NavSatFix>
        nsf_sub_;
    //rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr
    message_filters::Subscriber<nav_msgs::msg::Odometry>
        gps_odom_sub_;
    tf2_ros::CreateTimerROS::SharedPtr tf2_create_timer_ros_;
    std::shared_ptr<tf2_ros::MessageFilter<nav_msgs::msg::Odometry>> tf2_gps_odom_filter_;
    std::shared_ptr<tf2_ros::MessageFilter<sensor_msgs::msg::NavSatFix>> tf2_gps_nsf_filter_; // Use tf2_ros message filters to make sure transforms are ready
    
    rclcpp::CallbackGroup::SharedPtr cb_group_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr
        marker_pub_;
    rclcpp::Publisher<sensor_msgs::msg::NavSatFix>::SharedPtr
        gps_filtered_pub_;

    //////
    // TF
    //////

    shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
    shared_ptr<tf2_ros::StaticTransformBroadcaster> tf_static_broadcaster_;
    shared_ptr<tf2_ros::TransformListener> tf_listener_;
    shared_ptr<tf2_ros::Buffer> tf_buffer_;

    //////
    // parameters
    //////

    bool northern_hemisphere_mode_; 
    double datum_easting_;
    double datum_northing_;
    double max_covariance_det_;
    bool ignore_altitude_covariance_;
    geometry_msgs::msg::Point map_origin_;
    bool gps_data_received_;
    string local_frame_;
    string global_frame_;
    string gps_odom_topic_;
    string navsat_topic_;
    bool use_sim_delays_;
    bool stop_transform_;
    bool manual_stop_transform_;
    tf2::Transform utm_to_global_;
    tf2::Transform global_to_local_;
    double min_displacement_;
    double initial_orientation_yaw_;
    sensor_msgs::msg::NavSatFix gps_msg_;
    std_msgs::msg::Header gps_msg_header_;
    bool gps_msg_used_;
    tf2::Transform g_gps;
    geometry_msgs::msg::Vector3 gps_pt;
    int window_size_;
    bool best_instead_of_latest_;
    double characteristic_displacement_;
    double scale_;
    int utm_zone_;
    double covar_factor_;
    std::vector<std::pair<geometry_msgs::msg::Vector3, geometry_msgs::msg::Vector3>> gps_track_history;  // Next, make this a fixed window of the recent past
    std::priority_queue<std::tuple<double, geometry_msgs::msg::Vector3, geometry_msgs::msg::Vector3>, 
        std::vector<std::tuple<double, geometry_msgs::msg::Vector3, geometry_msgs::msg::Vector3>>, 
        CompareTuplesDet<geometry_msgs::msg::Vector3>> gps_track_queue;  // First parameter is how good the measurement is(lower is better) to sort on for removing the worst
    geometry_msgs::msg::Vector3 last_attempted_track_point_;
    std::vector<geometry_msgs::msg::Vector3> raw_gps_trajectory_;
    std::vector<geometry_msgs::msg::Vector3> filtered_gps_trajectory_;
    std::vector<std::tuple<double, double, geometry_msgs::msg::Vector3, geometry_msgs::msg::Vector3>> current_track_points_;
    bool moved_enough_since_last_traj_raw_;
    bool moved_enough_since_last_traj_filtered_;
    double path_length_curr_;


    std::shared_ptr<DynamicParameterManagerNode> dyncfg_node_ptr_;
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr stop_trans_srv_;
    rclcpp::Service<gps_tf_parent::srv::SetInitialHeading>::SharedPtr set_initial_heading_srv_;

};  // class GeofogGpsToOdomDifference

#endif  // GEOFOG_GPS_TO_ODOM_DIFFERENCE_H_
