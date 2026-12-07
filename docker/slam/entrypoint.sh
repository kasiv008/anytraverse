#!/bin/bash
set -e
# Zenoh by default (robot stack); the sim compose overrides with rmw_fastrtps_cpp.
: "${RMW_IMPLEMENTATION:=rmw_zenoh_cpp}"
: "${ROS_DOMAIN_ID:=0}"
export RMW_IMPLEMENTATION ROS_DOMAIN_ID
source /opt/ros/jazzy/setup.bash
source /ws/install/setup.bash
exec "$@"
