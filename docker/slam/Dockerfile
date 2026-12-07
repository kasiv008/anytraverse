# VECTR SLAM (lidar-inertial odometry + pose-graph map) for AnyTraverse.
#
# Owns the TF chain  map -> odom -> base_link  (plus datum -> map when
# gps_tf_parent is enabled). Nothing else in the stack may publish those.
# Sources live in src/localization/ (vendored from vectr_slam_ws, see
# src/localization/README.vectr_slam_ws.md). Robot extrinsics come from
# ${CONFIG_DIR}/vectr_slam.yaml, bind-mounted at runtime -- no rebuild to retune.
FROM ros:jazzy-ros-base

ENV DEBIAN_FRONTEND=noninteractive

# Deps from src/localization/README.vectr_slam_ws.md. Stock ros-jazzy-gtsam
# (4.2) ships gtsam_unstable, which vectr_slam needs.
RUN apt-get update && apt-get install -y --no-install-recommends \
    build-essential \
    cmake \
    python3-colcon-common-extensions \
    ros-jazzy-pcl-ros \
    ros-jazzy-pcl-conversions \
    ros-jazzy-gtsam \
    ros-jazzy-diagnostic-updater \
    ros-jazzy-topic-tools \
    ros-jazzy-tf2-eigen \
    ros-jazzy-tf2-geometry-msgs \
    ros-jazzy-rmw-zenoh-cpp \
    libgeographiclib-dev \
    libpcl-dev \
    libeigen3-dev \
    libboost-all-dev \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /ws
COPY src/localization/ ./src/localization/

RUN . /opt/ros/jazzy/setup.sh && \
    colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF \
      --packages-up-to vectr_slam_bringup \
    && rm -rf build log

COPY docker/slam/entrypoint.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh
ENTRYPOINT ["/entrypoint.sh"]
CMD ["ros2", "launch", "vectr_slam_bringup", "mapping.launch.xml", "--show-args"]
