# vectr_slam_ws

Standalone VECTR SLAM extracted from phoenix-r2 (branch kasiv/LRP_dev). It also
includes the packages that Phoenix's `mapping_launch/launch/mapping.launch.xml`
uses. Phoenix is not needed. The only dependencies are apt and ROS Jazzy packages.

| Package | From (phoenix-r2) | Why |
|---|---|---|
| `vectr_slam` | `src/mapping/vectr_slam` | odom + map nodes, msgs, cfg/ for all robots |
| `gps_tf_parent` | `src/estimation/gps_tf_parent` | publishes `datum -> map` from GPS |
| `phx_dyncfg_manager` | `src/utils/phx_dyncfg_manager` | small param helper lib `gps_tf_parent` needs (source only, not on apt) |
| `vectr_slam_bringup` | new, replaces `mapping_launch` | standalone `mapping.launch.xml` |

To merge this into another workspace, copy the four folders into its `src/`.

## Install dependencies (Ubuntu 24.04 + ROS 2 Jazzy)

```bash
sudo apt install ros-jazzy-pcl-ros ros-jazzy-pcl-conversions ros-jazzy-gtsam \
  ros-jazzy-diagnostic-updater ros-jazzy-topic-tools ros-jazzy-tf2-eigen \
  ros-jazzy-tf2-geometry-msgs libgeographiclib-dev libpcl-dev libeigen3-dev libboost-all-dev
```
or `rosdep install --from-paths src --ignore-src -y`, which resolves to the same packages.

The stock `ros-jazzy-gtsam` (4.2.0) includes `gtsam_unstable`, which vectr_slam needs.
Phoenix's `arl-gtsam` apt package is not required.

## Build

```bash
cd ~/vectr_slam_ws
source /opt/ros/jazzy/setup.bash
# If conda is active, deactivate it first (it breaks ament: "No module named catkin_pkg")
colcon build
source install/setup.bash
```

## Run

```bash
ros2 launch vectr_slam_bringup mapping.launch.xml \
  lidar_topic:=/my/points imu_topic:=/my/imu gps_topic:=/my/gps/fix \
  robot_params:=/path/to/my_robot.yaml
```

Defaults: lidar `/points`, IMU `/imu`, GPS `/gps/fix`, frames `map`/`odom`/`base_link`.
Run `ros2 launch vectr_slam_bringup mapping.launch.xml --show-args` to list all args.

- `robot_params`: robot yaml with extrinsics (`baselink2imu`, `baselink2lidar`) and tuning. The default is a copy of
  Phoenix's `warthog1.yaml`. **Make your own** from `vectr_slam/cfg/*.yaml` for your robot.
- `frame_prefix:="warthog1/"` gives the Phoenix `warthog1/map`-style frame names. You can also set
  `map_frame`, `odom_frame`, `baselink_frame`, `lidar_frame`, `imu_frame` one at a time.
- `use_gps_tf_parent:=false`: SLAM only, with no GPS or datum.
- `datum_easting` / `datum_northing` / `utm_zone`: the defaults (384100, 4356600, zone 18) are the
  Phoenix site. **Set them for your site.**
- `relay_odom:=true` republishes SLAM odom on `odom_relay_topic` (default `/odometry/local`).

`ros2 launch vectr_slam vectr_slam.launch.py pointcloud_topic:=... imu_topic:=... robot_params:=...`
is a minimal alternative with SLAM only and an optional rviz.

## Requirements on the robot you're integrating with

1. **TF ownership.** vectr_slam publishes `map -> odom` and `odom -> base_link`. Nothing else
   may publish those. For example, turn off `publish_tf` in robot_localization or wheel odometry.
2. **Lidar.** A PointCloud2 with a per-point time field: `t` (Ouster), `time` (Velodyne) or `timestamp` (Hesai).
   The sensor type is detected automatically.
3. **Extrinsics** come from `robot_params`, not TF. vectr_slam does not need base_link->lidar/imu in TF.
4. **GPS (gps_tf_parent only).** TF must contain a transform from `map` to the NavSatFix
   `header.frame_id`. In practice that means a `base_link -> <gps frame>` from your URDF or a static TF.

## Changes vs. the Phoenix copies

- `vectr_slam/CMakeLists.txt`: added `find_package(GTSAM_UNSTABLE)`. Without it, linking fails with
  `cannot find -lgtsam_unstable` against stock `ros-jazzy-gtsam`, which installs to a non-default lib dir.
- `vectr_slam/package.xml`: declares `pcl_conversions` and `eigen`, which were used but not declared.
- `vectr_slam/launch/vectr_slam.launch.py`: it loaded a non-existent `cfg/vectr_slam.yaml`. It now loads
  `params.yaml` plus a `robot_params` arg.
- `gps_tf_parent/CMakeLists.txt`: if the static `libGeographicLib.a` is missing, it now links the shared library instead.
- `gps_tf_parent/package.xml`: `phx_dyncfg_manager` and `geographiclib` changed from build-only to full depends.
- Launch: no `ROBOT_NAME` env and no `/<name>/sensors/...` topics. `gps_topic` is declared, and
  `robot_params` is a path arg. The gvom branch and the sim/rzr IMU-topic switching are gone.
