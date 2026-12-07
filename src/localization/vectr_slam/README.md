# Direct LiDAR-Inertial Odometry and Mapping
Internal repository containing VECTR_SLAM.

## Instructions
Requires point cloud input of type `sensor_msgs::PointCloud2` and IMU input of type `sensor_msgs::Imu`.
Inputs must be time-synchronized.

This Branch ports original VECTR_SLAM from ROS1 to ROS2.

### Dependencies
- Ubuntu 22.04
- ROS2 Humble (`rclcpp`, `std_msgs`, `sensor_msgs`, `geometry_msgs`, `nav_msgs`, `pcl_ros`)
- C++ 17
- CMake >= `3.12.4`
- OpenMP >= `4.5`
- GTSAM >= `4.1`
- Point Cloud Library >= `1.10.0`
- Eigen >= `3.3.7`

#### To install dependencies interactively:
```
sudo add-apt-repository ppa:borglab/gtsam-release-4.1
sudo apt install libomp-dev libgtsam-dev libgtsam-unstable-dev libpcl-dev libeigen3-dev
```

#### Alternatively, to use the Phoenix-R2 CLI:
```
phx image setup -a software-properties-common
phx image update -r ppa:borglab/gtsam-release-4.1 -a libgtsam-dev -a libgtsam-unstable-dev
phx run
colcon build --packages-select vectr_slam
```

### Compiling
```
git clone https://github.com/vectr-ucla/localizer_dlio.git
colcon build
```

### Execution
```
ros2 launch vectr_slam vectr_slam.launch.py \
  rviz:={true, false} \
  pointcloud_topic:=/aquila1/os_cloud_node/points \
  imu_topic:=/aquila1/mpu6050/imu
```

### Services
```
ros2 service call /save_pcd \
  vectr_slam/srv/SavePCD \
  "{leaf_size: xxx, save_path: path/to/map}"
```

## Citation
```
@article{chen2022vectr_slam,
  title={Direct LiDAR-Inertial Odometry and Mapping},
  author={Chen, Kenny and Nemiroff, Ryan and Lopez, Brett T.},
  year={2022}
}
```

## License
This work is licensed under the terms of the MIT license.
