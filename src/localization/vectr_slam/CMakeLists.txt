###########################################################
#                                                         #
# Copyright (c) 2023                                      #
#                                                         #
# The Verifiable & Control-Theoretic Robotics (VECTR) Lab #
# University of California, Los Angeles                   #
#                                                         #
# Authors: Kenny J. Chen, Ryan Nemiroff, Brett T. Lopez   #
# Contact: {kennyjchen, ryguyn, btlopez}@ucla.edu         #
#                                                         #
###########################################################

cmake_minimum_required(VERSION 3.12.4)
project(vectr_slam)

find_package(rosidl_default_generators REQUIRED)
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(pcl_ros REQUIRED)

find_package(PCL REQUIRED)
find_package(Eigen3 REQUIRED )
find_package(Threads REQUIRED)
find_package(GTSAM REQUIRED )
find_package(GTSAM_UNSTABLE REQUIRED)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_BUILD_TYPE "Release")

include(FindOpenMP)
if(OPENMP_FOUND)
  set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} ${OpenMP_C_FLAGS}")
  set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} ${OpenMP_CXX_FLAGS}")
  set(CMAKE_EXE_LINKER_FLAGS "${CMAKE_EXE_LINKER_FLAGS} ${OpenMP_EXE_LINKER_FLAGS}")
else(OPENMP_FOUND)
  message("ERROR: OpenMP could not be found.")
endif(OPENMP_FOUND)

set(CMAKE_THREAD_PREFER_PTHREAD TRUE)
set(THREADS_PREFER_PTHREAD_FLAG TRUE)

# Not all machines have <cpuid.h> available
set(CMAKE_TRY_COMPILE_TARGET_TYPE STATIC_LIBRARY)
file(WRITE ${CMAKE_BINARY_DIR}/test_cpuid.cpp "#include <cpuid.h>")
try_compile(HAS_CPUID ${CMAKE_BINARY_DIR} ${CMAKE_BINARY_DIR}/test_cpuid.cpp)
file(REMOVE ${CMAKE_BINARY_DIR}/test_cpuid.cpp)
if(HAS_CPUID)
  add_compile_definitions(HAS_CPUID)
endif()

set(msg_files
  "msg/VectrSlam.msg"
  "msg/Info.msg"
  "msg/Sensor.msg"
  "msg/State.msg"
  "msg/Metrics.msg"
  "msg/Statistics.msg"
  "msg/Odom2Map.msg"
  "msg/Map2Odom.msg"
)

set(srv_files
  srv/SavePCD.srv
)

rosidl_generate_interfaces(
    ${PROJECT_NAME}
    ${srv_files}
    ${msg_files}
    DEPENDENCIES
    rclcpp
    geometry_msgs
    sensor_msgs
    nav_msgs
    visualization_msgs
    std_msgs
)
rosidl_get_typesupport_target(cpp_typesupport_target
  ${PROJECT_NAME} rosidl_typesupport_cpp)

include_directories(include)
include_directories(SYSTEM)
include_directories(${PCL_INCLUDE_DIRS})
include_directories(${EIGEN3_INCLUDE_DIR})
include_directories(${GTSAM_INCLUDE_DIRS})

# NanoFLANN
add_library(nanoflann STATIC
  src/nano_gicp/nanoflann.cc
)
target_link_libraries(nanoflann ${PCL_LIBRARIES})
ament_target_dependencies(nanoflann)

# NanoGICP
add_library(nano_gicp STATIC
  src/nano_gicp/lsq_registration.cc
  src/nano_gicp/nano_gicp.cc
)
target_link_libraries(nano_gicp ${PCL_LIBRARIES} ${OpenMP_LIBS} nanoflann)
ament_target_dependencies(nano_gicp)

# IMU Estimation
add_library(imu_est STATIC
  src/imu_est/Unit3Smooth.cpp
)
target_link_libraries(imu_est gtsam)
ament_target_dependencies(imu_est)

# Typesupport target
rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} "rosidl_typesupport_cpp")

# Odometry Node
add_executable(vectr_slam_odom_node src/vectr_slam/odom_node.cc src/vectr_slam/odom.cc)
target_compile_options(vectr_slam_odom_node PRIVATE ${OpenMP_FLAGS})
target_link_libraries(vectr_slam_odom_node ${PCL_LIBRARIES} ${OpenMP_LIBS} Threads::Threads nano_gicp imu_est gtsam gtsam_unstable)
ament_target_dependencies(
  vectr_slam_odom_node 
  "tf2_ros" 
  "pcl_ros" 
  "rclcpp" 
  "pcl_conversions" 
  "nav_msgs" 
  "sensor_msgs" 
  "geometry_msgs" 
  "visualization_msgs" 
  "std_msgs"
)
target_link_libraries(vectr_slam_odom_node ${cpp_typesupport_target})

# Mapping Node
add_executable (vectr_slam_map_node src/vectr_slam/map_node.cc src/vectr_slam/map.cc)
target_compile_options(vectr_slam_map_node PRIVATE ${OpenMP_FLAGS})
target_link_libraries(vectr_slam_map_node ${PCL_LIBRARIES} ${OpenMP_LIBS} Threads::Threads nano_gicp imu_est gtsam)
ament_target_dependencies(
  vectr_slam_map_node 
  "tf2_ros" 
  "pcl_ros" 
  "rclcpp" 
  "pcl_conversions" 
  "geometry_msgs" 
  "visualization_msgs"
  "sensor_msgs" 
  "std_msgs"
  "nav_msgs"
  "tf2_geometry_msgs"
)
target_link_libraries(vectr_slam_map_node ${cpp_typesupport_target})

ament_export_include_directories(include)
ament_export_libraries(${PROJECT_NAME} nano_gicp nanoflann)
ament_export_dependencies(
  rosidl_default_runtime
  rclcpp 
  std_msgs 
  sensor_msgs 
  geometry_msgs 
  visualization_msgs
  nav_msgs
  pcl_ros)
ament_package()

# Binaries
install( TARGETS vectr_slam_odom_node vectr_slam_map_node
         DESTINATION lib/${PROJECT_NAME} )
install( DIRECTORY cfg launch
         DESTINATION share/${PROJECT_NAME} )

add_compile_options(-std=c++14)
link_directories(${PCL_LIBRARY_DIRS})