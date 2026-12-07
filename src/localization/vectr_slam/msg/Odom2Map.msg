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

std_msgs/Header header
std_msgs/Float64MultiArray connectivity
geometry_msgs/PoseStamped pose
float64[9] kf_pos_cov
int32[] submap_indices
sensor_msgs/PointCloud2 cloud
geometry_msgs/Vector3 grav
float64[4] grav_cov
