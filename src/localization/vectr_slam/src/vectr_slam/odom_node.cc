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

#include "vectr_slam/odom.h"

int main(int argc, char** argv) {

  mallopt(M_ARENA_MAX, 1);

  rclcpp::init(argc, argv);

  auto node = std::make_shared<vectr_slam::OdomNode>();
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(node);
  executor.spin();

  rclcpp::shutdown();

  return 0;

}
