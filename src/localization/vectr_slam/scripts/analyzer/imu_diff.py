#!/usr/bin/env python3

import rosbag
import sys

avg = 0
mse = 0
n = 0

bag = rosbag.Bag(sys.argv[1])
for topic, msg, t in bag.read_messages(topics=['/robot/vectr_slam']):
    avg += msg.metrics.imu_diff_pos
    mse += msg.metrics.imu_diff_pos**2
    n += 1
bag.close()

print("Average: {}".format(avg/n))
print("RMSE: {}".format((mse/n)**0.5))
