#!/usr/bin/env python3

import rosbag
import sys

def get_grav_est(bag_path):
    grav_est = None
    bag = rosbag.Bag(bag_path)
    for topic, msg, t in bag.read_messages(topics=['/robot/vectr_slam']):
        grav_est = (msg.state.gravity.x, msg.state.gravity.y, msg.state.gravity.z)
    bag.close()
    return grav_est

if __name__ == '__main__':
    print(get_grav_est(sys.argv[1]))
