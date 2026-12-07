#!/usr/bin/env python3

import os
import sys
import numpy as np
import subprocess

from final_grav_est import get_grav_est

subprocess.run(["evo_traj", "bag", sys.argv[2], "/robot/vectr_slam/odom_node/pose", "--save_as_tum"])
os.remove(os.path.join(os.path.expanduser('~'), ".evo/evo.log"))
subprocess.run(["evo_traj", "tum", "--ref", sys.argv[1], "robot_vectr_slam_odom_node_pose.tum", "-a", "--t_offset", "-0.05", "--t_max_diff", "0.05", "-p"])
# subprocess.run(["evo_ape", "tum", sys.argv[1], "robot_vectr_slam_odom_node_pose.tum", "-a", "--t_offset", "-0.05"])
os.remove("robot_vectr_slam_odom_node_pose.tum")

R = np.zeros((3, 3))

found_rotation = False
i = 0
with open(os.path.join(os.path.expanduser('~'), ".evo/evo.log"), "r") as f:
    for line in f:
        if found_rotation:
            R[i] = np.array([float(x) for x in line.replace('[', '').replace(']', '').strip().split(' ') if x != ''])
            i += 1
            if i == 3:
                break
        if "Rotation of alignment:" in line:
            found_rotation = True

grav = get_grav_est(sys.argv[2])
# grav = np.array([0, 0, 1.0])
# print(grav)
grav = grav / np.linalg.norm(grav)
grav = R @ grav

print(np.rad2deg(np.arccos(np.clip(np.dot(grav, np.array([0, 0, 1.0])), -1, 1))), "degrees")
