#!/usr/bin/env python3

import rosbag
import sys
import matplotlib.pyplot as plt

t0 = -1
time_1 = []
a_bias_x_1 = []
a_bias_y_1 = []
a_bias_z_1 = []
imu_diff_1 = []

bag = rosbag.Bag(sys.argv[1])
for topic, msg, t in bag.read_messages(topics=['/robot/vectr_slam']):
    if t0 < 0:
        t0 = t.to_sec()
    time_1.append(t.to_sec() - t0)
    a_bias_x_1.append(msg.state.accel_bias.x)
    a_bias_y_1.append(msg.state.accel_bias.y)
    a_bias_z_1.append(msg.state.accel_bias.z)
    imu_diff_1.append(msg.metrics.imu_diff_pos)
bag.close()

t0 = -1
time_2 = []
a_bias_x_2 = []
a_bias_y_2 = []
a_bias_z_2 = []
imu_diff_2 = []

bag = rosbag.Bag(sys.argv[2])
for topic, msg, t in bag.read_messages(topics=['/robot/vectr_slam']):
    if t0 < 0:
        t0 = t.to_sec()
    time_2.append(t.to_sec() - t0)
    a_bias_x_2.append(msg.state.accel_bias.x)
    a_bias_y_2.append(msg.state.accel_bias.y)
    a_bias_z_2.append(msg.state.accel_bias.z)
    imu_diff_2.append(msg.metrics.imu_diff_pos)
bag.close()

plt.rcParams["font.family"] = "serif"
plt.rcParams["font.size"] = 13
plt.rcParams["mathtext.fontset"] = "dejavuserif"

plt.figure()

ax1 = plt.subplot(211)
ax1.patch.set_visible(False)
ax1.tick_params('x', labelbottom=False)
ax1b = ax1.twinx()
# ax1b.set_zorder(ax1.get_zorder()-1)
ax1.set_ylabel('(DLIO w/o GE)\nBias Estimate [m/s$^2$]')
ax1.plot(time_1, a_bias_x_1, label='$b_x$')
ax1.plot(time_1, a_bias_y_1, label='$b_y$')
ax1.plot(time_1, a_bias_z_1, label='$b_z$')
ax1b.set_ylabel('IMU-LiDAR Dev. [m]')
ax1b.plot(time_1, imu_diff_1, label='$||{\delta}p||$', color=(0, 0, 0, 0.33))
ax1.legend(loc='upper left')
ax1b.legend(loc='upper right')

# share x only
ax2 = plt.subplot(212, sharex=ax1, sharey=ax1)
ax2.patch.set_visible(False)
ax2b = ax2.twinx()
# ax2b.set_zorder(ax2.get_zorder()-1)
ax1b.get_shared_y_axes().join(ax1b, ax2b)
ax2.set_xlabel('Time [s]')
ax2.set_ylabel('(DLIO w/ GE)\nBias Estimate [m/s$^2$]')
ax2.plot(time_2, a_bias_x_2, label='$b_x$')
ax2.plot(time_2, a_bias_y_2, label='$b_y$')
ax2.plot(time_2, a_bias_z_2, label='$b_z$')
ax2b.set_ylabel('IMU-LiDAR Dev. [m]')
ax2b.plot(time_2, imu_diff_2, label='$||{\delta}p||$', color=(0, 0, 0, 0.33))
ax2.legend(loc='upper left')
ax2b.legend(loc='upper right')

plt.tight_layout()
plt.show()
