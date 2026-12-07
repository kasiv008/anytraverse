#!/usr/bin/env python3

import numpy as np
import rosbag
from rospy import Time
from std_msgs.msg import Header
from sensor_msgs.msg import Imu, PointField
from sensor_msgs import point_cloud2
from traj_lin import TrajectoryLin
from traj_ang import TrajectoryAng, q_mult, q_to_R

# gravity = np.array([0, np.sin(np.radians(5)), np.cos(np.radians(5))]) * 9.796
gravity = np.array([0, 0, 1.0]) * 9.80665
print("gravity", gravity)

gyro_noise_density = 0.01 # rad/s/sqrt(Hz)
acc_noise_density = 0.01 # m/s^2/sqrt(Hz)

gyro_bias = [-0.05, 0.10, -0.15]
acc_bias = [0.5, 0.1, -0.5]
acc_scale_inv = np.linalg.inv(np.array([[0.97, 0.0, 0.02],
                                        [-0.02, 1.0, 0.0],
                                        [0.0, 0.02, 1.03]]))

# gyro_bias = np.zeros(3)
# acc_bias = np.zeros(3)
# acc_scale_inv = np.identity(3)

lidar_pos_noise = 0.005 # m
lidar_rot_noise = 0.000 # ?

def make_point_cloud_box():
    x_min, x_max = -10, 10
    y_min, y_max = -7.5, 7.5
    z_min, z_max = -5, 5
    resolution = 0.25

    x = np.linspace(x_min, x_max, round((x_max - x_min) / resolution))
    y = np.linspace(y_min, y_max, round((y_max - y_min) / resolution))
    z = np.linspace(z_min, z_max, round((z_max - z_min) / resolution))

    side1 = [[i, y_min, k, 1] for i in x for k in z]
    side2 = [[i, y_max, k, 1] for i in x for k in z]
    side3 = [[x_min, j, k, 1] for j in y for k in z]
    side4 = [[x_max, j, k, 1] for j in y for k in z]
    side5 = [[i, j, z_min, 1] for i in x for j in y]
    side6 = [[i, j, z_max, 1] for i in x for j in y]

    return np.array(side1 + side2 + side3 + side4 + side5 + side6)

def transformed_point_cloud(point_cloud, transform):
    return np.dot(point_cloud, transform.T)

point_cloud_I = make_point_cloud_box()

fields = [PointField('x', 0, PointField.FLOAT32, 1),
          PointField('y', 4, PointField.FLOAT32, 1),
          PointField('z', 8, PointField.FLOAT32, 1),
          PointField('intensity', 16, PointField.FLOAT32, 1),
          PointField('t', 20, PointField.UINT32, 1),
          PointField('reflectivity', 24, PointField.UINT16, 1),
          PointField('ring', 26, PointField.UINT8, 1),
          PointField('ambient', 28, PointField.UINT16, 1),
          PointField('range', 32, PointField.UINT32, 1)]


if __name__ == '__main__':
    bag = rosbag.Bag('generated.bag', 'w')

    try:
        imu_rate = 100
        lidar_rate = 10

        T = 1
        traj_rate = 25 # 1 / traj_time_step
        N = round(T * traj_rate)

        assert(int(imu_rate / traj_rate) == imu_rate / traj_rate)
        assert(int(T * traj_rate) == T * traj_rate)
        assert(int(T * lidar_rate) == T * lidar_rate)
        assert(int(T * imu_rate) == T * imu_rate)

        waypoints = np.array([([0.0, 0.0, 0.0], [0.0, 0.0, 0.0]), # pos, ang_vel
                              ([0.0, 0.0, 0.0], [0.0, 0.0, 0.0]),
                              ([0.0, 0.0, 0.0], [0.0, 0.0, 0.0]),
                              ([1.0, 0.0, 0.0], [T*np.pi/2, 0.0, 0.0]),
                              ([1.5, 0.5, 0.0], [0.0, 0.0, 0.0]),
                              ([2.0, 1.0, 0.0], [0.0, 0.0, T*np.pi/2]),
                              ([2.0, 2.0, 0.0], [0.0, 0.0, T*np.pi/2]),
                              ([2.0, 2.5, 0.5], [0.0, 0.0, T*np.pi/2]),
                              ([2.0, 3.0, 0.0], [0.0, 0.0, 0.0]),
                              ([2.0, 3.5,-0.5], [0.0, T*np.pi/2, 0.0]),
                              ([2.0, 5.0, 0.0], [0.0, 0.0, 0.0]),
                              ([2.0, 5.0, 0.0], [0.0, 0.0, 0.0])])

        prev_q = np.array([1.0, 0.0, 0.0, 0.0])
        prev_omega = waypoints[0][1]
        prev_p = waypoints[0][0]
        prev_v = np.zeros(3)
        prev_a = np.zeros(3)

        for i in range(len(waypoints)-1):
            print("waypoint", i)
            t_offset = i * T
            omega = np.linspace(prev_omega, waypoints[i+1][1], N+1)
            traj_ang = TrajectoryAng.from_ang_vel(prev_q, omega, 1 / traj_rate)
            prev_q, prev_omega = traj_ang.state(T)
            p = np.array([[np.NAN]*3] * (N+1))
            p[0] = prev_p
            p[N] = waypoints[i+1][0]
            traj_lin = TrajectoryLin.min_jerk(p, prev_v, prev_a, [np.NAN]*3, [np.NAN]*3, 1 / traj_rate, 0.0, 0.0, 1000.0)
            prev_p, prev_v, prev_a = traj_lin.state(T)

            i = 0
            while i / imu_rate < T:
                t = i / imu_rate
                q, ang_vel = traj_ang.state(t)
                p, v, a = traj_lin.state(t)
                t += t_offset

                a += gravity
                q_conj = np.array([q[0], -q[1], -q[2], -q[3]])
                a_pure = np.array([0, a[0], a[1], a[2]])
                a = q_mult(q_conj, q_mult(a_pure, q))[1:]

                ang_vel += gyro_bias + np.random.normal(scale=gyro_noise_density*np.sqrt(imu_rate), size=3)
                a += acc_bias + np.random.normal(scale=acc_noise_density*np.sqrt(imu_rate), size=3)
                a = acc_scale_inv @ a

                imu = Imu()
                imu.header.seq = i
                imu.header.stamp = Time(int(t), int((t - int(t)) * 1e9))
                imu.header.frame_id = 'robot/os_imu'
                imu.angular_velocity.x = ang_vel[0]
                imu.angular_velocity.y = ang_vel[1]
                imu.angular_velocity.z = ang_vel[2]
                imu.linear_acceleration.x = a[0]
                imu.linear_acceleration.y = a[1]
                imu.linear_acceleration.z = a[2]
                bag.write('/synthetic/imu', imu, t=imu.header.stamp)

                i += 1

            i = 0
            while i / lidar_rate < T:
                t = i / lidar_rate
                q, ang_vel = traj_ang.state(t)
                p, v, a = traj_lin.state(t)
                t += t_offset

                p += np.random.normal(scale=lidar_pos_noise, size=3)
                q += np.random.normal(scale=lidar_rot_noise, size=4)
                q /= np.linalg.norm(q)

                header = Header()
                header.seq = i
                header.stamp = Time(int(t), int((t - int(t)) * 1e9))
                header.frame_id = 'robot/os_sensor'

                transform = np.identity(4)
                transform[:3, :3] = q_to_R(q)
                transform[:3, 3] = p
                transform = np.linalg.inv(transform)
                point_cloud_B = transformed_point_cloud(point_cloud_I, transform)
                pts = []
                for pt in point_cloud_B:
                    pts.append([pt[0], pt[1], pt[2], 1.0, 0, 0, 0, 0, 0])

                point_cloud = point_cloud2.create_cloud(header, fields, pts)
                bag.write('/synthetic/points', point_cloud, t=point_cloud.header.stamp)

                i += 1
    finally:
        bag.close()
