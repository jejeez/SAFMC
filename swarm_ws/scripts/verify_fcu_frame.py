#!/usr/bin/env python3
"""Passive check after transform_to_fcu_frame: true (subscribe only, never publishes).
Averages roll/pitch/yaw over --duration s for /Odometry, /mavros/vision_pose/pose,
/mavros/imu/data and /mavros/local_position/pose, and prints the differences."""
import argparse, math, time
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from geometry_msgs.msg import PoseStamped


def rpy(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return np.degrees([roll, pitch, yaw])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--duration', type=float, default=10.0)
    a = ap.parse_args()
    rclpy.init()
    n = rclpy.create_node('verify_fcu_frame')
    data = {k: [] for k in ('odom', 'vision', 'imu', 'local')}
    n.create_subscription(Odometry, '/Odometry', lambda m: data['odom'].append(rpy(m.pose.pose.orientation)), qos_profile_sensor_data)
    n.create_subscription(PoseStamped, '/mavros/vision_pose/pose', lambda m: data['vision'].append(rpy(m.pose.orientation)), qos_profile_sensor_data)
    n.create_subscription(Imu, '/mavros/imu/data', lambda m: data['imu'].append(rpy(m.orientation)), qos_profile_sensor_data)
    n.create_subscription(PoseStamped, '/mavros/local_position/pose', lambda m: data['local'].append(rpy(m.pose.orientation)), qos_profile_sensor_data)
    t0 = time.time()
    while time.time() - t0 < a.duration:
        rclpy.spin_once(n, timeout_sec=0.05)
    mean = {}
    for k, v in data.items():
        if not v:
            print(f'{k:7s}: NO DATA'); continue
        v = np.array(v)
        yaw = math.degrees(math.atan2(np.mean(np.sin(np.radians(v[:, 2]))), np.mean(np.cos(np.radians(v[:, 2])))))
        mean[k] = np.array([v[:, 0].mean(), v[:, 1].mean(), yaw])
        print(f'{k:7s}: n={len(v):5d} ({len(v)/a.duration:5.1f} Hz)  roll {mean[k][0]:+7.2f}  pitch {mean[k][1]:+7.2f}  yaw {mean[k][2]:+8.2f}  '
              f'(pitch std {v[:, 1].std():.2f})')
    def d(a_, b_, name):
        if a_ in mean and b_ in mean:
            r = mean[a_] - mean[b_]
            r[2] = (r[2] + 180) % 360 - 180
            print(f'{name:28s}: droll {r[0]:+6.2f}  dpitch {r[1]:+6.2f}  dyaw {r[2]:+6.2f} deg')
    print()
    d('odom', 'imu', 'Odometry - FCU attitude')
    d('vision', 'odom', 'vision_pose - Odometry')
    d('local', 'vision', 'PX4 local - vision (heading)')
    d('local', 'imu', 'PX4 local - FCU attitude')
    n.destroy_node(); rclpy.shutdown()


if __name__ == '__main__':
    main()
