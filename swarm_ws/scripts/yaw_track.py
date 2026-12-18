#!/usr/bin/env python3
"""Passive heading check (subscribe only): records yaw of /mavros/vision_pose/pose (EV yaw),
/mavros/local_position/pose (PX4 EKF2 heading) and /mavros/imu/data for --duration s while the drone
is turned slowly by hand, then prints PX4 heading - EV yaw over time. Writes a CSV with --csv."""
import argparse, math, time
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from geometry_msgs.msg import PoseStamped


def yaw(q):
    return math.degrees(math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))


def stamp(m):
    return m.header.stamp.sec + m.header.stamp.nanosec * 1e-9


def wrap(a):
    return (np.asarray(a) + 180.0) % 360.0 - 180.0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--duration', type=float, default=60.0)
    ap.add_argument('--csv', default='')
    a = ap.parse_args()
    rclpy.init()
    n = rclpy.create_node('yaw_track')
    d = {'vision': [], 'local': [], 'imu': []}
    n.create_subscription(PoseStamped, '/mavros/vision_pose/pose', lambda m: d['vision'].append((stamp(m), yaw(m.pose.orientation))), qos_profile_sensor_data)
    n.create_subscription(PoseStamped, '/mavros/local_position/pose', lambda m: d['local'].append((stamp(m), yaw(m.pose.orientation))), qos_profile_sensor_data)
    n.create_subscription(Imu, '/mavros/imu/data', lambda m: d['imu'].append((stamp(m), yaw(m.orientation))), qos_profile_sensor_data)
    t0 = time.time(); last = 0
    print(f'[yaw] recording {a.duration:.0f} s - turn the drone SLOWLY by hand (~90 deg and back)', flush=True)
    while time.time() - t0 < a.duration:
        rclpy.spin_once(n, timeout_sec=0.05)
        if time.time() - t0 - last >= 10:
            last += 10
            v = d['vision'][-1][1] if d['vision'] else float('nan')
            l = d['local'][-1][1] if d['local'] else float('nan')
            print(f'[yaw] t={last:3d}s  EV {v:+7.1f}  PX4 {l:+7.1f}', flush=True)
    n.destroy_node(); rclpy.shutdown()
    for k in d:
        print(f'{k:7s}: {len(d[k])} msgs')
    V = np.array(d['vision']); L = np.array(d['local']); I = np.array(d['imu'])
    if len(V) < 10 or len(L) < 10:
        print('not enough data'); return
    # unwrap then interpolate PX4 heading and FCU attitude yaw onto the EV stamps
    tv, yv = V[:, 0], np.degrees(np.unwrap(np.radians(V[:, 1])))
    yl = np.interp(tv, L[:, 0], np.degrees(np.unwrap(np.radians(L[:, 1]))))
    yi = np.interp(tv, I[:, 0], np.degrees(np.unwrap(np.radians(I[:, 1])))) if len(I) else yl
    e = wrap(yl - yv); ei = wrap(yi - yv)
    rate = np.abs(np.gradient(yv, tv))
    print(f'\nEV yaw range covered: {yv.min():+.1f} .. {yv.max():+.1f} deg (span {yv.max()-yv.min():.1f}), max turn rate {np.percentile(rate, 99):.0f} deg/s (p99)')
    print(f'PX4 heading - EV yaw : mean {e.mean():+.2f}  |max| {np.abs(e).max():.2f}  p95 |e| {np.percentile(np.abs(e), 95):.2f} deg')
    print(f'FCU att yaw - EV yaw : mean {ei.mean():+.2f}  |max| {np.abs(ei).max():.2f}  p95 |e| {np.percentile(np.abs(ei), 95):.2f} deg')
    still = rate < 2.0
    if still.sum() > 10:
        print(f'  while still (<2 deg/s): PX4 - EV mean {e[still].mean():+.2f}, |max| {np.abs(e[still]).max():.2f} deg')
    # per-10-s summary
    for s in np.arange(tv[0], tv[-1], 10.0):
        m = (tv >= s) & (tv < s + 10)
        if m.sum():
            print(f'  {s - tv[0]:4.0f}-{s - tv[0] + 10:3.0f} s: EV {yv[m].mean():+7.1f}  PX4-EV mean {e[m].mean():+5.2f} |max| {np.abs(e[m]).max():5.2f}')
    if a.csv:
        np.savetxt(a.csv, np.column_stack([tv - tv[0], wrap(yv), wrap(yl), e]), delimiter=',',
                   header='t_s,ev_yaw_deg,px4_yaw_deg,px4_minus_ev_deg', comments='', fmt='%.4f')
        print('CSV:', a.csv)


if __name__ == '__main__':
    main()
