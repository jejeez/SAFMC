#!/usr/bin/env python3
"""Passive lidar-IMU -> FCU tilt calibration for pi1-swarm (FAST-LIO extrinsic_R_fcu / _T_fcu).

Subscribe-only: it never arms, never sends setpoints and never changes a parameter.
Needs lio.sh and px4.sh running, FAST-LIO with mapping.transform_to_fcu_frame: false, and the
drone STILL (props off, on level ground is best).

It averages a few seconds of
  /mavros/imu/data  FCU attitude R_E_F (ENU world, FLU body; PX4 EKF2 attitude), and
  /Odometry         lidar-IMU attitude R_M_L in FAST-LIO's gravity-aligned map (transform off),
turns each into the gravity direction in its body frame (g_F, g_L), and solves R_F_L with
g_F = R_F_L g_L. Roll/pitch of the mount are observable this way; mount yaw is not (default 0,
or --yaw-deg). Convention as laserMapping.cpp (AEROMAZE_FCU_PORT): R_F_L maps lidar-IMU-frame
vectors into the FCU frame; extrinsic_T_fcu = lidar-IMU origin in the FCU frame (FLU, metres).
The "lidar IMU" is the MID-360S's built-in IMU = FAST-LIO's body frame (not the optical centre).

Usage (on the Pi, after lio.sh and px4.sh):
  taskset -c 2,3 python3 calib_tilt.py [--duration 5] [--yaw-deg 0]
        [--lever X Y Z | --lever-lidar X Y Z]
  --lever        lidar-IMU origin in the FCU frame (FLU, m)
  --lever-lidar  lidar OPTICAL CENTRE in the FCU frame (FLU, m); the tool adds the built-in IMU
                 offset from FAST-LIO's mapping.extrinsic_T (rotated by the solved R_F_L)
  --selftest     check the maths against the aeromaze matrix (no ROS needed)

The result is PROVISIONAL until the FCU accelerometer + level calibration is redone in this
frame: the FCU attitude still includes SENS_BOARD_X/Y_OFF from the old frame.
"""
import argparse
import math
import sys
import time

import numpy as np

AEROMAZE_R = np.array([[0.951438, -0.025704, 0.306765],
                       [0.021907, 0.999635, 0.015814],
                       [-0.307059, -0.008326, 0.951654]])
FASTLIO_NODE = '/laser_mapping'
FASTLIO_LOG = '~/ros_log/fast_lio.log'


# ---------------------------------------------------------------- maths
def quat_to_R(x, y, z, w):
    n = math.sqrt(x * x + y * y + z * z + w * w)
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def axis_angle(axis, ang):
    a = np.asarray(axis, float) / np.linalg.norm(axis)
    K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + math.sin(ang) * K + (1 - math.cos(ang)) * K @ K


def euler_zyx(R):
    """roll, pitch, yaw (deg) with R = Rz(yaw) Ry(pitch) Rx(roll) (same as FAST-LIO SO3ToEuler)."""
    pitch = -math.asin(max(-1.0, min(1.0, R[2, 0])))
    roll = math.atan2(R[2, 1], R[2, 2])
    yaw = math.atan2(R[1, 0], R[0, 0])
    return math.degrees(roll), math.degrees(pitch), math.degrees(yaw)


def tilt_vs_gravity(g_body):
    """roll/pitch (deg) of a body frame whose gravity direction (unit, pointing down) is g_body."""
    gx, gy, gz = g_body
    # For R_W_B = Rz Ry(p) Rx(r): g_B = R^T (0,0,-1) = (sin p, -sin r cos p, -cos r cos p)
    pitch = math.asin(max(-1.0, min(1.0, gx)))
    roll = math.atan2(-gy, -gz)
    return math.degrees(roll), math.degrees(pitch)


def wrap_deg(a):
    return (a + 180.0) % 360.0 - 180.0


def solve_R_F_L(g_F, g_L, yaw_deg=0.0):
    """Rotation with g_F = R g_L whose ZYX yaw is yaw_deg."""
    g_F = g_F / np.linalg.norm(g_F)
    g_L = g_L / np.linalg.norm(g_L)
    c = np.cross(g_L, g_F)
    s = np.linalg.norm(c)
    R0 = np.eye(3) if s < 1e-12 else axis_angle(c, math.atan2(s, float(np.dot(g_L, g_F))))
    # All solutions: Rot(g_F, th) R0. Pick th so the yaw matches (coarse scan, then bisection-ish).
    f = lambda th: wrap_deg(euler_zyx(axis_angle(g_F, th) @ R0)[2] - yaw_deg)
    ths = np.radians(np.arange(-180.0, 180.0, 0.5))
    th = ths[int(np.argmin([abs(f(t)) for t in ths]))]
    step = math.radians(0.5)
    for _ in range(60):
        best = min((th - step, th, th + step), key=lambda t: abs(f(t)))
        th = best
        step *= 0.6
    R = axis_angle(g_F, th) @ R0
    return R


def selftest():
    ok = True
    roll, pitch, yaw = euler_zyx(AEROMAZE_R)
    print(f'aeromaze R_F_L: roll {roll:+.2f} pitch {pitch:+.2f} yaw {yaw:+.2f} deg '
          '(lidar nose-down -> pitch POSITIVE in this convention)')
    ok &= pitch > 15
    U, _, Vt = np.linalg.svd(AEROMAZE_R)   # the 6-decimal matrix is ~0.02 deg off orthonormal
    R_ref = U @ Vt
    # Synthetic: FCU level-ish with a small attitude, lidar = R_F_L^T applied.
    rng = np.random.default_rng(1)
    for _ in range(5):
        R_E_F = axis_angle(rng.normal(size=3), math.radians(rng.uniform(0, 8)))
        R_E_F = axis_angle([0, 0, 1], rng.uniform(-3, 3)) @ R_E_F
        R_M_L = axis_angle([0, 0, 1], rng.uniform(-3, 3)) @ R_E_F @ R_ref   # R_W_L = R_W_F R_F_L
        g_F = R_E_F.T @ np.array([0, 0, -1.0])
        g_L = R_M_L.T @ np.array([0, 0, -1.0])
        R = solve_R_F_L(g_F, g_L, yaw)
        err = math.degrees(math.acos(max(-1, min(1, (np.trace(R.T @ R_ref) - 1) / 2))))
        print(f'  synthetic case: recovered aeromaze matrix within {err:.4f} deg')
        ok &= err < 0.01
    # tilt_vs_gravity consistency
    R = axis_angle([0, 1, 0], math.radians(19)) @ axis_angle([1, 0, 0], math.radians(-1))
    r, p = tilt_vs_gravity(R.T @ np.array([0, 0, -1.0]))
    print(f'  tilt_vs_gravity(roll -1, pitch 19) = roll {r:+.3f} pitch {p:+.3f}')
    ok &= abs(r + 1) < 1e-6 and abs(p - 19) < 1e-6
    print('SELFTEST', 'PASS' if ok else 'FAIL')
    return 0 if ok else 1


# ---------------------------------------------------------------- ROS
def get_fastlio_params(node, names, timeout=5.0):
    """Values of FAST-LIO parameters via its GetParameters service, or None if unreachable."""
    import rclpy
    from rcl_interfaces.srv import GetParameters
    cli = node.create_client(GetParameters, FASTLIO_NODE + '/get_parameters')
    if not cli.wait_for_service(timeout_sec=timeout):
        return None
    fut = cli.call_async(GetParameters.Request(names=names))
    rclpy.spin_until_future_complete(node, fut, timeout_sec=timeout)
    if not fut.done() or fut.result() is None:
        return None
    out = {}
    for n, v in zip(names, fut.result().values):
        # ParameterType: 1 bool, 2 int, 3 double, 4 string, 8 double array
        out[n] = {1: v.bool_value, 2: v.integer_value, 3: v.double_value, 4: v.string_value,
                  8: list(v.double_array_value)}.get(v.type)
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--duration', type=float, default=10.0, help='averaging time, s (default 10)')
    ap.add_argument('--yaw-deg', type=float, default=0.0, help='mount yaw of R_F_L, deg (unobservable; default 0)')
    g = ap.add_mutually_exclusive_group()
    g.add_argument('--lever', type=float, nargs=3, metavar=('X', 'Y', 'Z'),
                   help='lidar-IMU origin in the FCU frame (FLU, m)')
    g.add_argument('--lever-lidar', type=float, nargs=3, metavar=('X', 'Y', 'Z'),
                   help='lidar optical centre in the FCU frame (FLU, m); IMU offset added from extrinsic_T')
    ap.add_argument('--max-spread-deg', type=float, default=2.0,
                    help='refuse if either gravity direction wanders more than this (p95, deg; warn above 0.5)')
    ap.add_argument('--selftest', action='store_true')
    a = ap.parse_args()
    if a.selftest:
        return selftest()

    import os
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Imu

    rclpy.init()
    node = Node('calib_tilt_probe')

    # 1. Refuse if FAST-LIO already outputs the FCU frame (then /Odometry is not the lidar attitude).
    p = get_fastlio_params(node, ['mapping.transform_to_fcu_frame', 'mapping.extrinsic_T', 'mapping.extrinsic_R'])
    if p is None:
        log = os.path.expanduser(FASTLIO_LOG)
        txt = open(log).read() if os.path.exists(log) else ''
        if 'transform_to_fcu on' in txt:
            sys.exit('REFUSED: fast_lio.log says transform_to_fcu is ON. Set mapping.transform_to_fcu_frame: false, '
                     'restart lio.sh, then calibrate.')
        if 'transform_to_fcu off' not in txt:
            sys.exit(f'REFUSED: cannot reach {FASTLIO_NODE} parameters and {FASTLIO_LOG} does not show '
                     '"transform_to_fcu off". Is lio.sh running?')
        print(f'[calib] {FASTLIO_NODE} parameters unreachable; fast_lio.log says transform_to_fcu off')
        p = {}
    elif p['mapping.transform_to_fcu_frame']:
        sys.exit('REFUSED: FAST-LIO runs with mapping.transform_to_fcu_frame: true, so /Odometry is already the '
                 'FCU attitude. Set it false in mid360l_pi.yaml, restart lio.sh, then calibrate.')
    else:
        print('[calib] FAST-LIO mapping.transform_to_fcu_frame = false: /Odometry = lidar-IMU attitude, OK')

    # 2. Collect.
    data = {'fcu': [], 'lio': [], 'lio_pos': []}
    down = np.array([0.0, 0.0, -1.0])

    def on_imu(m):
        q = m.orientation
        data['fcu'].append(quat_to_R(q.x, q.y, q.z, q.w).T @ down)

    def on_odom(m):
        q = m.pose.pose.orientation
        data['lio'].append(quat_to_R(q.x, q.y, q.z, q.w).T @ down)
        pp = m.pose.pose.position
        data['lio_pos'].append((pp.x, pp.y, pp.z))

    node.create_subscription(Imu, '/mavros/imu/data', on_imu, qos_profile_sensor_data)
    node.create_subscription(Odometry, '/Odometry', on_odom, 50)
    print(f'[calib] averaging {a.duration:.1f} s of /mavros/imu/data and /Odometry - keep the drone still...')
    t0 = time.time()
    while time.time() - t0 < a.duration:
        rclpy.spin_once(node, timeout_sec=0.05)
    node.destroy_node()
    rclpy.shutdown()

    n_f, n_l = len(data['fcu']), len(data['lio'])
    print(f'[calib] samples: FCU {n_f} ({n_f / a.duration:.0f} Hz), FAST-LIO {n_l} ({n_l / a.duration:.0f} Hz)')
    if n_f < 20 or n_l < 20:
        sys.exit('ERROR: too few samples (is px4.sh running and /mavros/imu/data streaming? lio.sh?)')

    def mean_dir(vs, name):
        V = np.array(vs)
        m = V.mean(axis=0)
        m /= np.linalg.norm(m)
        dev = np.degrees(np.arccos(np.clip((V @ m) / np.linalg.norm(V, axis=1), -1, 1)))
        spread = float(np.percentile(dev, 95))
        print(f'[calib] {name}: gravity in body {np.array2string(m, precision=4)}, deviation p95 {spread:.2f} '
              f'max {dev.max():.2f} deg')
        if spread > a.max_spread_deg:
            sys.exit(f'ERROR: {name} attitude p95 deviation {spread:.2f} deg (> {a.max_spread_deg}) - drone not still. Retry.')
        if spread > 0.5:
            print(f'[calib] WARNING: {name} attitude wanders {spread:.2f} deg although the drone should be still. '
                  'FAST-LIO drifts in tilt on a still drone (seen 2026-11-20: +-1 deg pitch over 10 s); the mean '
                  'is used. Best: restart lio.sh right before calibrating and compare with the start-up tilt below.')
        return m

    g_F = mean_dir(data['fcu'], 'FCU      ')
    g_L = mean_dir(data['lio'], 'lidar IMU')
    P = np.array(data['lio_pos'])
    drift = float(np.linalg.norm(P.max(axis=0) - P.min(axis=0)))
    if drift > 0.05:
        sys.exit(f'ERROR: FAST-LIO position moved {drift * 100:.1f} cm during the average - drone not still. Retry.')

    rF, pF = tilt_vs_gravity(g_F)
    rL, pL = tilt_vs_gravity(g_L)
    print(f'[calib] FCU       vs gravity: roll {rF:+6.2f}  pitch {pF:+6.2f} deg')
    print(f'[calib] lidar IMU vs gravity: roll {rL:+6.2f}  pitch {pL:+6.2f} deg')
    print(f'[calib] lidar - FCU (simple):  roll {rL - rF:+6.2f}  pitch {pL - pF:+6.2f} deg')

    # FAST-LIO's start-up gravity estimate (accelerometer average at init): with the transform off its
    # "FCU roll/pitch vs gravity" log line is the lidar-IMU tilt. Independent of the later drift.
    import re
    log = os.path.expanduser(FASTLIO_LOG)
    mt = re.findall(r'FCU roll (-?[\d.]+) pitch (-?[\d.]+) deg vs gravity', open(log).read()) if os.path.exists(log) else []
    if mt:
        r0, p0 = float(mt[-1][0]), float(mt[-1][1])
        print(f'[calib] lidar IMU at FAST-LIO start-up (fast_lio.log): roll {r0:+6.2f}  pitch {p0:+6.2f} deg '
              f'-> lidar - FCU roll {r0 - rF:+.2f} pitch {p0 - pF:+.2f} (cross-check; differs by the drift)')

    R = solve_R_F_L(g_F, g_L, a.yaw_deg)
    roll, pitch, yaw = euler_zyx(R)
    resid = math.degrees(math.acos(max(-1, min(1, float((R @ g_L) @ g_F)))))
    print()
    print(f'R_F_L (lidar IMU -> FCU), ZYX: roll {roll:+.2f}  pitch {pitch:+.2f}  yaw {yaw:+.2f} deg '
          f'(yaw = --yaw-deg, not measured; gravity residual {resid:.4f} deg)')
    print(f'  sign check: pitch {"POSITIVE = lidar nose-down, same sense as aeromaze (+17.9)" if pitch > 0 else "NEGATIVE = lidar nose-UP?! aeromaze is +17.9 (nose-down) - check"}')
    print()
    print('# ---- paste into ~/swarm_ws/src/FAST_LIO/config/mid360l_pi.yaml (mapping:) ----')
    rows = [', '.join(f'{v: .6f}' for v in R[i]) for i in range(3)]
    print(f'            extrinsic_R_fcu: [ {rows[0]},')
    print(f'                               {rows[1]},')
    print(f'                               {rows[2]} ]')

    T = None
    if a.lever is not None:
        T = np.array(a.lever)
        print(f'            extrinsic_T_fcu: [ {T[0]:.4f}, {T[1]:.4f}, {T[2]:.4f} ]   # --lever (lidar-IMU origin in FCU frame)')
    elif a.lever_lidar is not None:
        p_I_L = p.get('mapping.extrinsic_T') if p else None
        src = f'{FASTLIO_NODE} mapping.extrinsic_T'
        if not p_I_L or len(p_I_L) != 3:
            p_I_L, src = [-0.011, -0.02329, 0.04412], 'MID-360 default (FAST-LIO param unreadable)'
        R_I_L = np.array(p.get('mapping.extrinsic_R') or np.eye(3).ravel()).reshape(3, 3) if p else np.eye(3)
        # lidar-IMU origin in FCU = lidar origin in FCU - R_F_I p_I_L (IMU->lidar vector, in IMU frame)
        T = np.array(a.lever_lidar) - R @ np.array(p_I_L)
        print(f'            extrinsic_T_fcu: [ {T[0]:.4f}, {T[1]:.4f}, {T[2]:.4f} ]   '
              f'# lidar centre {a.lever_lidar} + built-in IMU offset ({src}: p_I_L {p_I_L}'
              f'{"" if np.allclose(R_I_L, np.eye(3)) else ", extrinsic_R not identity!"})')
    else:
        print('            extrinsic_T_fcu: [ ?, ?, ? ]   # rerun with --lever X Y Z (ruler, FCU FLU, m)')
    print('            transform_to_fcu_frame: true   # only after the FCU accel + level calibration')
    print()
    print('# ---- EPIC: ~/swarm_ws/src/epic_planner/config/pi1_swarm.yaml (lidar_perception:) ----')
    print(f'      lidar_pitch: {pitch:.1f}     # deg, + = lidar nose-down (frontier_manager rotates by -lidar_pitch about y)')
    print()
    print('WARNING: PROVISIONAL. The FCU attitude still includes the old frame\'s level offsets '
          '(SENS_BOARD_X/Y_OFF). Redo the accelerometer + level-horizon calibration in QGC in THIS frame, '
          'then rerun this tool on level ground before using the numbers. Mount yaw is assumed, not measured.')
    return 0


if __name__ == '__main__':
    sys.exit(main())
