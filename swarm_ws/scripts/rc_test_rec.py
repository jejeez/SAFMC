#!/usr/bin/env python3
"""Passive recorder for the props-off px4ctrl RC test (subscribe only, never publishes).
Records /mavros/rc/in, /mavros/state, /debugPx4ctrl and /mavros/setpoint_raw/attitude for --duration s,
prints live switch/stick changes, then a summary: FSM-relevant switch states, des_pitch/roll in hover,
stick -> des_v sign, /debugPx4ctrl loop rate + jitter. Writes CSVs with --prefix."""
import argparse, math, time
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from mavros_msgs.msg import RCIn, State, AttitudeTarget
from quadrotor_msgs.msg import Px4ctrlDebug

DEAD = 0.25  # stick deflection (normalised) counted as "pushed" for the summary


def norm(us):
    return (us - 1500.0) / 500.0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--duration', type=float, default=300.0, help='hard limit, s')
    ap.add_argument('--switch-ch', type=int, default=16, help='1-based px4ctrl switch channel (stops 8 s after it goes high then low)')
    ap.add_argument('--prefix', default='')
    a = ap.parse_args()
    rclpy.init()
    n = rclpy.create_node('rc_test_rec')
    rc, st, dbg, sp = [], [], [], []
    t0 = time.time()
    last = {'ch': None, 'mode': None, 'armed': None}
    phase = {'p': 'wait_low_or_high', 't_done': None}

    def on_rc(m):
        t = time.time() - t0
        ch = list(m.channels[:18]) + [0] * max(0, 18 - len(m.channels))
        rc.append([t] + ch)
        # live print on switch change (CH5..CH8 = idx 4..7) or a stick crossing DEAD
        sw = tuple(int(round(c / 100.0)) for c in ch[4:8]) + (int(round(ch[a.switch_ch - 1] / 100.0)),)
        sticks = tuple(int(np.sign(norm(c)) if abs(norm(c)) > DEAD else 0) for c in ch[0:4])
        key = (sw, sticks)
        if key != last['ch']:
            last['ch'] = key
            print(f'[{t:6.1f}s] RC  CH1-4 {ch[0]:4d} {ch[1]:4d} {ch[2]:4d} {ch[3]:4d}  CH5 {ch[4]:4d} CH6 {ch[5]:4d} CH7 {ch[6]:4d} CH8 {ch[7]:4d}  CH{a.switch_ch} {ch[a.switch_ch - 1]:4d}', flush=True)
        sv = ch[a.switch_ch - 1]
        if sv > 1750 and phase['p'] == 'wait_low_or_high':
            phase['p'] = 'high'
        if sv < 1250 and phase['p'] == 'high':
            phase['p'] = 'done'; phase['t_done'] = time.time()

    def on_state(m):
        t = time.time() - t0
        st.append((t, m.mode, m.armed))
        if (m.mode, m.armed) != (last['mode'], last['armed']):
            last['mode'], last['armed'] = m.mode, m.armed
            print(f'[{t:6.1f}s] FCU mode {m.mode}  armed {m.armed}', flush=True)

    def on_dbg(m):
        t = time.time() - t0
        s = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        dbg.append([t, s, m.des_roll, m.des_pitch, m.des_yaw, m.des_v_x, m.des_v_y, m.des_v_z,
                    m.des_thr, m.real_roll_px4, m.real_pitch_px4, m.real_roll_lio, m.real_pitch_lio,
                    m.des_p_x, m.des_p_y, m.des_p_z])

    def on_sp(m):
        sp.append((time.time() - t0, m.thrust))

    n.create_subscription(RCIn, '/mavros/rc/in', on_rc, qos_profile_sensor_data)
    n.create_subscription(State, '/mavros/state', on_state, 10)
    n.create_subscription(Px4ctrlDebug, '/debugPx4ctrl', on_dbg, 50)
    n.create_subscription(AttitudeTarget, '/mavros/setpoint_raw/attitude', on_sp, 50)
    print(f'[rec] recording until CH{a.switch_ch} goes high then low (+8 s), max {a.duration:.0f} s', flush=True)
    while time.time() - t0 < a.duration and not (phase['t_done'] and time.time() - phase['t_done'] > 8.0):
        rclpy.spin_once(n, timeout_sec=0.02)
    n.destroy_node(); rclpy.shutdown()

    print(f'\nmsgs: rc {len(rc)}, state {len(st)}, debugPx4ctrl {len(dbg)}, setpoint_raw/attitude {len(sp)}')
    if a.prefix:
        if rc: np.savetxt(a.prefix + '_rc.csv', np.array(rc), delimiter=',', fmt='%.4f', header='t,ch1..ch18', comments='')
        if dbg: np.savetxt(a.prefix + '_dbg.csv', np.array(dbg), delimiter=',', fmt='%.5f',
                           header='t,stamp,des_roll,des_pitch,des_yaw,des_vx,des_vy,des_vz,des_thr,roll_px4,pitch_px4,roll_lio,pitch_lio,des_px,des_py,des_pz', comments='')
    if not dbg:
        print('no /debugPx4ctrl (px4ctrl never left MANUAL_CTRL?)'); return
    D = np.array(dbg); R = np.array(rc)
    # loop timing from header stamps
    dt = np.diff(D[:, 1]); dt = dt[(dt > 0) & (dt < 0.5)]
    if len(dt):
        print(f'/debugPx4ctrl rate {1/np.median(dt):.1f} Hz (median dt {np.median(dt)*1e3:.2f} ms, p99 {np.percentile(dt,99)*1e3:.2f}, max {dt.max()*1e3:.2f} ms, >7.5 ms: {(dt>0.0075).sum()})')
    print(f'des_roll  mean {D[:,2].mean():+.2f} [{D[:,2].min():+.2f} .. {D[:,2].max():+.2f}] deg?  des_pitch mean {D[:,3].mean():+.2f} [{D[:,3].min():+.2f} .. {D[:,3].max():+.2f}]')
    print(f'real pitch px4 {D[:,10].mean():+.2f}  lio {D[:,12].mean():+.2f}; real roll px4 {D[:,9].mean():+.2f} lio {D[:,11].mean():+.2f}')
    print(f'des_thr mean {D[:,8].mean():.3f} [{D[:,8].min():.3f} .. {D[:,8].max():.3f}]')
    # stick -> des_v sign: interpolate RC onto debug times
    if len(R):
        for name, idx, vcol in (('CH2 pitch', 2, 5), ('CH1 roll', 1, 6), ('CH3 throttle', 3, 7)):
            c = norm(np.interp(D[:, 0], R[:, 0], R[:, idx]))
            for sgn, lab in ((1, 'high PWM'), (-1, 'low PWM')):
                m = (sgn * c) > DEAD
                if m.sum() > 20:
                    print(f'  {name} {lab:8s} ({m.sum():4d} samples): des_v {["x","y","z"][vcol-5]} mean {D[m, vcol].mean():+.2f} m/s, des_p {["x","y","z"][vcol-5]} moved {D[m, vcol+8].max()-D[m, vcol+8].min():.2f} m')


if __name__ == '__main__':
    main()
