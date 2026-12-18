#!/usr/bin/env python3
"""Passive pre-takeoff check for px4ctrl takeoff.sh on pi2-swarm (subscribe only, never publishes).
Listens ~2.5 s to /mavros/state, /mavros/extended_state, /mavros/rc/in, /mavros/battery, /Odometry_hf
and prints one OK / WARN / FAIL line per check. Exit code = number of FAILs.
Run it with FASTDDS_BUILTIN_TRANSPORTS=UDPv4 off core 0 (takeoff.sh does)."""
import argparse
import math
import time
import rclpy
from rclpy.qos import qos_profile_sensor_data, QoSProfile, ReliabilityPolicy, DurabilityPolicy
from mavros_msgs.msg import State, ExtendedState, RCIn
from sensor_msgs.msg import BatteryState
from nav_msgs.msg import Odometry


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--switch-ch', type=int, default=8, help='1-based px4ctrl mode/gear switch channel')
    ap.add_argument('--kill-ch', type=int, default=6)
    ap.add_argument('--listen', type=float, default=3.0)
    ap.add_argument('--vmin', type=float, default=22.0, help='FAIL below this battery voltage (6S)')
    ap.add_argument('--vwarn', type=float, default=23.0)
    a = ap.parse_args()

    rclpy.init()
    n = rclpy.create_node('takeoff_check')
    d = {'state': None, 'ext': None, 'rc': None, 'rc_n': 0, 'bat': None, 'odom': None, 'odom_n': 0}

    def on_state(m): d['state'] = m
    def on_ext(m): d['ext'] = m
    def stamp(k):
        now = time.monotonic()
        d.setdefault(k + '_t0', now); d[k + '_t1'] = now; d[k + '_n'] += 1
    def on_rc(m): d['rc'] = m; stamp('rc')
    def on_bat(m): d['bat'] = m
    def on_odom(m): d['odom'] = m; stamp('odom')

    rel = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE)
    n.create_subscription(State, '/mavros/state', on_state, rel)
    n.create_subscription(ExtendedState, '/mavros/extended_state', on_ext, rel)
    n.create_subscription(RCIn, '/mavros/rc/in', on_rc, qos_profile_sensor_data)
    n.create_subscription(BatteryState, '/mavros/battery', on_bat, qos_profile_sensor_data)
    n.create_subscription(Odometry, '/Odometry_hf', on_odom, qos_profile_sensor_data)

    t0 = time.monotonic()
    while time.monotonic() - t0 < a.listen:
        rclpy.spin_once(n, timeout_sec=0.05)

    def rate(k):  # from the first to the last message, so DDS discovery time does not count
        span = d.get(k + '_t1', 0) - d.get(k + '_t0', 0)
        return (d[k + '_n'] - 1) / span if span > 0.5 else 0.0

    fails = 0
    def out(level, msg):
        nonlocal fails
        if level == 'FAIL':
            fails += 1
        print(f'[check] {level:4s} {msg}')

    s = d['state']
    if s is None:
        out('FAIL', '/mavros/state: nothing received (mavros running? px4.sh)')
    else:
        out('OK' if s.connected else 'FAIL', f'FCU connected={s.connected}')
        out('OK' if not s.armed else 'FAIL', f'armed={s.armed} (must be disarmed: px4ctrl arms it)')
        out('OK', f'FCU mode {s.mode}')

    e = d['ext']
    if e is None:
        out('WARN', '/mavros/extended_state: nothing received (landed state not checked here; px4ctrl checks it)')
    else:
        out('OK' if e.landed_state == ExtendedState.LANDED_STATE_ON_GROUND else 'FAIL',
            f'landed_state {e.landed_state} (1 = on ground)')

    r = d['rc']
    if r is None:
        out('FAIL', '/mavros/rc/in: nothing received (RC off / receiver?)')
    else:
        ch = list(r.channels)
        def c(i): return ch[i - 1] if len(ch) >= i else 0
        rate_rc = rate('rc')
        out('OK' if rate_rc > 3 else 'WARN', f'RC {rate_rc:.0f} msg/s, {len(ch)} ch')
        sw = c(a.switch_ch)
        # px4ctrl: gear = (pwm - 1000) / 1000 must be > 0.75 for hover AND command mode
        out('OK' if sw > 1750 else 'FAIL', f'CH{a.switch_ch} = {sw} (must be HIGH > 1750: AUTO_HOVER + command)')
        # px4ctrl dead zone 0.25 -> 1375..1625 is "zero"; use a tighter 1400..1600
        for i, nm in ((1, 'roll'), (2, 'pitch'), (4, 'yaw'), (3, 'THROTTLE')):
            v = c(i)
            ok = 1400 <= v <= 1600
            extra = '' if ok or i != 3 else '  <- throttle must be at MID: px4ctrl hovers on mid-stick, bottom = descend 1.5 m/s'
            out('OK' if ok else 'FAIL', f'CH{i} {nm:8s} = {v} (centred 1400..1600){extra}')
        out('INFO', f'CH{a.kill_ch} kill switch = {c(a.kill_ch)}: make sure it is in the RUN position')

    b = d['bat']
    if b is None:
        out('WARN', '/mavros/battery: nothing received')
    else:
        v = b.voltage
        lvl = 'FAIL' if v < a.vmin else ('WARN' if v < a.vwarn else 'OK')
        out(lvl, f'battery {v:.2f} V (FAIL < {a.vmin}, WARN < {a.vwarn})')

    o = d['odom']
    if o is None:
        out('FAIL', '/Odometry_hf: nothing received (lio running?)')
    else:
        r_od = rate('odom')
        v = o.twist.twist.linear
        sp = math.sqrt(v.x * v.x + v.y * v.y + v.z * v.z)
        p = o.pose.pose.position
        out('OK' if r_od > 150 else 'FAIL', f'/Odometry_hf {r_od:.0f} Hz (expect ~200)')
        out('OK' if sp < 0.05 else 'FAIL', f'odom speed {sp:.3f} m/s (px4ctrl refuses > 0.1; keep it still)')
        out('OK', f'odom position x {p.x:+.2f} y {p.y:+.2f} z {p.z:+.2f} m')

    n.destroy_node()
    rclpy.shutdown()
    return fails


if __name__ == '__main__':
    raise SystemExit(main())
