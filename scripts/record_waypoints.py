#!/usr/bin/env python3
"""Waypoint recorder for EGO-Planner (flight_type 2, preset waypoints) on pi2-swarm.

Carry the drone along the route with lio running (FAST-LIO frame = where lio started, the same
frame EGO-Planner plans in). Press SPACE at each waypoint. The route is saved after every key
press to ~/waypoints/<name>_<YYYYmmdd-HHMMSS>.yaml, so a dropped SSH session loses nothing.

  record:  waypoints.sh [--name lab] [--z 1.0] [--odom /Odometry]
  apply:   waypoints.sh --apply ~/waypoints/lab_20261125-201500.yaml [--lookahead 2.0]
  show:    waypoints.sh --show  ~/waypoints/lab_20261125-201500.yaml

Keys while recording:
  SPACE / ENTER  add current pose as a waypoint
  u              undo last waypoint
  p              print the list
  q              save and quit
  x              quit (the file of the last key press stays)

--apply writes waypoint_num + waypointN_x/y/z/yaw/lookahead/signpost_* into
swarm_ws/src/ego_planner/config/ego_planner_node.yaml AND the installed copy
install/ego_planner/share/ego_planner/config/ (a copy, not a symlink; the launch file reads it),
each backed up as .bak-YYYYMMDD-waypoints first. Only waypoint lines change. Restart the planner
(plan / planner.sh) to load them: EGO reads the parameters once at startup.
Read-only on ROS: subscribes to odometry only, publishes nothing.
"""
import argparse
import math
import os
import re
import select
import shutil
import sys
import termios
import threading
import time
import tty

MAX_WP = 50                      # ego_replan_fsm.h: double waypoints_[50][3]
WS = os.path.expanduser('~/swarm_ws')
CFG_SRC = f'{WS}/src/ego_planner/config/ego_planner_node.yaml'
CFG_INST = f'{WS}/install/ego_planner/share/ego_planner/config/ego_planner_node.yaml'
OUTDIR = os.path.expanduser('~/waypoints')


# ---------------------------------------------------------------- route file (plain yaml, no deps)
def save_route(path, wps, meta):
    tmp = path + '.tmp'
    with open(tmp, 'w') as f:
        f.write('# EGO-Planner waypoints, FAST-LIO frame (origin = lio start pose)\n')
        for k, v in meta.items():
            f.write(f'# {k}: {v}\n')
        f.write('waypoints:\n')
        for w in wps:
            f.write(f'  - {{x: {w[0]:.3f}, y: {w[1]:.3f}, z: {w[2]:.3f}, yaw: {w[3]:.3f}}}\n')
    os.replace(tmp, path)


def load_route(path):
    wps = []
    pat = re.compile(r'x:\s*([-\d.eE+]+),\s*y:\s*([-\d.eE+]+),\s*z:\s*([-\d.eE+]+),\s*yaw:\s*([-\d.eE+]+)')
    with open(path) as f:
        for line in f:
            m = pat.search(line)
            if m and not line.lstrip().startswith('#'):
                wps.append(tuple(float(g) for g in m.groups()))
    return wps


def print_route(wps, out=sys.stdout):
    prev = None
    total = 0.0
    for i, w in enumerate(wps):
        d = math.dist(w[:3], prev[:3]) if prev else math.dist(w[:3], (0, 0, 0))
        total += d
        out.write(f'  wp{i:<2d} x {w[0]:7.2f}  y {w[1]:7.2f}  z {w[2]:5.2f}  yaw {math.degrees(w[3]):7.1f} deg'
                  f'   leg {d:5.2f} m\r\n')
        prev = w
    out.write(f'  {len(wps)} waypoints, path from origin {total:.1f} m\r\n')


# ---------------------------------------------------------------- apply to EGO config
def apply_route(path, lookahead):
    wps = load_route(path)
    if not wps:
        sys.exit(f'no waypoints in {path}')
    if len(wps) > MAX_WP:
        sys.exit(f'{len(wps)} waypoints; EGO-Planner holds at most {MAX_WP}')
    for p in (CFG_SRC, CFG_INST):
        if not os.path.isfile(p):
            sys.exit(f'missing {p}')
    with open(CFG_SRC) as f:
        lines = f.read().split('\n')

    wp_re = re.compile(r'^(\s*)waypoint(\d+_\w+|_num):')
    idx = [i for i, l in enumerate(lines) if wp_re.match(l)]
    if not idx:
        sys.exit(f'no fsm waypoint keys found in {CFG_SRC}')
    indent = wp_re.match(lines[idx[0]]).group(1)
    drop = set(idx)
    keep = [l for i, l in enumerate(lines) if i not in drop]
    insert_at = idx[0]           # lines before the first waypoint key are unchanged

    block = []
    for i, (x, y, z, yaw) in enumerate(wps):
        block += [f'{indent}waypoint{i}_lookahead: {lookahead}',
                  f'{indent}waypoint{i}_signpost_id: -1',
                  f'{indent}waypoint{i}_signpost_offset_x: 0.0',
                  f'{indent}waypoint{i}_signpost_offset_y: 0.0',
                  f'{indent}waypoint{i}_x: {x:.3f}',
                  f'{indent}waypoint{i}_y: {y:.3f}',
                  f'{indent}waypoint{i}_yaw: {yaw:.3f}',
                  f'{indent}waypoint{i}_z: {z:.3f}']
    block.append(f'{indent}waypoint_num: {len(wps)}')
    new = keep[:insert_at] + block + keep[insert_at:]
    text = '\n'.join(new)

    stamp = time.strftime('%Y%m%d')
    for p in (CFG_SRC, CFG_INST):
        bak = f'{p}.bak-{stamp}-waypoints'
        n = 2
        while os.path.exists(bak):
            bak = f'{p}.bak-{stamp}-waypoints{n}'
            n += 1
        shutil.copy2(p, bak)
        with open(p, 'w') as f:
            f.write(text)
        print(f'wrote {p}\n  backup {bak}')
    print(f'{len(wps)} waypoints from {path}:')
    print_route(wps)
    ft = re.search(r'^\s*flight_type:\s*(\S+)', text, re.M)
    if not ft or ft.group(1) != '2':
        print(f'WARNING: fsm/flight_type is {ft.group(1) if ft else "missing"}, preset waypoints need 2')
    print('Restart the planner to load them:  planner.sh   (plan)')


# ---------------------------------------------------------------- recorder
def yaw_from_q(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def record(args):
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
    from nav_msgs.msg import Odometry

    state = {'pose': None, 't': 0.0, 'frame': ''}
    lock = threading.Lock()

    class Rec(Node):
        def __init__(self):
            super().__init__('waypoint_recorder')
            qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                             history=HistoryPolicy.KEEP_LAST)
            self.create_subscription(Odometry, args.odom, self.cb, qos)

        def cb(self, m):
            p = m.pose.pose.position
            with lock:
                state['pose'] = (p.x, p.y, p.z, yaw_from_q(m.pose.pose.orientation))
                state['t'] = time.monotonic()
                state['frame'] = m.header.frame_id

    rclpy.init()
    node = Rec()
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()

    os.makedirs(OUTDIR, exist_ok=True)
    path = os.path.join(OUTDIR, f'{args.name}_{time.strftime("%Y%m%d-%H%M%S")}.yaml')
    wps = []
    meta = {'recorded': time.strftime('%Y-%m-%d %H:%M:%S'), 'odom': args.odom,
            'z': 'fixed %.2f' % args.z if args.z is not None else 'measured'}

    print(f'waiting for {args.odom} ...')
    t0 = time.monotonic()
    while state['pose'] is None:
        if time.monotonic() - t0 > 10:
            print(f'no {args.odom} in 10 s - is lio running?  (lio.sh)')
            rclpy.shutdown()
            sys.exit(1)
        time.sleep(0.1)
    p0 = state['pose']
    print(f'odom OK, frame "{state["frame"]}", now at ({p0[0]:.2f}, {p0[1]:.2f}, {p0[2]:.2f})')
    if math.hypot(p0[0], p0[1]) > 0.5:
        print('NOTE: more than 0.5 m from the lio origin. Waypoints are in the lio frame, so the '
              'flight must start from the same lio session (do not restart lio before flying).')
    print(f'saving to {path}\nSPACE/ENTER add   u undo   p list   q save+quit   x quit\n')

    fd = sys.stdin.fileno()
    old = termios.tcgetattr(fd)
    tty.setcbreak(fd)
    out = sys.stdout
    last_draw = 0.0
    try:
        while True:
            r, _, _ = select.select([sys.stdin], [], [], 0.1)
            with lock:
                pose, age = state['pose'], time.monotonic() - state['t']
            if r:
                c = sys.stdin.read(1)
                if c in (' ', '\n', '\r'):
                    if age > 0.5:
                        out.write(f'\r\033[K  odom is {age:.1f} s old - NOT added\n')
                    elif len(wps) >= MAX_WP:
                        out.write(f'\r\033[K  already {MAX_WP} waypoints (EGO max) - NOT added\n')
                    else:
                        z = args.z if args.z is not None else pose[2]
                        w = (pose[0], pose[1], z, pose[3])
                        leg = math.dist(w[:3], wps[-1][:3]) if wps else None
                        wps.append(w)
                        save_route(path, wps, meta)
                        msg = f'  + wp{len(wps)-1}  ({w[0]:.2f}, {w[1]:.2f}, {w[2]:.2f})  yaw {math.degrees(w[3]):.0f} deg'
                        if leg is not None:
                            msg += f'  leg {leg:.2f} m'
                            if leg < args.min_dist:
                                msg += f'  WARNING < {args.min_dist} m from previous'
                        if z > args.max_z:
                            msg += f'  WARNING z > {args.max_z} m'
                        if z < 0.2:
                            msg += '  WARNING z < 0.2 m'
                        out.write(f'\r\033[K{msg}\n')
                elif c == 'u':
                    if wps:
                        w = wps.pop()
                        save_route(path, wps, meta)
                        out.write(f'\r\033[K  - removed wp{len(wps)} ({w[0]:.2f}, {w[1]:.2f}, {w[2]:.2f})\n')
                elif c == 'p':
                    out.write('\r\033[K')
                    print_route(wps, out)
                elif c == 'q':
                    save_route(path, wps, meta)
                    break
                elif c == 'x':
                    break
            now = time.monotonic()
            if now - last_draw > 0.25:
                last_draw = now
                stale = f'  STALE {age:.1f}s' if age > 0.5 else ''
                out.write(f'\r\033[K  now ({pose[0]:6.2f}, {pose[1]:6.2f}, {pose[2]:5.2f})  '
                          f'yaw {math.degrees(pose[3]):6.1f}  [{len(wps)} wp]{stale}')
                out.flush()
    except KeyboardInterrupt:
        pass
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old)
        print()
        node.destroy_node()
        rclpy.shutdown()

    if wps:
        print(f'{len(wps)} waypoints in {path}:')
        print_route(wps)
        print(f'\nload into EGO-Planner:  waypoints.sh --apply {path}')
    else:
        print('no waypoints recorded')
        if os.path.exists(path):
            os.remove(path)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--name', default='route', help='file name prefix (default route)')
    ap.add_argument('--odom', default='/Odometry', help='odometry topic (default /Odometry, FAST-LIO)')
    ap.add_argument('--z', type=float, default=None, help='fixed flight height for every waypoint '
                    '(default: the measured height while carrying)')
    ap.add_argument('--min-dist', type=float, default=0.3, help='warn when closer than this to the previous wp')
    ap.add_argument('--max-z', type=float, default=1.5, help='warn when a wp is higher than this')
    ap.add_argument('--apply', metavar='FILE', help='write FILE into the EGO-Planner config')
    ap.add_argument('--show', metavar='FILE', help='print a route file')
    ap.add_argument('--lookahead', type=float, default=2.0,
                    help='--apply: anticipatory-yaw lookahead time per wp, s (default 2.0)')
    args = ap.parse_args()
    if args.show:
        print_route(load_route(args.show))
    elif args.apply:
        apply_route(os.path.expanduser(args.apply), args.lookahead)
    else:
        record(args)


if __name__ == '__main__':
    main()
