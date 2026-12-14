#!/usr/bin/env python3
"""A made-up drone and world for the real ROS chain: `sitl_world.py SEED SECONDS OUTPUT_DIR [faults]`.

With `faults`: camera silent 25-31 s, "stop" at the first moment of movement after 36 s, "start" at
50 s, odometry lost from 62 s.

Stands in for FAST-LIO, the detector and px4ctrl: publishes odometry, a LiDAR cloud of a random arena
and detector heartbeats, and moves the drone to follow /position_cmd. map_node, explorer_node,
EGO-Planner and traj_server are the real ones. Run it through sitl.sh, never near a real drone.
"""
import sys
import time
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from quadrotor_msgs.msg import PositionCommand
from rclpy.qos import QoSProfile
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Float64, Header, String

from fsm_safmc_swarm.msg import TriStateMap

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from core.camera_footprint import Footprint                      # noqa: E402
from core.config import load_config                              # noqa: E402
from core.grid import Grid                                       # noqa: E402
from sim import arena as arenas                                  # noqa: E402
from sim.world import lidar_message, ray_circles, ray_segments   # noqa: E402

DT = 0.01
HEIGHT = 0.5


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def clearance(arena, x, y):
    """Distance from (x, y) to the nearest wall or pillar surface."""
    d = np.inf
    for x0, y0, x1, y1 in arena.walls:
        dx, dy = x1 - x0, y1 - y0
        t = np.clip(((x - x0) * dx + (y - y0) * dy) / max(dx * dx + dy * dy, 1e-12), 0, 1)
        d = min(d, np.hypot(x - x0 - t * dx, y - y0 - t * dy))
    return min([d] + [np.hypot(x - cx, y - cy) - r for cx, cy, r in arena.pillars])


def main(seed, seconds, out_dir, faults=False):
    cfg = load_config()
    grid = Grid.from_config(cfg['grid'])
    arena = arenas.make(seed, grid, Footprint.from_config(cfg['camera']))
    band = (cfg['lidar_map']['z_min'], cfg['lidar_map']['z_max'])
    rng = np.random.default_rng(seed)

    rclpy.init()
    node = rclpy.create_node('sitl_world')
    odom_pubs = [node.create_publisher(Odometry, t, QoSProfile(depth=10)) for t in ('/Odometry_hf', '/Odometry')]
    cloud_pub = node.create_publisher(PointCloud2, '/cloud_registered', 20)
    camera_pub = node.create_publisher(String, '/aruco/detections', 10)
    command_pub = node.create_publisher(String, '/fsm_safmc/command', 5)

    start = arenas.START
    pos = np.array([start[0], start[1], HEIGHT], float)
    yaw = float(start[2]) if len(start) > 2 else 0.0
    vel = np.zeros(3)
    cmd = None
    log = {'t': [], 'pos': [], 'yaw': [], 'vel': [], 'cmd': [], 'goals': [], 'states': [], 'yaw_ref': []}
    state_map = [None]
    began = time.monotonic()

    def on_cmd(m):
        nonlocal cmd
        cmd = (time.monotonic(), np.array((m.position.x, m.position.y, m.position.z)),
               np.array((m.velocity.x, m.velocity.y, m.velocity.z)), m.yaw)
        log['cmd'].append((cmd[0] - began, *cmd[1], cmd[3], m.yaw_dot))

    node.create_subscription(PositionCommand, '/position_cmd', on_cmd, 100)
    node.create_subscription(PoseStamped, '/move_base_simple/goal', lambda m: log['goals'].append(
        (time.monotonic() - began, m.pose.position.x, m.pose.position.y, m.pose.position.z, pos[0], pos[1], yaw)), 10)
    node.create_subscription(Float64, '/fsm_safmc/yaw_ref',
                             lambda m: log['yaw_ref'].append((time.monotonic() - began, m.data)), 50)
    node.create_subscription(String, '/fsm/explorer_state',
                             lambda m: log['states'].append((time.monotonic() - began, m.data)), 10)
    node.create_subscription(TriStateMap, '/fsm/local_map',
                             lambda m: state_map.__setitem__(0, np.array(m.data).reshape(grid.shape)), 1)

    step, started, done_at, stopped_at = 0, False, None, None
    nxt = time.monotonic()
    while rclpy.ok() and time.monotonic() - began < seconds:
        while time.monotonic() < nxt:
            rclpy.spin_once(node, timeout_sec=max(nxt - time.monotonic(), 0))
        nxt = max(nxt + DT, time.monotonic() - 0.05)
        t = time.monotonic() - began
        # The drone follows the command closely (as px4ctrl roughly does), and hovers without one.
        old = pos.copy()
        if cmd and time.monotonic() - cmd[0] < 0.3:
            move = (cmd[1] - pos) * DT / 0.1 + cmd[2] * DT
            speed = np.linalg.norm(move) / DT
            pos = pos + move * min(1.0, 1.8 / max(speed, 1e-9))
            yaw = wrap(yaw + np.clip(wrap(cmd[3] - yaw), -np.radians(90) * DT, np.radians(90) * DT))
        vel = 0.8 * vel + 0.2 * (pos - old) / DT

        stamp = node.get_clock().now().to_msg()
        m = Odometry()
        m.header.stamp, m.header.frame_id, m.child_frame_id = stamp, 'map', 'fcu'
        m.pose.pose.position.x, m.pose.pose.position.y, m.pose.pose.position.z = map(float, pos)
        m.pose.pose.orientation.z, m.pose.pose.orientation.w = float(np.sin(yaw / 2)), float(np.cos(yaw / 2))
        c, s = np.cos(yaw), np.sin(yaw)
        m.twist.twist.linear.x = float(c * vel[0] + s * vel[1])
        m.twist.twist.linear.y = float(-s * vel[0] + c * vel[1])
        m.twist.twist.linear.z = float(vel[2])
        if not (faults and t > 62):
            for p in odom_pubs:
                p.publish(m)
        if step % 5 == 0:                                # 20 Hz, five 10 ms messages' worth of points
            cloud = lidar_message(pos[0], pos[1], yaw, arena.walls, arena.pillars, rng, band, 5 * 65)
            cloud_pub.publish(point_cloud2.create_cloud_xyz32(Header(stamp=stamp, frame_id='map'),
                                                              cloud.astype(np.float32)))
        if faults:
            if stopped_at is None and t > 36 and np.hypot(vel[0], vel[1]) > 0.5:
                command_pub.publish(String(data='stop'))
                stopped_at = t
            if 50 <= t < 50 + DT * 1.5:
                command_pub.publish(String(data='start'))
        if step % 7 == 0 and not (faults and 25 < t < 31):
            camera_pub.publish(String(data='{}'))
        if not started and t > 12.0:
            command_pub.publish(String(data='start'))
            started = True
        if step % 10 == 0:
            log['t'].append(t)
            log['pos'].append(pos.copy())
            log['yaw'].append(yaw)
            log['vel'].append(vel.copy())
        if log['states'] and log['states'][-1][1].endswith('DONE'):
            done_at = done_at or t
            if t - done_at > 5:
                break
        step += 1

    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    state = state_map[0] if state_map[0] is not None else np.zeros(grid.shape, int)
    np.savez(out / 'sitl.npz', state=state, truth=arena.occupied, viewable=arena.viewable,
             **{k: np.array(v) for k, v in log.items() if k != 'states'},
             state_t=np.array([s[0] for s in log['states']]), state_name=np.array([s[1] for s in log['states']]))
    p, v, y = np.array(log['pos']), np.array(log['vel']), np.array(log['yaw'])
    speed = np.hypot(v[:, 0], v[:, 1])
    moving = speed > 0.3
    off = np.degrees(np.abs(wrap(y - np.arctan2(v[:, 1], v[:, 0]))))
    near = np.array([clearance(arena, a, b) for a, b in p[:, :2]])
    print(f'ran {log["t"][-1]:.0f} s, finished {done_at is not None}; path {np.linalg.norm(np.diff(p[:, :2], axis=0), axis=1).sum():.1f} m; '
          f'covered {100 * ((state == 1) & arena.viewable).sum() / arena.viewable.sum():.1f} % of the viewable floor')
    print(f'closest to a wall or pillar {near.min():.2f} m (samples under 0.2 m: {int((near < 0.2).sum())}); '
          f'fastest {speed.max():.2f} m/s; nose off the direction of travel while moving: 95 % {np.percentile(off[moving], 95) if moving.any() else 0:.0f}, '
          f'worst {off[moving].max() if moving.any() else 0:.0f} deg')
    c = np.array(log['cmd'])
    if len(c) > 1:
        gap = np.diff(c[:, 0])
        jump = np.linalg.norm(np.diff(c[:, 1:4], axis=0), axis=1)
        turn = np.degrees(np.abs(wrap(np.diff(c[:, 4]))))
        same = gap < 0.1
        print(f'position_cmd: {len(c)} messages, height {c[:, 3].min():.2f}..{c[:, 3].max():.2f} m, largest step while streaming '
              f'{jump[same].max():.3f} m and {turn[same].max():.1f} deg; {int((~same).sum())} pauses; first command '
              f'{np.linalg.norm(c[0, 1:4] - (start[0], start[1], HEIGHT)):.2f} m from the drone')
    print(f'goals sent {len(log["goals"])}; heights {sorted(set(round(float(g[3]), 2) for g in log["goals"]))}; '
          f'last state {log["states"][-1][1] if log["states"] else None}')
    if faults:
        goals = np.array([g[0] for g in log['goals']])
        cmds, yaws = c[:, 0], np.array([y[0] for y in log['yaw_ref']])
        print('states: ' + ', '.join(f'{a:.0f}s {b}' for k, (a, b) in enumerate(log['states'])
                                    if k == 0 or b.split('/')[0] != log['states'][k - 1][1].split('/')[0]))
        after = (cmds >= (stopped_at or 1e9)) & (cmds < 50)
        if after.any():
            print(f'"stop" sent while moving at {stopped_at:.1f} s: position_cmd went on for {cmds[after].max() - stopped_at:.1f} s, '
                  f'fastest turn in that time {np.degrees(np.abs(c[after, 5]).max()):.0f} deg/s')
        for name, t0, t1 in (('camera silent', 28, 31), ('after stop', 45, 50), ('after odometry lost', 66, 70)):
            count = lambda times: int(((times >= t0) & (times < t1)).sum())
            moved = np.ptp(p[(np.array(log['t']) >= t0) & (np.array(log['t']) < t1), :2], axis=0).max()
            print(f'{name} ({t0}-{t1} s): goals {count(goals)}, yaw messages {count(yaws)}, position_cmd {count(cmds)}, drone moved {moved:.2f} m')
    rclpy.shutdown()


if __name__ == '__main__':
    main(int(sys.argv[1]), float(sys.argv[2]), sys.argv[3], sys.argv[4:] == ['faults'])
