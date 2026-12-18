#!/usr/bin/env python3
"""Fly to an ArUco marker on the floor and land on it (pi2-swarm, px4ctrl).

Needs, already running: lio.sh, px4.sh, fsm.sh, the drone HOVERING after takeoff.sh (px4ctrl AUTO_HOVER,
CH8 high), and the detector:  aruco.sh bg --ros --size 0.20   (publishes /aruco/detections).
EGO / EPIC must NOT run (they also publish /position_cmd).

Steps
  1. SEARCH  hover and wait (--search-timeout) for marker --id; collect --min-det consistent sightings,
             each turned into map coordinates with the odometry at that moment; take the median.
  2. CHECK   marker within --max-dist horizontally, spread < --max-spread, height near the floor.
  3. FLY     straight line at the current height to above the marker, trapezoid speed profile
             (--vel 0.6, --acc 0.5), yaw held. /position_cmd at 50 Hz -> px4ctrl CMD_CTRL.
  4. SETTLE  keep commanding the point above the marker for --settle s.
  5. LAND    stop commanding (px4ctrl falls back to AUTO_HOVER after 0.5 s), then send LAND
             (px4ctrl AUTO_LAND: straight down at 0.2 m/s, disarms on the ground).
Abort at any time: Ctrl-C or odometry loss -> commands stop -> px4ctrl holds AUTO_HOVER where it is.
Pilot override at any time: CH8 low (px4ctrl -> manual).

--dry-run does steps 1-3 as calculations only and publishes nothing (carry the drone by hand to test).

Frames: OpenCV camera (x right, y down, z forward) -> body FLU via --cam-pitch (deg, camera tilted down
positive) and --cam-xyz (camera position in body, m) -> map via /Odometry_hf (body pose in map).
"""
import argparse, json, math, sys, time
from collections import deque

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from quadrotor_msgs.msg import PositionCommand, TakeoffLand


def parse():
    a = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    a.add_argument("--id", type=int, default=-1, help="marker id to land on (-1 = first one seen)")
    a.add_argument("--dry-run", action="store_true", help="compute and print only, publish nothing")
    a.add_argument("--vel", type=float, default=0.6, help="max horizontal speed, m/s (capped at 1.0 = EGO max_vel)")
    a.add_argument("--acc", type=float, default=0.5, help="acceleration, m/s^2 (capped at 1.0)")
    a.add_argument("--max-dist", type=float, default=3.0, help="refuse markers further than this (horizontal), m")
    a.add_argument("--min-det", type=int, default=10, help="sightings needed before flying")
    a.add_argument("--max-spread", type=float, default=0.15, help="max spread of the sightings (m) to accept")
    a.add_argument("--floor-z", type=float, default=0.0,
                   help="floor height in the map frame (map origin = FAST-LIO start, drone on the floor), m")
    a.add_argument("--floor-tol", type=float, default=0.4,
                   help="marker must be within this of --floor-z, m (catches wrong --cam-pitch / --size)")
    a.add_argument("--min-height", type=float, default=0.5, help="refuse to start below this height, m")
    a.add_argument("--search-timeout", type=float, default=30.0, help="s to wait for the marker")
    a.add_argument("--settle", type=float, default=2.0, help="s to hold above the marker before landing")
    a.add_argument("--land-tol", type=float, default=0.25,
                   help="land only if this close (horizontal) to the marker after settling, m; else hover")
    a.add_argument("--cam-pitch", type=float, default=0.0, help="camera tilt down from level, deg")
    a.add_argument("--cam-xyz", type=float, nargs=3, default=[0.08, 0.0, -0.05],
                   help="camera position in body FLU, m (forward, left, up)")
    a.add_argument("--odom", default="/Odometry_hf")
    o = a.parse_args()
    o.vel = min(max(o.vel, 0.05), 1.0)   # same ceiling as EGO-Planner's max_vel on this drone
    o.acc = min(max(o.acc, 0.05), 1.0)
    return o


def quat_to_R(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class MarkerLand(Node):
    def __init__(s, o):
        super().__init__("marker_land")
        s.o = o
        # camera (x right, y down, z fwd) -> body FLU, then pitch the camera down by cam_pitch
        R0 = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]], dtype=float)
        p = math.radians(o.cam_pitch)
        Ry = np.array([[math.cos(p), 0, math.sin(p)], [0, 1, 0], [-math.sin(p), 0, math.cos(p)]])
        s.R_bc = Ry @ R0
        s.t_bc = np.array(o.cam_xyz, dtype=float)

        s.odom_hist = deque(maxlen=200)     # (t_stamp, p(3), R(3x3), yaw, t_received)
        s.sightings = deque(maxlen=60)      # (t, id, p_map)
        be = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=10)
        s.create_subscription(Odometry, o.odom, s.on_odom, be)
        s.create_subscription(String, "/aruco/detections", s.on_det, 10)
        s.cmd_pub = s.create_publisher(PositionCommand, "/position_cmd", 10)
        s.tl_pub = s.create_publisher(TakeoffLand, "/px4ctrl/takeoff_land", 10)
        s.last_det_t = 0.0

    # ---------- inputs ----------
    def on_odom(s, m):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        pp = m.pose.pose.position
        q = m.pose.pose.orientation
        s.odom_hist.append((t, np.array([pp.x, pp.y, pp.z]), quat_to_R(q), yaw_of(q), time.time()))

    def odom_at(s, t):
        if not s.odom_hist:
            return None
        best = min(s.odom_hist, key=lambda h: abs(h[0] - t))
        return best if abs(best[0] - t) < 0.1 else None

    def on_det(s, msg):
        d = json.loads(msg.data)
        s.last_det_t = time.time()
        for m in d.get("markers", []):
            if "pose" not in m or (s.o.id >= 0 and m["id"] != s.o.id):
                continue
            od = s.odom_at(d["t"])
            if od is None:
                continue
            p_cam = np.array(m["pose"][:3])
            p_map = od[2] @ (s.R_bc @ p_cam + s.t_bc) + od[1]
            s.sightings.append((d["t"], m["id"], p_map))

    # ---------- helpers ----------
    def odom_ok(s):
        return s.odom_hist and time.time() - s.odom_hist[-1][4] < 0.3

    def spin_for(s, dt):
        end = time.time() + dt
        while time.time() < end:
            rclpy.spin_once(s, timeout_sec=0.01)

    def cmd(s, p, v, a, yaw):
        c = PositionCommand()
        c.header.stamp = s.get_clock().now().to_msg()     # px4ctrl times commands by header stamp
        c.header.frame_id = "map"
        c.position.x, c.position.y, c.position.z = map(float, p)
        c.velocity.x, c.velocity.y, c.velocity.z = map(float, v)
        c.acceleration.x, c.acceleration.y, c.acceleration.z = map(float, a)
        c.yaw = float(yaw)
        c.trajectory_flag = PositionCommand.TRAJECTORY_STATUS_READY
        c.trajectory_id = 9001
        s.cmd_pub.publish(c)

    # ---------- mission ----------
    def run(s):
        o = s.o
        log = lambda *x: print(time.strftime("%H:%M:%S"), "[marker_land]", *x, flush=True)

        log("waiting for odometry", o.odom)
        t0 = time.time()
        while not s.odom_ok():
            s.spin_for(0.1)
            if time.time() - t0 > 5:
                log("ABORT: no odometry on", o.odom); return 1
        _, p0, _, yaw0, _ = s.odom_hist[-1]
        log(f"drone at ({p0[0]:.2f}, {p0[1]:.2f}, {p0[2]:.2f}) yaw {math.degrees(yaw0):.0f} deg")
        if not o.dry_run and p0[2] < o.min_height:
            log(f"ABORT: height {p0[2]:.2f} m < {o.min_height} m. Take off first (takeoff.sh)."); return 1

        # 1. SEARCH
        log(f"searching for marker {'any' if o.id < 0 else o.id} (timeout {o.search_timeout:.0f} s)")
        t0 = time.time()
        while True:
            s.spin_for(0.1)
            if not s.odom_ok():
                log("ABORT: odometry lost"); return 1
            if time.time() - s.last_det_t > 2.0 and time.time() - t0 > 3.0:
                log("ABORT: no /aruco/detections (run: aruco.sh bg --ros --size 0.20)"); return 1
            recent = [x for x in s.sightings if time.time() - x[0] < 1.5]
            if o.id < 0 and recent:
                tid = recent[-1][1]
                recent = [x for x in recent if x[1] == tid]
            if len(recent) >= o.min_det:
                P = np.array([x[2] for x in recent])
                med = np.median(P, axis=0)
                spread = float(np.max(np.linalg.norm(P[:, :2] - med[:2], axis=1)))
                if spread <= o.max_spread:
                    mid = recent[-1][1]
                    break
                log(f"sightings too scattered ({spread:.2f} m > {o.max_spread}), still collecting")
                s.sightings.clear()
            if time.time() - t0 > o.search_timeout:
                log("ABORT: marker not found / not stable in time"); return 1

        # 2. CHECK
        _, p0, _, yaw0, _ = s.odom_hist[-1]
        dxy = med[:2] - p0[:2]
        dist = float(np.linalg.norm(dxy))
        log(f"marker {mid} at map ({med[0]:.2f}, {med[1]:.2f}, {med[2]:.2f}), {dist:.2f} m away, "
            f"spread {spread:.2f} m from {len(recent)} sightings")
        if abs(med[2] - o.floor_z) > o.floor_tol:
            log(f"ABORT: marker height {med[2] - o.floor_z:+.2f} m vs floor (tol {o.floor_tol}). "
                f"Not on the floor, or --cam-pitch / --size wrong."); return 1
        if dist > o.max_dist:
            log(f"ABORT: marker {dist:.2f} m away > --max-dist {o.max_dist}"); return 1

        # 3. FLY (trapezoid along the line, z and yaw held)
        z, yaw = p0[2], yaw0
        u = dxy / dist if dist > 1e-3 else np.zeros(2)
        v, a = o.vel, o.acc
        t_acc = v / a
        if dist < v * t_acc:            # triangle profile
            t_acc = math.sqrt(dist / a); v = a * t_acc
        t_cru = (dist - a * t_acc ** 2) / v if v > 0 else 0.0
        T = 2 * t_acc + t_cru
        log(f"plan: {dist:.2f} m at <= {v:.2f} m/s, {T:.1f} s, height {z:.2f} m"
            + ("  [DRY RUN: nothing published]" if o.dry_run else ""))
        if o.dry_run:
            return 0

        def prof(t):
            if t <= 0: return 0.0, 0.0, 0.0
            if t < t_acc: return 0.5 * a * t * t, a * t, a
            if t < t_acc + t_cru: return 0.5 * a * t_acc ** 2 + v * (t - t_acc), v, 0.0
            if t < T:
                r = T - t
                return dist - 0.5 * a * r * r, a * r, -a
            return dist, 0.0, 0.0

        start = time.time()
        rate = 1.0 / 50
        nxt = time.time()
        while True:
            t = time.time() - start
            if t > T + o.settle:
                break
            if not s.odom_ok():
                log("ABORT: odometry lost in flight - commands stopped, px4ctrl will hover"); return 1
            sx, sv, sa = prof(t)
            pxy = p0[:2] + u * sx
            s.cmd([pxy[0], pxy[1], z], [u[0] * sv, u[1] * sv, 0.0], [u[0] * sa, u[1] * sa, 0.0], yaw)
            if int(t * 50) % 50 == 0:
                cur = s.odom_hist[-1][1]
                log(f"t {t:4.1f}/{T + o.settle:.1f} s  cmd ({pxy[0]:.2f},{pxy[1]:.2f})  "
                    f"pos ({cur[0]:.2f},{cur[1]:.2f},{cur[2]:.2f})")
            nxt += rate
            s.spin_for(max(0.0, nxt - time.time()))

        cur = s.odom_hist[-1][1]
        err = float(np.linalg.norm(cur[:2] - med[:2]))
        log(f"end of path: {err:.2f} m from the marker. Stopping commands -> AUTO_HOVER")
        s.spin_for(1.0)                  # > 0.5 s cmd timeout: px4ctrl back in AUTO_HOVER
        if err > o.land_tol:
            log(f"NOT LANDING: {err:.2f} m off (> --land-tol {o.land_tol}). Hovering; land with land.sh or fly by hand.")
            return 1
        # 5. LAND (only accepted in AUTO_HOVER)
        tl = TakeoffLand(); tl.takeoff_land_cmd = TakeoffLand.LAND
        for _ in range(3):
            s.tl_pub.publish(tl); s.spin_for(0.2)
        log("LAND sent. px4ctrl descends at 0.2 m/s and disarms on the ground (watch: tail -f ~/ros_log/fsm.log)")
        return 0


def main():
    o = parse()
    rclpy.init()
    n = MarkerLand(o)
    rc = 1
    try:
        rc = n.run()
    except KeyboardInterrupt:
        print("\n[marker_land] Ctrl-C: commands stopped, px4ctrl holds AUTO_HOVER. Land with land.sh.", flush=True)
    finally:
        n.destroy_node(); rclpy.try_shutdown()
    sys.exit(rc)


if __name__ == "__main__":
    main()
