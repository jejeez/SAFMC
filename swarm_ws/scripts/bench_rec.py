#!/usr/bin/env python3
"""Bench vibration recorder for pi2 (passive: subscribes only, never publishes or touches the FCU).
  bench_rec.py <label> [--duration S]
Records /livox/imu and, if mavros runs, /mavros/imu/data to ~/calib/bench/<YYYYmmdd_HHMMSS>_<label>.npz.
The lidar driver must already be running (`lio` starts it).
While it runs:
  - every second it prints the lidar vibration over that second (rms with the mean removed, per axis, in g);
  - with the motors off it reports each tap it sees, and warns when the lidar accel clips at +-4 g;
  - type a note and press Enter to drop a marker (motor test: "m1 20"); Ctrl-C stops and saves.
npz: L = rx time, stamp, ax ay az [g], gx gy gz [rad/s]   (same columns as bagx.py)
     M = rx time, stamp, ax ay az [m/s^2], gx gy gz [rad/s], qw qx qy qz
     K = marker rx times, N = marker notes, label, t0 = start time"""
import argparse, os, sys, threading, time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu

CLIP = 3.95      # g; the MID-360L accel range is +-4 g
TAP = 0.25       # g above the 1 s median counts as a tap
QUIET = 0.05     # g rms; above this the motors are probably running, so no tap reports


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("label", help="test name, e.g. tap_old, tap_new, m1_sweep")
    ap.add_argument("--duration", type=float, default=0, help="stop after S s (default: run until Ctrl-C)")
    ap.add_argument("--dir", default=os.path.expanduser("~/calib/bench"))
    ap.add_argument("--topic", default="/livox/imu", help=argparse.SUPPRESS)   # for testing with a fake publisher
    args = ap.parse_args()
    label = "".join(c if c.isalnum() or c in "-_" else "_" for c in args.label)
    os.makedirs(args.dir, exist_ok=True)
    fn = os.path.join(args.dir, time.strftime("%Y%m%d_%H%M%S") + "_" + label + ".npz")

    L, M, K = [], [], []
    st = lambda h: h.stamp.sec + h.stamp.nanosec * 1e-9

    def cb_l(m):
        a, g = m.linear_acceleration, m.angular_velocity
        L.append((time.time(), st(m.header), a.x, a.y, a.z, g.x, g.y, g.z))

    def cb_m(m):
        a, g, q = m.linear_acceleration, m.angular_velocity, m.orientation
        M.append((time.time(), st(m.header), a.x, a.y, a.z, g.x, g.y, g.z, q.w, q.x, q.y, q.z))

    rclpy.init()
    node = Node("bench_rec")
    node.create_subscription(Imu, args.topic, cb_l, qos_profile_sensor_data)
    node.create_subscription(Imu, "/mavros/imu/data", cb_m, qos_profile_sensor_data)
    ex = SingleThreadedExecutor()
    ex.add_node(node)
    spin = threading.Thread(target=ex.spin, daemon=True)
    spin.start()

    def read_notes():
        for line in sys.stdin:
            note = line.strip()
            K.append((time.time(), note))
            print(f"  marker {len(K)} at {time.time() - t0:6.1f} s: {note or '(no text)'}", flush=True)
    if sys.stdin.isatty():
        threading.Thread(target=read_notes, daemon=True).start()

    t0 = time.time()
    print(f"recording {label} -> {fn}")
    print("type a note + Enter to drop a marker, Ctrl-C to stop and save", flush=True)
    seen, last_tap, taps, nl0, nm0 = 0, 0.0, 0, 0, 0
    try:
        while True:
            time.sleep(1.0)
            now = time.time()
            if not L:
                if now - t0 > 3:
                    print("no /livox/imu messages: start the lidar driver first (lio), then rerun")
                    break
                continue
            n = len(L); s0 = max(0, seen - 200)              # this second plus up to 1 s before it
            A = np.array(L[s0:n])
            new = np.arange(len(A)) >= seen - s0
            seen = n
            if not new.any():
                print(f"{now - t0:6.0f} s  no new lidar IMU samples", flush=True)
                continue
            acc = A[:, 2:5]
            dev = acc - np.median(acc, axis=0)
            blk = dev[new]
            rms = blk.std(axis=0)
            nclip = int((np.abs(acc[new]) >= CLIP).sum())
            lr, mr = (len(L) - nl0), (len(M) - nm0)
            nl0, nm0 = len(L), len(M)
            print(f"{now - t0:6.0f} s  lidar vib x/y/z {rms[0]:.3f}/{rms[1]:.3f}/{rms[2]:.3f} g  max {np.abs(blk).max():.2f} g"
                  f"  clipped {nclip}   lidar {lr} Hz  FCU imu {mr} Hz", flush=True)
            # tap reports only when the background is quiet (motors off)
            base = np.median(np.abs(blk), axis=0) * 1.4826
            if base.max() < QUIET:
                e = np.abs(dev).max(axis=1)
                for i in np.flatnonzero(new & (e > TAP)):
                    if A[i, 0] - last_tap < 0.8:
                        continue
                    last_tap = A[i, 0]
                    j = i + int(np.argmax(e[i:i + 6]))
                    ax = "xyz"[int(np.argmax(np.abs(dev[j])))]
                    taps += 1
                    near = np.abs(acc[max(0, j - 10):j + 30]) >= CLIP
                    print(f"         tap {taps}: mostly {ax}, peak {e[j]:.2f} g" + ("   CLIPPED, tap softer" if near.any() else ""), flush=True)
            if args.duration and now - t0 >= args.duration:
                break
    except KeyboardInterrupt:
        pass
    finally:
        ex.shutdown(timeout_sec=1.0)
        spin.join(timeout=1.0)
        La, Ma = np.array(L), np.array(M)
        if len(La) < 2:
            print("nothing recorded, no file saved")
        else:
            np.savez_compressed(fn, L=La, M=Ma.reshape(-1, 12), K=np.array([k[0] for k in K]),
                                N=np.array([k[1] for k in K], dtype=str), label=label, t0=t0)
            print(f"\nsaved {fn}: {len(La)} lidar IMU samples over {La[-1, 0] - La[0, 0]:.0f} s, {len(Ma)} FCU IMU samples, {len(K)} markers")
            print("analyse: bench an " + ("tap " if label.startswith("tap") else "run ") + fn)
        node.destroy_node()
        rclpy.try_shutdown()
        sys.exit(0 if len(La) >= 2 else 1)


if __name__ == "__main__":
    main()
