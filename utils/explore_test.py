#!/usr/bin/env python3
"""Run through explore_test.sh. Starts the explorer, watches it, and lands the drone when the test is
over: coverage reached, time up, explorer DONE, low battery, planner silent or explorer faulted. If the
pilot takes over (RC switch, FCU mode) it only stops the explorer and does not land."""
import argparse, csv, json, math, os, sys, time
from collections import deque

import numpy as np
import rosnode
import rospy
from mavros_msgs.msg import RCIn, State
from nav_msgs.msg import Odometry
from quadrotor_msgs.msg import PositionCommand, TakeoffLand
from sensor_msgs.msg import BatteryState
from std_msgs.msg import String

from fsm_safmc_swarm.msg import TriStateMap

SWITCH_HIGH = 1750          # px4ctrl's threshold on RC channels 7 (hover) and 8 (command)
SILENCE = 2.5               # s without /position_cmd while exploring = planner dead
TAG_AHEAD = 1.4             # m: where the camera wedge is centred ahead of the drone (rough tag position)

ap = argparse.ArgumentParser()
ap.add_argument("--minutes", type=float, default=5.0)
ap.add_argument("--coverage", type=float, default=95.0)
ap.add_argument("--min-volt", type=float, default=21.0)
ap.add_argument("--check", action="store_true")
ap.add_argument("--drone-id", type=int, required=True)
ap.add_argument("--out-dir", required=True)
args = ap.parse_args()

last = {}
path = [0.0]
tags = {}                    # id -> list of (t since start, drone x, y, yaw)
volts = deque(maxlen=40)     # (time, V)
rows = []


def keep(key):
    return lambda m: last.__setitem__(key, (m, time.time()))


def get(key, max_age):
    m, t = last.get(key, (None, 0.0))
    return m if m is not None and time.time() - t < max_age else None


def age(key):
    return time.time() - last[key][1] if key in last else 1e9


def pose():
    o = get("odom", 0.5)
    if o is None:
        return None
    p, q, v = o.pose.pose.position, o.pose.pose.orientation, o.twist.twist.linear
    return (p.x, p.y, p.z, math.atan2(2 * (q.x * q.y + q.z * q.w), 1 - 2 * (q.y * q.y + q.z * q.z)),
            math.sqrt(v.x * v.x + v.y * v.y + v.z * v.z))


prev = [None]
t_run = [None]


def on_odom(m):
    last["odom"] = (m, time.time())
    p = m.pose.pose.position
    if prev[0] is not None:
        step = math.dist((p.x, p.y), prev[0])
        if step < 0.5:
            path[0] += step
    prev[0] = (p.x, p.y)


def on_battery(m):
    last["bat"] = (m, time.time())
    volts.append((time.time(), m.voltage))


def on_tags(m):
    last["tags"] = (m, time.time())
    try:
        found = json.loads(m.data).get("markers", [])
    except ValueError:
        return
    p, st = pose(), (get("state_str", 3.0) or String()).data
    for k in found:
        rows.append([round(time.time(), 3), k["id"], k["c"][0], k["c"][1],
                     *(["%.3f" % v for v in p[:4]] if p else ["", "", "", ""]), st])
        if p and t_run[0] is not None:
            tags.setdefault(k["id"], []).append((time.time() - t_run[0], p[0], p[1], p[3]))


def coverage():
    m = get("map", 3.0)
    if m is None:
        return None
    d = np.frombuffer(bytes(m.data), np.uint8)
    free = d.size - int((d == TriStateMap.OCCUPIED).sum())
    return 100.0 * int((d == TriStateMap.EXPLORED).sum()) / max(free, 1)


def volt():
    now = time.time()
    v = [x for t, x in volts if now - t < 3.0]
    return float(np.median(v)) if v else None


def explorer_mode():
    s = get("state_str", 3.0)
    return s.data.split("/")[0] if s else None


rospy.init_node("explore_test", disable_signals=True)
rospy.Subscriber("/Odometry_hf", Odometry, on_odom, queue_size=1)
rospy.Subscriber("/position_cmd", PositionCommand, keep("cmd"), queue_size=1)
rospy.Subscriber("/fsm/local_map", TriStateMap, keep("map"), queue_size=1)
rospy.Subscriber("/fsm/explorer_state", String, keep("state_str"), queue_size=1)
rospy.Subscriber("/mavros/state", State, keep("fcu"), queue_size=1)
rospy.Subscriber("/mavros/rc/in", RCIn, keep("rc"), queue_size=1)
rospy.Subscriber("/mavros/battery", BatteryState, on_battery, queue_size=5)
rospy.Subscriber("/aruco/detections", String, on_tags, queue_size=10)
command = rospy.Publisher("/fsm_safmc/command", String, queue_size=1, latch=False)
land_pub = rospy.Publisher("/px4ctrl/takeoff_land", TakeoffLand, queue_size=1)
time.sleep(2.0)

fails = 0


def check(ok, good, bad):
    global fails
    print("[check] %s %s" % ("OK  " if ok else "FAIL", good if ok else bad))
    fails += not ok


nodes = rosnode.get_node_names()
for n, hint in (("/px4ctrl", "fsm.sh"), ("/explorer_node", "explore.sh"), ("/map_node", "explore.sh"),
                ("/drone_%d_ego_planner_node" % args.drone_id, "planner.sh"),
                ("/drone_%d_traj_server" % args.drone_id, "planner.sh")):
    check(n in nodes, "%s running" % n, "%s not running (%s)" % (n, hint))
check(age("tags") < 1.0, "detector publishing", "no /aruco/detections (cam.sh)")
check(get("map", 3.0) is not None, "map arriving", "no /fsm/local_map (explore.sh)")
mode = explorer_mode()
check(mode == "WAIT_HOVER", "explorer waiting for \"start\"",
      "explorer is %s, not WAIT_HOVER (BOOT: missing odometry, map or detector; EXPLORE: already started)" % mode)
fcu, rc, p = get("fcu", 2.0), get("rc", 1.0), pose()
check(fcu is not None and fcu.armed and fcu.mode == "OFFBOARD", "armed, OFFBOARD",
      "not flying: FCU is %s" % ("unknown" if fcu is None else "%s, %s" % (fcu.mode, "armed" if fcu.armed else "disarmed")))
check(rc is not None and rc.channels[6] > SWITCH_HIGH and rc.channels[7] > SWITCH_HIGH,
      "RC hover and command switches HIGH", "RC hover and command switches must both be HIGH")
check(p is not None and p[2] > 0.3 and p[4] < 0.2, "hovering at %.2f m" % (p[2] if p else 0),
      "not hovering (height %.2f m, speed %.2f m/s)" % ((p[2], p[4]) if p else (0, 0)))
v = volt()
check(v is not None and v >= args.min_volt + 1.5, "battery %s V" % ("%.1f" % v if v else "?"),
      "battery %s V is too low for %.0f minutes (needs %.1f V)" % ("%.1f" % v if v else "?", args.minutes, args.min_volt + 1.5))
if fails:
    sys.exit("[explore_test] %d check(s) FAILED. Nothing was sent." % fails)
if args.check:
    print("[explore_test] all checks passed (--check: nothing sent).")
    sys.exit(0)

stamp = time.strftime("%Y%m%d_%H%M%S")
os.makedirs(args.out_dir, exist_ok=True)
base = os.path.join(args.out_dir, "explore_d%d_%s" % (args.drone_id, stamp))


def send(text, times=3):
    for _ in range(times):
        command.publish(String(text))
        time.sleep(0.2)


def pilot_took_over():
    fcu, rc = get("fcu", 2.0), get("rc", 1.0)
    if rc is None or rc.channels[6] <= SWITCH_HIGH or rc.channels[7] <= SWITCH_HIGH:
        return "pilot flipped an RC switch"
    if fcu is None or not fcu.armed or fcu.mode != "OFFBOARD":
        return "FCU left OFFBOARD or disarmed"
    return None


def save_tags():
    with open(base + "_tags.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["unix_time", "id", "u", "v", "x", "y", "z", "yaw", "explorer_state"])
        w.writerows(rows)


def summary(reason, landed):
    dt = time.time() - t_run[0] if t_run[0] else 0
    cov = coverage()
    out = ["[explore_test] ended: %s" % reason,
           "[explore_test] exploring %d:%02d, covered %s %%, flew %.0f m, landing: %s" %
           (dt // 60, dt % 60, "%.1f" % cov if cov is not None else "?", path[0], landed),
           "[explore_test] tags read (%d ids; 1-2 frames are probably false reads); where = about %.1f m ahead of "
           "the drone, +-0.7 m:" % (len(tags), TAG_AHEAD)]
    for i in sorted(tags):
        s = tags[i]
        wx = np.mean([x + TAG_AHEAD * math.cos(h) for _, x, y, h in s])
        wy = np.mean([y + TAG_AHEAD * math.sin(h) for _, x, y, h in s])
        out.append("    id %3d: %4d frames, first %3.0f s, last %3.0f s, about (%.1f, %.1f)%s" %
                   (i, len(s), s[0][0], s[-1][0], wx, wy, "" if len(s) > 2 else "  (few frames)"))
    if not tags:
        out.append("    none")
    out.append("[explore_test] tag log: %s_tags.csv" % base)
    text = "\n".join(out)
    print("\n" + text)
    with open(base + "_summary.txt", "w") as f:
        f.write(text + "\n")


def land():
    send("stop")
    print("[explore_test] stop sent, waiting for the drone to hover (the path in progress is finished first)")
    t = time.time()
    while time.time() - t < 25:
        p = pose()
        if age("cmd") > 1.0 and p is not None and p[4] < 0.15:
            break
        time.sleep(0.1)
    else:
        print("[explore_test] still moving after 25 s: NOT landing. utils/land.sh once it hovers.")
        return "not attempted"
    sent, t0 = 0.0, time.time()
    print("[explore_test] hovering: landing")
    while time.time() - t0 < 45:
        fcu = get("fcu", 2.0)
        if fcu is not None and not fcu.armed:
            return "disarmed after %.0f s" % (time.time() - t0)
        if pilot_took_over() and fcu is not None and fcu.armed and get("rc", 1.0) is not None and \
                get("rc", 1.0).channels[7] <= SWITCH_HIGH:
            return "pilot took over while landing"
        if time.time() - sent > 3.0:      # px4ctrl accepts it only in hover, so repeat until it works
            land_pub.publish(TakeoffLand(takeoff_land_cmd=TakeoffLand.LAND))
            sent = time.time()
        time.sleep(0.1)
    print("[explore_test] not disarmed after 45 s: check the drone (utils/land.sh sends it again).")
    return "not confirmed"


print("[explore_test] start: %.0f %% covered or %.1f min, whichever first; low battery %.1f V" %
      (args.coverage, args.minutes, args.min_volt))
t_run[0] = time.time()
reason, landed, last_print, t_explore, low_since, bad_since = None, "not attempted", 0.0, None, None, None
try:
    t_try = 0.0
    while reason is None:
        if time.time() - t_try > 1.0 and explorer_mode() == "WAIT_HOVER":
            command.publish(String("start"))
            t_try = time.time()
        if explorer_mode() == "EXPLORE" and t_explore is None:
            t_explore = time.time()
            print("[explore_test] exploring")
        if t_explore is None and time.time() - t_run[0] > 20:
            reason = "the explorer did not start within 20 s (utils/explore.sh log)"
            break
        break_ = pilot_took_over()
        if break_:
            send("stop")
            print("\n[explore_test] %s: exploring stopped, NOT landing. The pilot has the drone." % break_)
            summary(break_, "left to the pilot")
            save_tags()
            sys.exit(3)
        now, mode, cov, v = time.time(), explorer_mode(), coverage(), volt()
        if now - last_print > 10:
            last_print, p = now, pose()
            print("[explore_test] %d:%02d  covered %s %%  %s  %s V  at %s" %
                  ((now - t_run[0]) // 60, (now - t_run[0]) % 60, "%.1f" % cov if cov is not None else "?",
                   (get("state_str", 3.0) or String()).data, "%.1f" % v if v else "?",
                   "(%.1f, %.1f)" % p[:2] if p else "?"))
        if t_explore is not None:
            if (get("state_str", 3.0) or String()).data.endswith("/DONE"):
                reason = "the explorer finished (nothing left to look at)"
            elif cov is not None and cov >= args.coverage:
                reason = "%.1f %% covered" % cov
            elif now - t_run[0] >= args.minutes * 60:
                reason = "%.1f minutes up" % args.minutes
            elif v is not None and v < args.min_volt:
                low_since = low_since or now
                if now - low_since > 2.0:
                    reason = "battery %.1f V" % v
            else:
                low_since = None
            if reason is None and now - t_explore > 8 and age("cmd") > SILENCE:
                reason = "no /position_cmd for %.1f s: the planner has stopped" % age("cmd")
            if reason is None and mode in ("FAULT", "HOLD", "BOOT", None):
                bad_since = bad_since or now
                if now - bad_since > 5.0:
                    reason = "explorer is %s" % mode
            else:
                bad_since = None
        time.sleep(0.1)
    print("\n[explore_test] ENDING: %s" % reason)
    landed = land()
except KeyboardInterrupt:
    send("stop")
    print("\n[explore_test] interrupted: exploring stopped, the drone hovers. utils/land.sh when ready.")
    reason, landed = "interrupted", "not attempted"
summary(reason, landed)
save_tags()
sys.exit(0)
