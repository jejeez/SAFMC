#!/usr/bin/env python3
"""Run through yawtest.sh. Sends one goal straight ahead to EGO-Planner and, while it flies there,
a heading that sweeps left, right and back on /fsm_safmc/yaw_ref (traj_server). Anything unexpected
ends the test by shutting EGO-Planner and traj_server down: px4ctrl then hovers on the spot."""
import argparse, math, os, signal, subprocess, sys, time

import rosnode
import rospy
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import RCIn, State
from nav_msgs.msg import Odometry
from quadrotor_msgs.msg import PositionCommand
from std_msgs.msg import Float64

SWITCH_HIGH = 1750      # px4ctrl's threshold on channels 7 (hover) and 8 (command)
MAX_SPEED_PARAM = 0.5   # refuse a planner started faster than this
MAX_SIDEWAYS = 0.6      # m off the straight line before the test stops itself

ap = argparse.ArgumentParser()
ap.add_argument("--distance", type=float, default=3.0)
ap.add_argument("--amplitude", type=float, default=30.0)
ap.add_argument("--rate", type=float, default=20.0)
ap.add_argument("--check", action="store_true")
ap.add_argument("--drone-id", type=int, required=True)
ap.add_argument("--bag-dir", required=True)
args = ap.parse_args()
if not (0.5 <= args.distance <= 6 and 0 <= args.amplitude <= 60 and 5 <= args.rate <= 30):
    sys.exit("[yawtest] out of range: distance 0.5..6 m, amplitude 0..60 deg, rate 5..30 deg/s")

PLANNER = "/drone_%d_ego_planner_node" % args.drone_id
TRAJ = "/drone_%d_traj_server" % args.drone_id
last = {}


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def keep(key):
    return lambda m: last.__setitem__(key, (m, time.time()))


def get(key, max_age):
    m, t = last.get(key, (None, 0.0))
    return m if m is not None and time.time() - t < max_age else None


def pose(o):
    p, q = o.pose.pose.position, o.pose.pose.orientation
    yaw = math.atan2(2 * (q.x * q.y + q.z * q.w), 1 - 2 * (q.y * q.y + q.z * q.z))
    v = o.twist.twist.linear
    return p.x, p.y, p.z, yaw, math.sqrt(v.x * v.x + v.y * v.y + v.z * v.z)


rospy.init_node("yawtest", disable_signals=True)
rospy.Subscriber("/Odometry_hf", Odometry, keep("odom"), queue_size=1)
rospy.Subscriber("/position_cmd", PositionCommand, keep("cmd"), queue_size=1)
rospy.Subscriber("/mavros/state", State, keep("state"), queue_size=1)
rospy.Subscriber("/mavros/rc/in", RCIn, keep("rc"), queue_size=1)
yaw_pub = rospy.Publisher("/fsm_safmc/yaw_ref", Float64, queue_size=1)
goal_pub = rospy.Publisher("/move_base_simple/goal", PoseStamped, queue_size=1)
time.sleep(1.5)

fails = 0


def check(ok, good, bad):
    global fails
    print("[check] %s %s" % ("OK  " if ok else "FAIL", good if ok else bad))
    fails += not ok


nodes = rosnode.get_node_names()
check("/px4ctrl" in nodes, "px4ctrl running", "px4ctrl not running (fsm.sh)")
check(PLANNER in nodes and TRAJ in nodes, "EGO-Planner and traj_server running",
      "planner not running (MAX_VEL=0.3 utils/planner.sh)")
check("/explorer_node" not in nodes, "explorer not running",
      "explorer_node is running: it sends its own goals (utils/explore.sh stop)")
speed_param = rospy.get_param(PLANNER + "/manager/max_vel", None)
check(speed_param is not None and speed_param <= MAX_SPEED_PARAM, "planner speed %s m/s" % speed_param,
      "planner max_vel is %s m/s: restart with MAX_VEL=0.3 utils/planner.sh" % speed_param)
odom = get("odom", 0.3)
check(odom is not None, "odometry", "no /Odometry_hf (lio.sh)")
state = get("state", 2.0)
check(state is not None and state.armed and state.mode == "OFFBOARD", "armed, OFFBOARD",
      "not flying: FCU is %s" % ("unknown" if state is None else
                                 "%s, %s" % (state.mode, "armed" if state.armed else "disarmed")))
rc = get("rc", 1.0)
check(rc is not None and rc.channels[6] > SWITCH_HIGH and rc.channels[7] > SWITCH_HIGH,
      "RC hover and command switches HIGH", "RC hover and command switches must both be HIGH")
if odom is not None:
    x0, y0, z0, yaw0, v0 = pose(odom)
    check(z0 > 0.3 and v0 < 0.2, "hovering at %.2f m" % z0,
          "not hovering (height %.2f m, speed %.2f m/s)" % (z0, v0))
    gx, gy = x0 + args.distance * math.cos(yaw0), y0 + args.distance * math.sin(yaw0)
    if rospy.get_param("/safmc/fence/enable", False):
        g, m = rospy.get_param("/safmc/grid"), rospy.get_param("/safmc/fence/margin")
        inside = (g["origin_x"] + m + 0.3 < gx < g["origin_x"] + g["size_x"] - m - 0.3 and
                  g["origin_y"] + m + 0.3 < gy < g["origin_y"] + g["size_y"] - m - 0.3)
        check(inside, "goal (%.2f, %.2f) inside the flight box" % (gx, gy),
              "goal (%.2f, %.2f) is outside the flight box" % (gx, gy))
if fails:
    sys.exit("[yawtest] %d check(s) FAILED. Nothing was sent." % fails)
if args.check:
    print("[yawtest] all checks passed (--check: nothing sent).")
    sys.exit(0)

A = math.radians(args.amplitude)
period = 2 * math.pi * args.amplitude / args.rate if args.amplitude else 0.0
ux, uy = math.cos(yaw0), math.sin(yaw0)

os.makedirs(args.bag_dir, exist_ok=True)
bag = os.path.join(args.bag_dir, "yawtest_d%d_%s.bag" % (args.drone_id, time.strftime("%Y%m%d_%H%M%S")))
rec = subprocess.Popen(
    ["taskset", "-c", "0", "rosbag", "record", "-O", bag, "--lz4", "__name:=yawtest_rec",
     "/Odometry_hf", "/Odometry", "/position_cmd", "/fsm_safmc/yaw_ref", "/move_base_simple/goal",
     "/mavros/setpoint_raw/attitude", "/mavros/imu/data", "/mavros/state", "/mavros/rc/in",
     "/mavros/battery", "/debugPx4ctrl"],
    stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, preexec_fn=os.setsid)


def interrupt(*_):
    raise KeyboardInterrupt


signal.signal(signal.SIGHUP, interrupt)    # a dropped SSH session stops the test too
signal.signal(signal.SIGTERM, interrupt)
rows = []          # t, along, side, height error, position error, yaw error, yaw from start, speed
flying = False


def send_yaw(yaw):
    yaw_pub.publish(Float64(wrap(yaw)))


def stop_planner(why):
    rosnode.kill_nodes([TRAJ, PLANNER])
    print("\n[yawtest] STOPPED: %s. Planner shut down, px4ctrl hovers." % why)
    print("[yawtest] restart it before trying again: MAX_VEL=0.3 utils/planner.sh")


def abort_reason():
    state, rc = get("state", 2.0), get("rc", 1.0)
    if rc is None or rc.channels[7] <= SWITCH_HIGH or rc.channels[6] <= SWITCH_HIGH:
        return "RC switch (pilot)"
    if state is None or not state.armed or state.mode != "OFFBOARD":
        return "FCU left OFFBOARD"
    if get("odom", 0.3) is None:
        return "odometry stopped"
    if get("cmd", 0.5) is None:
        return "no more /position_cmd"
    return None


code = 1
try:
    time.sleep(1.0)        # let rosbag subscribe
    rate = rospy.Rate(20)
    print("[yawtest] holding, then %.1f m ahead with +-%.0f deg of yaw" % (args.distance, args.amplitude))
    t = time.time()
    while time.time() - t < 2.0:
        send_yaw(yaw0)
        rate.sleep()
    flying = True
    reason = abort_reason()
    if reason is None:
        goal = PoseStamped()
        goal.header.frame_id, goal.header.stamp = "map", rospy.Time.now()
        goal.pose.position.x, goal.pose.position.y, goal.pose.position.z = gx, gy, z0
        goal.pose.orientation.w = 1.0
        goal_pub.publish(goal)
    t_goal, t_move, t_done = time.time(), None, None
    while reason is None:
        now = time.time()
        cmd = get("cmd", 0.5)
        if t_move is None and cmd is not None and math.hypot(cmd.velocity.x, cmd.velocity.y) > 0.05:
            t_move = now
            print("[yawtest] moving")
        sweeping = t_move is not None and now - t_move < period
        yaw = yaw0 + (A * math.sin(2 * math.pi * (now - t_move) / period) if sweeping else 0.0)
        send_yaw(yaw)
        reason = abort_reason()
        if reason is None:
            x, y, z, h, v = pose(get("odom", 0.3))
            c = get("cmd", 0.5)
            along = (x - x0) * ux + (y - y0) * uy
            side = -(x - x0) * uy + (y - y0) * ux
            rows.append((now - t_goal, along, side, z - z0,
                         math.dist((x, y, z), (c.position.x, c.position.y, c.position.z)),
                         math.degrees(wrap(h - c.yaw)), math.degrees(wrap(h - yaw0)), v))
            if abs(side) > MAX_SIDEWAYS or along > args.distance + 0.6 or along < -0.6:
                reason = "drifted off the line (along %.2f m, sideways %.2f m)" % (along, side)
            elif t_move is None and now - t_goal > 5.0:
                reason = "the planner did not start moving"
            elif now - t_goal > args.distance / 0.15 + 20:
                reason = "timeout"
            elif t_move is not None and not sweeping and math.hypot(x - gx, y - gy) < 0.25 and v < 0.15:
                t_done = t_done or now
                if now - t_done > 2.0:
                    break
        rate.sleep()
    if reason is None:
        print("[yawtest] DONE: at the goal. px4ctrl now hovers there; land with utils/land.sh.")
        code = 0
    else:
        stop_planner(reason)
except KeyboardInterrupt:
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    if flying:
        stop_planner("interrupted")
finally:
    rosnode.kill_nodes(["/yawtest_rec"])
    try:
        rec.wait(10)
    except subprocess.TimeoutExpired:
        os.killpg(rec.pid, signal.SIGINT)
    if rows:
        col = lambda i: [r[i] for r in rows]
        print("[yawtest] flew %.2f m in %.0f s, top speed %.2f m/s" % (rows[-1][1], rows[-1][0], max(col(7))))
        print("[yawtest] max off the line %.2f m, max height change %.2f m" %
              (max(map(abs, col(2))), max(map(abs, col(3)))))
        print("[yawtest] max position error %.2f m, max yaw error %.1f deg" %
              (max(col(4)), max(map(abs, col(5)))))
        print("[yawtest] yaw swept %+.0f .. %+.0f deg" % (min(col(6)), max(col(6))))
    print("[yawtest] bag: %s" % bag)
sys.exit(code)
