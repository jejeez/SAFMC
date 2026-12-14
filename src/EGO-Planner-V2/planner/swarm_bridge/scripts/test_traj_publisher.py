#!/usr/bin/env python3
"""
Test Trajectory Publisher
=========================
Publishes a fake but valid MINCOTraj message to /broadcast_traj_from_planner
to verify the full swarm bridge pipeline without running the real EGO-Planner.

Pipeline exercised:
  this script
    → /broadcast_traj_from_planner
    → bridge_node_udp (serialize → UDP :8081 broadcast)
    → [batman-adv mesh]
    → other drone's bridge_node_udp (receive UDP → deserialize)
    → /broadcast_traj_to_planner
    → ego_replan_fsm (stores in swarm_traj[drone_id])
    → traj2odom_node (evaluates at 100 Hz → /others_odom)

Usage:
  # Single publish (one-shot)
  rosrun swarm_bridge test_traj_publisher.py _drone_id:=0

  # Repeat every 2 seconds (simulates continuous replanning)
  rosrun swarm_bridge test_traj_publisher.py _drone_id:=0 _repeat:=true

  # Custom positions
  rosrun swarm_bridge test_traj_publisher.py \
    _drone_id:=0 _repeat:=true \
    _start_x:=0.0 _start_y:=0.0 _start_z:=1.0 \
    _end_x:=5.0   _end_y:=3.0   _end_z:=2.0

Verify on the receiving drone:
  rostopic hz /broadcast_traj_to_planner   # ~0.5 Hz when repeat=true
  rostopic hz /others_odom                 # ~100 Hz once a traj is stored
  rostopic echo /broadcast_traj_to_planner | grep drone_id
"""

import rospy
from traj_utils.msg import MINCOTraj


def make_traj(drone_id, traj_id, start, end, duration_sec=3.0, clearance=0.3):
    """
    Build a minimal single-segment MINCOTraj.

    Segment count (piece_num) = 1
    inner_x/y/z size = piece_num - 1 = 0   (no inner waypoints)
    duration size    = piece_num     = 1
    This satisfies the FSM check: duration.size() == inner_x.size() + 1
    """
    msg = MINCOTraj()
    msg.drone_id      = int(drone_id)
    msg.traj_id       = int(traj_id)
    msg.start_time    = rospy.Time.now()
    msg.order         = 5           # MUST be 5 — hardcoded in ego_replan_fsm.cpp
    msg.des_clearance = float(clearance)

    # Boundary conditions — position, velocity, acceleration at start and end
    msg.start_p = [float(start[0]), float(start[1]), float(start[2])]
    msg.start_v = [0.0, 0.0, 0.0]
    msg.start_a = [0.0, 0.0, 0.0]

    msg.end_p   = [float(end[0]),   float(end[1]),   float(end[2])]
    msg.end_v   = [0.0, 0.0, 0.0]
    msg.end_a   = [0.0, 0.0, 0.0]

    # Single segment: no inner waypoints, one duration value
    msg.inner_x  = []
    msg.inner_y  = []
    msg.inner_z  = []
    msg.duration = [float(duration_sec)]

    return msg


def main():
    rospy.init_node('test_traj_publisher', anonymous=True)

    # Parameters
    drone_id  = rospy.get_param('~drone_id',  0)
    repeat    = rospy.get_param('~repeat',    False)
    rate_hz   = rospy.get_param('~rate_hz',   0.5)   # publishes per second when repeat=true
    start_x   = rospy.get_param('~start_x',  0.0)
    start_y   = rospy.get_param('~start_y',  0.0)
    start_z   = rospy.get_param('~start_z',  1.0)
    end_x     = rospy.get_param('~end_x',    3.0)
    end_y     = rospy.get_param('~end_y',    3.0)
    end_z     = rospy.get_param('~end_z',    1.5)
    clearance = rospy.get_param('~clearance', 0.3)

    # Same topic the real planner publishes to
    pub = rospy.Publisher('/broadcast_traj_from_planner', MINCOTraj, queue_size=10)

    # Give publisher time to connect
    rospy.sleep(0.5)

    start = [start_x, start_y, start_z]
    end   = [end_x,   end_y,   end_z  ]

    rospy.loginfo("=" * 60)
    rospy.loginfo("Test Trajectory Publisher")
    rospy.loginfo("  Simulating drone_id : %d", drone_id)
    rospy.loginfo("  Start position      : %s", start)
    rospy.loginfo("  End position        : %s", end)
    rospy.loginfo("  Repeat              : %s  (%.1f Hz)", repeat, rate_hz)
    rospy.loginfo("  Topic               : /broadcast_traj_from_planner")
    rospy.loginfo("=" * 60)
    rospy.loginfo("")
    rospy.loginfo("Verify receipt on another drone:")
    rospy.loginfo("  rostopic hz /broadcast_traj_to_planner")
    rospy.loginfo("  rostopic hz /others_odom              (should be ~100 Hz)")
    rospy.loginfo("  rostopic echo /broadcast_traj_to_planner | grep drone_id")
    rospy.loginfo("")

    traj_id = 1

    if repeat:
        rate = rospy.Rate(rate_hz)
        while not rospy.is_shutdown():
            msg = make_traj(drone_id, traj_id, start, end, clearance=clearance)
            pub.publish(msg)
            rospy.loginfo("[traj_id=%d] Published MINCOTraj for drone %d  start=%s → end=%s",
                          traj_id, drone_id, start, end)
            traj_id += 1
            rate.sleep()
    else:
        msg = make_traj(drone_id, traj_id, start, end, clearance=clearance)
        pub.publish(msg)
        rospy.loginfo("[traj_id=%d] Published single MINCOTraj for drone %d  start=%s → end=%s",
                      traj_id, drone_id, start, end)
        rospy.loginfo("Use _repeat:=true to keep publishing every %.1fs", 1.0 / rate_hz)
        rospy.sleep(0.5)  # allow message to be sent before node exits


if __name__ == '__main__':
    try:
        main()
    except rospy.ROSInterruptException:
        pass
