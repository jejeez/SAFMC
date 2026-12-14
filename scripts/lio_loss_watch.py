#!/usr/bin/env python3
"""Bench check of the lio-loss failsafe (props off, DISARMED).

Run with lio + px4.sh up, then stop lio (lio.sh stop) in another terminal. Prints:
  - when /Odometry (lio) stops
  - when PX4's position loses validity (/mavros/estimator_status flags; note PX4 keeps
    publishing /mavros/local_position/pose even when it is invalid)
  - every PX4 status text (QGC messages), e.g. position lost / mode not available
  - mavros mode
and the delay from the last lio message to each event. Expect PX4 to drop position about
1 s after lio stops (EKF2_NOAID_TOUT 1 s). Ctrl-C to quit.

  source /opt/ros/jazzy/setup.bash; source ~/mavros_ws/install/setup.bash
  export FASTDDS_BUILTIN_TRANSPORTS=UDPv4; python3 ~/swarm_ws/scripts/lio_loss_watch.py
"""
import time
import rclpy
import rclpy.executors
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, ReliabilityPolicy, DurabilityPolicy
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import State, StatusText, EstimatorStatus

GAP = 0.3   # s without messages = "stopped"


class Watch(Node):
    def __init__(self):
        super().__init__("lio_loss_watch")
        self.t = {"lio": None, "pose": None}
        self.stopped = {"lio": False, "pose": False}
        self.t_lio_stop = None
        self.mode = None
        self.est = None
        self.create_subscription(Odometry, "/Odometry", lambda m: self.seen("lio"), qos_profile_sensor_data)
        self.create_subscription(PoseStamped, "/mavros/local_position/pose", lambda m: self.seen("pose"),
                                 qos_profile_sensor_data)
        self.create_subscription(State, "/mavros/state", self.on_state, 10)
        self.create_subscription(StatusText, "/mavros/statustext/recv", self.on_text, qos_profile_sensor_data)
        self.create_subscription(EstimatorStatus, "/mavros/estimator_status", self.on_est, qos_profile_sensor_data)
        self.create_timer(0.05, self.tick)
        self.create_timer(5.0, self.summary)
        self.p("watching... stop lio now with: lio.sh stop")

    def rel(self):
        return "" if self.t_lio_stop is None else f"  (+{time.monotonic() - self.t_lio_stop:.2f} s after last lio msg)"

    def p(self, s):
        print(f"{time.strftime('%H:%M:%S')}  {s}", flush=True)

    def seen(self, k):
        if self.stopped[k]:
            self.p(f"{k} is back{self.rel()}")
            self.stopped[k] = False
        self.t[k] = time.monotonic()

    def tick(self):
        now = time.monotonic()
        for k in ("lio", "pose"):
            if self.t[k] is not None and not self.stopped[k] and now - self.t[k] > GAP:
                self.stopped[k] = True
                if k == "lio":
                    self.t_lio_stop = self.t[k]
                    self.p("lio /Odometry STOPPED")
                else:
                    self.p(f"PX4 local position STOPPED{self.rel()}")

    def on_state(self, m):
        if m.mode != self.mode:
            self.p(f"mode {self.mode} -> {m.mode}  armed={m.armed}{self.rel()}")
            self.mode = m.mode

    def on_text(self, m):
        self.p(f"PX4: {m.text}{self.rel()}")

    def on_est(self, m):
        v = (m.pos_horiz_abs_status_flag, m.pos_horiz_rel_status_flag, m.velocity_horiz_status_flag)
        if v != self.est:
            self.p(f"estimator pos_abs={v[0]} pos_rel={v[1]} vel_xy={v[2]}{self.rel()}")
            self.est = v

    def summary(self):
        now = time.monotonic()
        age = {k: ("never" if t is None else f"{now - t:.1f} s ago") for k, t in self.t.items()}
        self.p(f"last lio {age['lio']}, last PX4 position {age['pose']}, mode {self.mode}")


def main():
    rclpy.init()
    n = Watch()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == "__main__":
    main()
