"""Fake mavros + lio for an isolated px4ctrl test of vel_from_fcu (run with ROS_DOMAIN_ID=77).
Timeline (s): 3 CH6 high -> AUTO_HOVER on EKF | 6-9 EKF odom stops -> fallback | 9 CH6 low (clears)
| 10 EKF back | 12 CH6 high | 14 EKF vel +1.5 m/s -> fallback | 17 CH6 low, EKF vel ok, PX4 flags bad
| 19 CH6 high -> expect reject | 21 CH6 low, flags bad but accel_error | 23 CH6 high -> accept | 26 end"""
import rclpy, time
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, BatteryState
from mavros_msgs.msg import State, RCIn, EstimatorStatus, ExtendedState
rclpy.init(); n = Node("fake_ekfvel")
q = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
P = {k: n.create_publisher(t, k, q) for k, t in [("/Odometry_hf", Odometry), ("/mavros/local_position/odom", Odometry),
     ("/mavros/imu/data", Imu), ("/mavros/state", State), ("/mavros/rc/in", RCIn), ("/mavros/estimator_status", EstimatorStatus),
     ("/mavros/battery", BatteryState), ("/mavros/extended_state", ExtendedState)]}
t0 = time.time(); k = 0; last_phase = None
def odom(z, vx, x=0.0):
    m = Odometry(); m.header.stamp = n.get_clock().now().to_msg(); m.header.frame_id = "map"
    m.pose.pose.position.x = x; m.pose.pose.position.z = z; m.pose.pose.orientation.w = 1.0; m.twist.twist.linear.x = vx; return m
while time.time() - t0 < 26:
    t = time.time() - t0
    ch6_high = (3 <= t < 9) or (12 <= t < 17) or (19 <= t < 21) or (t >= 23)
    ekf_on = not (6 <= t < 10)
    ekf_vx = 1.5 if 14 <= t < 17 else 0.0
    flags_ok = not (17 <= t)
    accel_err = t >= 21
    phase = (ch6_high, ekf_on, ekf_vx, flags_ok, accel_err)
    if phase != last_phase: print(f"[fake {t:5.1f}s] CH6 {'HIGH' if ch6_high else 'low'} ekf_odom {'on' if ekf_on else 'OFF'} ekf_vx {ekf_vx} flags_ok {flags_ok} accel_error {accel_err}", flush=True); last_phase = phase
    P["/Odometry_hf"].publish(odom(1.0, 0.0))                                  # 200 Hz
    if k % 2 == 0:
        im = Imu(); im.header.stamp = n.get_clock().now().to_msg(); im.orientation.w = 1.0; im.linear_acceleration.z = 9.81; P["/mavros/imu/data"].publish(im)
    if ekf_on and k % 7 == 0: P["/mavros/local_position/odom"].publish(odom(1.02, ekf_vx, 0.03))   # ~29 Hz
    if k % 40 == 0:
        e = EstimatorStatus(); e.header.stamp = n.get_clock().now().to_msg()
        e.attitude_status_flag = e.velocity_horiz_status_flag = e.velocity_vert_status_flag = e.pos_horiz_rel_status_flag = flags_ok
        e.accel_error_status_flag = accel_err; P["/mavros/estimator_status"].publish(e)
        s = State(); s.connected = True; s.mode = "POSCTL"; P["/mavros/state"].publish(s)
        r = RCIn(); r.channels = [1500, 1500, 1500, 1500, 1084, 1917 if ch6_high else 1084, 1084, 1084]; P["/mavros/rc/in"].publish(r)
        b = BatteryState(); b.voltage = 24.0; b.percentage = 0.9; P["/mavros/battery"].publish(b)
        P["/mavros/extended_state"].publish(ExtendedState())
    k += 1; time.sleep(0.005)
print("[fake] done", flush=True)
