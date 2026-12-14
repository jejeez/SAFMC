"""Record /position_cmd + /px4ctrl/takeoff_land for 26 s and summarise."""
import time
import rclpy
from quadrotor_msgs.msg import PositionCommand, TakeoffLand

rclpy.init()
n = rclpy.create_node("rec")
C, L = [], []
n.create_subscription(PositionCommand, "/position_cmd",
                      lambda m: C.append((time.time(), m.position.x, m.position.y, m.position.z,
                                          m.velocity.y, m.acceleration.y, m.yaw)), 10)
n.create_subscription(TakeoffLand, "/px4ctrl/takeoff_land", lambda m: L.append(m.takeoff_land_cmd), 10)
end = time.time() + 26
while time.time() < end:
    rclpy.spin_once(n, timeout_sec=0.05)
if C:
    dt = C[-1][0] - C[0][0]
    print("[rec] cmds %d over %.1f s = %.0f Hz" % (len(C), dt, len(C) / dt))
    print("[rec] first pos (%.2f, %.2f, %.2f) yaw %.2f" % (C[0][1], C[0][2], C[0][3], C[0][6]))
    print("[rec] last  pos (%.2f, %.2f, %.2f) yaw %.2f" % (C[-1][1], C[-1][2], C[-1][3], C[-1][6]))
    print("[rec] max vel %.2f m/s, max |acc| %.2f m/s2" % (max(c[4] for c in C), max(abs(c[5]) for c in C)))
else:
    print("[rec] no /position_cmd received")
print("[rec] land msgs", L)
