"""Fake /Odometry_hf (hover at z 1.0, yaw 90 deg, still) + /aruco/detections (id 8, floor marker 2 m ahead)."""
import json, math, time
import rclpy
from nav_msgs.msg import Odometry
from std_msgs.msg import String

rclpy.init()
n = rclpy.create_node("fake_inputs")
po = n.create_publisher(Odometry, "/Odometry_hf", 10)
pd = n.create_publisher(String, "/aruco/detections", 10)
yaw = math.radians(90)
k = 0
end = time.time() + 28
while time.time() < end:
    o = Odometry()
    o.header.stamp = n.get_clock().now().to_msg(); o.header.frame_id = "map"
    o.pose.pose.position.z = 1.0
    o.pose.pose.orientation.z = math.sin(yaw / 2); o.pose.pose.orientation.w = math.cos(yaw / 2)
    po.publish(o)
    if k % 4 == 0:   # camera frame: 0.95 m below, 1.92 m ahead (camera at body +0.08 fwd, -0.05 up)
        m = {"id": 8, "c": [640, 600], "pose": [0.01 * ((k // 4) % 3 - 1), 0.95, 1.92, 0, 0, 0]}
        pd.publish(String(data=json.dumps({"t": time.time(), "ids": [8], "markers": [m]})))
    k += 1
    time.sleep(0.02)
