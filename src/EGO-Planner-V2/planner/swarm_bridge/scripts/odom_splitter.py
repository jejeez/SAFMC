#!/usr/bin/env python3
"""
Splits /others_odom topic into per-drone topics based on child_frame_id.
Input:  /others_odom (nav_msgs/Odometry with child_frame_id = "drone_X")
Output: /drone_0/odom_gcs, /drone_1/odom_gcs, /drone_2/odom_gcs, etc.
"""

import rospy
from nav_msgs.msg import Odometry

class OdomSplitter:
    def __init__(self):
        self.publishers = {}
        self.max_drones = rospy.get_param("~max_drones", 6)

        # Pre-create publishers for expected drones
        for i in range(self.max_drones):
            topic = f"/drone_{i}/odom_gcs"
            self.publishers[f"drone_{i}"] = rospy.Publisher(topic, Odometry, queue_size=10)
            rospy.loginfo(f"Created publisher for {topic}")

        self.sub = rospy.Subscriber("/others_odom", Odometry, self.callback)
        rospy.loginfo("OdomSplitter ready, listening on /others_odom")

    def callback(self, msg):
        drone_id = msg.child_frame_id  # e.g., "drone_0"

        if drone_id.startswith("drone_") and drone_id not in self.publishers:
            topic = f"/{drone_id}/odom_gcs"
            self.publishers[drone_id] = rospy.Publisher(topic, Odometry, queue_size=10)
            rospy.loginfo(f"Created publisher for {topic}")

        if drone_id in self.publishers:
            self.publishers[drone_id].publish(msg)
        else:
            rospy.logwarn_throttle(5.0, f"Unknown drone_id: {drone_id}")

if __name__ == "__main__":
    rospy.init_node("odom_splitter")
    splitter = OdomSplitter()
    rospy.spin()
