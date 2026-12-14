#!/usr/bin/env python3
"""
Visualizes MINCOTraj messages as trajectory paths in RViz.
Subscribes to /broadcast_traj_to_planner and publishes LINE_STRIP markers.
"""
import rospy
import numpy as np
from traj_utils.msg import MINCOTraj
from visualization_msgs.msg import Marker, MarkerArray
from geometry_msgs.msg import Point
from std_msgs.msg import ColorRGBA


# Drone colors: Drone 0=Red, Drone 1=Green, Drone 2=Blue,
# Drone 3=Yellow, Drone 4=Magenta, Drone 5=Cyan
DRONE_COLORS = {
    0: ColorRGBA(1.0, 0.0, 0.0, 1.0),  # Red
    1: ColorRGBA(0.0, 1.0, 0.0, 1.0),  # Green
    2: ColorRGBA(0.0, 0.0, 1.0, 1.0),  # Blue
    3: ColorRGBA(1.0, 1.0, 0.0, 1.0),  # Yellow
    4: ColorRGBA(1.0, 0.0, 1.0, 1.0),  # Magenta
    5: ColorRGBA(0.0, 1.0, 1.0, 1.0),  # Cyan
}


class TrajVisualizer:
    def __init__(self):
        self.marker_pub = rospy.Publisher("/swarm_trajectories", MarkerArray, queue_size=10)
        rospy.Subscriber("/broadcast_traj_to_planner", MINCOTraj, self.traj_callback)
        self.trajectories = {}  # drone_id -> marker
        rospy.loginfo("Trajectory visualizer started")

    def traj_callback(self, msg):
        """Convert MINCOTraj to visualization marker."""
        drone_id = msg.drone_id

        # Reconstruct trajectory points using simple interpolation
        # (Full MinJerkOpt reconstruction requires C++ - use linear approx for visualization)
        points = []

        # Start point
        points.append(Point(msg.start_p[0], msg.start_p[1], msg.start_p[2]))

        # Inner points
        for i in range(len(msg.inner_x)):
            points.append(Point(msg.inner_x[i], msg.inner_y[i], msg.inner_z[i]))

        # End point
        points.append(Point(msg.end_p[0], msg.end_p[1], msg.end_p[2]))

        # Create LINE_STRIP marker
        marker = Marker()
        marker.header.frame_id = "world"
        marker.header.stamp = rospy.Time.now()
        marker.ns = f"drone_{drone_id}_trajectory"
        marker.id = drone_id
        marker.type = Marker.LINE_STRIP
        marker.action = Marker.ADD
        marker.pose.orientation.w = 1.0
        marker.scale.x = 0.05  # Line width
        marker.color = DRONE_COLORS.get(drone_id, ColorRGBA(1.0, 1.0, 0.0, 1.0))
        marker.points = points
        marker.lifetime = rospy.Duration(5.0)  # Auto-delete after 5s

        self.trajectories[drone_id] = marker

        # Publish all trajectories
        marker_array = MarkerArray()
        marker_array.markers = list(self.trajectories.values())
        self.marker_pub.publish(marker_array)

        rospy.loginfo(f"Visualized trajectory for drone {drone_id}: {len(points)} points")


if __name__ == "__main__":
    rospy.init_node("traj_visualizer")
    viz = TrajVisualizer()
    rospy.spin()
