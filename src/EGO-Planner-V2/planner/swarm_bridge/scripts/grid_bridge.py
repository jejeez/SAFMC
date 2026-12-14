#!/usr/bin/env python3
"""
Bridges occupancy grid from drone to GCS via compressed UDP.
Drone side: subscribes to PointCloud2, voxel downsamples, compresses, broadcasts
GCS side: receives, decompresses, accumulates, publishes to ROS

Usage:
  Drone: rosrun swarm_bridge grid_bridge.py _mode:=drone _drone_id:=1
  GCS:   rosrun swarm_bridge grid_bridge.py _mode:=gcs
"""
import rospy
import socket
import zlib
import struct
import numpy as np
from sensor_msgs.msg import PointCloud2
import sensor_msgs.point_cloud2 as pc2
from std_msgs.msg import Header

GRID_PORT = 5556  # Different from AeroView (5555) and swarm_bridge (8081)


class GridBridgeDrone:
    """Runs on drone - compresses and broadcasts grid."""

    def __init__(self):
        self.drone_id = rospy.get_param("~drone_id", 0)
        self.broadcast_ip = rospy.get_param("~broadcast_ip", "192.168.200.255")
        self.voxel_size = rospy.get_param("~voxel_size", 0.5)  # Downsample resolution
        self.rate_limit = rospy.get_param("~rate", 1.0)  # Hz

        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)

        self.last_send = rospy.Time.now()
        rospy.Subscriber("grid_map/occupancy_inflate", PointCloud2, self.grid_callback)
        rospy.loginfo(f"Grid bridge (drone) started: drone_id={self.drone_id}, voxel={self.voxel_size}m, rate={self.rate_limit}Hz")

    def grid_callback(self, msg):
        # Rate limit
        now = rospy.Time.now()
        if (now - self.last_send).to_sec() < (1.0 / self.rate_limit):
            return
        self.last_send = now

        # Extract points
        points = np.array(list(pc2.read_points(msg, field_names=("x", "y", "z"), skip_nans=True)))
        if len(points) == 0:
            return

        # Voxel downsample (simple grid-based)
        voxel_indices = np.floor(points / self.voxel_size).astype(np.int16)
        unique_voxels = np.unique(voxel_indices, axis=0)

        # Pack: [drone_id (1 byte), num_points (4 bytes), points (N * 6 bytes as int16)]
        header = struct.pack('!BI', self.drone_id, len(unique_voxels))
        data = unique_voxels.astype(np.int16).tobytes()
        compressed = zlib.compress(header + data, level=6)

        try:
            self.sock.sendto(compressed, (self.broadcast_ip, GRID_PORT))
            rospy.loginfo_throttle(5.0, f"Grid sent: {len(points)} pts -> {len(unique_voxels)} voxels -> {len(compressed)} bytes")
        except Exception as e:
            rospy.logwarn_throttle(5.0, f"Grid broadcast failed: {e}")


class GridBridgeGCS:
    """Runs on GCS - receives and ACCUMULATES grid over time."""

    def __init__(self):
        self.voxel_size = rospy.get_param("~voxel_size", 0.5)
        self.pubs = {}  # drone_id -> publisher
        self.accumulated = {}  # drone_id -> set of (x,y,z) voxel tuples

        # UDP receiver
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.bind(('0.0.0.0', GRID_PORT))
        self.sock.setblocking(False)

        rospy.Timer(rospy.Duration(0.1), self.receive_loop)
        rospy.Timer(rospy.Duration(1.0), self.publish_accumulated)  # Publish at 1Hz
        rospy.loginfo(f"Grid bridge (GCS) started - accumulating mode, listening on port {GRID_PORT}")

    def receive_loop(self, event):
        try:
            data, addr = self.sock.recvfrom(65535)
            decompressed = zlib.decompress(data)

            drone_id, num_points = struct.unpack('!BI', decompressed[:5])
            voxels = np.frombuffer(decompressed[5:], dtype=np.int16).reshape(-1, 3)

            # Initialize accumulator for this drone
            if drone_id not in self.accumulated:
                self.accumulated[drone_id] = set()
                self.pubs[drone_id] = rospy.Publisher(f"/drone_{drone_id}/grid_accumulated", PointCloud2, queue_size=1)

            # Add new voxels to accumulated set
            new_count = 0
            for v in voxels:
                key = (int(v[0]), int(v[1]), int(v[2]))
                if key not in self.accumulated[drone_id]:
                    self.accumulated[drone_id].add(key)
                    new_count += 1

            if new_count > 0:
                rospy.loginfo_throttle(5.0, f"Drone {drone_id}: +{new_count} voxels, total={len(self.accumulated[drone_id])}")

        except BlockingIOError:
            pass  # No data available
        except Exception as e:
            rospy.logwarn_throttle(5.0, f"Grid receive error: {e}")

    def publish_accumulated(self, event):
        """Publish accumulated map for each drone."""
        for drone_id, voxels in self.accumulated.items():
            if len(voxels) == 0:
                continue
            points = np.array(list(voxels), dtype=np.float32) * self.voxel_size
            header = Header(frame_id="world", stamp=rospy.Time.now())
            cloud = pc2.create_cloud_xyz32(header, points.tolist())
            self.pubs[drone_id].publish(cloud)


if __name__ == "__main__":
    rospy.init_node("grid_bridge")
    mode = rospy.get_param("~mode", "drone")  # "drone" or "gcs"

    if mode == "drone":
        bridge = GridBridgeDrone()
    else:
        bridge = GridBridgeGCS()

    rospy.spin()
