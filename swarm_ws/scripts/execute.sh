#!/bin/bash
# Record the flight and send the start trigger to EGO-Planner. ROS 2 counterpart of aeromaze
# utils/super_setup/execute.sh. Ctrl+C stops the recording (the bag is closed properly).
# Same topics as aeromaze minus /prior_map (relocalisation is not ported).
# Size: /cloud_registered (dense, 100 Hz) is most of it, roughly 0.5-1 GB per minute.
source "$(dirname "${BASH_SOURCE[0]}")/drone_id.sh" || exit 1
source /opt/ros/jazzy/setup.bash
source $HOME/swarm_ws/install/setup.bash

BAG_DIR=$HOME/swarm_ws/rosbag
mkdir -p "$BAG_DIR"
BAG="$BAG_DIR/flight_d${DRONE_ID}_$(date +%Y%m%d_%H%M%S)"

# Job control on: background jobs keep the default SIGINT handling, so the trap below can stop
# the recorder cleanly with SIGINT (without it, bash starts them with SIGINT ignored).
set -m
echo "Recording (drone $DRONE_ID): $BAG"
ros2 bag record -o "$BAG" /Odometry /Odometry_hf /cloud_registered > "$HOME/ros_log/execute_bag.log" 2>&1 &
REC=$!
trap 'echo; echo "Stopping recording..."; kill -INT $REC 2>/dev/null; wait $REC; echo "Saved $BAG"; exit 0' INT
sleep 2

echo "Publishing start trigger..."
ros2 topic pub --once /traj_start_trigger geometry_msgs/msg/PoseStamped "{header: {frame_id: world}}" > /dev/null
echo "Trigger sent: the planner starts the waypoint flight (px4ctrl must be in command mode to fly it)."
echo "Recording. Press Ctrl+C to stop recording."
wait $REC
