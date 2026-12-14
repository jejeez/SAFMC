#!/bin/bash
# Record the flight and send the start trigger to EPIC (epic.sh). EPIC counterpart of execute.sh.
# EPIC's trigger is a nav_msgs/Path on /waypoint_generator/waypoints (only the first pose's z is
# checked: >= -0.1). Exploration then runs until no frontier is left inside the box, then hovers.
# Ctrl+C stops the recording (the bag is closed properly).
source /opt/ros/jazzy/setup.bash
source $HOME/swarm_ws/install/setup.bash
pgrep -f "[e]pic_planner/exploration_node" > /dev/null || { echo "EPIC is not running (epic.sh)" >&2; exit 1; }

BAG_DIR=$HOME/swarm_ws/rosbag
mkdir -p "$BAG_DIR"
BAG="$BAG_DIR/explore_$(date +%Y%m%d_%H%M%S)"
set -m
echo "Recording: $BAG"
ros2 bag record -o "$BAG" /Odometry /Odometry_hf /cloud_registered /position_cmd /planning/trajectory > "$HOME/ros_log/explore_bag.log" 2>&1 &
REC=$!
trap 'echo; echo "Stopping recording..."; kill -INT $REC 2>/dev/null; wait $REC; echo "Saved $BAG"; exit 0' INT
sleep 2

echo "Publishing EPIC start trigger..."
ros2 topic pub --once /waypoint_generator/waypoints nav_msgs/msg/Path "{header: {frame_id: map}, poses: [{pose: {position: {z: 1.0}}}]}" > /dev/null
echo "Trigger sent: EPIC starts exploring (px4ctrl must be in command mode to fly it)."
echo "Recording. Press Ctrl+C to stop recording."
wait $REC
