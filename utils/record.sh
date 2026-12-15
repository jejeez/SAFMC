#!/bin/bash
# Record a whole flight. Start it in its own terminal before takeoff.sh; Ctrl+C after landing closes
# the bag. Sends nothing to the drone. CPU 0.
#   record.sh          state, commands, control, RC, battery, registered cloud
#   record.sh --raw    also the MID360's own scans and IMU (much bigger; FAST-LIO can be replayed)
# Bags: swarm_ws/rosbag/flight_d<id>_<time>.bag
source "$(dirname "${BASH_SOURCE[0]}")/common.sh" || exit 1
need_master record || exit 1
TOPICS="/Odometry /Odometry_hf /cloud_registered /position_cmd /fsm_safmc/yaw_ref /move_base_simple/goal
    /px4ctrl/takeoff_land /debugPx4ctrl /mavros/setpoint_raw/attitude /mavros/imu/data /mavros/state
    /mavros/rc/in /mavros/battery /aruco/detections /rosout_agg
    /fsm/explorer_state /fsm/local_map /fsm/seen_map /fsm_safmc/command"
case $1 in
    "") ;;
    --raw) TOPICS="$TOPICS /livox/lidar /livox/imu" ;;
    *) echo "[record] unknown option $1" >&2; exit 1 ;;
esac
mkdir -p "$WS/rosbag"
BAG="$WS/rosbag/flight_d${DRONE_ID}_$(date +%Y%m%d_%H%M%S).bag"
echo "[record] $BAG ($(df -h --output=avail "$WS" | tail -1 | tr -d ' ') free). Ctrl+C to stop."
# Named, so byebye.sh can stop it through the master (rosbag closes the bag on shutdown).
taskset -c 0 rosbag record -O "$BAG" --lz4 __name:=flight_rec $TOPICS
echo "[record] saved $BAG ($(du -h "$BAG" 2>/dev/null | cut -f1))"
