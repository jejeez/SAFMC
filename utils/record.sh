#!/bin/bash
# Record a whole flight. Start it in its own terminal before takeoff.sh; Ctrl+C after landing closes
# the bag. Sends nothing to the drone. CPU 0.
#   record.sh          state, commands, control, RC, battery, registered cloud
#   record.sh --raw    also the MID360's own scans and IMU (much bigger; FAST-LIO can be replayed)
#   record.sh --no-cam leave out the camera pictures
# The camera frames are the camera's own JPEGs from the ArUco detector (cam.sh), 10 per second,
# 1280x720, about 1 MB/s (a 2.5 minute flight is about 150 MB). They are only sent while this runs.
# Bags: swarm_ws/rosbag/flight_d<id>_<time>.bag
source "$(dirname "${BASH_SOURCE[0]}")/common.sh" || exit 1
need_master record || exit 1
TOPICS="/Odometry /Odometry_hf /cloud_registered /position_cmd /fsm_safmc/yaw_ref /move_base_simple/goal
    /px4ctrl/takeoff_land /debugPx4ctrl /mavros/setpoint_raw/attitude /mavros/imu/data /mavros/state
    /mavros/rc/in /mavros/battery /aruco/detections /rosout_agg
    /fsm/explorer_state /fsm/local_map /fsm/seen_map /fsm_safmc/command"
CAM=1
for a in "$@"; do
    case $a in
        --raw) TOPICS="$TOPICS /livox/lidar /livox/imu" ;;
        --no-cam) CAM=0 ;;
        *) echo "[record] unknown option $a" >&2; exit 1 ;;
    esac
done
if [ $CAM = 1 ]; then
    TOPICS="$TOPICS /aruco/image/compressed"
    # A detector started before this feature has no such topic; the bag would just lack the pictures.
    rostopic info /aruco/image/compressed 2>/dev/null | grep -q "Publishers:" && rostopic info /aruco/image/compressed 2>/dev/null | grep -A1 "Publishers:" | grep -q aruco_detect \
        || echo "[record] WARNING: the detector does not publish camera pictures (not running, or started before this change): run cam.sh again, or the bag will have none" >&2
fi
mkdir -p "$WS/rosbag"
BAG="$WS/rosbag/flight_d${DRONE_ID}_$(date +%Y%m%d_%H%M%S).bag"
echo "[record] $BAG ($(df -h --output=avail "$WS" | tail -1 | tr -d ' ') free). Ctrl+C to stop."
# Named, so byebye.sh can stop it through the master (rosbag closes the bag on shutdown).
taskset -c 0 rosbag record -O "$BAG" --lz4 __name:=flight_rec $TOPICS
echo "[record] saved $BAG ($(du -h "$BAG" 2>/dev/null | cut -f1))"
