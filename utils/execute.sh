#!/bin/bash
# Start exploring, and record the flight. The explorer starts only once the drone hovers still at
# flight height (WAIT_HOVER), so run this after takeoff.sh, with px4ctrl in command mode.
#   execute.sh      record + send "start". Ctrl+C stops the RECORDING only (the bag is closed
#                   properly); the drone keeps exploring until hold.sh, land.sh or the RC.
#   execute.sh norec   send "start" without recording
# Bags: swarm_ws/rosbag/explore_d<id>_<time>.bag
source "$(dirname "${BASH_SOURCE[0]}")/common.sh" || exit 1
need_master execute || exit 1
pgrep -f "^\S*/fsm_safmc_swarm/explorer_node" > /dev/null || { echo "[execute] explorer_node is not running (explore.sh)" >&2; exit 1; }

send_start() {
    rostopic pub -1 /fsm_safmc/command std_msgs/String "data: 'start'" > /dev/null \
        && echo "[execute] \"start\" sent: exploring once hovering still. Stop: hold.sh"
}
[ "$1" = "norec" ] && { send_start; exit; }

BAG_DIR=$WS/rosbag
mkdir -p "$BAG_DIR"
BAG="$BAG_DIR/explore_d${DRONE_ID}_$(date +%Y%m%d_%H%M%S).bag"
echo "[execute] recording $BAG"
# Named, so byebye.sh can stop it through the master (rosbag closes the bag on shutdown).
taskset -c 0 rosbag record -O "$BAG" --lz4 __name:=exec_rec_explore \
    /Odometry /Odometry_hf /cloud_registered /position_cmd /marker_detection/detections \
    /fsm/explorer_state /fsm/local_map /fsm/seen_map /move_base_simple/goal /fsm_safmc/yaw_ref \
    /mavros/state > "$LOGDIR/execute_bag.log" 2>&1 &
sleep 1.5
send_start || { rosnode kill /exec_rec_explore > /dev/null 2>&1; wait; exit 1; }
trap 'echo; echo "[execute] stopping the recording..."; rosnode kill /exec_rec_explore > /dev/null 2>&1; wait; echo "[execute] saved $BAG"; exit 0' INT
echo "[execute] recording. Ctrl+C stops the recording (not the drone)."
wait
