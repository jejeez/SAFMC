#!/bin/bash
# Bench test of the explorer (plan.md step 6). PROPS OFF, px4ctrl NOT running: nothing here can move
# the drone, but EGO-Planner and traj_server do publish /position_cmd, which px4ctrl would follow.
#   safmc.sh up [rec]   start LiDAR + FAST-LIO, detector, map_node, EGO-Planner (goal mode), explorer
#   safmc.sh go         start exploring (it also waits for a still drone at flight height)
#   safmc.sh halt       stop exploring: no more goals or headings
#   safmc.sh watch      one line a second: state, drone, goal, /position_cmd
#   safmc.sh down       stop everything
# Run "up" with the drone lying still ON THE FLOOR: that spot becomes the map origin and height zero.
# All ROS traffic stays on this computer.
S="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS=$HOME/swarm_ws
LOGDIR=$HOME/ros_log
OUT=$HOME/calib/safmc
mkdir -p "$LOGDIR" "$OUT"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST

ROS2="^/usr/bin/python3 /opt/ros/jazzy/bin/ros2"       # anchored, as in mapping.sh
BAG_PATTERN="$ROS2 bag record -s mcap -o $OUT/"
LAUNCH_PATTERN="$ROS2 launch fsm_safmc_swarm explorer.launch.py"
EXP_PATTERN="^$WS/install/fsm_safmc_swarm/lib/fsm_safmc_swarm/explorer_node"

setup() { source /opt/ros/jazzy/setup.bash; source $WS/install/setup.bash; }
send() {
    setup
    timeout 15 ros2 topic pub --times 3 -w 1 /fsm_safmc/command std_msgs/msg/String "{data: $1}" > /dev/null \
        && echo "sent: $1"
}
refuse_if_flight_stack() {
    if pgrep -f "[p]x4ctrl_node" > /dev/null; then
        echo "REFUSED: px4ctrl is running (flight stack). This script is for the bench only." >&2; exit 1
    fi
}
stop_all() {
    if pgrep -f "$BAG_PATTERN" > /dev/null; then
        pkill -INT -f "$BAG_PATTERN"
        for i in $(seq 20); do pgrep -f "$BAG_PATTERN" > /dev/null || break; sleep 0.5; done
        pkill -TERM -f "$BAG_PATTERN"
    fi
    pkill -INT -f "$LAUNCH_PATTERN"; sleep 1
    pkill -9 -f "$EXP_PATTERN"
    "$S/planner.sh" stop > /dev/null
    "$S/mapping.sh" stop > /dev/null
}

case "$1" in
  go)    refuse_if_flight_stack; send start; exit ;;
  halt)  send stop; exit ;;
  watch) setup; exec python3 "$S/safmc_watch.py" ;;
  down)  stop_all; echo "stopped"; exit 0 ;;
  up)    ;;
  *) echo "usage: safmc.sh up [rec] | go | halt | watch | down"; exit 1 ;;
esac

refuse_if_flight_stack
setup
fail() { echo "[safmc] FAILED: $*" >&2; stop_all; exit 1; }
stop_all 2>/dev/null
"$S/mapping.sh" || fail "mapping (see above)"
"$S/planner.sh" goals > $LOGDIR/safmc_planner_start.log 2>&1 || fail "planner, see $LOGDIR/planner.log"
setsid nohup env --default-signal=INT taskset -c 3 nice -n 5 ros2 launch fsm_safmc_swarm explorer.launch.py \
    > $LOGDIR/explorer.log 2>&1 &
sleep 4
pgrep -f "$EXP_PATTERN" > /dev/null || fail "explorer_node, see $LOGDIR/explorer.log"
if [ "$2" = "rec" ]; then
    BAG=$OUT/bag_$(date +%Y%m%d_%H%M%S)
    setsid nohup env --default-signal=INT taskset -c 0 nice -n 5 ros2 bag record -s mcap -o $BAG \
        /Odometry /Odometry_hf /aruco/detections /fsm/local_map /fsm/seen_map /fsm/explorer_state \
        /move_base_simple/goal /fsm_safmc/yaw_ref /position_cmd > $LOGDIR/safmc_rec.log 2>&1 &
    sleep 3
    pgrep -f "$BAG_PATTERN" > /dev/null || fail "recorder, see $LOGDIR/safmc_rec.log"
    echo "[safmc] recording to $BAG"
fi
echo "[safmc] running. Next: safmc.sh watch (another terminal), then safmc.sh go. Stop: safmc.sh down"
