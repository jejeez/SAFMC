#!/bin/bash
# Bench mapping for plan.md step 5: LiDAR + FAST-LIO, the 4x4 detector and map_node. No mavros, no
# px4ctrl, no planner: nothing here can move the drone. PROPS OFF.
#   mapping.sh          start
#   mapping.sh rec      start and record to ~/calib/mapping/bag_<stamp> (+ CPU use in cpu_<stamp>.txt)
#   mapping.sh stop
# Start it with the drone lying still ON THE FLOOR: that spot becomes the map origin and height zero.
# All ROS traffic stays on this computer (another machine on the network runs ROS on the same domain,
# and FAST-LIO publishes /mavros/vision_pose/pose). To look at its topics from a shell, first:
#   export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
S="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS=$HOME/swarm_ws
LOGDIR=$HOME/ros_log
OUT=$HOME/calib/mapping
mkdir -p "$LOGDIR" "$OUT"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST

# Anchored to the start of the command line, so a shell or editor that only mentions these is left alone.
ROS2="^/usr/bin/python3 /opt/ros/jazzy/bin/ros2"
BAG_PATTERN="$ROS2 bag record -s mcap -o $OUT/"
LAUNCH_PATTERN="$ROS2 launch fsm_safmc_swarm map.launch.py"
MAP_PATTERN="^$WS/install/fsm_safmc_swarm/lib/fsm_safmc_swarm/map_node"

# One at a time: two starts running together leave two of everything.
exec 9> /tmp/mapping.lock
flock -n 9 || { echo "another mapping.sh is still starting or stopping; wait for it" >&2; exit 1; }

stop_all() {
    if pgrep -f "$BAG_PATTERN" > /dev/null; then
        pkill -INT -f "$BAG_PATTERN"                        # SIGINT closes the bag properly
        for i in $(seq 20); do pgrep -f "$BAG_PATTERN" > /dev/null || break; sleep 0.5; done
        pkill -TERM -f "$BAG_PATTERN"
    fi
    [ -f /tmp/mapping_cpu.pid ] && kill "$(cat /tmp/mapping_cpu.pid)" 2>/dev/null; rm -f /tmp/mapping_cpu.pid
    pkill -INT -f "$LAUNCH_PATTERN"; sleep 1
    pkill -9 -f "$MAP_PATTERN"
    "$S/aruco.sh" stop > /dev/null
    "$S/lio.sh" stop > /dev/null
    # As byebye.sh: put back what lio.sh changed.
    GOV_FILE=/tmp/pi2_stack_governor
    if [ -f $GOV_FILE ]; then
        sudo sysctl -q -w net.core.rmem_max=212992 net.core.rmem_default=212992
        cat $GOV_FILE | sudo tee /sys/devices/system/cpu/cpu*/cpufreq/scaling_governor > /dev/null
        rm -f $GOV_FILE
    fi
}

case "$1" in
  stop) stop_all; echo "mapping stopped"; exit 0 ;;
  ""|rec) ;;
  *) echo "usage: mapping.sh [rec|stop]"; exit 1 ;;
esac

if pgrep -f "[p]x4ctrl_node" > /dev/null; then
    echo "REFUSED: px4ctrl is running (flight stack). Stop it first (byebye.sh)." >&2; exit 1
fi
source /opt/ros/jazzy/setup.bash
source $WS/install/setup.bash
fail() { echo "[mapping] FAILED: $*" >&2; stop_all; exit 1; }

stop_all 2>/dev/null
# 9>&-: what stays running must not keep the lock. env --default-signal: a background job in a
# script ignores Ctrl-C (SIGINT) unless told otherwise, and then "stop" cannot close it.
"$S/lio.sh" > $LOGDIR/mapping_lio.log 2>&1 9>&- || fail "LiDAR / FAST-LIO, see $LOGDIR/mapping_lio.log"
"$S/aruco.sh" bg --ros --size 0.18 --quiet --stats 10 > /dev/null 9>&- || fail "detector, see /tmp/aruco.log"
setsid nohup env --default-signal=INT taskset -c 3 nice -n 5 ros2 launch fsm_safmc_swarm map.launch.py \
    > $LOGDIR/map_node.log 2>&1 9>&- &
sleep 4
pgrep -f "$MAP_PATTERN" > /dev/null || fail "map_node, see $LOGDIR/map_node.log"

if [ "$1" = "rec" ]; then
    STAMP=$(date +%Y%m%d_%H%M%S)
    setsid nohup env --default-signal=INT taskset -c 0 nice -n 5 ros2 bag record -s mcap -o $OUT/bag_$STAMP \
        /livox/lidar /livox/imu /Odometry /aruco/detections /fsm/local_map /fsm/seen_map \
        > $LOGDIR/mapping_rec.log 2>&1 9>&- &
    sleep 3
    pgrep -f "$BAG_PATTERN" > /dev/null || fail "recorder, see $LOGDIR/mapping_rec.log"
    PIDS=$(pgrep -d, -f "[f]ast_lio/fastlio_mapping|[l]ivox_ros_driver2/livox_ros_driver2_node|$MAP_PATTERN|[a]ruco_detect.py|$BAG_PATTERN")
    setsid nohup pidstat -u -h -l -p $PIDS 5 > $OUT/cpu_$STAMP.txt 2>&1 9>&- &
    echo $! > /tmp/mapping_cpu.pid
    echo "[mapping] recording to $OUT/bag_$STAMP"
fi
echo "[mapping] running. map_node log: $LOGDIR/map_node.log. Stop: mapping.sh stop"
