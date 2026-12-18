#!/bin/bash
# Start EPIC exploration (exploration_node + epic_traj_server) on the Pi 5 drone. Alternative to
# planner.sh (EGO-Planner): run one or the other, never both (both publish /position_cmd).
#   epic.sh        start
#   epic.sh stop
# Exit 1 if exploration_node did not start.
# Cores 2-3 with FAST-LIO, normal priority (FAST-LIO is FIFO 50 and always gets the CPU first).
# OpenMP is limited to 2 threads so EPIC's parallel loops stay on those two cores.
WS=$HOME/swarm_ws
LOGDIR=$HOME/ros_log
mkdir -p "$LOGDIR"

stop_epic() {
    pkill -INT -f "[r]os2 launch epic_planner"; sleep 2
    pkill -9 -f "[e]pic_planner/exploration_node"; pkill -9 -f "[e]pic_planner/epic_traj_server"
    pkill -9 -f "[r]os2 launch epic_planner"
}
if [ "$1" = "stop" ]; then stop_epic; echo "epic stopped"; exit 0; fi

if pgrep -f "[e]go_planner/(ego_planner_node|traj_server)" > /dev/null; then
    echo "[epic] EGO-Planner is running (planner.sh). Stop it first: planner.sh stop" >&2; exit 1
fi
source /opt/ros/jazzy/setup.bash
source $WS/install/setup.bash
stop_epic 2>/dev/null

# EPIC's TSP solver (LKH) writes its problem files next to its .par files: give it a writable copy.
mkdir -p $WS/epic_tsp
cp -n $WS/install/epic_planner/share/epic_planner/lkh/resource/* $WS/epic_tsp/ 2>/dev/null

OMP_NUM_THREADS=2 OMP_WAIT_POLICY=PASSIVE taskset -c 2,3 setsid ros2 launch epic_planner epic.launch.py > $LOGDIR/epic.log 2>&1 &
for i in $(seq 15); do
    sleep 1
    pgrep -f "[e]pic_planner/epic_traj_server" > /dev/null && break
done
if pgrep -f "[e]pic_planner/exploration_node" > /dev/null; then
    echo "[epic] CPU 2-3. Log: $LOGDIR/epic.log. Check the exploration box in config/pi1_swarm.yaml. Start exploring with explore.sh"
else
    echo "[epic] ERROR: exploration_node not running - see $LOGDIR/epic.log" >&2
    exit 1
fi
