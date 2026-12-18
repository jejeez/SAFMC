#!/bin/bash
# Start EGO-Planner (planner + traj_server) on the Pi 5 drone. ROS 2 counterpart of aeromaze
# utils/super_setup/planner.sh (ego_exp.launch, no swarm_bridge -- as aeromaze runs it now).
#   planner.sh        start (preset waypoints, as configured)
#   planner.sh goals  start so that it flies to goals on /move_base_simple/goal (for fsm_safmc_swarm)
#   planner.sh stop
# Exit 1 if ego_planner_node did not start.
# Cores 2-3, shared with FAST-LIO: FAST-LIO runs FIFO 50 and uses ~30 % of the two cores, so it
# always gets the CPU first and the planner (~25 %, normal priority) uses what is left. Keeps the
# planner off core 0 (IRQs, mavros, px4ctrl) and core 1 (Livox driver, timestamps the data).
WS=$HOME/swarm_ws
LOGDIR=$HOME/ros_log
mkdir -p "$LOGDIR"

stop_planner() {
    pkill -INT -f "[r]os2 launch ego_planner"; sleep 2
    pkill -9 -f "[e]go_planner/ego_planner_node"; pkill -9 -f "[e]go_planner/traj_server"
    pkill -9 -f "[r]os2 launch ego_planner"
}
if [ "$1" = "stop" ]; then stop_planner; echo "planner stopped"; exit 0; fi
FLIGHT_TYPE=""; [ "$1" = "goals" ] && FLIGHT_TYPE="flight_type:=1"

if pgrep -f "[e]pic_planner/(exploration_node|epic_traj_server)" > /dev/null; then
    echo "[planner] EPIC is running (epic.sh). Stop it first: epic.sh stop" >&2; exit 1
fi
source "$(dirname "${BASH_SOURCE[0]}")/drone_id.sh" || { echo "[planner] not starting the planner" >&2; exit 1; }
source /opt/ros/jazzy/setup.bash
source $WS/install/setup.bash
stop_planner 2>/dev/null

taskset -c 2,3 setsid ros2 launch ego_planner ego_exp.launch.py drone_id:=$DRONE_ID $FLIGHT_TYPE > $LOGDIR/planner.log 2>&1 &
for i in $(seq 15); do
    sleep 1
    pgrep -f "[e]go_planner/traj_server" > /dev/null && break
done
if pgrep -f "[e]go_planner/ego_planner_node" > /dev/null; then
    echo "[planner] drone_id $DRONE_ID, CPU 2-3. Log: $LOGDIR/planner.log. Start the flight with execute.sh"
else
    echo "[planner] ERROR: ego_planner_node not running - see $LOGDIR/planner.log" >&2
    exit 1
fi
