#!/bin/bash
# EGO-Planner in GOAL mode (fsm_safmc_swarm ego_goals.launch: goals from explorer_node, heading from
# it through traj_server) + traj_server, core 2 as aeromaze's planner.
#   planner.sh        start in the background; log ~/ros_log/planner.log
#   planner.sh stop
source "$(dirname "${BASH_SOURCE[0]}")/common.sh" || exit 1
EGO="^\S*/ego_planner/ego_planner_node"
TS="^\S*/ego_planner/traj_server"

stop() {
    kill_nodes $(master_up && rosnode list 2>/dev/null | grep -E '^/drone_[0-9]+_(ego_planner_node|traj_server|odom_visualization)$')
    stop_procs "^\S*python3 \S*/roslaunch fsm_safmc_swarm ego_goals.launch" "$EGO" "$TS"
}
[ "$1" = "stop" ] && { stop; echo "[planner] stopped"; exit 0; }

need_master planner || exit 1
stop
echo "[planner] EGO-Planner (goal mode) + traj_server for drone $DRONE_ID (CPU 2)..."
bg planner.log 2 roslaunch fsm_safmc_swarm ego_goals.launch drone_id:=$DRONE_ID
wait_pid "$EGO" 20 > /dev/null || { echo "[planner] FAILED: ego_planner_node did not start, see $LOGDIR/planner.log" >&2; exit 1; }
wait_pid "$TS" 20 > /dev/null  || { echo "[planner] FAILED: traj_server did not start, see $LOGDIR/planner.log" >&2; exit 1; }
echo "[planner] up. Log: $LOGDIR/planner.log"
