#!/bin/bash
# fsm_safmc_swarm: map_node + explorer_node for this drone, core 2 (with the planner, whose goals they
# make). They wait: nothing is sent to EGO-Planner until execute.sh sends "start".
#   explore.sh        start in the background; log ~/ros_log/explore.log
#   explore.sh stop
source "$(dirname "${BASH_SOURCE[0]}")/common.sh" || exit 1
MAP="^\S*/fsm_safmc_swarm/map_node"
EXP="^\S*/fsm_safmc_swarm/explorer_node"

stop() {
    kill_nodes /explorer_node /map_node
    stop_procs "^\S*python3 \S*/roslaunch fsm_safmc_swarm fsm_safmc.launch" "$EXP" "$MAP"
}
[ "$1" = "stop" ] && { stop; echo "[explore] stopped"; exit 0; }

need_master explore || exit 1
stop
echo "[explore] map_node + explorer_node for drone $DRONE_ID (CPU 2)..."
bg explore.log 2 roslaunch fsm_safmc_swarm fsm_safmc.launch drone_id:=$DRONE_ID
wait_pid "$MAP" 15 > /dev/null || { echo "[explore] FAILED: map_node did not start, see $LOGDIR/explore.log" >&2; exit 1; }
wait_pid "$EXP" 15 > /dev/null || { echo "[explore] FAILED: explorer_node did not start, see $LOGDIR/explore.log" >&2; exit 1; }
S=$(timeout 10 rostopic echo -n 1 /fsm/explorer_state 2>/dev/null | sed -n 's/^data: *//p' | tr -d '"')
echo "[explore] up, state ${S:-unknown}. Log: $LOGDIR/explore.log"
