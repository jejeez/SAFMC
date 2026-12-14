#!/bin/bash
# Start this drone's whole stack, in order:
#   lio (LiDAR + FAST-LIO, perf settings) -> cam (camera + detector) -> px4 (mavros check + pinning)
#   -> fsm (px4ctrl) -> planner (EGO-Planner goal mode + traj_server) -> explore (map_node + explorer)
# Stops at the first step that fails (exit 1) and leaves the earlier ones running: read the logs in
# ~/ros_log, then byebye.sh.
#   autolaunch.sh          everything; then: takeoff.sh, execute.sh, (hold.sh), land.sh, byebye.sh
#   autolaunch.sh bench    everything but px4ctrl: nothing can arm or fly the drone. EGO-Planner and
#                          traj_server still publish /position_cmd once execute.sh starts exploring.
# Keep the drone still on its start spot: FAST-LIO's map origin is where it starts.
U="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
step() {    # step <name> <command...>
    if ! "${@:2}"; then
        echo "==========================================" >&2
        echo "[autolaunch] FAILED at '$1'. Later steps were NOT started; earlier ones still run." >&2
        echo "[autolaunch] Logs: ~/ros_log. Stop everything: byebye.sh" >&2
        echo "==========================================" >&2
        exit 1
    fi
}
BENCH=0; [ "$1" = "bench" ] && BENCH=1
if [ $BENCH = 1 ] && pgrep -f "^\S*/px4ctrl/px4ctrl_node" > /dev/null; then
    echo "[autolaunch] bench: px4ctrl is running, stop it first (fsm.sh stop)" >&2; exit 1
fi

"$U/byebye.sh" --quiet          # clean slate (keeps the master and mavros)
step lio "$U/lio.sh"
step cam "$U/cam.sh"
step px4 "$U/px4.sh"
[ $BENCH = 0 ] && step fsm "$U/fsm.sh"
step planner "$U/planner.sh"
step explore "$U/explore.sh"
echo "=========================================="
if [ $BENCH = 1 ]; then
    echo "Bench stack up (no px4ctrl). execute.sh norec / hold.sh to try the explorer; byebye.sh to stop."
else
    echo "Stack up. Next: takeoff.sh, then execute.sh. hold.sh stops exploring, land.sh lands. byebye.sh stops all."
fi
echo "=========================================="
