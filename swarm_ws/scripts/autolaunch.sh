#!/bin/bash
# Start the whole stack on the Pi 5 drone. ROS 2 counterpart of aeromaze autolaunch.sh:
#   lio (Livox + FAST-LIO) -> px4 (mavros) -> fsm (px4ctrl) -> planner (EGO-Planner)
# Stops at the first step that fails (exit 1) and leaves the earlier steps running: inspect, then
# stop everything with byebye.sh.
# Not here: cam.sh (no camera on this drone), mesh_check.sh (aeromaze's planner does not use the
# mesh either: ego_exp.launch has no swarm_bridge).
# Keep the drone still on the start pad: FAST-LIO's origin is where it starts.
S="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

step() {    # step <name> <command...>
    local name="$1"; shift
    if ! "$@"; then
        echo "==========================================" >&2
        echo "[autolaunch] FAILED at step '$name' ($*). Later steps were NOT started." >&2
        echo "[autolaunch] Earlier steps are still running. Check the logs in ~/ros_log, then run byebye.sh" >&2
        echo "==========================================" >&2
        exit 1
    fi
}

"$S/byebye.sh" --quiet          # clean slate: stop anything left from a previous run
step lio "$S/lio.sh"            # waits for FAST-LIO's output map frame
sleep 2
step px4 "$S/px4.sh"            # waits up to 90 s for the FCU heartbeat
sleep 2
step fsm "$S/fsm.sh"            # frame interlock; px4ctrl waits for RC before its control loop
sleep 2
step planner "$S/planner.sh"
echo "=========================================="
echo "Stack up. Next: RC switches, then takeoff.sh, then execute.sh. Stop everything: byebye.sh"
echo "=========================================="
