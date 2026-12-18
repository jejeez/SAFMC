#!/bin/bash
# Stop the whole stack and restore the system defaults. ROS 2 counterpart of aeromaze byebye.sh
# (which also does not power off). Order as aeromaze: control + planner, then LIO, then mavros.
#   byebye.sh [--quiet]
S="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
Q=0; [ "$1" = "--quiet" ] && Q=1
say() { [ $Q = 1 ] || echo "$@"; }

say "-> Stopping px4ctrl and EGO-Planner..."
"$S/fsm.sh" stop > /dev/null 2>&1
"$S/planner.sh" stop > /dev/null 2>&1
"$S/epic.sh" stop > /dev/null 2>&1
# execute.sh recorder: SIGINT closes the bag properly
pkill -INT -f "[r]os2 bag record" 2>/dev/null && sleep 2
say "-> Stopping FAST-LIO and the Livox driver..."
"$S/lio.sh" stop > /dev/null 2>&1
say "-> Stopping mavros..."
"$S/px4.sh" stop > /dev/null 2>&1

if [ $Q = 0 ]; then
    left=$(pgrep -af "[m]avros_node|[p]x4ctrl_node|[e]go_planner_node|[t]raj_server|[e]xploration_node|[f]astlio_mapping|[l]ivox_ros_driver2_node")
    [ -n "$left" ] && { echo "WARNING: still running:"; echo "$left"; }
    # Governor: the one lio.sh saved before setting performance (this Pi boots with performance),
    # fallback ondemand.
    GOV_FILE=/tmp/pi2_stack_governor
    GOV=$(cat $GOV_FILE 2>/dev/null); [ -n "$GOV" ] || GOV=ondemand
    say "-> Restoring default UDP buffers and CPU governor ($GOV)..."
    sudo sysctl -q -w net.core.rmem_max=212992 net.core.rmem_default=212992
    echo "$GOV" | sudo tee /sys/devices/system/cpu/cpu*/cpufreq/scaling_governor > /dev/null
    rm -f $GOV_FILE
    sync
    say "All stopped."
fi
