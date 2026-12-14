#!/bin/bash
# px4ctrl (the flight controller node: takeoff, hover, follows /position_cmd, land), core 3,
# SCHED_FIFO 70 (above mavros 60 and FAST-LIO 50: the 200 Hz control loop must never queue).
#   fsm.sh        start; output also on this terminal (state changes), log in ~/ros_log/fsm.log
#   fsm.sh stop
# Refuses unless FAST-LIO publishes in the FCU frame (transform_to_fcu_frame): otherwise px4ctrl
# would put the LiDAR's ~18 deg tilt into the attitude setpoint.
# px4ctrl takes off only from MANUAL_CTRL with the AUTO_HOVER switch already HIGH when it starts.
source "$(dirname "${BASH_SOURCE[0]}")/common.sh" || exit 1
CTL="^\S*/px4ctrl/px4ctrl_node"

if [ "$1" = "stop" ]; then
    kill_nodes /px4ctrl; stop_procs "^\S*python3 \S*/roslaunch px4ctrl" "$CTL"; echo "[fsm] stopped"; exit 0
fi
need_master fsm || exit 1
pgrep -f "$CTL" > /dev/null && { echo "[fsm] px4ctrl is already running (fsm.sh stop first)" >&2; exit 1; }
pgrep -f "^\S*/mavros/mavros_node" > /dev/null || { echo "[fsm] FAILED: mavros is not running (px4.sh)" >&2; exit 1; }

V=$(rosparam get /mapping/transform_to_fcu_frame 2>/dev/null)
[ -n "$V" ] || V=$(yq -r .mapping.transform_to_fcu_frame "$LIO_YAML" 2>/dev/null)
if [ "$V" != "true" ]; then
    echo "[fsm] REFUSED: FAST-LIO mapping/transform_to_fcu_frame is '$V', not true ($LIO_YAML)" >&2
    exit 1
fi

taskset -c 3 roslaunch px4ctrl run_ctrl.launch 2>&1 | tee "$LOGDIR/fsm.log" &
P=$(wait_pid "$CTL" 15) || { echo "[fsm] FAILED: px4ctrl did not start, see $LOGDIR/fsm.log" >&2; exit 1; }
sleep 1
rt_all "$P" 70 "px4ctrl"
