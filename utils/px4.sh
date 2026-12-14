#!/bin/bash
# mavros. It is NOT started here: roslaunch_autostart.service starts it at boot (~/ros/planner_ws,
# FCU and GCS settings from ~/ros/drone_config/drone_config.yaml), together with the ROS master.
# This script checks it is connected to the FCU and gives it aeromaze's place: core 3 (with px4ctrl,
# the other end of the FCU link), SCHED_FIFO 60 on every thread. byebye.sh puts it back.
#   px4.sh
source "$(dirname "${BASH_SOURCE[0]}")/common.sh" || exit 1
need_master px4 || exit 1

M=$(wait_pid "^\S*/mavros/mavros_node" 30) || {
    echo "[px4] FAILED: mavros_node is not running. It is started at boot by roslaunch_autostart.service;" >&2
    echo "[px4]   restarting that service also restarts the ROS master, so stop everything (byebye.sh) first." >&2
    exit 1
}
if ! timeout 30 bash -c 'until rostopic echo -n 1 /mavros/state 2>/dev/null | grep -q "connected: True"; do sleep 1; done'; then
    echo "[px4] FAILED: mavros (PID $M) is not connected to the FCU within 30 s (USB cable? FCU powered?)" >&2
    exit 1
fi
taskset -a -cp 3 "$M" > /dev/null
rt_all "$M" 60 "mavros"
echo "[px4] up: mavros connected to the FCU"
