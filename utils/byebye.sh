#!/bin/bash
# Stop everything the utils scripts started and put the system back (aeromaze byebye.sh order:
# recorder, control and planning, then camera, then LIO). The ROS master and mavros keep running:
# they belong to roslaunch_autostart.service. Does not power off.
#   byebye.sh [--quiet]
U="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$U/common.sh" || exit 1
Q=0; [ "$1" = "--quiet" ] && Q=1
say() { [ $Q = 1 ] || echo "$@"; }

say "-> Stopping the flight recorder..."
kill_nodes $(master_up && rosnode list 2>/dev/null | grep -E '^/(exec_rec_|flight_rec)')
say "-> Stopping px4ctrl, the explorer and EGO-Planner..."
"$U/fsm.sh" stop > /dev/null
"$U/explore.sh" stop > /dev/null
"$U/planner.sh" stop > /dev/null
say "-> Stopping the camera and detector..."
"$U/cam.sh" stop > /dev/null
say "-> Stopping FAST-LIO and the Livox driver..."
"$U/lio.sh" stop > /dev/null

# mavros, rosmaster and rosout back to every core and normal scheduling (px4.sh, lio.sh moved them).
for p in $(pgrep -f "^\S*/mavros/mavros_node") $(pgrep -f "^\S*python3 \S*/rosmaster --core") $(pgrep -x rosout); do
    for t in $(ls /proc/$p/task 2>/dev/null); do sudo -n chrt -o -p 0 "$t" 2>/dev/null; done
    taskset -a -cp 0-$(($(nproc) - 1)) "$p" > /dev/null 2>&1
done
say "-> Restoring the system settings..."
if [ $Q = 1 ]; then "$U/perf.sh" off > /dev/null; else "$U/perf.sh" off; fi
sync

left=$(pgrep -af "^\S*/(px4ctrl_node|ego_planner_node|traj_server|map_node|explorer_node|fastlio_mapping|livox_ros_driver2_node)( |$)|^\S*python3 -u \S*/aruco_detect.py")
if [ -n "$left" ]; then echo "WARNING: still running:"; echo "$left"; else say "All stopped (ROS master and mavros left running)."; fi
