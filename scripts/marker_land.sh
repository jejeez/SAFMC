#!/bin/bash
# Fly to an ArUco marker on the floor and land on it (marker_land.py). The drone must already HOVER
# (takeoff.sh done, CH8 high). Starts nothing else. CH8 low = you take over at any time.
#   marker_land.sh --dry-run          compute + print only, publishes nothing (carry the drone by hand)
#   marker_land.sh [--id 8] [opts]    FLY: go above the marker at hover height, then px4ctrl LAND
#   marker_land.sh -h                 all options (--vel 0.6 --max-dist 3 --cam-pitch 0 ...)
# Needs the detector with pose:  aruco.sh bg --ros --size 0.20
S="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/jazzy/setup.bash
source $HOME/swarm_ws/install/setup.bash
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4

if [[ " $* " != *" -h "* && " $* " != *" --help "* ]]; then
  if pgrep -f "[e]go_planner/traj_server|[e]pic_planner/epic_traj_server|[e]xploration_node" > /dev/null; then
    echo "[marker_land] EGO/EPIC is running and also publishes /position_cmd: stop it first (planner.sh stop / epic.sh stop)" >&2; exit 1
  fi
  pgrep -f "[a]ruco_detect.py.*--ros" > /dev/null || \
    { echo "[marker_land] detector not running with ROS: aruco.sh bg --ros --size 0.20" >&2; exit 1; }
  pgrep -f "[a]ruco_detect.py.*--size" > /dev/null || \
    { echo "[marker_land] detector has no pose: restart it with --size (aruco.sh stop; aruco.sh bg --ros --size 0.20)" >&2; exit 1; }
  if [[ " $* " != *" --dry-run "* ]]; then
    pgrep -f "[p]x4ctrl/px4ctrl_node" > /dev/null || { echo "[marker_land] px4ctrl not running (fsm.sh)" >&2; exit 1; }
  fi
fi
exec taskset -c 3 python3 -u $S/marker_land.py "$@"
