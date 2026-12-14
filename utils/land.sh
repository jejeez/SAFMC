#!/bin/bash
# px4ctrl auto land, as aeromaze planner_ws/shfiles/land.sh. px4ctrl accepts it only in AUTO_HOVER.
# Run hold.sh first if the drone is still exploring.
source "$(dirname "${BASH_SOURCE[0]}")/common.sh" || exit 1
need_master land || exit 1
rostopic pub -1 /px4ctrl/takeoff_land quadrotor_msgs/TakeoffLand "takeoff_land_cmd: 2" > /dev/null && echo "[land] sent"
