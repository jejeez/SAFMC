#!/bin/bash
# Waypoint recorder / loader for EGO-Planner on pi2-swarm. See record_waypoints.py --help.
#   waypoints.sh [--name lab] [--z 1.0]      record (lio must be running)
#   waypoints.sh --apply ~/waypoints/X.yaml  write into the EGO config (then restart planner.sh)
#   waypoints.sh --show  ~/waypoints/X.yaml
# Extra subscriber: UDPv4 only and core 3, so it cannot stall FAST-LIO / px4ctrl / mavros.
source /opt/ros/jazzy/setup.bash
source $HOME/swarm_ws/install/setup.bash
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
exec taskset -c 3 python3 "$(dirname "${BASH_SOURCE[0]}")/record_waypoints.py" "$@"
