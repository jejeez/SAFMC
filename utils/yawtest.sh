#!/bin/bash
# Flight test: straight ahead with a slow yaw sweep, through EGO-Planner -> traj_server -> px4ctrl
# (the path a mission uses). Run while the drone hovers, command switch HIGH.
#   yawtest.sh            3 m ahead, sweep +-30 deg at up to 20 deg/s
#   yawtest.sh --check    checks only, sends nothing
#   options: --distance M  --amplitude DEG  --rate DEG_PER_S
# Needs px4.sh, lio.sh, fsm.sh, "MAX_VEL=0.3 planner.sh" and NOT explore.sh.
# Stop: RC command switch down (hover), hover switch down (manual), or Ctrl+C here.
# Bags: swarm_ws/rosbag/yawtest_d<id>_<time>.bag
source "$(dirname "${BASH_SOURCE[0]}")/common.sh" || exit 1
need_master yawtest || exit 1
exec python3 "$U/yawtest.py" --drone-id "$DRONE_ID" --bag-dir "$WS/rosbag" "$@"
