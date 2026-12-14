#!/bin/bash
# The real map_node, explorer_node, EGO-Planner and traj_server against a made-up drone and arena.
#   sitl.sh [seed] [seconds] [output dir] [faults]   (faults: see sitl_world.py)
# Everything stays on this computer and on its own ROS domain. Do not run it beside a real flight.
if pgrep -f "[p]x4ctrl_node|[m]avros_node|[f]astlio_mapping" > /dev/null; then
    echo "REFUSED: a real stack is running" >&2; exit 1
fi
export ROS_DOMAIN_ID=88 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST PYTHONDONTWRITEBYTECODE=1
W=$HOME/swarm_ws
source /opt/ros/jazzy/setup.bash; source $W/install/setup.bash
SEED=${1:-1}; SECONDS_MAX=${2:-300}; OUT=${3:-/tmp/sitl}
mkdir -p $OUT
CFG=$W/install/fsm_safmc_swarm/share/fsm_safmc_swarm/config/fsm_safmc.yaml
setsid ros2 run fsm_safmc_swarm map_node --ros-args --params-file $CFG > $OUT/map_node.log 2>&1 &
MAP=$!
setsid ros2 run fsm_safmc_swarm explorer_node --ros-args --params-file $CFG > $OUT/explorer.log 2>&1 &
EXP=$!
setsid ros2 launch ego_planner ego_exp.launch.py drone_id:=1 flight_type:=1 > $OUT/planner.log 2>&1 &
EGO=$!
python3 $W/src/fsm_safmc_swarm/scripts/sim/sitl_world.py $SEED $SECONDS_MAX $OUT $4
for g in $MAP $EXP $EGO; do kill -INT -- -$g 2>/dev/null; done
sleep 3
for g in $MAP $EXP $EGO; do kill -KILL -- -$g 2>/dev/null; done
