#!/bin/bash
# Offline test of marker_land.py in an ISOLATED ROS domain (77): fake /Odometry_hf (hover 1 m, yaw 90 deg)
# + fake /aruco/detections (floor marker 2 m ahead) -> expects marker at map (0, 2, 0); records the
# /position_cmd it sends and any LAND. Safe with the real stack up (different domain, nothing reaches px4ctrl).
#   mland_sim_test.sh [extra marker_land.py args, e.g. --vel 0.8]
D="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/jazzy/setup.bash; source $HOME/swarm_ws/install/setup.bash
export ROS_DOMAIN_ID=77 FASTDDS_BUILTIN_TRANSPORTS=UDPv4
python3 $D/fake_inputs.py & python3 $D/rec_cmd.py &
sleep 2
timeout 25 python3 -u $D/../marker_land.py --id 8 "$@" 2>&1 | grep -v " t .*cmd"
wait
