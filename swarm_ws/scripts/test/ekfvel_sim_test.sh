#!/bin/bash
# Isolated px4ctrl test of vel_from_fcu (2026-12-10): px4ctrl + fake mavros/lio topics in ROS_DOMAIN_ID 77.
# Safe with the real stack up (different DDS domain, no FCU). Prints px4ctrl's source/fallback messages.
source /opt/ros/jazzy/setup.bash; source ~/swarm_ws/install/setup.bash
export ROS_DOMAIN_ID=77 FASTDDS_BUILTIN_TRANSPORTS=UDPv4
D=$(dirname "$(readlink -f "$0")")
(timeout 45 ros2 launch px4ctrl run_ctrl.launch.py > /tmp/ekfvel_px4ctrl.log 2>&1 &)
sleep 4
python3 "$D/fake_ekfvel.py"
sleep 1
# only kill the test instance: the one whose environment has ROS_DOMAIN_ID=77
for p in $(pgrep -f "[p]x4ctrl/px4ctrl_node"); do grep -qz "ROS_DOMAIN_ID=77" /proc/$p/environ 2>/dev/null && kill -INT $p; done
sleep 1
echo "=== px4ctrl (domain 77)"
grep -E "AUTO_HOVER|vel_from_fcu|feedback velocity|Reject" /tmp/ekfvel_px4ctrl.log | sed "s/\x1b\[[0-9;]*m//g" | cut -c1-200
