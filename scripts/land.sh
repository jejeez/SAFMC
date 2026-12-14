#!/bin/bash
# px4ctrl auto land. Same as aeromaze planner_ws/shfiles/land.sh. Only accepted in AUTO_HOVER.
source /opt/ros/jazzy/setup.bash
source $HOME/swarm_ws/install/setup.bash
ros2 topic pub --once /px4ctrl/takeoff_land quadrotor_msgs/msg/TakeoffLand "{takeoff_land_cmd: 2}"
