# EPIC exploration on pi1-swarm: exploration_node + epic_traj_server (-> /position_cmd for px4ctrl).
# Replaces EPIC's ROS 1 algorithm.xml + traj_server node; all values are in config/pi1_swarm.yaml.
# Run EITHER this OR ego_planner (both traj_servers publish /position_cmd); epic.sh checks that.
#   ros2 launch epic_planner epic.launch.py [config:=pi1_swarm.yaml]
# Start exploring: nav_msgs/Path on /waypoint_generator/waypoints (explore.sh).
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def nodes(context):
    cfg = os.path.join(get_package_share_directory('epic_planner'), 'config',
                       LaunchConfiguration('config').perform(context))
    return [
        Node(package='epic_planner', executable='exploration_node', name='exploration_node',
             output='screen', parameters=[cfg]),
        Node(package='epic_planner', executable='epic_traj_server', name='epic_traj_server',
             output='screen', parameters=[cfg]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value='pi1_swarm.yaml'),
        OpaqueFunction(function=nodes),
    ])
