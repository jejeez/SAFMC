"""explorer_node only. It sends EGO-Planner waypoints after the command "start"; it never arms."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    config = os.path.join(get_package_share_directory('fsm_safmc_swarm'), 'config', 'fsm_safmc.yaml')
    return LaunchDescription([Node(package='fsm_safmc_swarm', executable='explorer_node', output='screen',
                                   parameters=[config])])
