"""map_node only: builds the map from the sensors. It cannot move the drone."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    config = os.path.join(get_package_share_directory('fsm_safmc_swarm'), 'config', 'fsm_safmc.yaml')
    return LaunchDescription([Node(package='fsm_safmc_swarm', executable='map_node', output='screen',
                                   parameters=[config])])
