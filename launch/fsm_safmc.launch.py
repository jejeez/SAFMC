"""map_node and explorer_node together. EGO-Planner is started separately (planner.sh goals)."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    here = os.path.join(get_package_share_directory('fsm_safmc_swarm'), 'launch')
    return LaunchDescription([IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(here, name)))
                              for name in ('map.launch.py', 'explorer.launch.py')])
