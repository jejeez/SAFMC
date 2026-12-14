# ROS 2 version of aeromaze planner_ws/src/px4ctrl/launch/run_ctrl.launch:
# odom from FAST-LIO /Odometry_hf, commands from the planner's /position_cmd.
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    cfg = os.path.join(get_package_share_directory('px4ctrl'), 'config', 'ctrl_param_fpv.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('odom', default_value='/Odometry_hf'),
        DeclareLaunchArgument('cmd', default_value='/position_cmd'),
        DeclareLaunchArgument('config', default_value=cfg),
        Node(
            # No name=: it would rename BOTH nodes in the process (px4ctrl + px4ctrl_srv_client).
            package='px4ctrl', executable='px4ctrl_node', output='screen',
            parameters=[LaunchConfiguration('config')],
            remappings=[('~/odom', LaunchConfiguration('odom')),
                        ('~/cmd', LaunchConfiguration('cmd'))],
        ),
    ])
