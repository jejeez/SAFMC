# ROS 2 version of aeromaze plan_manage/launch/ego_exp.launch (+ advanced_param_exp.xml).
# All parameter values are in config/ego_planner_node.yaml and config/traj_server.yaml, generated
# from those files; drone_id only changes the node/topic names and manager.drone_id, as in ROS 1.
# Not ported: odom_visualization (RViz drone model only).
#   ros2 launch ego_planner ego_exp.launch.py drone_id:=0
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def nodes(context):
    i = LaunchConfiguration('drone_id').perform(context)
    odom = LaunchConfiguration('odom_topic').perform(context)
    cloud = LaunchConfiguration('cloud_topic').perform(context)
    cfg = os.path.join(get_package_share_directory('ego_planner'), 'config')
    # Empty = as in the yaml (preset waypoints). 1 = goals from /move_base_simple/goal (exploring).
    flight_type = LaunchConfiguration('flight_type').perform(context)
    override = {'manager.drone_id': int(i)}
    if flight_type:
        override['fsm.flight_type'] = int(flight_type)
    planner = Node(
        package='ego_planner', executable='ego_planner_node', name=f'drone_{i}_ego_planner_node',
        output='screen',
        parameters=[os.path.join(cfg, 'ego_planner_node.yaml'), override],
        remappings=[
            ('~/odom_world', odom),
            ('~/mandatory_stop', '/mandatory_stop_to_planner'),
            ('~/planning/trajectory', f'/drone_{i}_planning/trajectory'),
            ('~/planning/data_display', f'/drone_{i}_planning/data_display'),
            ('~/planning/broadcast_traj_send', '/broadcast_traj_from_planner'),
            ('~/planning/broadcast_traj_recv', '/broadcast_traj_to_planner'),
            ('~/planning/heartbeat', f'/drone_{i}_traj_server/heartbeat'),
            ('~/planning/next_waypoint', f'/drone_{i}_planning/next_waypoint'),
            ('/goal', '/move_base_simple/goal'),
            ('~/grid_map/odom', odom),
            ('~/grid_map/cloud', cloud),
            ('~/grid_map/pose', '/noise1'),
            ('~/grid_map/depth', '/noise2'),
        ])
    traj_server = Node(
        package='ego_planner', executable='traj_server', name=f'drone_{i}_traj_server',
        output='screen',
        parameters=[os.path.join(cfg, 'traj_server.yaml')],
        remappings=[
            ('~/planning/bspline', f'drone_{i}_planning/bspline'),
            ('~/planning/trajectory', f'/drone_{i}_planning/trajectory'),
            ('~/planning/next_waypoint', f'/drone_{i}_planning/next_waypoint'),
        ])
    return [planner, traj_server]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('drone_id', default_value='0'),
        DeclareLaunchArgument('flight_type', default_value=''),
        DeclareLaunchArgument('odom_topic', default_value='/Odometry_hf'),
        DeclareLaunchArgument('cloud_topic', default_value='/cloud_registered'),
        OpaqueFunction(function=nodes),
    ])
