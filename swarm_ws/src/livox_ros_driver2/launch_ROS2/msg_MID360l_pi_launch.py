"""MID-360L driver launch for ROS 2 (Jazzy) on the Pi drone, with arguments.

Recreated from aeromaze's ROS 1 msg_MID360.launch: CustomMsg output (xfer_format 1)
on /livox/lidar plus /livox/imu, which is what FAST-LIO expects.

  ros2 launch livox_ros_driver2 msg_MID360l_pi_launch.py              # 10 Hz frames
  ros2 launch livox_ros_driver2 msg_MID360l_pi_launch.py publish_freq:=100.0
  ros2 launch livox_ros_driver2 msg_MID360l_pi_launch.py xfer_format:=0  # PointCloud2, for RViz
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory('livox_ros_driver2')
    default_cfg = os.path.join(share, 'config', 'MID360l_pi_config.json')

    args = [
        # 0 = PointCloud2 (PointXYZRTL), 1 = livox CustomMsg (FAST-LIO)
        DeclareLaunchArgument('xfer_format', default_value='1'),
        # Frame rate of /livox/lidar. aeromaze (Orin NX) uses 100; 10 is lighter on the Pi.
        DeclareLaunchArgument('publish_freq', default_value='10.0'),
        DeclareLaunchArgument('frame_id', default_value='livox_frame'),
        DeclareLaunchArgument('user_config_path', default_value=default_cfg),
    ]

    driver = Node(
        package='livox_ros_driver2',
        executable='livox_ros_driver2_node',
        name='livox_lidar_publisher',
        output='screen',
        parameters=[{
            'xfer_format': ParameterValue(LaunchConfiguration('xfer_format'), value_type=int),
            'multi_topic': 0,
            'data_src': 0,
            'publish_freq': ParameterValue(LaunchConfiguration('publish_freq'), value_type=float),
            'output_data_type': 0,
            'frame_id': LaunchConfiguration('frame_id'),
            'lvx_file_path': '',
            'user_config_path': LaunchConfiguration('user_config_path'),
            'cmdline_input_bd_code': 'livox0000000001',
        }],
    )
    return LaunchDescription(args + [driver])
