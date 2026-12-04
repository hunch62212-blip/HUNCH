"""Scan the lab: bringup + slam_toolbox. Drive with the V5 controller, then save the map:
  ros2 run nav2_map_server map_saver_cli -f ~/maps/lab
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory("aegis_bringup")
    return LaunchDescription([
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(share, "launch", "bringup.launch.py"))),
        Node(package="slam_toolbox", executable="async_slam_toolbox_node", name="slam_toolbox", output="screen",
             parameters=[os.path.join(share, "config", "slam_params.yaml")]),
    ])
