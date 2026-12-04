"""Drive to waypoints on a saved map: bringup + Nav2 (map_server, AMCL, planner, controller).
  ros2 launch aegis_bringup navigation.launch.py map:=$HOME/maps/lab.yaml
Then start the web UI: python3 pi/webui/server.py --backend ros --map $HOME/maps/lab.yaml
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    share = get_package_share_directory("aegis_bringup")
    nav2 = get_package_share_directory("nav2_bringup")
    return LaunchDescription([
        DeclareLaunchArgument("map", default_value=os.path.expanduser("~/maps/lab.yaml")),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(share, "launch", "bringup.launch.py"))),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(nav2, "launch", "bringup_launch.py")),
                                 launch_arguments={"map": LaunchConfiguration("map"), "use_sim_time": "false", "autostart": "true",
                                                   "params_file": os.path.join(share, "config", "nav2_params.yaml")}.items()),
    ])
