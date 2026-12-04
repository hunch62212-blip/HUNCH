"""Hardware bringup: V5 bridge + lidar + static transforms. UNTESTED on a real Pi.
  ros2 launch aegis_bringup bringup.launch.py lidar:=ydlidar lidar_port:=/dev/ttyUSB0
lidar: ydlidar | ld19 | rplidar | none. Start with ONE forward-facing lidar; merging two needs a laser-merge node.
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory("aegis_bringup")
    lidar = LaunchConfiguration("lidar")
    return LaunchDescription([
        DeclareLaunchArgument("lidar", default_value="ydlidar"),
        DeclareLaunchArgument("lidar_port", default_value="/dev/ttyUSB0"),
        DeclareLaunchArgument("vex_port", default_value="/dev/vex_drive"),
        Node(package="aegis_bringup", executable="vex_bridge", name="vex_bridge", output="screen",
             parameters=[{"port": LaunchConfiguration("vex_port")}]),
        # lidar mounted 0.20 m forward of base_link, 0.25 m up. Measure yours and edit. [VERIFY]
        Node(package="tf2_ros", executable="static_transform_publisher", name="laser_tf",
             arguments=["0.20", "0", "0.25", "0", "0", "0", "base_link", "laser_frame"]),
        Node(package="ydlidar_ros2_driver", executable="ydlidar_ros2_driver_node", name="ydlidar_ros2_driver_node",
             output="screen", parameters=[os.path.join(share, "config", "ydlidar.yaml"), {"port": LaunchConfiguration("lidar_port")}],
             condition=IfCondition(PythonExpression(["'", lidar, "' == 'ydlidar'"]))),
        Node(package="ldlidar_stl_ros2", executable="ldlidar_stl_ros2_node", name="ld19", output="screen",
             parameters=[{"product_name": "LDLiDAR_LD19", "topic_name": "scan", "frame_id": "laser_frame",
                          "port_name": LaunchConfiguration("lidar_port"), "port_baudrate": 230400, "laser_scan_dir": True}],
             condition=IfCondition(PythonExpression(["'", lidar, "' == 'ld19'"]))),
        Node(package="rplidar_ros", executable="rplidar_node", name="rplidar", output="screen",
             parameters=[{"serial_port": LaunchConfiguration("lidar_port"), "frame_id": "laser_frame", "angle_compensate": True}],
             condition=IfCondition(PythonExpression(["'", lidar, "' == 'rplidar'"]))),
    ])
