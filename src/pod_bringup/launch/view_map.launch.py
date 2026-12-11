"""Interactive 3D view of a saved map PCD in RViz.
  ros2 launch pod_bringup view_map.launch.py map:=$PWD/results/<bag>/lio_map_aligned.pcd
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    rviz = os.path.join(get_package_share_directory("pod_bringup"), "rviz", "map.rviz")
    return LaunchDescription([
        DeclareLaunchArgument("map", description="absolute path to a .pcd file"),
        Node(package="pcl_ros", executable="pcd_to_pointcloud", name="map_pcd", output="screen",
             parameters=[{"file_name": LaunchConfiguration("map"), "tf_frame": "map",
                          "interval": 2.0}]),
        Node(package="rviz2", executable="rviz2", name="rviz_map", arguments=["-d", rviz]),
    ])
