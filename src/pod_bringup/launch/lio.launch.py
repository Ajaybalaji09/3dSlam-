"""FAST-LIO2 baseline (Phase 3). Use with sensors.launch.py live or with `ros2 bag play --clock`."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    cfg = os.path.join(get_package_share_directory("pod_bringup"), "config", "sensors",
                       "fast_lio_mid360s.yaml")
    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("config", default_value=cfg),
        DeclareLaunchArgument("dense", default_value="false",
                              description="publish full-resolution /cloud_registered (for map_saver)"),
        Node(package="fast_lio", executable="fastlio_mapping", name="fast_lio", output="screen",
             parameters=[LaunchConfiguration("config"),
                         {"use_sim_time": LaunchConfiguration("use_sim_time"),
                          "publish.dense_publish_en": ParameterValue(LaunchConfiguration("dense"), value_type=bool)}]),
    ])
