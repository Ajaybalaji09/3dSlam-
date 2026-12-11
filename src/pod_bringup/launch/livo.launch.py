"""FAST-LIVO2 on the pod (Phase 5). Use with sensors.launch.py live or with `ros2 bag play --clock`.

Publishes /aft_mapped_to_init (IMU pose in camera_init) and /cloud_registered.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    sens = os.path.join(get_package_share_directory("pod_bringup"), "config", "sensors")
    sim = {"use_sim_time": LaunchConfiguration("use_sim_time")}
    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("config", default_value=os.path.join(sens, "fast_livo2_mid360s.yaml")),
        DeclareLaunchArgument("camera_config", default_value=os.path.join(sens, "d435i_ir1_640x480.yaml")),
        # vikit's camera_loader reads the intrinsics from this node (FAST-LIVO2 convention).
        Node(package="demo_nodes_cpp", executable="parameter_blackboard", name="parameter_blackboard",
             parameters=[LaunchConfiguration("camera_config"), sim], output="log"),
        Node(package="fast_livo", executable="fastlivo_mapping", name="laserMapping", output="screen",
             parameters=[LaunchConfiguration("config"), sim]),
    ])
