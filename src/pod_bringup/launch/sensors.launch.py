"""Bring up the pod sensors: Livox Mid-360s (CustomMsg + IMU) and RealSense D435i.

D435i note (plan 4.2): the RGB sensor is rolling shutter, so the photometric update
uses the left IR stream (global shutter) with the IR emitter OFF. RGB is only used to
colour the map.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory("pod_bringup")
    lidar_cfg = os.path.join(share, "config", "sensors", "MID360s_config.json")

    args = [
        DeclareLaunchArgument("lidar", default_value="true"),
        DeclareLaunchArgument("camera", default_value="true"),
        DeclareLaunchArgument("enable_depth", default_value="false"),
        DeclareLaunchArgument("enable_color", default_value="true"),
        DeclareLaunchArgument("ir_exposure", default_value="8000",
                              description="IR exposure in us when auto exposure is off"),
        DeclareLaunchArgument("ir_auto_exposure", default_value="true"),
    ]

    livox = Node(
        package="livox_ros_driver2",
        executable="livox_ros_driver2_node",
        name="livox_lidar_publisher",
        output="screen",
        condition=IfCondition(LaunchConfiguration("lidar")),
        parameters=[{
            "xfer_format": 1,          # CustomMsg with per-point time (needed for deskew)
            "multi_topic": 0,
            "data_src": 0,
            "publish_freq": 10.0,
            "output_data_type": 0,
            "frame_id": "livox_frame",
            "user_config_path": lidar_cfg,
            "cmdline_input_bd_code": "livox0000000001",
        }],
    )

    realsense = Node(
        package="realsense2_camera",
        executable="realsense2_camera_node",
        namespace="camera",
        name="camera",
        output="screen",
        condition=IfCondition(LaunchConfiguration("camera")),
        parameters=[{
            "camera_name": "camera",
            "enable_infra1": True,
            "enable_infra2": False,
            "enable_depth": LaunchConfiguration("enable_depth"),
            "enable_color": LaunchConfiguration("enable_color"),
            "enable_gyro": False,
            "enable_accel": False,
            "enable_sync": True,
            "depth_module.infra_profile": "640,480,30",
            "depth_module.depth_profile": "640,480,30",
            "rgb_camera.color_profile": "640,480,30",
            "depth_module.emitter_enabled": 0,
            "depth_module.enable_auto_exposure": LaunchConfiguration("ir_auto_exposure"),
            "depth_module.exposure": LaunchConfiguration("ir_exposure"),
            "depth_module.global_time_enabled": True,
            "rgb_camera.global_time_enabled": True,
            # keep 30 fps in dim light (auto-exposure priority drops frames instead)
            "rgb_camera.auto_exposure_priority": False,
            "publish_tf": True,
            "tf_publish_rate": 0.0,
        }],
    )

    return LaunchDescription(args + [livox, realsense])
