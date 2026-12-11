"""robot_state_publisher for the pod. mount:=<robot> picks config/robots/<robot>.yaml."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro


def _setup(context):
    bringup = get_package_share_directory("pod_bringup")
    desc = get_package_share_directory("pod_description")
    mount = LaunchConfiguration("mount").perform(context)
    robot_yaml = os.path.join(bringup, "config", "robots", f"{mount}.yaml")
    ext_yaml = LaunchConfiguration("extrinsics").perform(context) or os.path.join(
        bringup, "config", "sensors", "extrinsics.yaml")
    urdf = xacro.process_file(
        os.path.join(desc, "urdf", "pod.urdf.xacro"),
        mappings={"robot": robot_yaml, "extrinsics": ext_yaml,
                  "meshes": LaunchConfiguration("meshes").perform(context)},
    ).toxml()
    return [Node(package="robot_state_publisher", executable="robot_state_publisher",
                 name="pod_state_publisher", output="screen",
                 parameters=[{"robot_description": urdf}])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("mount", default_value="handheld"),
        DeclareLaunchArgument("extrinsics", default_value=""),
        DeclareLaunchArgument("meshes", default_value="true"),
        OpaqueFunction(function=_setup),
    ])
