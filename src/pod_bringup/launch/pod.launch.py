"""Whole pod in one launch: description, sensors, crop filter, odometry, odom adapter, back end, health.

  ros2 launch pod_bringup pod.launch.py mount:=handheld                 # mapping, FAST-LIO2
  ros2 launch pod_bringup pod.launch.py mount:=go2 estimator:=livo      # FAST-LIVO2 front end
  ros2 launch pod_bringup pod.launch.py mode:=localization map_dir:=~/pod_maps/<run>
  ros2 launch pod_bringup pod.launch.py sensors:=false use_sim_time:=true   # with `ros2 bag play --clock`

Topics for the robot: /pod/odometry (odom -> base_link), TF map -> odom -> base_link, /pod/ready,
/pod/status, /diagnostics. The map is saved on shutdown (mapping) or with
`ros2 service call /pod_backend/save_map std_srvs/srv/Trigger`.
"""
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

ESTIMATORS = {
    # package, executable, node name, config file, odometry topic
    "lio": ("fast_lio", "fastlio_mapping", "fast_lio", "fast_lio_mid360s.yaml", "/Odometry"),
    "livo": ("fast_livo", "fastlivo_mapping", "laserMapping", "fast_livo2_mid360s.yaml", "/aft_mapped_to_init"),
}


def _truthy(v):
    return v.lower() in ("1", "true", "yes", "on")


def _setup(context):
    a = {k: v for k, v in context.launch_configurations.items()}
    bringup = get_package_share_directory("pod_bringup")
    sens = os.path.join(bringup, "config", "sensors")
    sim = _truthy(a["use_sim_time"])
    est = a["estimator"]
    if est not in ESTIMATORS:
        raise RuntimeError(f"estimator must be one of {list(ESTIMATORS)}")
    pkg, exe, name, cfg, odom_topic = ESTIMATORS[est]
    with open(os.path.join(bringup, "config", "robots", f"{a['mount']}.yaml")) as f:
        robot = yaml.safe_load(f)
    crop = _truthy(a["crop"])
    lidar_topic = "/livox/lidar_crop" if crop else "/livox/lidar"
    actions = [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory("pod_description"), "launch", "description.launch.py")),
            launch_arguments={"mount": a["mount"]}.items()),
    ]
    if _truthy(a["sensors"]):
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(bringup, "launch", "sensors.launch.py")),
            launch_arguments={"camera": a["camera"]}.items()))
    if crop:
        box = robot.get("crop_box", {})
        actions.append(Node(
            package="pod_odom_adapter", executable="cloud_crop", name="cloud_crop", output="screen",
            remappings=[("input", "/livox/lidar"), ("output", lidar_topic)],
            parameters=[{"use_sim_time": sim, "crop_frame": "pod_base",
                         "crop_min": [float(x) for x in box.get("min", [0, 0, 0])],
                         "crop_max": [float(x) for x in box.get("max", [0, 0, 0])]}]))
    est_params = [a["estimator_config"] or os.path.join(sens, cfg), {"use_sim_time": sim, "common.lid_topic": lidar_topic}]
    if est == "lio":
        est_params[1]["publish.dense_publish_en"] = True  # full scans for the back end
    if est == "livo":
        actions.append(Node(package="demo_nodes_cpp", executable="parameter_blackboard",
                            name="parameter_blackboard", output="log",
                            parameters=[os.path.join(sens, "d435i_ir1_640x480.yaml"), {"use_sim_time": sim}]))
    actions.append(Node(package=pkg, executable=exe, name=name, output="log", parameters=est_params))
    actions.append(Node(
        package="pod_odom_adapter", executable="odom_adapter", name="odom_adapter", output="screen",
        remappings=[("odom_in", odom_topic), ("imu", "/livox/imu")],
        parameters=[{"use_sim_time": sim, "imu_rate": _truthy(a["imu_rate_odom"])}]))
    if _truthy(a["backend"]):
        backend_params = {"use_sim_time": sim, "mode": a["mode"]}
        if a["map_dir"]:
            backend_params["map_dir"] = os.path.expanduser(a["map_dir"])
        if a["save_dir"]:
            backend_params["save_dir"] = os.path.expanduser(a["save_dir"])
        actions.append(Node(
            package="pod_backend", executable="backend", name="pod_backend", output="screen",
            remappings=[("odometry", "/pod/odometry"), ("cloud", "/cloud_registered")],
            parameters=[os.path.join(get_package_share_directory("pod_backend"), "config", "backend.yaml"),
                        backend_params]))
    actions.append(Node(
        package="pod_tools", executable="health_monitor", name="pod_health", output="screen",
        parameters=[{"use_sim_time": sim, "camera": _truthy(a["camera"]), "lidar_topic": "/livox/lidar"}]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("mount", default_value="handheld", description="config/robots/<mount>.yaml"),
        DeclareLaunchArgument("estimator", default_value="lio", description="lio (FAST-LIO2) | livo (FAST-LIVO2)"),
        DeclareLaunchArgument("estimator_config", default_value="", description="override the estimator yaml"),
        DeclareLaunchArgument("sensors", default_value="true", description="false for bag replay"),
        DeclareLaunchArgument("camera", default_value="true"),
        DeclareLaunchArgument("crop", default_value="true", description="remove the robot body from the scan"),
        DeclareLaunchArgument("backend", default_value="true"),
        DeclareLaunchArgument("mode", default_value="mapping", description="mapping | localization"),
        DeclareLaunchArgument("map_dir", default_value="", description="localization: saved map folder"),
        DeclareLaunchArgument("save_dir", default_value="", description="mapping: output folder ('' = ~/pod_maps/<date>)"),
        DeclareLaunchArgument("imu_rate_odom", default_value="false", description="also publish /pod/odometry_fast at IMU rate"),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        OpaqueFunction(function=_setup),
    ])
