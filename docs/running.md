# Running the pod

## Live: the whole stack

```bash
sudo src/pod_tools/scripts/start_ptp.sh          # terminal 1: PTP master for the LiDAR
source install/setup.bash                        # terminal 2: then one of the launches below
```

=== "Mapping, FAST-LIO2 (default)"

    ```bash
    ros2 launch pod_bringup pod.launch.py mount:=handheld
    ```

=== "Mapping, FAST-LIVO2"

    ```bash
    ros2 launch pod_bringup pod.launch.py mount:=handheld estimator:=livo
    ```

    Not recommended yet: uncalibrated, and its memory grows ~6.5 MB/s (see [known issues](roadmap.md)).

=== "Localization in a saved map"

    ```bash
    ros2 launch pod_bringup pod.launch.py mode:=localization map_dir:=~/pod_maps/<run>
    ```

    The back end relocalizes globally (Scan Context + GICP). If it cannot, give it a pose with
    RViz "2D Pose Estimate" (`/initialpose`).

!!! tip "Keep the pod still for about 2 s at start"
    The odom adapter estimates gravity from the first still IMU window. `/pod/ready` turns true once it has;
    do not use `/pod/odometry` before that.

The map is saved on shutdown to `~/pod_maps/<date_time>/` (or `save_dir:=...`), or at any time with:

```bash
ros2 service call /pod_backend/save_map std_srvs/srv/Trigger
```

A saved map folder contains `keyframes/*.pcd`, `poses.tum` (optimised), `odom_poses.tum` (raw odometry),
`loops.csv`, `map.pcd` and `info.yaml`.

### Launch arguments of `pod.launch.py`

| Argument | Values / meaning | Default |
|---|---|---|
| `mount` | `handheld`, `go2`, ... (`config/robots/<mount>.yaml`) | `handheld` |
| `estimator` | `lio` (FAST-LIO2), `livo` (FAST-LIVO2) | `lio` |
| `mode` | `mapping`, `localization` | `mapping` |
| `map_dir` | saved map folder to load (localization) | |
| `save_dir` | where to save the map (mapping) | `~/pod_maps/<date_time>` |
| `sensors` | `false` for bag replay | `true` |
| `camera` | start the D435i | `true` |
| `crop` | remove the robot body / operator from the scan | `true` |
| `backend` | start the back end | `true` |
| `use_sim_time` | `true` for bag replay | `false` |
| `estimator_config` | override the estimator YAML | |
| `imu_rate_odom` | also publish `/pod/odometry_fast` at IMU rate (not tested yet) | `false` |

## Sensors only, checks, recording

```bash
ros2 launch pod_bringup sensors.launch.py        # LiDAR + IMU + D435i IR/RGB
ros2 run pod_tools sync_check                    # rates, gaps, latency, relative offsets
ros2 run pod_tools level_check                   # pod on the floor: floor tilt/height in pod_base
ros2 launch pod_description description.launch.py mount:=handheld
src/pod_tools/scripts/record_bag.sh <name>       # -> bags/<date>_<name>/, then add a row to bags/README.md
src/pod_tools/scripts/stop_pod.sh                # kill stale drivers (they hold the Livox UDP ports)
```

!!! warning "Stale drivers"
    A Livox driver left running from an earlier session keeps the UDP ports, and a new driver then gets no
    data. Run `stop_pod.sh` before starting the sensors again.

How to record a useful bag: start and end on the same marked spot, start with 3 s still, and keep the same
bags to compare methods. The bag set the plan asks for is listed on [Test bags](bags.md).

## Bag replay and evaluation

Replays run on `ROS_DOMAIN_ID=77`, so they never mix with live sensors. Output goes to `results/<bag>/`.

```bash
# Front end only: TUM trajectory, gravity alignment, drift table, CPU/RAM. SAVE_MAP=1 also saves a map
SAVE_MAP=1 src/pod_tools/scripts/run_lio_on_bag.sh bags/<dir> lio     # or livo

# Variant runs with another config; outputs are named <method><TAG>
TAG=_x LAUNCH_ARGS="config:=/path/to.yaml" src/pod_tools/scripts/run_lio_on_bag.sh bags/<dir> lio

# Whole stack (crop, estimator, adapter, back end, health): saved map, loop-closed trajectory, drift
src/pod_tools/scripts/run_pod_on_bag.sh bags/<dir> lio                # or livo
```

CPU and memory of the estimator process are sampled from `/proc` during every replay and written to
`results/<bag>/<method>_usage.txt`.

## Looking at maps

```bash
# Open3D viewer, with the trajectory and the ceiling removed
ros2 run pod_tools view_pcd results/<bag>/lio_map_aligned.pcd --traj results/<bag>/lio_aligned.tum --no-ceiling
# Top and oblique PNG renders
ros2 run pod_tools map_render results/<bag>/lio_map_aligned.pcd --traj results/<bag>/lio_aligned.tum
# RViz
ros2 launch pod_bringup view_map.launch.py map:=<map.pcd>
```
