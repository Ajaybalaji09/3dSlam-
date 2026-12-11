# Robot integration

## What the robot receives

| Topic / TF | Type | Content |
|---|---|---|
| `/pod/odometry` | `nav_msgs/Odometry` | frame `odom`, child `base_link`; pose gravity-levelled, twist in `base_link`, with covariance |
| TF `odom -> base_link` | | from `odom_adapter` |
| TF `map -> odom` | | from `pod_backend` (loop-closed in mapping, map-referenced in localization) |
| `/pod/ready` | `std_msgs/Bool`, latched | `true` once gravity is known and odometry is valid |
| `/pod/status` | `std_msgs/String` | `OK` / `DEGRADED` / `ERROR` (see [health monitor](architecture.md#pod_toolshealth_monitor)) |
| `/diagnostics` | `diagnostic_msgs/DiagnosticArray` | per-stream rate, age, latency; back end keyframes, loops, degeneracy, localized |
| `/pod_backend/path` | `nav_msgs/Path` | optimised keyframe poses |
| `/pod_backend/loops` | `visualization_msgs/Marker` | accepted loop edges |
| `/pod_backend/map` | `sensor_msgs/PointCloud2` | global map (every 10 s) |
| `/pod/odometry_fast` | `nav_msgs/Odometry` | optional, IMU rate (`imu_rate_odom:=true`, not tested yet) |

!!! warning "Use `/pod/status` as an interlock"
    When it reads `ERROR`, LiDAR, IMU or odometry is missing or stale. A robot should stop trusting
    `/pod/odometry` and fall back to its own odometry or stop.

## Mount files

Each robot has a file `src/pod_bringup/config/robots/<mount>.yaml`, selected with `mount:=<mount>`:

```yaml
# Pose of the pod's pod_base frame in the robot's base_link (m, rad)
T_base_link_pod: {x: 0.120, y: 0.0, z: 0.0955, roll: 0.0, pitch: 0.0, yaw: 0.0}

# Points inside this box (pod_base frame, m) are removed before odometry
crop_box:
  min: [-0.50, -0.20, -0.45]
  max: [ 0.30,  0.20,  0.00]

# Optional wheel odometry topic for a later back-end factor ("" = none)
wheel_odom_topic: ""
```

| Mount | State |
|---|---|
| `handheld` | `base_link == pod_base`. Crop box sized from the office_loop bag: it catches 60 % of the operator's points behind the pod and removes 0.9 % of all points |
| `go2` | Unitree Go2 EDU slide plate. `x` and `z` come from the mount drawings and are marked **VERIFY**; the crop box must be checked on the first Go2 bag |

## Adding a new robot

1. Copy `go2.yaml` to `<robot>.yaml`.
2. Measure `T_base_link_pod` from the robot's `base_link` origin to the pod's `pod_base`.
3. Check the transform in RViz: `ros2 launch pod_description description.launch.py mount:=<robot>`.
4. Record a short bag on the robot, replay it with `crop:=true`, and adjust `crop_box` until no robot
   body points remain. `cloud_crop` logs the removed percentage every 100 scans.
5. Compare `/pod/odometry` with the robot's own odometry on a straight drive and a turn in place.

## Portability

The robot computer is not chosen yet, so:

- no `-march=native`, no x86-only dependencies (small_gicp is built with OpenMP only)
- the back end runs on 2 threads (`num_threads` in `backend.yaml`)
- every replay records CPU and RAM per process, so the numbers in [Results](results.md) can be compared
  against a candidate computer
