# LVIO SLAM pod

Software for a LiDAR-visual-inertial SLAM sensor pod: **Livox Mid-360S** (tilted 20° nose-down, built-in IMU)
and **Intel RealSense D435i** (mounted upside down, IR stream for VIO), on ROS 2 Humble.
It runs handheld or mounted on a robot (`config/robots/<mount>.yaml`). The robot gets gravity-levelled
odometry in `base_link`, TF `map -> odom -> base_link`, a saved map, and a localization mode.

- **Documentation site:** built from `docs/` with MkDocs and published to GitHub Pages by
  `.github/workflows/docs.yml`. Local preview: `pip install -r docs/requirements.txt && mkdocs serve`
- Build plan: [`LVIO_SLAM_POD_PLAN.md`](LVIO_SLAM_POD_PLAN.md) (phases 0-8 with acceptance checks)
- Detailed log, measurements and decisions: [`docs/progress.md`](docs/progress.md)
- Recorded test bags: [`bags/README.md`](bags/README.md)
- Calibration targets and procedure: [`calibration/README.md`](calibration/README.md)

## Status (2026-12-08)

| Phase | Status | Notes |
|---|---|---|
| 0 Environment | partial | Native build works. `docker/Dockerfile` and CI are written, but the image has not been built yet |
| 1 Drivers, network, PTP | **PASS** | 10 min run: LiDAR 10 Hz with 0 gaps, IMU 200 Hz, IR 30 Hz with 0 gaps. PTP offset ~0.18 ms |
| 2 URDF / CAD extrinsics | **PASS** | Floor check: tilt 0.80°, height +7 mm |
| 3 FAST-LIO2 baseline | in progress | office_loop: 61 m. Needs the motion bags (real loop, corridor, stairs, dark, fast, outdoor) |
| 4 Calibration | targets ready | Waiting for: locked camera bracket, prints, FAST-Calib board, recordings |
| 5 FAST-LIVO2 | first test done | Runs and is stable after config fixes. Not better than FAST-LIO yet (uncalibrated). Visual-map memory grows without bound |
| 6 Back end | written, tested on replay | Loop closure, map save/load and localization work on office_loop. Needs real_loop and corridor bags |
| 7 Robot integration | written, tested on replay | Odom adapter, crop filter, health monitor and one launch file. Needs a robot |
| 8 Evaluation | not started | |

The target computer is not chosen yet (Jetson or something else). The code avoids `-march=native` and
x86-only dependencies, and every test reports CPU and RAM use.

### Results so far (office_loop bag: 61 m, 132 s, handheld, out-and-back route)

| Front end | Return-to-start error | CPU (% of one core, x86 laptop) | RAM |
|---|---|---|---|
| FAST-LIO2 | 0.112 m, yaw −1.3° | 28 % | 161 MB |
| FAST-LIVO2, LiDAR only | 0.119 m | 66 % | 235 MB |
| FAST-LIVO2, IR camera at 7.5 Hz | 0.10–0.13 m, yaw about −1.1° | 125 % | ~1.1 GB after 2 min, still growing |
| Back end (pod_backend) | 12 loops accepted, each correcting ≤ 2 cm | 7 % | 51 MB |

**Caution:** this bag cannot measure drift. The final scan lines up with the first one to within 1 cm, so the
~0.11 m "error" is how far from the start mark the pod was set down. A true loop of 100 m or more is needed.

Localization test: the saved map was moved by a known transform (yaw 90°, translation [5, −3, 0.2] m).
The back end recovered [5.003, −3.003, 0.201] m, yaw 89.98°.

## Hardware and frames

```
base_link -> pod_mount (robot yaml) -> pod_base -> lidar_mount -> livox_frame -> livox_imu
                                                 -> camera_mount -> camera_link (D435i, roll 180°)
map -> odom -> base_link        (pod_backend, pod_odom_adapter)
odom -> camera_init             (estimator world frame = IMU frame at start-up, tilted 20°)
```

- LiDAR: Mid-360S (SDK device type 35, needs the `"Mid360s"` config block). IP 192.168.1.164, host 192.168.1.50.
  The host is PTP master on `enx3cab7201c6f6`.
- IMU: the Livox IMU. Acceleration is in **g**; both estimators rescale it.
- Camera: the D435i left IR stream (global shutter, emitter off) at 640x480, 30 Hz. RGB is only used to colour the map.
- Extrinsics: `src/pod_bringup/config/sensors/extrinsics.yaml`, generated from CAD by
  `ros2 run pod_tools cad_extrinsics --write`. Calibrated values will replace these in Phase 4.

## Repository layout

```
LVIO_SLAM_POD_PLAN.md   build plan
pod.repos               pinned third-party sources (vcs import --recursive src < pod.repos)
patches/                local patches for third-party code (applied in the Dockerfile too)
docker/                 Dockerfile (ros:humble-perception, everything built with -j2)
deps/                   Sophus 1.22.10, installed header-only (COLCON_IGNORE)
mkdocs.yml, docs/       documentation site; docs/progress.md is the phase-by-phase log
bags/                   test bags + README table
results/<bag>/          trajectories (TUM), maps (PCD), rendered images, logs
print/                  STL files of the 3D-printed mount parts (print/README.md)
calibration/            AprilGrid and FAST-Calib targets (PDF/SVG/YAML) + procedure
src/
  pod_bringup/          launch files (sensors, lio, livo, pod, view_map); sensor and robot configs
  pod_description/      URDF/xacro with meshes from the CAD; joints read from extrinsics.yaml
  pod_odom_adapter/     odom_adapter (estimator -> gravity-levelled odom/base_link), cloud_crop
  pod_backend/          keyframes, Scan Context, small_gicp check, GTSAM iSAM2, map save/load, localization
  pod_tools/            sync_check, level_check, cad_extrinsics, health_monitor, map/eval tools, scripts/
  livox_ros_driver2/    Livox ROS 2 driver
  third_party/          FAST_LIO_ROS2, FAST-LIVO2 (patched), rpg_vikit, small_gicp
```

## Build

Prerequisites (Ubuntu 22.04, ROS 2 Humble):
- Livox-SDK2 at c0796f0, plus PCL, OpenCV, Eigen, GTSAM 4.1, librealsense and `realsense2_camera`.
- `demo_nodes_cpp` and OpenMP.

See `docker/Dockerfile` for the exact list.

```bash
cd ~/ws_livox
vcs import --recursive src < pod.repos         # fresh checkout only; --recursive fetches ikd-Tree
git -C src/third_party/FAST-LIVO2 apply ../../../patches/fast_livo2_vikit_lib_path.patch
git -C src/third_party/FAST-LIVO2 apply ../../../patches/fast_livo2_stamps_full_cloud.patch
src/pod_tools/scripts/safe_build.sh            # all packages
src/pod_tools/scripts/safe_build.sh --packages-select pod_backend   # one package
source install/setup.bash
```

**Always build with `safe_build.sh`.** It runs colcon with 1 worker and `make -j2`, and stops the build if
free memory drops below 2 GB. Default colcon parallelism once ran this 14 GB laptop out of RAM and swap,
and the PC crashed. Never run two heavy builds at once.

## Run

### Live, whole stack

```bash
sudo src/pod_tools/scripts/start_ptp.sh          # terminal 1: PTP master for the LiDAR
source install/setup.bash
ros2 launch pod_bringup pod.launch.py mount:=handheld                  # mapping with FAST-LIO2
ros2 launch pod_bringup pod.launch.py mount:=handheld estimator:=livo  # FAST-LIVO2 front end
ros2 launch pod_bringup pod.launch.py mode:=localization map_dir:=~/pod_maps/<run>
```

Keep the pod still for about 2 s at start: `/pod/ready` turns true once gravity is known. The map is saved on
shutdown to `~/pod_maps/<date_time>/` (set the folder with `save_dir:=...`), or at any time with:

```bash
ros2 service call /pod_backend/save_map std_srvs/srv/Trigger
```

Outputs for the robot:

| Topic / TF | Content |
|---|---|
| `/pod/odometry` | `nav_msgs/Odometry`, frame `odom`, child `base_link`, twist in `base_link` |
| TF `odom -> base_link`, `map -> odom` | from the odom adapter and the back end |
| `/pod/ready` | `std_msgs/Bool` (latched): odometry valid |
| `/pod/status`, `/diagnostics` | OK / DEGRADED / ERROR, per-sensor rates, latency, back end state |
| `/pod_backend/path`, `/pod_backend/loops`, `/pod_backend/map` | optimised keyframes, loop edges, global map |
| `/pod/odometry_fast` | optional, at IMU rate (`imu_rate_odom:=true`; not tested yet) |

Launch arguments of `pod.launch.py`:

| Argument | Values / meaning | Default |
|---|---|---|
| `mount` | `handheld`, `go2`, ... (`config/robots/<mount>.yaml`) | `handheld` |
| `estimator` | `lio`, `livo` | `lio` |
| `mode` | `mapping`, `localization` | `mapping` |
| `map_dir` | saved map folder to load (localization) | |
| `save_dir` | where to save the map (mapping) | `~/pod_maps/<date_time>` |
| `sensors` | `false` for bag replay | `true` |
| `camera` | start the D435i | `true` |
| `crop` | remove the robot body from the scan | `true` |
| `backend` | start the back end | `true` |
| `use_sim_time` | `true` for bag replay | `false` |
| `estimator_config` | override the estimator YAML | |
| `imu_rate_odom` | also publish `/pod/odometry_fast` | `false` |

### Sensors only, checks, recording

```bash
ros2 launch pod_bringup sensors.launch.py        # LiDAR + IMU + D435i IR/RGB
ros2 run pod_tools sync_check                    # rates, gaps, latency, relative offsets
ros2 run pod_tools level_check                   # pod on the floor: floor tilt/height in pod_base
ros2 launch pod_description description.launch.py mount:=handheld
src/pod_tools/scripts/record_bag.sh <name>       # -> bags/<date>_<name>/, then add a row to bags/README.md
src/pod_tools/scripts/stop_pod.sh                # kill stale drivers (they hold the Livox UDP ports)
```

### Bag replay and evaluation

Replays run on `ROS_DOMAIN_ID=77`, so they do not mix with live sensors. Output goes to `results/<bag>/`.

```bash
# Front end only: TUM trajectory, gravity alignment, drift table, CPU/RAM; SAVE_MAP=1 also saves a map
SAVE_MAP=1 src/pod_tools/scripts/run_lio_on_bag.sh bags/<dir> lio     # or livo
# Variant runs: TAG=_x LAUNCH_ARGS="config:=/path/to.yaml" run_lio_on_bag.sh ...

# Whole stack (crop, estimator, adapter, back end, health): saved map, loop-closed trajectory, drift
src/pod_tools/scripts/run_pod_on_bag.sh bags/<dir> lio                # or livo
```

### Looking at maps

```bash
ros2 run pod_tools view_pcd results/<bag>/lio_map_aligned.pcd --traj results/<bag>/lio_aligned.tum --no-ceiling
ros2 run pod_tools map_render results/<bag>/lio_map_aligned.pcd --traj results/<bag>/lio_aligned.tum   # PNGs
ros2 launch pod_bringup view_map.launch.py map:=<map.pcd>                                             # RViz
```

## Configuration

| File | Content |
|---|---|
| `src/pod_bringup/config/sensors/MID360s_config.json` | Livox driver (IPs, `Mid360s` block) |
| `src/pod_bringup/config/sensors/extrinsics.yaml` | CAD and calibrated extrinsics (`use: cad`) |
| `src/pod_bringup/config/sensors/fast_lio_mid360s.yaml` | FAST-LIO2 (blind 0.5 m, 0.3 m voxels) |
| `src/pod_bringup/config/sensors/fast_livo2_mid360s.yaml` | FAST-LIVO2 (IR camera at 7.5 Hz via `hilti_en`, blind 0.2 m, CAD Rcl/Pcl) |
| `src/pod_bringup/config/sensors/d435i_ir1_640x480.yaml` | IR intrinsics (factory, rectified pinhole) |
| `src/pod_bringup/config/robots/<mount>.yaml` | `T_base_link_pod` and the crop box (in `pod_base`) |
| `src/pod_backend/config/backend.yaml` | keyframe spacing, loop thresholds, noise, localization settings |

## Patches to third-party code (`patches/`)

- `fast_livo2_vikit_lib_path.patch`: the vikit library paths were hard-coded and broke under `src/third_party/`.
- `fast_livo2_stamps_full_cloud.patch` fixes two problems:
  - Odometry and clouds were stamped with processing time (`now()`); they now carry the measurement time.
  - `/cloud_registered` now carries the full scan segment, as in FAST-LIO. The coloured, camera-only points
    moved to `/cloud_registered_rgb`.

## Known issues / next steps

- **FAST-LIVO2 memory grows without bound** (about 6.5 MB/s): the visual map is never pruned, and every
  feature keeps its whole image. It must be patched before long runs or a small target computer.
- FAST-LIVO2 at 30 Hz unsynced IR was unstable. It needs ~10 Hz (now 7.5 Hz) and calibration
  (extrinsics + camera time offset) before VIO helps.
- Needed bags: real_loop (≥ 100 m, no retracing), corridor (false loops), stairs, dark room, fast motion,
  outdoor, and a second session in the same place (localization).
- Calibration (Phase 4): lock the camera bracket, 2-3 h IMU static run, Kalibr camera-IMU, FAST-Calib LiDAR-camera.
- Robot: Go2 mount numbers (VERIFY), a crop box from a Go2 bag, and `/pod/odometry` compared with robot odometry.
- Docker image build, CI, Phase 8 benchmarks (LIR-LIVO, GLIM).
- Health monitor does not yet show estimator internals (effective points, iterations): they are not published.
