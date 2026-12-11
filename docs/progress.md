# LVIO SLAM pod: progress log

Workspace: `/home/top/ws_livox` (ROS 2 Humble, Ubuntu 22.04, native build on the dev laptop:
Ryzen 7 7840HS, 16 threads, 14 GB RAM, RTX 4050).

## Answers to the plan's ASK USER / VERIFY items

| Item | Answer | Source |
|---|---|---|
| Camera model | **Intel RealSense D435i**, S/N 261222074311, FW 5.17.3.10, on USB 3.2 | `rs-enumerate-devices` |
| LiDAR model | **Livox Mid-360S** (SDK device type 35), S/N ARMCP8R0033664, IP 192.168.1.164 | SDK2 discovery reply |
| Inner M3/M2.5 standoffs (86 x 58 mm) | Jetson Orin Nano dev kit | `~/Documents/universal_mount/README.md` |
| Target computer | **Not decided** (Jetson or something else, user 2026-12-08). Keep the code portable x86/ARM; this laptop for development | user |
| LiDAR yaw (connector faces -x) | Confirmed: README says connector faces rear; Mid-360S manual: +X points away from connector; static accel in livox frame = (-0.342, 0.013, 0.940) g = exactly Ry(+20 deg) with yaw 0 | manual p.19, IMU |
| h_L (LiDAR origin above mounting face) | **47.0 mm**, on the body axis, hole pattern 48 x 36 centred on it | Mid-360S manual v1.0 p.16 |
| Mid-360(S) IMU position | (11.0, 23.29, -44.12) mm in O-XYZ, axes aligned. Same as Mid-360, so FAST-LIO `extrinsic_T: [-0.011, -0.02329, 0.04412]` holds | Mid-360S manual 3.5 |
| IMU units | Acceleration in **g** (norm 0.988 static). Must be scaled by 9.81 where the estimator does not | `/livox/imu` |
| D435i orientation | **Mounted upside down (rolled 180 deg about the viewing axis), as designed.** Upright, the USB-C port is on the camera's right (xacro `usb_plug` at camera -Y); flipped, it is on the robot's left, matching CAD `cam_usb = 1`. Confirmed from live IR and RGB frames (rotated 180 deg) | user, live images, xacro |
| camera_mount -> camera_link | (20.75, -17.5, 0) mm, roll 180 deg: rear face is 25.05 - 4.3 mm behind camera_link; camera_link is 17.5 mm to the camera's own left of the body centre = robot's right when flipped. Left IR optical centre at pod_base y = -23.5 mm. VERIFY rear M3 holes are centred on the body: with the flip, a vertical hole offset d moves the camera by 2d | realsense2_description `_d435.urdf.xacro` |
| Go2 mount | `T_base_link_pod` = (0.120, 0, 0.0955): go2_px 120 mm, rail top 85.5 mm + 10 mm plate. VERIFY | README |
| PTP | Mid-360S supports IEEE 1588-2008 PTP (UDP/IPv4) and GPS PPS. Host NIC (USB Ethernet `enx3cab7201c6f6`) has **no hardware timestamping**, `linuxptp` not installed, needs sudo. See Phase 1 | manual 3.5, `ethtool -T` |

## Phase 0: environment. PARTIAL (Docker image not built yet)
- Native Humble build on the dev laptop (all deps present: PCL 1.12, OpenCV 4.5.4, Eigen 3.4, GTSAM 4.1.1, Ceres 2.0, librealsense 2.57.7, realsense2_camera 4.57.7).
- **Build only with `src/pod_tools/scripts/safe_build.sh`** (colcon 1 worker, make -j2, stops the build if
  MemAvailable < 2 GB). Default colcon parallelism + `-j8` + a background docker build crashed the
  laptop on 2026-12-07. With the script, FAST-LIVO2 builds in ~70 s and MemAvailable stays above 8.4 GB.
- Pinned sources: `pod.repos` (vcs import). Local patches: `patches/`.
- Sophus: the ROS 2 FAST-LIVO2 port and its rpg_vikit need the **templated Sophus 1.22.10** (`sophus/se3.hpp`),
  not the plan's a621ff (that is for the ROS 1 code). Installed header-only to `deps/install` (no sudo).
- `docker/Dockerfile` + `.github/workflows/build.yml` written (throttled to -j2). The first image build
  was killed by the crash; not re-run yet (run it only when nothing else is building).

## Phase 1: drivers, network, time. PASS
Fixes needed to bring up the LiDAR:
1. The copied `MID360_config.json` had `#` comments (invalid JSON: "parse lidar type failed") and host IP 192.168.1.64; this PC is 192.168.1.50.
2. The sensor is a Mid-360**S**: the SDK only opens data sockets for LiDAR types listed in the config, so the `MID360` block never matched. Now `pod_bringup/config/sensors/MID360s_config.json` (`"Mid360s"` block, host 192.168.1.50).
3. Stale driver processes from killed launches keep the UDP ports. Use `src/pod_tools/scripts/stop_pod.sh`.

Without PTP the driver stamps each LiDAR/IMU packet with **host arrival time** (`pub_handler.cpp: GetEthPacketTimestamp`, time_type NoSync); per-point offsets inside a packet still come from the sensor, so deskew works.

`sync_check` (raw CDR header parsing; deserialising CustomMsg in Python distorted the numbers), 10 min run, 2026-12-07, pod static on desk:

| stream | Hz | gaps | latency mean / std / max |
|---|---|---|---|
| /livox/lidar | 10.00 | 0 / 6100 | 104.0 / 0.7 / 110.8 ms (= 100 ms frame + ~4 ms) |
| /livox/imu | 200.00 | 2 / 121999 (max dt 7.9 ms) | 0.33 / 0.27 / 6.1 ms |
| infra1 640x480 | 29.97 | 0 / 18287 | 35.3 / 0.6 / 39.5 ms |
| color 640x480 | 29.7 | 185 / 18097 (1 %) | 35.0 / 0.5 / 37.8 ms |

Driver crashes with SIGBUS on shutdown (exit -7); harmless.
RGB drops ~1 % even with `auto_exposure_priority` off; RGB is only for map colour, IR (used by LIVO) has no drops.

PTP (2026-12-07): `sudo src/pod_tools/scripts/start_ptp.sh` (linuxptp 3.1.1, software timestamping, host is
grand master). Verified with `pod_tools/src/livox_status.cpp` (SDK2 probe; stop the ROS driver first):
- LiDAR status push: `time_sync_type = 1` (PTP), `time_offset` between -37 us and +6 us, last sync < 1 s old.
- 1599/1599 IMU packets have `time_type = PTP`; host receive - sensor stamp = **0.175 +- 0.054 ms**. PASS.
- The sensor's own IMU stamps alternate ~4.3 / 5.7 ms (mean exactly 5.000 ms, std 0.71 ms). This is the
  Mid-360S firmware, not the network (it is in the raw packets). Harmless for FAST-LIO (uses real dt).
- LiDAR firmware: "DevType:Mid-360 FmVer:35010108 BuildTime:2025/06/09"; `hms_code` = [0x04010002, 0x04050002]
  (health codes, meaning unknown: VERIFY in the Livox HMS table).
- ptp4l must be running before/while recording bags.

## Phase 2: description and static TF. PASS
- `pod_tools/cad_extrinsics.py` builds all transforms; output in `pod_bringup/config/sensors/extrinsics.yaml` (`cad` section; `calibrated` empty).
  CAD numbers cross-checked against the STL exports: LiDAR plate n.p = 101.85 mm, bracket face n.p = 14.20 mm (plan point gives 14.17).
- `pod_description/urdf/pod.urdf.xacro` reads extrinsics.yaml and `config/robots/<robot>.yaml`; `check_urdf` OK.
- `level_check` (2 s static scan into pod_base with the CAD extrinsics, RANSAC planes), pod on a desk:
  - ceiling plane tilt 0.48 / 1.06 deg (two segments), walls 1.4 deg / 3.9 deg off vertical
  - IMU gravity in pod_base: pitch 0.0 deg, roll 0.75 deg (agrees with ceiling to ~0.5 deg)
  - no floor in view (desk). Repeated on the floor, see below.
- `level_check` with the pod **on the floor** (2026-12-07, run by the user): floor tilt **0.80 deg** (pitch -0.50,
  roll +0.62), floor height +7 mm, residual 3 mm, **PASS (< 1 deg)**; floor tilted 19.5 deg in the raw livox_frame
  (expect 20); wall 0.34 deg off vertical; ceiling 0.65 deg. `level_check` now fits the floor explicitly.
- Recurring "slanted plane" just above/behind the LiDAR: points at 0.3-0.5 m range (nearby person or furniture).
  FAST-LIO `blind` raised from 0.4 to 0.5 m, which removes 98 % of them.

Phase 2 update (2026-12-07): camera roll 180 deg added to `cad_extrinsics.py` (`CAM_ROLL_DEG`), extrinsics.yaml
regenerated, sanity check now also tests image orientation. Camera images are upside down by design;
this does not matter to FAST-LIVO2 as long as Rcl/Pcl include the roll (they do).

## Phase 3: LiDAR-inertial baseline. IN PROGRESS (needs the motion bags)
- FAST-LIO2 (`Ericsii/FAST_LIO_ROS2` 2fffc57) built; `pod_bringup/config/sensors/fast_lio_mid360s.yaml`
  (extrinsic from cad_extrinsics, online extrinsic estimation off, blind 0.5 m, voxel 0.3 m);
  `ros2 launch pod_bringup lio.launch.py`. FAST-LIO rescales g-unit acceleration itself (IMU_Processing.hpp:260).
- Live static test (desk, 30 s): 10 Hz odometry, 4 mm movement.
- Tooling, tested end to end on `bags/20261207_2230_static_desk_test` (25 s static, 9 mm drift):
  `record_bag.sh <name>` -> `run_lio_on_bag.sh <bag> lio` -> `results/<bag>/lio.tum` + drift table (`eval_drift`).
- Baseline results (FAST-LIO2, `run_lio_on_bag.sh <bag> lio`, return-to-start, 1 s still windows):

| bag | path m | drift m | drift % | dz m | yaw err deg | CPU (1 core) | RSS |
|---|---|---|---|---|---|---|---|
| 20261207_2308_office_loop | 61.0 | 0.112 | 0.18 | +0.003 | -1.27 | 28 % | 161 MB |

  (dz / yaw from the gravity-aligned trajectory.) Map: `results/20261207_2308_office_loop/lio_map_aligned_{top,oblique}.png`,
  PCD `lio_map_aligned.pcd` (700k pts, 5 cm voxels); 3D view: `ros2 launch pod_bringup view_map.launch.py map:=<abs path>`.
- **FAST-LIO's world frame (camera_init) is the start-up IMU frame, NOT gravity-aligned.** On the pod it is
  pitched 20 deg nose-down, so raw trajectories/maps are tilted ~20 deg (first read as a 3.5 m "climb";
  wrong). `gravity_align` levels results with the mean accel of the first 1 s (office_loop: 19.95 deg).
  `run_lio_on_bag.sh` now does this automatically. Phase 7 `pod_odom_adapter` must do the same for `odom`.
- Caveat: FAST-LIO keeps the whole map inside a 1000 m cube, so on a retraced or closing route it registers
  back onto the map it built at the start. Return-to-start drift is then optimistic (an implicit loop
  closure). Needed: a real loop (>= 100 m, no retracing), and for a fair odometry-only number also run with
  a short-memory local map (small `cube_side_length`/`det_range`) and report both.
- TODO: rest of the section 9 bag set (corridor, stairs, dark room, outdoor loop, fast motion).

## Phase 4: calibration. TARGETS READY (waiting for user: bracket lock, prints, board, recordings)
- `calibration/README.md`: what to print/build and how to record.
- AprilGrid 6x6 (Kalibr `kalibr_create_target_pdf`): 70 mm tags for A1, 34 mm for A3, with matching Kalibr YAMLs.
  Checked: all 36 tags detected (tag36h11, 2-bit border).
- FAST-Calib board 1400x1000 mm, 4 holes dia 240 mm, ArUco DICT_6X6_250 ids 1-4 at 200 mm
  (`pod_tools/scripts/make_fastcalib_target.py`): 1:1 PDF, A3 marker sheets, cut SVG.
  Checked: ids and positions decode correctly from the rendered PDF.

## Phase 5 (first test before calibration): FAST-LIVO2
- Port chosen: `Robotic-Developer-Road/FAST-LIVO2` (humble, 837b7bb) + `Robotic-Developer-Road/rpg_vikit` (4b7abc8).
  The VIS4ROB-lab and Rhymer-Lcy ports are forks of it with fisheye additions (not needed: D435i IR is pinhole).
  All three rescale g-unit acceleration (`acc * G / |mean_acc|`).
- Patch: vikit library paths were hard-coded as `../../install/...` (breaks under `src/third_party/`);
  replaced with `find_library` (`patches/fast_livo2_vikit_lib_path.patch`). Builds and links.

### First FAST-LIVO2 test, office_loop, CAD extrinsics + factory IR intrinsics (2026-12-07)
Files: `pod_bringup/config/sensors/fast_livo2_mid360s.yaml`, `d435i_ir1_640x480.yaml`, `launch/livo.launch.py`.
Run: `[SAVE_MAP=1] run_lio_on_bag.sh <bag> livo` (variants: `TAG=_x LAUNCH_ARGS="config:=..."`).
- Conventions checked in source: `p_cam = Rcl * p_lidar + Pcl` (vio.cpp), extrinsic_T/R as FAST-LIO, acc rescaled
  by |mean acc|. IR1 `image_rect_raw` is mono8 and rectified (pinhole, zero distortion), fx = fy = 387.02.
- `uav.gravity_align_en: false` so the world frame matches FAST-LIO and `gravity_align` levels both the same way.
- FAST-LIVO2 segfaults on shutdown (exit -11 after SIGINT); the run itself completes. Harmless for replay.

| variant | drift m (61 m route) | dz m | jitter rms mm | CPU % of 1 core | RSS after 130 s |
|---|---|---|---|---|---|
| FAST-LIO2 (baseline) | 0.112 | +0.003 | 5.8 | 28 | 161 MB |
| FAST-LIVO2 LIO only (`img_en 0`) | 0.119 | -0.001 | 5.6 | 66 | 235 MB |
| FAST-LIVO2, IR 30 Hz, run 1 | 0.133 | +0.003 | - | - | - |
| FAST-LIVO2, IR 30 Hz, run 2 | **22.0 (diverged)** | -3.5 | - | 120 | 1.1 GB |
| FAST-LIVO2, IR 7.5 Hz (x2 runs + final) | 0.092 / 0.127 / 0.123 | ~0 | 16.5 | 120 | 1.06 GB |

Findings:
- 30 Hz unsynced IR: diverged in 1 of 2 identical replays, right after the pod was put back on the floor
  (estimate flew off while FAST-LIO stayed put). Replay is not deterministic (callback timing decides how
  scans are cut at image times). Default now keeps every 4th image (upstream `hilti_en` flag) -> 7.5 Hz, stable 3/3.
- VIO currently makes the pose **noisier** (16.5 vs 5.8 mm jitter) and does not reduce drift: camera and LiDAR
  disagree a little. Expected with CAD extrinsics and no camera-IMU time offset; re-test after Phase 4.
- **Memory grows without bound with VIO** (~6.5 MB/s here): the visual map `feat_map` is never pruned and each
  feature holds a reference to its whole source image (`Feature::img_`). LIO-only memory is flat.
  Must be patched (prune visual voxels outside the local map / keep patches only) before long robot runs,
  especially on a Jetson-class target. TODO Phase 5.
- CPU: 1.2 cores on this PC (x86) with VIO, 0.66 core LIO only.

Conclusion for now: FAST-LIO2 stays the default front end; FAST-LIVO2 is re-evaluated after calibration and the
memory patch.

Follow-ups (2026-12-08):
- Patch `patches/fast_livo2_stamps_full_cloud.patch` (applied in the workspace and the Dockerfile):
  odometry and clouds were stamped with processing time `now()` (wrong TF times on a robot, and the
  back end could not pair scans with poses); now the update's measurement time. In LIVO mode
  `/cloud_registered` only had the camera-visible coloured points (and empty messages after LiDAR
  updates); now it carries the full deskewed scan segment like FAST-LIO, colour goes to `/cloud_registered_rgb`.
- `blind` 0.5 -> 0.2 m: with 0.5 m the full stack run jumped 26 deg in yaw when the pod was set on the
  floor (camera view entirely inside the blind radius -> no depth for occlusion checks). 0.2 m: 4/4 runs fine
  (drift 0.10-0.13 m, yaw -1.0..-1.3 deg, same as FAST-LIO). The crop box removes the operator instead.

## Phase 6: back end. WRITTEN, tested on office_loop (needs real_loop + corridor bags for the acceptance check)
`src/pod_backend` (C++, GTSAM 4.1.1 system, small_gicp v1.0.1 in third_party):
- Keyframes every 1 m / 10 deg from `/pod/odometry` + `/cloud_registered` (paired by stamp), stored in
  base_link at 0.1 m voxels.
- Loop candidates: Scan Context (20 rings x 60 sectors, 40 m, on the gravity-levelled keyframe; yaw convention
  checked by `sc_selftest`) + nearest old keyframe within 5 m in the graph estimate. Recent 20 s excluded.
- Check: small_gicp GICP (coarse 2 m, fine 0.5 m correspondences) against a +-5 keyframe submap, from the graph
  guess and the Scan Context yaw; accept if overlap >= 0.6 (neighbour within 0.3 m) and rmse <= 0.12 m and the
  correction <= max(2 m, 5 % of the path between the two keyframes).
- iSAM2: odometry between factors, Pose3AttitudeFactor gravity prior per keyframe, Cauchy loop factors.
  Publishes TF map -> odom (odometry stays smooth), `~/path`, `~/loops`, `~/map`, `/diagnostics`
  (keyframes, loops, LiDAR degeneracy = min/max eigenvalue of sum n n^T).
- Map folder (saved on exit or `ros2 service call /pod_backend/save_map std_srvs/srv/Trigger`):
  `keyframes/*.pcd`, `poses.tum`, `odom_poses.tum`, `loops.csv`, `map.pcd`, `info.yaml`.
- Localization mode (`mode:=localization map_dir:=...`): global relocalization by Scan Context + GICP (or
  `/initialpose`), then scan-to-map GICP every 1 s; lost after 5 failures -> global again.

Tests on office_loop (`src/pod_tools/scripts/run_pod_on_bag.sh <bag> [lio|livo]`):
- Mapping, FAST-LIO: 136 keyframes, 12 loops accepted (159 tried), every accepted loop moved the graph <= 2 cm.
  Back end: ~7 % of one core, 51 MB.
- **The 0.11 m "return-to-start drift" of this bag is placement, not drift**: the final scan registers onto the
  first one with a 1 cm correction (FAST-LIO still holds the start area in its map on a 61 m route, so it is
  consistent with it). Return-to-start numbers here are limited by how exactly the pod was put down.
  Drift has to come from real_loop (longer, no retracing) and a short-memory map run.
- Localization: map moved by a known transform (yaw 90 deg, t [5, -3, 0.2]); recovered
  t [5.003, -3.003, 0.201], yaw 89.98 deg; 196/196 tracking updates accepted, mean overlap 1.00.
  (Same bag as the map: a real test needs a second recording of the same place.)
- Not yet checked: no false loops on a repetitive corridor (corridor bag), loops across a long real loop.

## Phase 7: robot integration. WRITTEN, tested on office_loop replay (needs a robot)
- `pod_odom_adapter/odom_adapter`: waits until the pod is still (acc rel std < 2 %, gyro < 0.05 rad/s), then
  defines `odom` from gravity: z up, x = heading of base_link, origin = base_link at that moment.
  Publishes `/pod/odometry` (odom -> base_link, twist in base_link: linear from pose differences low-passed,
  angular from the gyro), TF odom -> base_link, static TF odom -> camera_init, `/pod/ready` (latched),
  optional `/pod/odometry_fast` at IMU rate (`imu_rate_odom:=true`).
  office_loop: "camera_init tilted 19.71 deg from gravity"; dz start->end -0.003 m without any post-processing.
- `pod_odom_adapter/cloud_crop`: removes points inside `crop_box` (pod_base, from `config/robots/<mount>.yaml`)
  from the CustomMsg, keeps per-point time. Handheld box re-sized from the bag: behind the tilted pod the
  LiDAR looks up, the operator is at z 0.15..1.0 m (old box stopped at 0.15 m and removed nothing).
- `pod_tools/health_monitor`: rates, staleness and latency of LiDAR, IMU, camera, odometry + ready flag + back end
  status -> `/diagnostics` and `/pod/status` (OK / DEGRADED / ERROR).
  Not included yet: estimator iteration counts / effective points (not published by the estimators).
- `pod_bringup/launch/pod.launch.py mount:=<robot> estimator:=lio|livo mode:=mapping|localization`.
- Portability (target computer not chosen): no `-march=native`, small_gicp with OpenMP, back end
  `num_threads: 2`; the Dockerfile builds the same on arm64.
- To do on a robot: Go2 mount numbers (VERIFY), crop box from a Go2 bag, compare `/pod/odometry` with the
  robot's own odometry (direction, scale) on straight lines and turns.
