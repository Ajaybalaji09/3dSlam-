# LVIO SLAM pod: build plan for Claude Code

This file tells Claude Code how to build the software for a sensor pod that can be bolted onto any robot (or held in the hand) and gives tightly coupled LiDAR-visual-inertial odometry plus full 3D SLAM.

Hardware: Livox Mid-360 (3D LiDAR with built-in IMU) and an RGB-D camera (looks like an Intel RealSense D4xx, see section 2.3), on a 3D-printed base, tower and camera bracket. The CAD numbers below come from `base.step`, `tower.step` and `camera_bracket.step`.

## 0. How to work through this file

- Do the phases in section 8 in order. Each phase ends with an acceptance check. Do not start the next phase until the check passes, and record the result in `docs/progress.md`.
- Anything marked `ASK USER` needs an answer from Tahsin before you continue. Anything marked `VERIFY` is a value or API name taken from memory or from CAD that you must confirm against the real repo, datasheet or sensor before relying on it.
- Record every rosbag you use for testing in `bags/README.md` with date, place, motion type and what it is for. Re-use the same bags to compare methods.
- Prefer existing, maintained packages. Write new code only for the glue listed in section 6 (extrinsics generator, odometry adapter, back end, health monitor, tools).

## 1. Goal and what "done" means

The pod should:

1. Publish smooth odometry of the robot's `base_link` at IMU rate (about 200 Hz) and full state at LiDAR rate (10 Hz), with the standard ROS TF tree `map -> odom -> base_link`.
2. Fuse LiDAR, IMU and camera in one tightly coupled estimator, so it keeps working when either the LiDAR (long corridor, open field) or the camera (dark, blank wall) degrades.
3. Close loops and build a globally consistent, coloured point cloud map that can be saved and loaded again for localization.
4. Move between robots by changing one file: the robot's mount transform `T_base_link_pod`. Nothing else changes.

Done means:

- Return-to-start drift under 0.3% of path length on a 200 m indoor+outdoor walk without loop closure, and under 0.1 m with loop closure. (Starting targets. Adjust after the Phase 3 baseline.)
- No divergence on the test set in section 9 (corridor, stairs, dark room, fast handheld motion).
- Runs in real time on the target computer with at least 30% CPU headroom.
- `ros2 launch pod_bringup pod.launch.py mount:=<robot>` brings everything up from one command.

## 2. Hardware, frames and CAD-derived extrinsics

### 2.1 Pod frame

`pod_base` frame: origin at the centre of the bottom face of `base.step`, x forward (towards the camera), y left, z up. The STEP parts are already placed in this frame (units mm), so all numbers below are in it.

| Item | Value from CAD |
|---|---|
| Base outer size | 137.6 x 117.6 x 44 mm (x, y, z) |
| Robot mounting holes in base floor | 4 x Ø6.4 mm (M6 clearance) at (±57.5, ±37.5) mm, so a 115 x 75 mm pattern, counterbored from inside |
| Inner M3 standoff pattern | 4 holes at x = -45 / 13, y = -46 / 40 mm (58 x 86 mm). Probably for the compute board or a hub. `ASK USER` what goes here |
| Tower | Sits on the base at z = 44 mm, joined with 4 x M3 at (-58, ±48) and (62.5, ±40) mm |
| LiDAR plate (top of tower) | Tilted 20° nose-down: plate normal = (0.342, 0, 0.940). Top surface at n·p = 101.85 mm |
| LiDAR hole pattern on plate | 4 x M3 (Ø3.4) in a 48 x 36 mm rectangle. Centre of pattern on the plate surface: (20.79, 0.00, 100.82) mm |
| Camera bracket | Pivots on one M3 bolt along y at (19.8, y, 73.8) mm. Camera face normal = (0.985, 0, -0.174), so the camera looks forward and 10° down |
| Camera mounting holes | 2 x M3 (Ø3.4), 45 mm apart, at y = -28.5 and +16.5 mm. Centre point between them on the bracket face: (27.16, -6.00, 72.44) mm |

### 2.2 Frame tree

```
map
 └─ odom                      (published by pod_backend: loop-closure correction)
     └─ base_link             (published by pod_odom_adapter from LIVO output)
         └─ pod_mount         (static, robot-specific: config/robots/<robot>.yaml)
             └─ pod_base      (static, identity unless the adapter plate adds an offset)
                 ├─ lidar_mount    (static, CAD)
                 │   └─ livox_frame (static, Mid-360 datasheet: mount face -> point cloud origin)
                 │       └─ livox_imu (static, Mid-360 internal IMU)
                 └─ camera_mount   (static, CAD prior, replaced by calibration)
                     └─ camera_link -> camera_*_optical_frame (from realsense2_description)
```

In handheld mode `base_link == pod_base` (identity mount).

### 2.3 CAD priors (starting values only, calibration replaces them)

`T_pod_lidarmount`: translation (0.02079, 0.0, 0.10082) m, rotation = Ry(+20°) (roll 0, pitch +0.3491 rad, yaw 0).

`T_lidarmount_livox`: translation (0, 0, h_L) where h_L is the height of the Mid-360 point cloud origin above its mounting face. `VERIFY` h_L and any x/y offset from the dimension drawing in the Livox Mid-360 user manual (the manual marks the origin O on the drawing). Also `VERIFY` the hole pattern centre matches the Mid-360 body axis.

Yaw assumption: the Mid-360 connector faces -x (towards the cable holes in the back wall of the tower), so LiDAR +x points along pod +x. `ASK USER` to confirm by looking at the pod.

`T_livox_imu`: FAST-LIO's `mid360.yaml` uses `extrinsic_T: [-0.011, -0.02329, 0.04412]` with identity rotation (this is the LiDAR position in the IMU frame, FAST-LIO convention). Use the same in FAST-LIVO2. `VERIFY` the convention in the FAST-LIVO2 port you choose.

`T_pod_cameramount`: translation (0.02716, -0.006, 0.07244) m, rotation = Ry(+10°).

`T_cameramount_cameralink`: the mount point is the middle of the two rear M3 holes. Get the offset from that point to `camera_link` and the optical frames from `realsense2_description` (the xacro for the exact model) or from the RealSense D400 datasheet mechanical drawing. `VERIFY`.

Camera model: the bracket has 2 x M3 at 45 mm and is about 106 mm wide, and with the camera centred at y = -6 mm a 90 mm wide body (D435/D435i) fits inside the tower walls, while a 124 mm D455 would not. `ASK USER` which camera it is, because it changes the image source (section 4.2).

Write `pod_tools/scripts/cad_extrinsics.py` that builds all of these as 4x4 matrices from the numbers above, composes them, and prints the values in the formats needed by the URDF, FAST-LIO2 and FAST-LIVO2 (`extrinsic_T/R`, `Rcl/Pcl`). Never hand-compose rotations. Starting point:

```python
import numpy as np
from scipy.spatial.transform import Rotation as R

def T(t_m, rpy_deg=(0, 0, 0)):
    M = np.eye(4)
    M[:3, :3] = R.from_euler("xyz", rpy_deg, degrees=True).as_matrix()
    M[:3, 3] = t_m
    return M

T_pod_lidarmount = T([0.02079, 0.0, 0.10082], (0, 20, 0))
T_pod_cammount   = T([0.02716, -0.006, 0.07244], (0, 10, 0))
h_L = None  # VERIFY from Mid-360 drawing
# camera_link -> optical: standard ROS optical convention (z fwd, x right, y down)
T_link_optical = np.eye(4)
T_link_optical[:3, :3] = R.from_euler("xyz", [-90, 0, -90], degrees=True).as_matrix()
```

Sanity check for the script: with the pod sitting flat, a point on the floor 2 m ahead must have z close to 0 in `pod_base`, and the floor in a raw Mid-360 cloud must look tilted by 20°.

### 2.4 Hardware notes to raise with Tahsin

- The camera bracket hangs on a single M3 pivot. If it can rotate, every knock changes the camera extrinsic. Lock it with a second screw or pin (or glue) before calibrating, and add a witness mark so drift is visible.
- The Mid-360 minimum range is about 0.1 m, and the operator's body or the robot will show up in the cloud. Plan a crop box per robot (section 6.4).
- Check camera self-occlusion: the top plate overhangs the camera. A rough check (assuming a 25 mm deep D435 body) puts the top of the camera's vertical FOV close to the plate edge. Look at the first real images and mask any part of the pod that appears.

## 3. State of the art and choices

### 3.1 Odometry front end

| Method | Type | Notes for this pod |
|---|---|---|
| FAST-LIVO2 (HKU MARS, T-RO 2024) | Direct LiDAR + direct photometric, sequential-update ESIKF, shared voxel map | Strongest open-source LIVO on public benchmarks (about 0.044 m average ATE on 25 NTU-VIRAL / Hilti sequences, roughly 3x better than FAST-LIVO and FAST-LIO2, LVI-SAM fails on 9). Code is ROS 1. Community ROS 2 Humble ports exist, including ones with Mid-360 configs. No loop closure. GPL-2.0, commercial use needs a licence from the authors. |
| FAST-LIVO2 on resource-constrained platforms (RA-L 2025) | Same, plus degeneracy-aware adaptive visual updates | Use its ideas if the target computer is an ARM board and FAST-LIVO2 is too heavy. |
| Omni-LIVO (2025) | FAST-LIVO2 extended to several cameras | Only relevant if a second camera is added later. |
| LIR-LIVO (2025) | FAST-LIO2 + SuperPoint/LightGlue features with LiDAR depth | Better under bad lighting, needs a GPU. Good second candidate to benchmark. |
| R3LIVE, LVI-SAM | Older LIVO baselines | Beaten by FAST-LIVO2 on the same benchmarks. Skip. |
| OKVIS2-X (2025) | Keyframe VI SLAM with optional LiDAR, loop closure | Reported to beat FAST-LIVO2 on its benchmark. Worth one benchmark run, not the main path. |
| FAST-LIO2 / Point-LIO | LiDAR-inertial only | FAST-LIO2 is the Phase 3 baseline and the fallback when the camera is unusable. Point-LIO handles very aggressive motion and IMU saturation better. |
| GLIM (koide3) | LiDAR-IMU SLAM with GPU factor graph and global optimisation, ROS 2 | Reference SLAM system to compare the whole pipeline against. |

Decision: FAST-LIVO2 (a ROS 2 Humble port) as the main front end, FAST-LIO2 as baseline and fallback, LIR-LIVO and GLIM as benchmark comparisons only.

Known ROS 2 ports to evaluate (pick one in Phase 5, `VERIFY` each still builds):
- `Robotic-Developer-Road/FAST-LIVO2` (branch `humble`)
- `Rhymer-Lcy/FAST-LIVO2-ROS2-MID360-Fisheye` (Humble, has a Mid-360 config)
- `VIS4ROB-lab/FAST-LIVO2-ROS2` (Humble, Mid-360 + fisheye dataset config)
- Intel `open-edge-platform/edge-ai-suites` FAST-LIVO2 demo: a patch set porting FAST-LIVO2 to ROS 2 Jazzy and bringing up a Mid-360 with a RealSense D415, plus a change that removes about 30 ms of waiting per VIO update. This is the closest match to this pod; read its patches even if you use another port.

### 3.2 Back end (loop closure and global map)

FAST-LIVO2 has no loop closure, so build a separate keyframe pose graph (`pod_backend`):

- Keyframes every 1 m or 10° from the LIVO odometry, each storing the deskewed scan (body frame) and the image.
- Loop candidates from a LiDAR place descriptor: Scan Context++ first (simple, robust to the 360° FOV). STD (Stable Triangle Descriptor, HKU MARS) is the alternative if Scan Context gives too many false positives with the tilted Mid-360.
- Geometric check with GICP (`small_gicp`), accept only with good fitness and a reasonable overlap.
- GTSAM iSAM2 pose graph with robust (Cauchy or Huber) loop factors and a gravity prior.
- Publish the correction as `map -> odom`. Do not feed corrections back into the FAST-LIVO2 local map at first, so odometry stays smooth for control.
- Offline map refinement after a session with HBA (HKU MARS hierarchical bundle adjustment). `VERIFY` repo and ROS version.

Reference implementations to read before writing it: `FAST_LIO_SLAM` (Scan Context + GTSAM on FAST-LIO), its ROS 2 port `rohrschacht/FAST_LIO_SLAM_ros2`, and MOLA's `mola_mapper` / `mola_sm_loop_closure` (GTSAM back end with background loop closure on ROS 2).

### 3.3 Calibration tools

| What | Tool |
|---|---|
| IMU noise (Mid-360 IMU) | `allan_variance_ros`, 2 to 3 hours static |
| LiDAR-IMU | Use the known Mid-360 internal extrinsic (2.3). Optionally check with LI-Init (HKU MARS) |
| Camera intrinsics | RealSense factory intrinsics first, then Kalibr or OpenCV with a checkerboard/AprilGrid to confirm |
| LiDAR-camera extrinsic | FAST-Calib (HKU MARS, 2025): target with circular holes, needs no initial guess, tested on Mid-360, written for FAST-LIVO2. A ROS 2 port exists. Fallback: koide3 `direct_visual_lidar_calibration` (targetless) |
| Camera-IMU extrinsic and time offset | Kalibr `kalibr_calibrate_imu_camera` with the Mid-360 IMU (run Kalibr in a ROS 1 Docker image and convert bags) |

## 4. Sensors, drivers and time

### 4.1 LiDAR

- Driver: `livox_ros_driver2` (build with `./build.sh humble`). Use `msg_MID360_launch.py` so it publishes `livox_ros_driver2/msg/CustomMsg` with per-point time, which FAST-LIO2 and FAST-LIVO2 need for deskewing. Set `xfer_format: 1`.
- IMU at 200 Hz on `/livox/imu`. The Mid-360 reports acceleration in g. `VERIFY` that the chosen FAST-LIVO2 port rescales it (FAST-LIO does this during IMU init); if not, multiply by 9.81 in a small relay or in the code.
- Static network: host NIC and LiDAR on their own subnet, set IPs in `MID360_config.json`. Use a NIC with hardware timestamping if possible.

### 4.2 Camera

- Driver: `realsense-ros` (ROS 2 wrapper), with `enable_sync` and global time on.
- Image source for the photometric update depends on the model (`ASK USER`, section 2.3):
  - D435 / D435i: the RGB sensor is rolling shutter. FAST-LIVO2's direct photometric alignment assumes a global-shutter image, so feed it the left infrared stream instead (global shutter, mono), with the IR emitter turned off. The emitter's dot pattern stays fixed in the image as the camera moves and breaks photometric tracking. Use RGB only to colour the map, through the extra RGB-to-IR extrinsic from the factory calibration.
  - D455: the RGB sensor is global shutter, so it can feed FAST-LIVO2 directly.
- Fixed exposure or limited auto-exposure. FAST-LIVO2 estimates exposure time, but large auto-exposure jumps still hurt.
- Resolution 640x480 or 848x480 at 30 Hz is enough. Higher resolution costs CPU in the patch alignment.
- RealSense depth is optional. LiDAR depth drives the estimator. Use RealSense depth only for near-field obstacles or dense close-range mapping, and turn it off if USB bandwidth or CPU is short.

### 4.3 Time synchronisation

FAST-LIVO2 is sensitive to camera timing. Do this properly before tuning anything else:

1. LiDAR to host: run `ptp4l` (and `phc2sys`) on the host NIC as PTP master. The Mid-360 supports IEEE 1588 PTP. `VERIFY` in the Livox manual and check that LiDAR header stamps follow host time.
2. Camera to host: RealSense global time maps the device clock to host time. Expect a few ms of jitter and a fixed offset.
3. Estimate the fixed camera offset with Kalibr (camera-IMU) and put it in FAST-LIVO2's image time offset parameter. Re-check it if the USB port, cable or driver changes.
4. Upgrade path if residual jitter is too high: hardware trigger. The D4xx supports external sync (genlock) on its sync connector for depth/IR frames. A small MCU locked to PTP/PPS can trigger it. `VERIFY` firmware support and whether the RGB stream follows the trigger on your model.
5. Write `pod_tools/sync_check`: logs the stamp of each LiDAR scan, IMU sample and image against arrival time, and reports rate, gaps and offset jitter. Run it in every phase.

## 5. Software stack

- Ubuntu 22.04 + ROS 2 Humble (most FAST-LIVO2 ports target Humble). Use Docker with a dev container so the same image runs on the laptop and the robot computer.
- Pinned dependencies for FAST-LIVO2: Sophus at the non-templated commit `a621ff`, the `xuankuzcr/rpg_vikit` fork (a ROS 2 compatible version for the chosen port), PCL ≥ 1.8, Eigen ≥ 3.3.4, OpenCV ≥ 4.2.
- Back end: GTSAM 4.2, `small_gicp`, a Scan Context++ implementation.
- Evaluation: `evo`, `rosbag2` with MCAP.

Target computer: `ASK USER` (x86 mini PC, Jetson Orin, or something on the 58 x 86 mm standoffs). If it is a Jetson, budget for FAST-LIVO2 on the CPU only and expect to use the resource-constrained variant's settings.

Workspace layout:

```
pod_ws/src/
  third_party/            # git submodules, pinned commits
    livox_ros_driver2/
    realsense-ros/
    fast_livo2_ros2/      # chosen port
    rpg_vikit/
    FAST_LIO_ROS2/        # Ericsii/FAST_LIO_ROS2, baseline
    small_gicp/
  pod_description/        # URDF/xacro, STL meshes exported from the STEP files
  pod_bringup/            # launch files, config/sensors/*.yaml, config/robots/*.yaml
  pod_odom_adapter/       # LIVO output -> base_link odometry + TF
  pod_backend/            # keyframes, loop closure, map save/load, relocalization
  pod_tools/              # cad_extrinsics.py, sync_check, bag scripts, eval scripts
docs/progress.md
bags/README.md
```

## 6. Glue code to write

### 6.1 `pod_description`

- Export STL meshes from the three STEP files with OCP (`pip install cadquery-ocp`), keeping the assembly frame so the meshes sit correctly with an identity origin in `pod_base`.
- `pod.urdf.xacro` with the frames in 2.2. Read extrinsics from one YAML (`config/sensors/extrinsics.yaml`) produced by `cad_extrinsics.py` and later overwritten by calibration results. Keep CAD and calibrated values side by side in that file.

### 6.2 `pod_odom_adapter`

FAST-LIVO2 estimates the IMU pose in its own world frame (`camera_init`, gravity-aligned at start). The adapter:

- Takes LIVO odometry (10 Hz) and IMU-propagated odometry (200 Hz, if the port publishes it; otherwise propagate with the IMU here).
- Converts to the robot: `T_odom_baselink = T_odom_imu * inv(T_baselink_imu)`, with `T_baselink_imu` from TF.
- Publishes `nav_msgs/Odometry` on `/pod/odometry` (frame `odom`, child `base_link`) with covariance, and the TF `odom -> base_link`.
- Rotates velocities into `base_link`, so robots get correct body-frame twist.
- Handles start-up: the robot must stay still about 2 s for IMU init. Publish a `ready` flag and refuse to output until init is done.

### 6.3 `pod_backend`

As in 3.2. Plus:
- Map saving: global PCD (coloured), keyframe poses, descriptors, all in one folder.
- Localization mode: load a saved map, relocalize globally with the descriptor plus GICP, then keep `map -> odom` updated with scan-to-map GICP at about 1 Hz.

### 6.4 Robot configs

`config/robots/<robot>.yaml` holds only:
- `T_base_link_pod` (x, y, z, roll, pitch, yaw), measured from the robot's CAD or adapter plate.
- A crop box (in `pod_base`) that removes the robot's own body from the cloud.
- Optional: wheel odometry topic, if the back end should add it as a factor later.

Ship `handheld.yaml` (identity, crop box for the operator behind the pod) as the first one.

### 6.5 Health monitor

Publish `diagnostic_msgs` with: sensor rates, sync offsets, LIVO iteration count and number of effective LiDAR points and visual patches, a LiDAR degeneracy measure (smallest eigenvalue of the point-to-plane Hessian), and a `degraded` state when either modality drops out.

## 7. Architecture

```mermaid
flowchart LR
  L[Mid-360 driver\nCustomMsg 10 Hz] --> F
  I[Mid-360 IMU\n200 Hz] --> F
  C[RealSense\nIR-left or RGB 30 Hz] --> F
  F[FAST-LIVO2\nESIKF: IMU predict,\nLiDAR update, then\nphotometric update] --> A[pod_odom_adapter\nodom -> base_link]
  F --> K[pod_backend\nkeyframes, Scan Context++,\nGICP check, iSAM2]
  K --> M[map -> odom TF\nglobal coloured map]
  A --> R[Robot: nav stack,\ncontrollers]
  M --> R
  P[ptp4l / phc2sys] -.time.-> L
  H[health monitor] -.-> R
```

## 8. Build phases

### Phase 0: environment
Docker image with ROS 2 Humble and all pinned dependencies. CI job that builds the workspace.
Check: `colcon build` passes from a clean clone.

### Phase 1: drivers, network, time
Bring up `livox_ros_driver2` and `realsense-ros`, set up PTP, write `sync_check`.
Check: `/livox/lidar` 10 Hz, `/livox/imu` 200 Hz, camera 30 Hz with no gaps over 10 minutes. `ptp4l` offset steady in the sub-microsecond to microsecond range. LiDAR and IMU stamps within 1 ms of host arrival minus transport delay.

### Phase 2: description and static TF
URDF from CAD, `cad_extrinsics.py`, meshes.
Check: in RViz the cloud lines up with the pod mesh; with the pod on a flat floor the floor plane in `pod_base` is level to within 1°; a wall in front appears vertical.

### Phase 3: LiDAR-inertial baseline
FAST-LIO2 (`Ericsii/FAST_LIO_ROS2`) with the Mid-360 config and the CAD/IMU extrinsics.
Record the standard bag set (section 9). Measure return-to-start drift.
Check: drift numbers written to `docs/progress.md`. This is the bar FAST-LIVO2 has to beat.

### Phase 4: calibration
Lock the camera bracket. Allan variance, camera intrinsics, FAST-Calib LiDAR-camera, Kalibr camera-IMU with time offset.
Check: LiDAR points projected into the image line up with edges to within 1 to 2 px across the whole image; Kalibr reprojection error under 0.3 px; calibrated extrinsic within a few mm and about 1° of the CAD prior (a larger gap means a frame or sign error, so find it before going on).

### Phase 5: FAST-LIVO2
Build the chosen ROS 2 port. Create `config/sensors/fast_livo2_mid360.yaml` starting from the port's Mid-360 config. Settings to set and check (`VERIFY` the exact names in the port's YAML):
- topics: LiDAR, IMU, image
- `lidar_type` for Livox, `scan_line: 4` (as FAST-LIO uses for Mid-360), `blind` 0.3 to 0.5 m
- LiDAR-IMU extrinsic (`extrinsic_T`, `extrinsic_R`), camera-LiDAR extrinsic (`Rcl`, `Pcl`); `VERIFY` direction (LiDAR to camera vs camera to LiDAR) in the code before filling them
- image time offset from Kalibr, exposure estimation on
- camera intrinsics file (pinhole + distortion of the stream actually used)
- voxel size about 0.5 m outdoors, 0.2 to 0.3 m indoors; local map sliding on for long runs
- IMU noise from Allan variance as a start, then inflate (real motion is never as clean as a static test)
Run on the same bags as Phase 3.
Check: FAST-LIVO2 beats FAST-LIO2 on drift on the full bag set and does not diverge on the corridor and dark-room bags. If it diverges in the dark, check that the visual update backs off (high photometric error should down-weight it) and that it falls back to LIO.

### Phase 6: back end
Build `pod_backend`, map save/load and localization mode.
Check: on a loop bag, loop closures are detected at every revisit, no false loops on the corridor bag (repetitive structure), and final return-to-start error under 0.1 m.

### Phase 7: robot integration
`pod_odom_adapter`, robot configs, single launch file, health monitor.
Check: mount on one real robot, drive a loop, confirm `/pod/odometry` in `base_link` matches the robot's wheel odometry direction and scale on straight lines and turns, and that the nav stack (if any) can use it.

### Phase 8: evaluation and hardening
Run all bags, write a results table (ATE/RPE with `evo` where ground truth exists, return-to-start drift otherwise, CPU and memory). Benchmark LIR-LIVO and GLIM on the same bags for comparison. Fix the worst failure case, then repeat.

## 9. Test bag set

Record each with the pod handheld and, later, on a robot. Start and end at the same marked spot, start with 3 s still.

1. Indoor office loop, normal walking, about 100 m.
2. Long featureless corridor (LiDAR degenerate).
3. Stairs between two floors.
4. Dark or very dim room (visual degenerate) with the lights switched off partway through.
5. Outdoor campus loop, about 300 m, mixed open and built areas.
6. Fast handheld shaking and quick turns.
7. Robot run with vibration (once Phase 7 starts).

## 10. Common failure causes to check first

- Wrong extrinsic direction or a rotation built in the wrong order. The 20° LiDAR tilt makes sign errors obvious in Phase 2, so check them there.
- Camera time offset. Symptom: visual residuals grow with rotation speed. Re-run Kalibr or check global time is on.
- Rolling-shutter RGB fed to the photometric update (D435). Symptom: fine when slow, drifts on fast turns.
- IR emitter left on when using the IR stream.
- IMU acceleration in g not rescaled. Symptom: gravity estimate wrong at init, immediate drift.
- Robot body or operator in the cloud. Symptom: drift that follows the robot. Fix the crop box and `blind`.
- Starting while moving. Symptom: bad gravity alignment. Wait for the `ready` flag.
