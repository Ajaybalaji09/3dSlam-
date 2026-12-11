# Architecture

## Data flow

```mermaid
flowchart TB
  PTP["ptp4l / phc2sys<br/>(host is PTP master)"] -. time .-> L
  L["livox_ros_driver2<br/>/livox/lidar 10 Hz"] --> CROP["cloud_crop<br/>/livox/lidar_crop"]
  I["Livox IMU<br/>/livox/imu 200 Hz"]
  C["realsense2_camera<br/>IR left, 30 Hz"]
  CROP --> EST["Front end<br/>FAST-LIO2 (default) or FAST-LIVO2"]
  I --> EST
  C -. "livo only, 7.5 Hz" .-> EST
  EST -- "odometry in camera_init" --> AD["odom_adapter<br/>gravity levelling, imu to base_link"]
  I --> AD
  AD -- "/pod/odometry" --> BE["pod_backend<br/>keyframes, Scan Context,<br/>GICP check, iSAM2"]
  EST -- "/cloud_registered" --> BE
  AD -- "/pod/odometry<br/>TF odom to base_link" --> R["Robot<br/>nav stack, controllers"]
  BE -- "TF map to odom<br/>map, path, loops" --> R
  HM["health_monitor<br/>watches sensors, odometry, back end"] -- "/pod/status, /diagnostics" --> R
```

Everything is started by one launch file, `pod_bringup/launch/pod.launch.py`
(see [Running the pod](running.md)).

## Frames

```
base_link -> pod_mount (robot yaml) -> pod_base -> lidar_mount -> livox_frame -> livox_imu
                                                 -> camera_mount -> camera_link (D435i, roll 180°)
map -> odom -> base_link        (pod_backend, pod_odom_adapter)
odom -> camera_init             (static, from the adapter: estimator world frame)
```

- `pod_base`: the pod's own reference frame. For a robot, `T_base_link_pod` in
  `config/robots/<mount>.yaml` places it in the robot's `base_link`. Handheld, `base_link == pod_base`.
- `camera_init`: the estimator's world frame. Both FAST-LIO2 and FAST-LIVO2 set it to the **IMU frame at
  start-up**, so it is **tilted 20°** with the pod and is not gravity-aligned. The adapter fixes this.
- Extrinsics come from the CAD (`ros2 run pod_tools cad_extrinsics --write` writes
  `config/sensors/extrinsics.yaml`); the URDF reads its joints from that file. Calibrated values replace
  them in Phase 4 (`use: cad` → `use: calibrated`).

## Packages

### Front end: FAST-LIO2 or FAST-LIVO2

| | FAST-LIO2 | FAST-LIVO2 |
|---|---|---|
| Inputs | LiDAR + IMU | LiDAR + IMU + IR camera |
| Odometry topic | `/Odometry` | `/aft_mapped_to_init` |
| Role now | **default** | evaluated; waits for calibration and a memory fix |

Both read the Livox `CustomMsg` and rescale the Livox IMU acceleration, which is in **g**.
FAST-LIVO2 splits every LiDAR scan at image times and expects a camera of about 10 Hz, so the IR
stream is decimated 30 → 7.5 Hz (`hilti_en: true`). Two local patches fix its timestamps and make
`/cloud_registered` carry the full scan (see [Configuration](configuration.md#patches-to-third-party-code)).

### `pod_odom_adapter`

**`cloud_crop`** removes points inside a box given in `pod_base` (the robot body, or the operator behind
a handheld pod). It looks the scan-frame TF up once, keeps every per-point field of the Livox message, and
logs the removed percentage every 100 scans.

**`odom_adapter`** turns estimator odometry into what a robot expects:

1. Waits for a still window (0.5 s; accelerometer relative std < 2 %, gyro < 0.05 rad/s).
2. Measures gravity in `camera_init` from the mean acceleration, and builds the rotation that makes it
   vertical (yaw left unchanged). This becomes the static TF `odom -> camera_init`.
3. Transforms every estimator pose from the IMU to `base_link` and publishes `/pod/odometry`
   (pose in `odom`, twist in `base_link`, low-pass filtered velocity) and TF `odom -> base_link`.
4. Latches `/pod/ready = true`.

On office_loop it reported `camera_init` tilted 19.71° from gravity (the pod's 20° mount) and a final
height error of −3 mm.

### `pod_backend`

One node, two modes.

**Mapping**

- Pairs each registered scan with the odometry of the same stamp (|dt| < 1 ms).
- A **keyframe** every 1 m or 10°; its cloud is stored in `base_link` at 0.1 m voxels.
- Factor graph (GTSAM iSAM2): odometry `BetweenFactor`s, plus a roll/pitch prior per keyframe
  (`Pose3AttitudeFactor`) because the odometry is gravity-levelled.
- A **loop thread** proposes candidates:
    - Scan Context on the gravity-levelled keyframe cloud (20 rings × 60 sectors, ring-key retrieval,
      sector-key yaw alignment); the best 2 under distance 0.3
    - the nearest old keyframe within 5 m of the current graph estimate
    - keyframes from the last 20 s are excluded
- Each candidate is **verified** with small_gicp GICP against a submap of ±5 keyframes (coarse, then fine).
  It is accepted only if ≥ 60 % of points have a neighbour within 0.3 m, RMSE ≤ 0.12 m, and the correction
  is plausible (< max(2 m, 5 % of the path travelled between the two keyframes)).
- Accepted loops enter the graph with a **Cauchy robust** kernel. The optimised graph gives `map -> odom`.

**Localization**

- Loads a saved map folder and relocalizes globally (Scan Context top-3 + GICP), or from `/initialpose`.
- Then tracks once per second with GICP against the map within 30 m; after 5 failures in a row it is lost and
  goes back to global relocalization.

**Outputs**: `~/path`, `~/loops` (marker), `~/map`, `/diagnostics` (keyframes, loops, degeneracy
λmin/λmax of the scan normals, localized, overlap), `~/save_map` service.

**Cost** on office_loop: about 7 % of one core and 51 MB.

### `pod_tools/health_monitor`

Reads only message header stamps (raw CDR), so monitoring a 20k-point scan costs nothing. Each stream gets a
rate, age and latency check; the summary on `/pod/status` is:

| Status | Meaning |
|---|---|
| `OK` | everything nominal |
| `DEGRADED` | camera missing or slow (LiDAR-inertial odometry still runs), odometry not ready yet, or the back end reports a problem such as degenerate geometry |
| `ERROR` | LiDAR, IMU or odometry missing or stale: **do not trust `/pod/odometry`** |

It uses the ROS clock, so it also works on bag replay.

## Time synchronisation

- The LiDAR is a PTP slave; the host runs `ptp4l`/`phc2sys` as master on the LiDAR Ethernet port
  (`start_ptp.sh`). Measured offset ≈ 0.18 ms.
- The Livox IMU is on the same clock as the LiDAR.
- The D435i uses the host clock (global time); its offset to the IMU is estimated in calibration
  (Kalibr `timeshift_cam_imu`) and goes into the FAST-LIVO2 `img_time_offset`.
