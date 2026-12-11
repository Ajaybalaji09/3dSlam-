# Configuration

## Files

| File | Content |
|---|---|
| `src/pod_bringup/config/sensors/MID360s_config.json` | Livox driver: IPs and the `Mid360s` block |
| `src/pod_bringup/config/sensors/extrinsics.yaml` | CAD and calibrated extrinsics (`use: cad`) |
| `src/pod_bringup/config/sensors/fast_lio_mid360s.yaml` | FAST-LIO2: blind 0.5 m, 0.3 m voxels |
| `src/pod_bringup/config/sensors/fast_livo2_mid360s.yaml` | FAST-LIVO2: IR camera at 7.5 Hz via `hilti_en`, blind 0.2 m, CAD `Rcl`/`Pcl` |
| `src/pod_bringup/config/sensors/d435i_ir1_640x480.yaml` | IR intrinsics: factory values, rectified pinhole |
| `src/pod_bringup/config/robots/<mount>.yaml` | `T_base_link_pod` and the crop box (see [Robot integration](robot-integration.md)) |
| `src/pod_backend/config/backend.yaml` | keyframe spacing, loop thresholds, noise, localization |

## Sensors and network

- LiDAR: Mid-360S, SDK device type 35, which needs the `"Mid360s"` config block (without it the SDK never opens the data
  ports; the JSON file must not contain comments). LiDAR IP `192.168.1.164`, host `192.168.1.50`.
- IMU: the Livox IMU, 200 Hz. Acceleration is in **g**.
- Camera: D435i left IR stream, 640x480 at 30 Hz, emitter off. RGB is used only to colour maps.

## Back end parameters (`backend.yaml`)

| Parameter | Default | Meaning |
|---|---|---|
| `kf_dist`, `kf_angle_deg` | 1.0 m, 10° | keyframe spacing |
| `map_voxel` / `reg_voxel` | 0.1 / 0.25 m | stored-cloud and GICP downsampling |
| `sc_rings`, `sc_sectors`, `sc_max_range` | 20, 60, 40 m | Scan Context descriptor |
| `sc_thresh` | 0.3 | Scan Context distance for a candidate (lower = stricter) |
| `loop_radius` | 5 m | also try the nearest old keyframe within this radius |
| `loop_exclude_recent_s` | 20 s | ignore recent keyframes as loop candidates |
| `submap_kf` | 5 | candidate submap: keyframes c-5 .. c+5 |
| `inlier_dist`, `min_overlap` | 0.3 m, 0.6 | GICP acceptance: share of points with a neighbour within `inlier_dist` |
| `max_rmse` | 0.12 m | GICP acceptance |
| `max_correction`, `max_correction_per_m` | 2 m, 0.05 | reject loops that move the graph more than max(2 m, 5 % of the path between) |
| `odom_sigma_rot/trans` | 0.005 rad, 0.02 m | odometry factor noise per keyframe |
| `loop_sigma_rot/trans` | 0.02 rad, 0.05 m | loop factor noise (Cauchy kernel) |
| `gravity_sigma` | 0.02 rad | roll/pitch prior |
| `num_threads` | 2 | keep low on small computers |
| `save_dir`, `save_on_exit` | `""`, true | `""` = `~/pod_maps/<date_time>` |
| `map_dir` | `""` | localization: map folder written by a mapping run |
| `track_period`, `target_radius`, `lost_after` | 1 s, 30 m, 5 | localization tracking |
| `map_publish_period` | 10 s | `~/map` rate |

## Patches to third-party code

Kept in `patches/`, applied after `vcs import` (and in the Dockerfile).

`fast_livo2_vikit_lib_path.patch`
:   The vikit library paths were hard-coded and broke when the package lives under `src/third_party/`.

`fast_livo2_stamps_full_cloud.patch`
:   - Odometry and clouds were stamped with processing time (`now()`); they now carry the measurement time.
    - `/cloud_registered` now carries the full scan segment, as in FAST-LIO2. The coloured, camera-only
      points moved to a new topic, `/cloud_registered_rgb`.
