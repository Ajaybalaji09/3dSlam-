# Results so far

All numbers are from bag replay of **office_loop** (2026-12-07): handheld, 61 m in 132 s, two rooms and a
corridor on one floor, out-and-back route, start and end on a taped floor mark. CPU is % of one core on the
x86 development laptop.

## Front ends

| Front end | Return-to-start error | Pose jitter (rms) | CPU | RAM |
|---|---|---|---|---|
| **FAST-LIO2** (default) | 0.112 m, yaw −1.3° | 5.8 mm | 28 % | 161 MB |
| FAST-LIVO2, LiDAR only | 0.119 m | 5.6 mm | 66 % | 235 MB |
| FAST-LIVO2, IR at 30 Hz | 0.133 m, then **diverged (22 m)** on a repeat run | | 120 % | 1.1 GB |
| FAST-LIVO2, IR at 7.5 Hz | 0.10–0.13 m, yaw about −1.1° (4 runs) | 16.5 mm | 125 % | ~1.1 GB after 2 min, still growing |

!!! warning "This bag cannot measure drift"
    The final scan registers onto the first one with a 1 cm correction, so the ~0.11 m "error" is how far
    from the start mark the pod was set down, not odometry drift. A true loop of 100 m or more, without
    retracing, is needed (the **real_loop** bag).

What the FAST-LIVO2 runs showed:

- With 30 Hz unsynchronised IR it diverged in 1 of 2 identical replays. At 7.5 Hz (`hilti_en`) it was stable
  in every run.
- With `blind` 0.5 m it jumped 26° in yaw when the pod was put on the floor (the camera view was all inside
  the blind radius). With 0.2 m it was fine in 4 of 4 runs.
- Before calibration, VIO makes the pose **noisier** (16.5 vs 5.8 mm) and does not reduce drift. This is
  expected with CAD extrinsics and no camera-IMU time offset. It is tested again after Phase 4.
- Its memory grows by about 6.5 MB/s with the camera on.

**Decision:** FAST-LIO2 stays the default front end until FAST-LIVO2 is calibrated and its memory is fixed.

<div class="grid" markdown>

![FAST-LIO2 map, top view](assets/img/lio_map_aligned_top.png){ loading=lazy }

![FAST-LIVO2 map, top view](assets/img/livo_map_aligned_top.png){ loading=lazy }

</div>

*Gravity-aligned maps of office_loop, top view: FAST-LIO2 (left) and FAST-LIVO2 with IR at 7.5 Hz (right).*

![FAST-LIO2 map, oblique view](assets/img/lio_map_aligned_oblique.png){ loading=lazy }

![FAST-LIO2 trajectory](assets/img/lio_traj.png){ loading=lazy }

## Back end (`pod_backend`)

| Check | Result |
|---|---|
| Mapping, FAST-LIO2 front end | 136 keyframes, 12 loops accepted out of 159 tried; each accepted loop moved the graph by ≤ 2 cm |
| Cost | about 7 % of one core, 51 MB |
| Localization: map moved by yaw 90°, t = [5, −3, 0.2] m | recovered t = [5.003, −3.003, 0.201] m, yaw 89.98° |
| Localization tracking | 196 of 196 updates accepted, mean overlap 1.00 |

The localization test uses the same bag as the map. A real test needs a second recording of the same place.

Not checked yet: no false loops in a repetitive corridor (**corridor** bag), and loops across a long real
loop (**real_loop** bag).

## Robot glue

- `odom_adapter`: measured `camera_init` tilted 19.71° from gravity (the 20° mount); final height error −3 mm.
- `cloud_crop`, handheld box: removes 0.9 % of all points, including 60 % of the near points behind the pod
  (the operator).

## Sensors (Phase 1, 10 min live run)

| Stream | Rate | Gaps |
|---|---|---|
| LiDAR | 10 Hz | 0 |
| IMU | 200 Hz | |
| IR camera | 30 Hz | 0 |
| PTP offset | ≈ 0.18 ms | |

Floor check with the CAD extrinsics (Phase 2): tilt 0.80°, height +7 mm.
