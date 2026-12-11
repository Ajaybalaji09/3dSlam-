# LVIO SLAM pod

Software for a LiDAR-visual-inertial SLAM sensor pod on ROS 2 Humble:

- **Livox Mid-360S** LiDAR with built-in IMU, tilted 20° nose-down
- **Intel RealSense D435i**, mounted upside down; its left IR stream (global shutter) is used for VIO

The pod runs handheld or bolted to a robot. The robot gets:

- gravity-levelled odometry `/pod/odometry` in its own `base_link`
- TF `map -> odom -> base_link`
- a saved map that can be reloaded in **localization** mode
- a single health signal, `/pod/status` (OK / DEGRADED / ERROR)

!!! info "Target computer"
    The robot computer is not chosen yet (Jetson or something else). The code avoids `-march=native` and
    x86-only dependencies, and every test reports CPU and RAM use so the choice can be made from numbers.

## Status (2026-12-08)

| Phase | Status | Notes |
|---|---|---|
| 0 Environment | partial | Native build works. Docker image and CI are written; the first CI run is being fixed |
| 1 Drivers, network, PTP | **PASS** | 10 min run: LiDAR 10 Hz with 0 gaps, IMU 200 Hz, IR 30 Hz with 0 gaps. PTP offset ~0.18 ms |
| 2 URDF / CAD extrinsics | **PASS** | Floor check: tilt 0.80°, height +7 mm |
| 3 FAST-LIO2 baseline | in progress | office_loop: 61 m. Needs the motion bags (real loop, corridor, stairs, dark, fast, outdoor) |
| 4 Calibration | targets ready | Waiting for: locked camera bracket, prints, FAST-Calib board, recordings |
| 5 FAST-LIVO2 | first test done | Stable after config fixes. Not better than FAST-LIO2 yet (uncalibrated). Visual-map memory grows without bound |
| 6 Back end | written, tested on replay | Loop closure, map save/load and localization work on office_loop |
| 7 Robot integration | written, tested on replay | Odom adapter, crop filter, health monitor, one launch file. Needs a robot |
| 8 Evaluation | not started | |

Details for every phase, with measurements and the reasons behind each decision, are in the
[progress log](progress.md).

## Where to go next

<div class="grid cards" markdown>

- **[Build](getting-started.md)**: Docker or native build, and why builds are memory-limited
- **[Running the pod](running.md)**: live launch, recording bags, replay and evaluation, viewing maps
- **[Architecture](architecture.md)**: nodes, topics, frames, and how the back end works
- **[Robot integration](robot-integration.md)**: what the robot receives and how to add a new mount
- **[Calibration](calibration.md)**: targets and capture procedure for Phase 4
- **[Results](results.md)**: accuracy, CPU and RAM on the recorded bags

</div>
