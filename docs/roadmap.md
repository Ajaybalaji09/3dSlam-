# Known issues and next steps

## Known issues

- **FAST-LIVO2 memory grows without bound** (about 6.5 MB/s with the camera). Its visual map (`feat_map`)
  is never pruned, and every feature keeps a reference to its whole source image. It must be patched (prune
  visual voxels outside the local map, keep only patches) before long runs or a small target computer.
- **FAST-LIVO2 needs a ~10 Hz camera and calibration.** At 30 Hz unsynchronised IR it was unstable; it now
  runs at 7.5 Hz. VIO does not help until the extrinsics and the camera time offset are calibrated.
- **FAST-LIVO2 segfaults on shutdown** (exit −11 after Ctrl-C). The run itself completes; harmless for replay.
- The health monitor does not show estimator internals (effective points, iterations), because the
  estimators do not publish them.
- `run_lio_on_bag.sh` does not crop the scan, so front-end-only maps show the operator's trail. The
  whole-stack `run_pod_on_bag.sh` does crop.
- `imu_rate_odom` (`/pod/odometry_fast`) is written but not tested.

## Next steps

### Needs recordings (user)

- [ ] **real_loop**: ≥ 100 m, true loop, no retracing (drift, loop closure)
- [ ] **corridor**: repetitive corridor (false loops)
- [ ] stairs, dark room, fast motion, outdoor
- [ ] a second session in the office (real localization test)

### Calibration (Phase 4)

- [ ] Lock the camera bracket
- [ ] 2–3 h IMU static run (Allan variance noise values)
- [ ] Kalibr camera-IMU with the AprilGrid (extrinsics and time offset)
- [ ] FAST-Calib LiDAR-camera with the hole board
- [ ] Switch `extrinsics.yaml` to `use: calibrated` and re-test FAST-LIVO2

### Software

- [ ] FAST-LIVO2 memory patch
- [ ] Docker image built in CI (GTSAM PPA fix pushed, waiting for the next run)
- [ ] Phase 8: benchmarks (LIR-LIVO, GLIM), long-run tests, hardening

### Robot (Phase 7)

- [ ] Go2 mount numbers (marked VERIFY) and a crop box from a Go2 bag
- [ ] Compare `/pod/odometry` with the robot's own odometry
- [ ] Choose the target computer and repeat the CPU/RAM measurements on it
