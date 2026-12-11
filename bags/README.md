# Test bags

Record with `src/pod_tools/scripts/record_bag.sh <name>` while `ros2 launch pod_bringup sensors.launch.py` runs.
Start and end at the same marked spot, start with 3 s still. Re-use the same bags to compare methods.
Evaluate with `src/pod_tools/scripts/run_lio_on_bag.sh bags/<dir> [lio|livo]` (results go to `results/<dir>/`).

| dir | date | place | motion | length / duration | purpose (plan sec. 9 #) | notes |
|---|---|---|---|---|---|---|
| 20261207_2308_office_loop | 2026-12-07 23:08 | office building, indoor | handheld walk, start/end on floor (taped), out-and-back route (retraced), flat single floor, two rooms + corridor | 61 m / 132 s, 0.56 m/s median | #1 office loop (but out-and-back, not a true loop) | PTP on. 1319 scans, 26386 IMU, 3955 IR |
