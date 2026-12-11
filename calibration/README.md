# Calibration targets (Phase 4)

Everything here is generated and checked by script: AprilGrid PDFs with Kalibr's own
`kalibr_create_target_pdf`, verified by detecting all 36 tags; FAST-Calib board with
`src/pod_tools/scripts/make_fastcalib_target.py`, verified by decoding marker IDs and positions.

**Before any calibration: lock the camera bracket** (second screw or glue + pen witness mark).

## 1. AprilGrid (camera intrinsics check + Kalibr camera-IMU)

| File | Print on | Tag size |
|---|---|---|
| `targets/aprilgrid_6x6_70mm_A1.pdf` | **A1 (recommended)** | 70 mm |
| `targets/aprilgrid_6x6_34mm_A3.pdf` | A3 (fallback, keep it within ~0.6 m of the camera) | 34 mm |

- Print at **100 % / actual size**, no "fit to page". Matte paper (gloss reflects the IR).
- Glue it **perfectly flat** on a rigid board (foam board, MDF, acrylic). No bubbles, no bending.
- Measure one tag's black square with a ruler and write the real size into the matching
  `targets/*.yaml` (`tagSize`, metres).

## 2. FAST-Calib board (LiDAR-camera extrinsic)

Board 1400 x 1000 mm, 4 **through-holes** dia 240 mm, 4 ArUco markers (DICT_6X6_250, ids 1-4, 200 mm).
Same as the HKU-MARS FAST-Calib drawing.

| File | Use |
|---|---|
| `targets/fastcalib_board_1400x1000_1to1.pdf` | Large-format print at 1:1. Glue on the board, then cut out the red circles |
| `targets/fastcalib_markers_A3.pdf` | Alternative: 4 A3 pages, one marker each; glue on a cut board at the positions below |
| `targets/fastcalib_board_cut.svg` | Laser cutter / CNC file (mm): outline + holes (red), marker positions (blue, mark only) |

Marker positions (if gluing A3 sheets), seen from the front, marker outer edge 50 mm from both board edges:
id **1 top-left**, id **2 top-right**, id **3 bottom-left**, id **4 bottom-right**.

Board requirements:
- Rigid and flat (5-10 mm foam board, MDF, plywood or acrylic), **real holes** (the LiDAR must see through them).
- Matte white surface; markers exactly 200 mm (check with a ruler).
- During capture: board 2-4 m from the pod, with free space **at least 1 m behind it** (so the holes show
  a clear depth jump), on a stand (no hands near the holes). Three placements: facing the pod, turned
  right, turned left (FAST-Calib multi-scene).

## 3. IMU noise (Allan variance)

Pod on a solid table, nothing touching it, no one walking nearby, 2-3 h (overnight is fine).
Only the Livox IMU is used (the D435i IMU is off; FAST-LIVO2 and Kalibr use the Livox IMU).

```bash
# terminal 1 (PTP not needed for this one)
source ~/ws_livox/install/setup.bash
ros2 launch pod_bringup sensors.launch.py camera:=false
# terminal 2: let it warm up ~10 min first (bias settles), then
cd ~/ws_livox && ros2 bag record -o bags/$(date +%Y%m%d_%H%M)_imu_static /livox/imu
# Ctrl-C after >= 2 h
```

Note: Livox publishes acceleration in **g**, multiply by 9.81 before Allan analysis.

## 4. Capture order (once the bracket is locked)

1. IMU static run (section 3), any time.
2. FAST-Calib: 3 board placements, ~10 s still each, LiDAR + IR (+ colour). Recorded with
   `record_bag.sh fastcalib_N`.
3. Kalibr camera-IMU: AprilGrid fixed to a wall, move the pod in front of it for ~60 s exciting all
   6 axes, smoothly, good light, IR emitter off (already default). `record_bag.sh kalibr_camimu`.
