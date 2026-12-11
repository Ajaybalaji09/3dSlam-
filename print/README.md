# 3D-printed parts

STL files for printing the pod's mount parts. All files are binary STL in **millimetres**.

| File | Part | Size (mm) | Triangles |
|---|---|---|---|
| `Mount - Mid360 Tilt Base.STL` | base of the LiDAR tilt mount | 160 × 48 × 50 | 5 880 |
| `Mount - Mid360 Tilt Plate.STL` | tilting plate the Mid-360(S) is screwed to | 78 × 20 × 58 | 7 010 |
| `Mount - D455 Bracket.STL` | camera bracket | 160 × 38 × 35 | 8 214 |

Sizes are the bounding box of each file as exported (not the print orientation).

Notes:

- The camera bracket is named for a **D455**, but the pod currently runs a **D435i**. Check the screw
  holes and width against the camera before printing (the D435i body is 90 mm wide, the D455 124 mm).
- The SLAM software uses the mount geometry from the URDF meshes in `src/pod_description/meshes/`
  (`base`, `tower`, `camera_bracket`) and from `config/sensors/extrinsics.yaml`. If the pod is rebuilt
  with these parts, the LiDAR tilt and the camera position may change: update `extrinsics.yaml`
  (`ros2 run pod_tools cad_extrinsics --write`) and redo the calibration.
- After assembly, lock the camera bracket (second screw or glue, plus a pen witness mark) before any
  calibration; see `calibration/README.md`.
