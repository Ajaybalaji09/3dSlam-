# Build

The workspace targets **Ubuntu 22.04 + ROS 2 Humble**, on x86-64 or ARM64.

## Option A: Docker (same image on laptop and robot computer)

```bash
docker build -f docker/Dockerfile -t lvio_pod:humble .
docker run --rm -it --net=host --privileged -v /dev:/dev lvio_pod:humble
```

The image starts from `ros:humble-perception` and adds:

- Livox-SDK2 at `c0796f0` (Mid-360S support)
- Sophus 1.22.10 (needed by the ROS 2 FAST-LIVO2 port and rpg_vikit)
- GTSAM 4.1.1 from the borglab PPA (Ubuntu 22.04 does not package it; the PPA has amd64 and arm64)
- the pinned third-party sources from `pod.repos`, with the local patches applied

Everything is compiled with `make -j2` and one colcon worker. CI (`.github/workflows/build.yml`) builds
this image on every push and runs a CAD-extrinsics sanity check inside it.

## Option B: native build

### Prerequisites

- ROS 2 Humble, `python3-vcstool`, `python3-colcon-common-extensions`
- Livox-SDK2 at `c0796f0`
- PCL, OpenCV, Eigen, glog, Boost, Ceres, TBB, OpenMP
- GTSAM 4.1.1 (`sudo add-apt-repository ppa:borglab/gtsam-release-4.1 && sudo apt install libgtsam-dev libgtsam-unstable-dev`)
- `ros-humble-realsense2-camera`, `ros-humble-librealsense2`, `ros-humble-demo-nodes-cpp`
- Sophus 1.22.10 (this repo keeps a header-only install in `deps/`)

`docker/Dockerfile` has the exact package list.

### Fetch, patch, build

```bash
cd ~/ws_livox
vcs import --recursive src < pod.repos         # fresh checkout only; --recursive fetches ikd-Tree
git -C src/third_party/FAST-LIVO2 apply ../../../patches/fast_livo2_vikit_lib_path.patch
git -C src/third_party/FAST-LIVO2 apply ../../../patches/fast_livo2_stamps_full_cloud.patch
src/pod_tools/scripts/safe_build.sh            # all packages
src/pod_tools/scripts/safe_build.sh --packages-select pod_backend   # one package
source install/setup.bash
```

!!! danger "Always build with `safe_build.sh`"
    It runs colcon with **1 worker and `make -j2`**, and stops the build if free memory drops below 2 GB.
    Default colcon parallelism once ran the 14 GB development laptop out of RAM and swap and crashed it.
    Never run two heavy builds (or a build and a bag replay) at the same time.

## Pinned third-party sources

| Package | Source | Version |
|---|---|---|
| `livox_ros_driver2` | Livox-SDK/livox_ros_driver2 | `21445540` |
| `FAST_LIO_ROS2` | Ericsii/FAST_LIO_ROS2 | `2fffc570` |
| `FAST-LIVO2` | Robotic-Developer-Road/FAST-LIVO2 | `837b7bbc` + 2 local patches |
| `rpg_vikit` | Robotic-Developer-Road/rpg_vikit | `4b7abc83` |
| `small_gicp` | koide3/small_gicp | v1.0.1 (`57c1106d`), OpenMP, no `-march=native` |

## Repository layout

```
LVIO_SLAM_POD_PLAN.md   build plan
mkdocs.yml, docs/       this documentation site, and the progress log
pod.repos               pinned third-party sources (vcs import --recursive src < pod.repos)
patches/                local patches for third-party code (applied in the Dockerfile too)
docker/                 Dockerfile (ros:humble-perception, everything built with -j2)
deps/                   Sophus 1.22.10, installed header-only (COLCON_IGNORE, not in git)
bags/                   test bags (not in git) + README table
results/<bag>/          trajectories (TUM), maps (PCD), rendered images, logs (not in git)
print/                  STL files of the 3D-printed mount parts
calibration/            AprilGrid and FAST-Calib targets (PDF/SVG/YAML) + procedure
src/
  pod_bringup/          launch files (sensors, lio, livo, pod, view_map); sensor and robot configs
  pod_description/      URDF/xacro with meshes from the CAD; joints read from extrinsics.yaml
  pod_odom_adapter/     odom_adapter (estimator -> gravity-levelled odom/base_link), cloud_crop
  pod_backend/          keyframes, Scan Context, small_gicp check, GTSAM iSAM2, map save/load, localization
  pod_tools/            sync_check, level_check, cad_extrinsics, health_monitor, map/eval tools, scripts/
  livox_ros_driver2/    Livox ROS 2 driver (from pod.repos)
  third_party/          FAST_LIO_ROS2, FAST-LIVO2 (patched), rpg_vikit, small_gicp (from pod.repos)
```

## Building this documentation

```bash
pip install -r docs/requirements.txt
mkdocs serve          # live preview at http://127.0.0.1:8000
mkdocs build          # static site in site/
```

`.github/workflows/docs.yml` builds the site on every push and pull request, and publishes it to
GitHub Pages from the default branch.
