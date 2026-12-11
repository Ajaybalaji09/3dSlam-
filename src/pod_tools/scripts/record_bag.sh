#!/usr/bin/env bash
# Record a pod test bag (plan section 9). Sensors must already be running:
#   ros2 launch pod_bringup sensors.launch.py
# Usage: record_bag.sh <name> [extra topics...]   -> bags/<date>_<name>/
# Start and end at the same marked spot, and stay still for 3 s at the start.
# Then add a line to bags/README.md (date, place, motion, purpose).
set -e
name=${1:?usage: record_bag.sh <name>}; shift
root=$(cd "$(dirname "$(readlink -f "$0")")/../../.." && pwd)
out="$root/bags/$(date +%Y%m%d_%H%M)_${name}"
storage=sqlite3
ros2 bag record -s --help 2>/dev/null | grep -q mcap && storage=mcap || true
echo "recording to $out (storage $storage). Ctrl-C to stop."
exec ros2 bag record -o "$out" -s "$storage" --max-cache-size 200000000 \
  /livox/lidar /livox/imu \
  /camera/camera/infra1/image_rect_raw /camera/camera/infra1/camera_info \
  /camera/camera/color/image_raw/compressed /camera/camera/color/camera_info \
  /camera/camera/extrinsics/depth_to_color /camera/camera/extrinsics/depth_to_infra1 \
  /tf_static "$@"
