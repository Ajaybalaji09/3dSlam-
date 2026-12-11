#!/usr/bin/env bash
# Full pod stack (pod.launch.py: crop, estimator, odom adapter, back end, health) on a bag.
# Usage: run_pod_on_bag.sh <bag_dir> [estimator=lio|livo] [rate=1.0]
# Output in results/<bag>/pod_<est>*: odometry TUM (/pod/odometry, odom frame), saved map folder,
# loop-closed TUM (map frame), drift table, logs.
set -e
export ROS_DOMAIN_ID=${REPLAY_DOMAIN:-77}
bag=$(readlink -f "${1:?bag dir}"); est=${2:-lio}; rate=${3:-1.0}
root=$(cd "$(dirname "$(readlink -f "$0")")/../../.." && pwd)
out="$root/results/$(basename "$bag")"; mkdir -p "$out"
name="pod_${est}${TAG:-}"; map="$out/${name}_map"; rm -rf "$map"
camera=true; ros2 bag info "$bag" 2>/dev/null | grep -q infra1/image_rect_raw || camera=false
setsid ros2 launch pod_bringup pod.launch.py sensors:=false use_sim_time:=true estimator:=$est \
  camera:=$camera save_dir:="$map" ${LAUNCH_ARGS:-} > "$out/${name}.log" 2>&1 &
lp=$!
setsid ros2 run pod_tools odom_to_tum --topic /pod/odometry --out "$out/${name}.tum" \
  --ros-args -p use_sim_time:=true > /dev/null 2>&1 &
tp=$!
sleep 4
ros2 bag play "$bag" --clock -r "$rate"
sleep 3
kill -INT -$tp 2>/dev/null || true
kill -INT -$lp 2>/dev/null || true
for i in $(seq 1 60); do kill -0 $lp 2>/dev/null || break; sleep 1; done  # back end saves the map on exit
kill -KILL -$lp -$tp 2>/dev/null || true
grep -E "odom initialised|ACCEPT|saved|removed .* of points" "$out/${name}.log" | sed 's/^\[[^]]*\] //' | tail -n 25
echo "loop attempts: $(grep -c 'loop .* -> ' "$out/${name}.log" || true), accepted: $(grep -c ACCEPT "$out/${name}.log" || true)"
ros2 run pod_tools map_correct_tum "$out/${name}.tum" "$map" --out "$out/${name}_loopclosed.tum"
ros2 run pod_tools eval_drift "$out/${name}.tum" "$out/${name}_loopclosed.tum"
