#!/usr/bin/env bash
# Run an odometry front end on a bag and save its trajectory as TUM, then print drift.
# Usage: [SAVE_MAP=1] [TAG=_x] [LAUNCH_ARGS="config:=..."] run_lio_on_bag.sh <bag_dir> [method=lio] [rate=1.0]
#   method: lio (FAST-LIO2 baseline) | livo (FAST-LIVO2, Phase 5)
#   TAG: suffix for the output names (variants); LAUNCH_ARGS: extra launch arguments
set -e
# Isolate the replay from live sensors on the default domain (they publish the same topics).
export ROS_DOMAIN_ID=${REPLAY_DOMAIN:-77}
bag=$(readlink -f "${1:?bag dir}"); method=${2:-lio}; rate=${3:-1.0}
root=$(cd "$(dirname "$(readlink -f "$0")")/../../.." && pwd)
out="$root/results/$(basename "$bag")"; mkdir -p "$out"
case $method in
  lio)  launch="pod_bringup lio.launch.py";  topic=/Odometry;           exe=fastlio_mapping ;;
  livo) launch="pod_bringup livo.launch.py"; topic=/aft_mapped_to_init; exe=fastlivo_mapping ;;
  *) echo "unknown method $method"; exit 1 ;;
esac
name=${method}${TAG:-}
tum="$out/${name}.tum"
extra=""; mp=""
if [ "${SAVE_MAP:-0}" = 1 ]; then
  [ "$method" = lio ] && extra="dense:=true"
  setsid ros2 run pod_tools map_saver --out "$out/${name}_map.pcd" --voxel "${MAP_VOXEL:-0.05}" \
    --ros-args -p use_sim_time:=true > "$out/${name}_map.log" 2>&1 &
  mp=$!
fi
setsid ros2 launch $launch use_sim_time:=true $extra ${LAUNCH_ARGS:-} > "$out/${name}.log" 2>&1 &
lp=$!
setsid ros2 run pod_tools odom_to_tum --topic $topic --out "$tum" --ros-args -p use_sim_time:=true > /dev/null 2>&1 &
tp=$!
sleep 3
# CPU (% of one core, averaged over each 5 s) and RSS of the estimator, for sizing the target computer.
usage="$out/${name}_usage.txt"; : > "$usage"
hz=$(getconf CLK_TCK)
( prev=""; while sleep 5; do p=$(pgrep -f "/$exe --ros-args" | head -1); [ -z "$p" ] && continue
  t=$(awk '{print $14+$15}' /proc/$p/stat 2>/dev/null) || continue
  r=$(awk '/VmRSS/{print $2}' /proc/$p/status 2>/dev/null)
  [ -n "$prev" ] && echo "$(( (t - prev) * 100 / (5 * hz) )) $r" >> "$usage"; prev=$t; done ) &
up=$!
ros2 bag play "$bag" --clock -r "$rate"
sleep 3
kill $up 2>/dev/null || true
awk '{c+=$1; if($2+0>r) r=$2+0; n++} END{if(n) printf "estimator CPU mean %.0f %% of one core, peak RSS %.0f MB (%d samples)\n", c/n, r/1024, n}' "$usage"
if [ -n "$mp" ]; then kill -INT -$mp 2>/dev/null; for i in $(seq 1 60); do kill -0 $mp 2>/dev/null || break; sleep 1; done; fi
kill -INT -$tp -$lp 2>/dev/null || true; sleep 3; kill -KILL -$tp -$lp 2>/dev/null || true
# FAST-LIO's world frame is the start-up IMU frame (20 deg nose-down on the pod): level it with gravity.
pcds=""; [ -n "$mp" ] && pcds="--pcd $out/${name}_map.pcd" && tail -1 "$out/${name}_map.log"
ros2 run pod_tools gravity_align --bag "$bag" --tum "$tum" $pcds || true
if [ -n "$mp" ]; then
  ros2 run pod_tools map_render "$out/${name}_map_aligned.pcd" --traj "${tum%.tum}_aligned.tum" \
    --out "$out/${name}_map_aligned" || true
fi
ros2 run pod_tools eval_drift "${tum%.tum}_aligned.tum"
