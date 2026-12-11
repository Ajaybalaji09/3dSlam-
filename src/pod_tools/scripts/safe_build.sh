#!/usr/bin/env bash
# Memory-safe colcon build for this laptop (14 GB RAM, 2 GB swap):
# one package at a time, 2 compiler jobs, and a watchdog that stops the build if
# MemAvailable drops below $MIN_MB (default 2000). Extra args go to colcon build.
#   src/pod_tools/scripts/safe_build.sh --packages-select fast_livo
WS=$(cd "$(dirname "$(readlink -f "$0")")/../../.." && pwd)
MIN_MB=${MIN_MB:-2000}
JOBS=${JOBS:-2}
cd "$WS" || exit 1
source /opt/ros/humble/setup.bash
[ -f install/setup.bash ] && source install/setup.bash
export MAKEFLAGS=-j$JOBS
colcon build --executor sequential --parallel-workers 1 --symlink-install \
  --event-handlers console_direct- "$@" \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DSophus_DIR="$WS/deps/install/share/sophus/cmake" -DSophus_INCLUDE_DIRS="$WS/deps/install/include" &
pid=$!
low=999999
while kill -0 $pid 2>/dev/null; do
  a=$(awk '/MemAvailable/{print int($2/1024)}' /proc/meminfo)
  [ "$a" -lt "$low" ] && low=$a
  if [ "$a" -lt "$MIN_MB" ]; then
    echo "WATCHDOG: MemAvailable ${a} MB < ${MIN_MB} MB, stopping build" >&2
    kill -INT $pid; pkill -TERM cc1plus; sleep 3; kill -KILL $pid 2>/dev/null
    wait $pid; echo "lowest MemAvailable: ${low} MB"; exit 99
  fi
  sleep 3
done
wait $pid; rc=$?
echo "lowest MemAvailable: ${low} MB"
exit $rc
