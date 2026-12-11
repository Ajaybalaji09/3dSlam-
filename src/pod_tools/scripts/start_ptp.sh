#!/usr/bin/env bash
# Run the host as PTP master on the LiDAR NIC. Needs root and linuxptp:
#   sudo apt install linuxptp
#   sudo src/pod_tools/scripts/start_ptp.sh            (foreground, -m logs to stdout)
# Check: the Livox driver then reports synced time (sync_check LiDAR latency stays ~100 ms
# and the IMU latency is a steady few hundred us; with no sync they are host arrival times).
IFACE=${1:-enx3cab7201c6f6}
CONF=$(dirname "$(readlink -f "$0")")/../../pod_bringup/config/ptp/ptp4l_master.conf
exec ptp4l -i "$IFACE" -f "$CONF" -S -m
