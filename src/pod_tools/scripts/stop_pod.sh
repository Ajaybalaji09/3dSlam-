#!/usr/bin/env bash
# Kill every pod-related node left running (stale drivers hold the Livox UDP ports).
pkill -INT -f '^/home/top/ws_livox/install/' ; pkill -INT -f '^/opt/ros/humble/lib/realsense2_camera'
sleep 2
pkill -KILL -f '^/home/top/ws_livox/install/' ; pkill -KILL -f '^/opt/ros/humble/lib/realsense2_camera'
exit 0
