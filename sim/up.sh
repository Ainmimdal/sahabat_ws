#!/bin/bash
# Usage: up.sh <maps dir> <log> [x y yaw]   (one stack per ROS_DOMAIN_ID)
cd "$(dirname "$0")/.." || exit 1
export SAHABAT_SKIP_DEVICE_DETECTION=1
exec ros2 launch sim/gallery.launch.py maps_directory:="$1" \
  x:="${3:--2.257}" y:="${4:-5.177}" yaw:="${5:-1.182}" > "$2" 2>&1
