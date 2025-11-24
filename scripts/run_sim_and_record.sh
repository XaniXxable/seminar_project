#!/usr/bin/env bash
set -e

STAMP=$(date +"%Y%m%d_%H%M%S")
file_path="${BAG_PATH}/mavs_${STAMP}"

echo "Recording to: $file_path"

source install/setup.bash

ros2 launch mavs_simu mavs_vehicle.launch.py &
SIM_PID=$!

# Give MAVS a moment to initialize topics (important)
sleep 3

ros2 bag record \
  /mavs/odometry \
  /mavs/gps_fix \
  -o "$file_path" &

BAG_PID=$!

# Wait for user to press Ctrl+C
trap "echo 'Stopping...'; kill $SIM_PID $BAG_PID" SIGINT

wait
