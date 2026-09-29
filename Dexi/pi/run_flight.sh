#!/usr/bin/env bash
# Source the native ROS and PX4 message overlays; never auto-arm.
set -e
cd "$(dirname "$0")"
for source_file in /opt/ros/*/setup.bash "$HOME"/ros2_jazzy/install/setup.bash "$HOME"/*_ws/install/setup.bash /opt/*_ws/install/setup.bash; do
    if [ -f "$source_file" ]; then . "$source_file"; fi
done
exec python3 flight_owner.py
