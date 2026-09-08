#!/usr/bin/env bash
# One command to bring up the whole Pi side. Run on the DEXI Raspberry Pi:
#     bash ~/Dexi/pi/pi.sh
#
# Starts, in order, whatever it can find:
#   1. rosbridge_server        -> the laptop's telemetry / PX4 widgets get a bridge
#   2. pi_agent.py (as root)   -> the laptop's LED ring + GPIO / laser buttons
#
# On the laptop:  DEXI_PI_URL=http://<this-pi-ip>:8080 python main.py
cd "$(dirname "$0")"

# --- source ROS 2 if present ------------------------------------------------
for s in /opt/ros/*/setup.bash "$HOME"/*_ws/install/setup.bash \
         /opt/*_ws/install/setup.bash; do
    [ -f "$s" ] && . "$s"
done

# --- 1. rosbridge on :9090 (background) -----------------------------------
if command -v ros2 >/dev/null && ros2 pkg prefix rosbridge_server >/dev/null 2>&1; then
    echo "[pi.sh] starting rosbridge_server on :9090"
    ros2 launch rosbridge_server rosbridge_websocket_launch.xml &
    ROSBRIDGE_PID=$!
    trap 'kill $ROSBRIDGE_PID 2>/dev/null' EXIT
else
    echo "[pi.sh] no rosbridge_server installed - telemetry / PX4 widgets stay offline"
    echo "[pi.sh]   install it with:  sudo apt install ros-\$ROS_DISTRO-rosbridge-suite"
fi

# --- 2. hardware agent on :8080 (foreground, needs root for NeoPixel) -----
echo "[pi.sh] starting pi_agent.py on :8080 (sudo - NeoPixel needs /dev/mem)"
exec sudo -E python3 pi_agent.py "$@"
