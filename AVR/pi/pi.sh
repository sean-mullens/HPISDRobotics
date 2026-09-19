#!/usr/bin/env bash
# Manual / dev start of the Pi side. Normally pi_agent.py runs as
# avr-agent.service (installed by pi/install.sh) and you don't need this.
# Use this when you want rosbridge too, or to run the agent in the foreground:
#     sudo systemctl stop avr-agent
#     bash ~/AVR/pi/pi.sh
#
# Starts, in order, whatever it can find:
#   1. rosbridge_server        -> the laptop's telemetry / PX4 widgets get a bridge
#   2. pi_agent.py (as root)   -> the laptop's LED ring + GPIO / laser buttons
#
# On the laptop:  AVR_PI_URL=http://<this-pi-ip>:$AVR_AGENT_PORT python3 backend/main.py
cd "$(dirname "$0")"

# 8080 is code-server on the DroneBlocks image - the agent uses 8088 (match the service)
PORT=${AVR_AGENT_PORT:-8088}
export AVR_AGENT_PORT=$PORT

# --- don't fight the service --------------------------------------------------
if systemctl is-active --quiet avr-agent.service; then
    echo "[pi.sh] avr-agent.service is running (it already serves :$PORT)."
    echo "[pi.sh] stop it first if you want a foreground run:  sudo systemctl stop avr-agent"
    exit 1
fi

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

# --- 2. hardware agent (foreground, needs root for NeoPixel) --------------
echo "[pi.sh] starting pi_agent.py on :$PORT (sudo - NeoPixel needs /dev/mem)"
exec sudo -E python3 pi_agent.py "$@"
