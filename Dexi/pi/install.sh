#!/usr/bin/env bash
# One-time setup. Run once on each machine, then use the normal start command:
#
#   laptop:  bash install.sh   ->  python3 backend/main.py
#   Pi:      bash install.sh   ->  bash pi/pi.sh
#
# Auto-detects which side it's on. Safe to re-run.
set -e
cd "$(dirname "$0")"

chmod +x install.sh pi/pi.sh 2>/dev/null || true

pip_install() {   # cope with python.org / Homebrew / PEP-668 Debian pythons
    python3 -m pip install "$@" \
        || python3 -m pip install --user "$@" \
        || python3 -m pip install --break-system-packages "$@"
}

# ---------------------------------------------------------------- laptop side
if ! grep -qi raspberry /proc/device-tree/model 2>/dev/null; then
    echo "[install] laptop detected - installing dashboard deps (flask, roslibpy)"
    pip_install -r backend/requirements.txt
    echo
    echo "[install] done.  Start it with:"
    echo "    DEXI_PI_URL=http://192.168.4.1:8080 python3 backend/main.py"
    exit 0
fi

# -------------------------------------------------------------------- Pi side
echo "[install] Raspberry Pi detected - preparing the hardware agent"
have() { python3 -c "import $1" 2>/dev/null; }

# 1. GPIO + LED-ring drivers for pi/hardware.py (the DEXI image usually has these)
missing=""
have gpiozero    || missing="$missing python3-gpiozero"
have lgpio       || missing="$missing python3-lgpio"
have rpi_ws281x  || have board || missing="$missing python3-rpi-ws281x"
if [ -n "$missing" ]; then
    echo "[install] installing hardware libs:$missing"
    sudo apt-get update && sudo apt-get install -y $missing || cat <<'EOF'
[install] apt failed - the Pi has no internet in WiFi-AP mode.
[install] Connect it to a normal network once and re-run install.sh, OR if the
[install] DEXI image already has gpiozero/lgpio/rpi_ws281x you can ignore this.
EOF
fi

# 2. rosbridge - only needed for the camera / battery / AprilTag / PX4 widgets
for s in /opt/ros/*/setup.bash "$HOME"/*_ws/install/setup.bash /opt/*_ws/install/setup.bash; do
    [ -f "$s" ] && . "$s"
done
if command -v ros2 >/dev/null && ros2 pkg prefix rosbridge_server >/dev/null 2>&1; then
    echo "[install] rosbridge_server present - telemetry / PX4 widgets will work"
elif [ -n "$ROS_DISTRO" ]; then
    echo "[install] installing ros-$ROS_DISTRO-rosbridge-suite"
    sudo apt-get install -y "ros-$ROS_DISTRO-rosbridge-suite" \
        || echo "[install] couldn't install rosbridge - LED + laser still work; camera/telemetry/PX4 stay blank"
else
    echo "[install] no ROS 2 found - LED + laser will work; camera/telemetry/PX4 widgets need"
    echo "[install]   a ROS 2 install + 'sudo apt install ros-\$ROS_DISTRO-rosbridge-suite', then re-run"
fi

echo
echo "[install] done.  Start it with:  bash pi/pi.sh"
