#!/usr/bin/env bash
# One-time setup. Run once on each machine, then use the normal start command:
#
#   laptop:  bash pi/install.sh   ->  python3 backend/main.py
#   Pi:      bash pi/install.sh   ->  the dexi-agent service starts on every boot
#
# Auto-detects which side it's on. Safe to re-run.
set -e
cd "$(dirname "$0")/.."          # repo root (this script lives in pi/)

chmod +x pi/install.sh pi/pi.sh pi/nuke-nodered.sh 2>/dev/null || true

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

# 3. shift off Node-RED - stop it autostarting, free :8080
echo "[install] disabling Node-RED autostart (was the old :8080 dashboard)"
bash pi/nuke-nodered.sh || echo "[install] nuke-nodered reported a problem - check :8080 by hand"

# 4. install the hardware agent as a boot service (Node-RED's replacement)
echo "[install] installing dexi-agent.service (starts pi_agent.py on every boot)"
sudo cp pi/dexi-agent.service /etc/systemd/system/dexi-agent.service
sudo systemctl daemon-reload
sudo systemctl enable --now dexi-agent.service
sleep 1
sudo systemctl --no-pager --lines=0 status dexi-agent.service || true

echo
echo "[install] done.  The agent runs on :8080 now and after every reboot."
echo "[install]   logs:    journalctl -u dexi-agent -f"
echo "[install]   manual:  bash pi/pi.sh   (stop the service first: sudo systemctl stop dexi-agent)"
