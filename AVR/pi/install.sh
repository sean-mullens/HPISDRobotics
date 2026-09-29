#!/usr/bin/env bash
# One-time setup. Run once on each machine, then use the normal start command:
#
#   laptop:  bash pi/install.sh   ->  python3 backend/main.py
#   Pi:      bash pi/install.sh   ->  the avr-agent service starts on every boot
#
# Auto-detects which side it's on. Safe to re-run.
set -e
cd "$(dirname "$0")/.."          # repo root (this script lives in pi/)
ROOT=$(pwd)

chmod +x pi/install.sh pi/pi.sh pi/nuke-nodered.sh pi/probe.sh 2>/dev/null || true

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
    echo "    AVR_PI_URL=http://192.168.4.1:8090 python3 backend/main.py"
    exit 0
fi

# -------------------------------------------------------------------- Pi side
echo "[install] Raspberry Pi detected - preparing the hardware agent"
have() { python3 -c "import $1" 2>/dev/null; }

# 1. GPIO / servo / LED-ring drivers for pi/hardware.py
missing=""
have gpiozero    || missing="$missing python3-gpiozero"
have lgpio       || missing="$missing python3-lgpio"
have rpi_ws281x  || have board || missing="$missing python3-rpi-ws281x"
if [ -n "$missing" ]; then
    echo "[install] installing hardware libs:$missing"
    sudo apt-get update && sudo apt-get install -y $missing || cat <<'EOF'
[install] apt failed - the Pi has no internet in WiFi-AP mode.
[install] Connect it to a normal network once and re-run install.sh, OR if the
[install] Compute Kit image already has gpiozero/lgpio/rpi_ws281x, ignore this.
EOF
fi
# Compute Kit servo ports usually sit behind a PCA9685; hardware.py falls back
# to gpiozero PWM without it, so a failure here is not fatal.
have adafruit_servokit || pip_install adafruit-circuitpython-servokit \
    || echo "[install] no adafruit-circuitpython-servokit - servos fall back to gpiozero PWM on SERVO_PINS"

# 2. rosbridge - only needed for the camera / battery / AprilTag / PX4 widgets
for s in /opt/ros/*/setup.bash "$HOME"/*_ws/install/setup.bash /opt/*_ws/install/setup.bash; do
    [ -f "$s" ] && . "$s"
done
if command -v ros2 >/dev/null && ros2 pkg prefix rosbridge_server >/dev/null 2>&1; then
    echo "[install] rosbridge_server present - telemetry / PX4 widgets will work"
elif [ -n "$ROS_DISTRO" ]; then
    echo "[install] installing ros-$ROS_DISTRO-rosbridge-suite"
    sudo apt-get install -y "ros-$ROS_DISTRO-rosbridge-suite" \
        || echo "[install] couldn't install rosbridge - LED + servo + laser still work; camera/telemetry/PX4 stay blank"
else
    echo "[install] no ROS 2 found - LED + servo + laser will work; camera/telemetry/PX4 widgets need"
    echo "[install]   a ROS 2 install + 'sudo apt install ros-\$ROS_DISTRO-rosbridge-suite', then re-run"
fi

# 3. shift off Node-RED - stop the container / any other autostart
echo "[install] disabling Node-RED autostart"
bash pi/nuke-nodered.sh || echo "[install] nuke-nodered reported a leftover - see its output above"

# 4. install the hardware agent as a boot service (Node-RED's replacement).
#    The unit is GENERATED, not shipped: hardcoding /home/<user>/<dir> breaks on
#    any Pi whose login or checkout path differs from whoever wrote the file.
PORT=${AVR_AGENT_PORT:-8090}
echo "[install] installing avr-agent.service (runs pi_agent.py from $ROOT/pi on every boot)"
sudo tee /etc/systemd/system/avr-agent.service >/dev/null <<EOF
[Unit]
Description=AVR hardware agent (LED ring + servos + GPIO/laser over HTTP) - Node-RED replacement
After=network-online.target
Wants=network-online.target
# retry forever - never rate-limit ourselves out at boot if the port is slow to free
StartLimitIntervalSec=0

[Service]
# NeoPixel needs /dev/mem -> root. Runs the same script pi.sh runs by hand.
ExecStart=/usr/bin/python3 $ROOT/pi/pi_agent.py
WorkingDirectory=$ROOT/pi
# 8080 is code-server, 8088 is mavlink2rest (DroneBlocks image); 8090 is ours
Environment=AVR_AGENT_PORT=$PORT
# so [hw] output reaches journald live, not stuck in a pipe buffer
Environment=PYTHONUNBUFFERED=1
Restart=on-failure
RestartSec=5
User=root

[Install]
WantedBy=multi-user.target
EOF
sudo systemctl daemon-reload
sudo systemctl enable --now avr-agent.service
sleep 1
sudo systemctl --no-pager --lines=0 status avr-agent.service || true

echo
echo "[install] done.  The agent runs on :$PORT now and after every reboot."
echo "[install]   logs:    journalctl -u avr-agent -f"
echo "[install]   probe:   bash pi/probe.sh   (what ROS services/topics this drone actually has)"
echo "[install]   manual:  bash pi/pi.sh      (stop the service first: sudo systemctl stop avr-agent)"
