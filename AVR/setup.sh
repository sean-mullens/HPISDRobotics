#!/usr/bin/env bash
# Configure the AVR's Compute Kit Pi once. Run this on the laptop while connected to its Wi-Fi.
# Safe to re-run if the Pi image or checkout location changes.
set -e
cd "$(dirname "$0")"
ROOT=$(pwd)

if ! grep -qi raspberry /proc/device-tree/model 2>/dev/null; then
    PI_SSH=$(python3 -c 'from config import PI_SSH; print(PI_SSH)')
    # one ssh login per run - every ssh/rsync below reuses this connection
    SSH_OPTS="-o ControlMaster=auto -o ControlPath=/tmp/avr-ssh-%C -o ControlPersist=60"
    ssh() { command ssh $SSH_OPTS "$@"; }
    export RSYNC_RSH="ssh $SSH_OPTS"
    echo "[setup] copying the Pi runtime to $PI_SSH:~/AVR"
    ssh "$PI_SSH" 'mkdir -p ~/AVR/pi'
    rsync -az config.py setup.sh "$PI_SSH:~/AVR/"
    rsync -az pi/*.py pi/probe.sh "$PI_SSH:~/AVR/pi/"
    # the pre-2026 port's Node-RED-era launchers; setup below replaces all of them
    ssh "$PI_SSH" 'rm -f ~/AVR/pi/install.sh ~/AVR/pi/pi.sh ~/AVR/pi/nuke-nodered.sh'
    ssh -t "$PI_SSH" 'chmod +x ~/AVR/setup.sh && ~/AVR/setup.sh'
    echo "[setup] done - the Pi services start now and on every boot"
    exit 0
fi

echo "[setup] Raspberry Pi detected"

have() { python3 -c "import $1" 2>/dev/null; }
missing=""
have gpiozero || missing="$missing python3-gpiozero"
have lgpio || missing="$missing python3-lgpio"
PI5=false; grep -q "Raspberry Pi 5" /proc/device-tree/model 2>/dev/null && PI5=true
[ "$PI5" = true ] || have rpi_ws281x || have board || missing="$missing python3-rpi-ws281x"
if [ -n "$missing" ]; then
    echo "[setup] installing hardware drivers:$missing"
    sudo apt-get update
    sudo apt-get install -y $missing
fi
# the agent runs as root on /usr/bin/python3, so install where root's python looks
pip_root() { sudo python3 -m pip install "$@" || sudo python3 -m pip install --break-system-packages "$@"; }
# Compute Kit servo ports sit behind a PCA9685 (0x40 on i2c-1); without it hardware.py
# falls back to gpiozero PWM, so a failure here is a warning, not a stop
have adafruit_servokit || pip_root adafruit-circuitpython-servokit \
    || echo "[setup] WARNING: no adafruit-circuitpython-servokit - servos fall back to gpiozero PWM" >&2
# Pi 5 has a new GPIO block: rpi_ws281x can't drive the LED ring there, Blinka's Pi 5 driver can
if [ "$PI5" = true ]; then
    have adafruit_raspberry_pi5_neopixel_write || pip_root adafruit-circuitpython-neopixel adafruit-blinka-raspberry-pi5-neopixel \
        || echo "[setup] WARNING: no Pi 5 neopixel driver - the LED ring stays dark" >&2
fi

ROS_SETUP_FILES=()
for source_file in /opt/ros/*/setup.bash "$HOME"/ros2_jazzy/install/setup.bash "$HOME"/*_ws/install/setup.bash /opt/*_ws/install/setup.bash; do
    if [ -f "$source_file" ]; then
        . "$source_file"
        ROS_SETUP_FILES+=("$source_file")
    fi
done

if command -v ros2 >/dev/null && ! ros2 pkg prefix rosbridge_server >/dev/null 2>&1; then
    echo "[setup] installing rosbridge"
    sudo apt-get update
    sudo apt-get install -y "ros-$ROS_DISTRO-rosbridge-suite"
fi

echo "[setup] disabling the old Node-RED runtime"
sudo systemctl disable --now nodered.service node-red.service 2>/dev/null || true
if command -v docker >/dev/null 2>&1; then
    for container in $(sudo docker ps -a --format '{{.Names}}' 2>/dev/null | grep -Ei 'node-?red' || true); do
        sudo docker update --restart=no "$container" >/dev/null
        sudo docker stop "$container" >/dev/null
    done
fi

PI_PORT=$(python3 -c 'from config import PI_AGENT_PORT; print(PI_AGENT_PORT)')
# the pre-2026 port's unit ran on port 8088; this one replaces it in place
sudo tee /etc/systemd/system/avr-agent.service >/dev/null <<EOF
[Unit]
Description=AVR hardware agent (LED ring, servos, GPIO)
After=network-online.target
Wants=network-online.target
StartLimitIntervalSec=0

[Service]
ExecStart=/usr/bin/python3 $ROOT/pi/pi_agent.py
WorkingDirectory=$ROOT/pi
Environment=PYTHONUNBUFFERED=1
Restart=on-failure
RestartSec=5
User=root

[Install]
WantedBy=multi-user.target
EOF

if [ "${#ROS_SETUP_FILES[@]}" -gt 0 ] && command -v ros2 >/dev/null && ros2 pkg prefix rosbridge_server >/dev/null 2>&1; then
    # keep the full overlay chain; root's login shell isn't the setup environment
    {
        printf '#!/usr/bin/env bash\nset -e\n'
        for source_file in "${ROS_SETUP_FILES[@]}"; do
            printf 'source %q\n' "$source_file"
        done
        printf '%s\n' \
            'ros2 pkg prefix rosbridge_server >/dev/null' \
            'python3 -c "from px4_msgs.msg import VehicleOdometry, VehicleStatus, VehicleControlMode, VehicleLandDetected, FailsafeFlags, VehicleLocalPosition, DistanceSensor, VehicleCommand, OffboardControlMode, TrajectorySetpoint; from sensor_msgs.msg import CameraInfo, CompressedImage"' \
            '[ "${1:-}" = "--check" ] && exit 0' \
            'exec ros2 launch rosbridge_server rosbridge_websocket_launch.xml delay_between_messages:=0.0'
    } | sudo tee "$ROOT/pi/run_rosbridge.sh" >/dev/null
    # a failed check leaves rosbridge down (flight fails closed) but still finishes the
    # agent restart and old-owner removal below
    if ! sudo env -i HOME=/root PATH=/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin /bin/bash "$ROOT/pi/run_rosbridge.sh" --check; then
        echo "[setup] ERROR: rosbridge can't load px4_msgs/sensor_msgs from ${ROS_SETUP_FILES[*]} - not installing it" >&2
        sudo systemctl disable --now avr-rosbridge.service 2>/dev/null || true
        sudo rm -f /etc/systemd/system/avr-rosbridge.service
    else
    sudo tee /etc/systemd/system/avr-rosbridge.service >/dev/null <<EOF
[Unit]
Description=AVR rosbridge websocket
After=network-online.target
Wants=network-online.target
StartLimitIntervalSec=0

[Service]
ExecStart=/bin/bash "$ROOT/pi/run_rosbridge.sh"
Restart=on-failure
RestartSec=5
User=root

[Install]
WantedBy=multi-user.target
EOF
    fi
else
    echo "[setup] rosbridge is unavailable; camera and telemetry will stay offline"
fi

# stock bringup launches its own offboard manager (competes with our controller)
# and its own rosbridge on 9090 (fights ours for the port). camera/apriltag/xrce stay.
# older images hardcode offboard:=true in start.bash. newer ones pass offboard:=$OFFBOARD_ENABLED
# read from /home/dexi/.dexi-config.yaml first (beats the packaged dexi_config*.yaml), so the
# sed is a no-op there - set it in the user config too
BRINGUP="$HOME/dexi_ws/src/dexi_bringup/scripts/start.bash"
if [ -f "$BRINGUP" ]; then
    STOCK_ROSBRIDGE=true
    [ -f /etc/systemd/system/avr-rosbridge.service ] && STOCK_ROSBRIDGE=false
    sudo sed -i 's/offboard:=true/offboard:=false/g' "$BRINGUP"
    [ "$STOCK_ROSBRIDGE" = false ] && sudo sed -i 's/rosbridge:=true/rosbridge:=false/g' "$BRINGUP"
    python3 - /home/dexi/.dexi-config.yaml "$STOCK_ROSBRIDGE" <<'EOF' || echo "[setup] WARNING: couldn't write /home/dexi/.dexi-config.yaml" >&2
import sys, yaml
path, rosbridge = sys.argv[1], sys.argv[2] == "true"
try:
    config = yaml.safe_load(open(path)) or {}
except FileNotFoundError:
    config = {}
# start.bash parses this with awk: nodes: / 2-space node / 4-space key, which safe_dump's block style matches
nodes = config.setdefault("nodes", {})
nodes.setdefault("offboard", {})["enabled"] = False
nodes.setdefault("rosbridge", {})["enabled"] = rosbridge
yaml.safe_dump(config, open(path, "w"), default_flow_style=False, sort_keys=False)
EOF
    # stock LED nodes drive the same ring (GPIO 12, same PWM/DMA) and repaint it with flight-mode
    # colours, so avr-agent's route colours never stick. there's no config switch - comment out the
    # include. -R/--follow-symlinks: colcon symlink installs point install/share at src
    for launch_file in $(grep -RlF --include='dexi_bringup_*.launch.py' 'ld.add_action(led_launch)' "$HOME/dexi_ws/src" "$HOME/dexi_ws/install" 2>/dev/null); do
        sudo sed -i --follow-symlinks 's/^\(\s*\)ld\.add_action(led_launch)\s*$/\1pass  # led ring owned by avr-agent (AVR\/setup.sh)/' "$launch_file"
    done
    sudo systemctl restart dexi.service 2>/dev/null || true
    sleep 30   # bringup takes ~25 s to reach the offboard manager
    if pgrep -f px4_offboard_manager >/dev/null; then
        echo "[setup] WARNING: stock px4_offboard_manager still running - check $BRINGUP and /home/dexi/.dexi-config.yaml" >&2
    fi
    if pgrep -f 'led_service|led_flight_mode_status' >/dev/null; then
        echo "[setup] WARNING: stock LED nodes still running - they'll fight avr-agent for the ring" >&2
    fi
    # the restart above also restarts the XRCE agent, and PX4's DDS client doesn't rejoin a
    # restarted agent (seen 2026-10-17: every /fmu/out topic gone until a reboot)
    echo "[setup] >>> POWER-CYCLE THE DRONE NOW (battery off/on) - PX4 telemetry stays dead until you do <<<"
fi

sudo systemctl daemon-reload
sudo systemctl enable avr-agent.service
sudo systemctl restart avr-agent.service
if [ -f /etc/systemd/system/avr-rosbridge.service ]; then
    sudo systemctl enable avr-rosbridge.service
    sudo systemctl restart avr-rosbridge.service
fi

echo "[setup] hardware agent listening on port $PI_PORT"
sudo systemctl --no-pager --lines=2 status avr-agent.service || true
