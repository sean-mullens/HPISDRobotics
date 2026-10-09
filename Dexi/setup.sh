#!/usr/bin/env bash
# Configure the Pi once. Run this on the laptop while connected to DEXI Wi-Fi.
# Safe to re-run if the Pi image or checkout location changes.
set -e
cd "$(dirname "$0")"
ROOT=$(pwd)

if ! grep -qi raspberry /proc/device-tree/model 2>/dev/null; then
    PI_SSH=$(python3 -c 'from config import PI_SSH; print(PI_SSH)')
    # one ssh login per run - every ssh/rsync below reuses this connection
    SSH_OPTS="-o ControlMaster=auto -o ControlPath=/tmp/dexi-ssh-%C -o ControlPersist=60"
    ssh() { command ssh $SSH_OPTS "$@"; }
    export RSYNC_RSH="ssh $SSH_OPTS"
    echo "[setup] copying the Pi runtime to $PI_SSH:~/Dexi"
    ssh "$PI_SSH" 'mkdir -p ~/Dexi/pi'
    rsync -az config.py setup.sh "$PI_SSH:~/Dexi/"
    rsync -az pi/*.py "$PI_SSH:~/Dexi/pi/"
    ssh "$PI_SSH" 'rm -f ~/Dexi/pi/flight_owner.py ~/Dexi/pi/stability.py ~/Dexi/pi/run_flight.sh ~/Dexi/pi/test_flight_transport.py ~/Dexi/pi/test_hardware_safety.py ~/Dexi/pi/test_setup.py'
    ssh -t "$PI_SSH" 'chmod +x ~/Dexi/setup.sh && ~/Dexi/setup.sh'
    echo "[setup] done - the Pi services start now and on every boot"
    exit 0
fi

echo "[setup] Raspberry Pi detected"

have() { python3 -c "import $1" 2>/dev/null; }
missing=""
have gpiozero || missing="$missing python3-gpiozero"
have lgpio || missing="$missing python3-lgpio"
have rpi_ws281x || have board || missing="$missing python3-rpi-ws281x"
if [ -n "$missing" ]; then
    echo "[setup] installing hardware drivers:$missing"
    sudo apt-get update
    sudo apt-get install -y $missing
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
sudo tee /etc/systemd/system/dexi-agent.service >/dev/null <<EOF
[Unit]
Description=Dexi hardware agent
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
            'exec ros2 launch rosbridge_server rosbridge_websocket_launch.xml'
    } | sudo tee "$ROOT/pi/run_rosbridge.sh" >/dev/null
    # a failed check leaves rosbridge down (flight fails closed) but still finishes the
    # agent restart and old-owner removal below
    if ! sudo env -i HOME=/root PATH=/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin /bin/bash "$ROOT/pi/run_rosbridge.sh" --check; then
        echo "[setup] ERROR: rosbridge can't load px4_msgs/sensor_msgs from ${ROS_SETUP_FILES[*]} - not installing it" >&2
        sudo systemctl disable --now dexi-rosbridge.service 2>/dev/null || true
        sudo rm -f /etc/systemd/system/dexi-rosbridge.service
    else
    sudo tee /etc/systemd/system/dexi-rosbridge.service >/dev/null <<EOF
[Unit]
Description=Dexi rosbridge websocket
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

sudo systemctl daemon-reload
sudo systemctl enable dexi-agent.service
sudo systemctl restart dexi-agent.service
if [ -f /etc/systemd/system/dexi-rosbridge.service ]; then
    sudo systemctl enable dexi-rosbridge.service
    sudo systemctl restart dexi-rosbridge.service
fi

echo "[setup] hardware agent listening on port $PI_PORT"
# Flight commands use the dashboard's one controller over rosbridge. Remove the
# abandoned second owner so it cannot publish competing Offboard messages.
sudo systemctl disable --now dexi-flight.service 2>/dev/null || true
sudo rm -f /etc/systemd/system/dexi-flight.service
sudo systemctl daemon-reload
sudo systemctl --no-pager --lines=2 status dexi-agent.service || true
