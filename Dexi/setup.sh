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
    echo "[setup] copying Dexi to $PI_SSH:~/Dexi (the brain flies from there now)"
    # Nov 23: whole tree - backend + frontend + pi/wheels (the Pi has no internet). the Pi's own flight_logs stay put
    rsync -az --exclude .venv --exclude __pycache__ --exclude .git --exclude flight_logs --exclude ulogs \
        --exclude '*.params' --exclude '*.log' --exclude '*.ulg' ./ "$PI_SSH:~/Dexi/"
    ssh "$PI_SSH" 'rm -f ~/Dexi/pi/flight_owner.py ~/Dexi/pi/stability.py ~/Dexi/pi/run_flight.sh ~/Dexi/pi/test_flight_transport.py ~/Dexi/pi/test_hardware_safety.py ~/Dexi/pi/test_setup.py'
    ssh -t "$PI_SSH" "chmod +x ~/Dexi/setup.sh && ~/Dexi/setup.sh $*"
    echo "[setup] done - the Pi services start now and on every boot"
    exit 0
fi

echo "[setup] Raspberry Pi detected"

have() { python3 -c "import $1" 2>/dev/null; }
missing=""
have gpiozero || missing="$missing python3-gpiozero"
have lgpio || missing="$missing python3-lgpio"
have rpi_ws281x || have board || missing="$missing python3-rpi-ws281x"
command -v curl >/dev/null || missing="$missing curl"   # rosbridge watchdog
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

# Nov 23: the brain (backend/main.py) flies onboard, so a Wi-Fi drop mid-route doesn't end the route.
# venv from pi/wheels only - no internet here. Debian without python3-venv has no ensurepip: pip comes from its wheel
if ! "$ROOT/.venv/bin/python" -c 'import flask, roslibpy, cv2, numpy, pymavlink' 2>/dev/null; then
    echo "[setup] building the brain's venv from pi/wheels (offline, ~1 min)"
    [ -x "$ROOT/.venv/bin/python" ] || python3 -m venv "$ROOT/.venv" 2>/dev/null || python3 -m venv --without-pip "$ROOT/.venv"
    "$ROOT/.venv/bin/python" -m pip --version >/dev/null 2>&1 || "$ROOT/.venv/bin/python" "$(ls "$ROOT"/pi/wheels/pip-*.whl)/pip" install -q --no-index "$ROOT"/pi/wheels/pip-*.whl
    "$ROOT/.venv/bin/python" -m pip install -q --no-index --find-links "$ROOT/pi/wheels" flask roslibpy opencv-contrib-python-headless numpy pymavlink
fi
sudo tee /etc/systemd/system/dexi-brain.service >/dev/null <<EOF
[Unit]
Description=Dexi brain - flight controller + dashboard (backend/main.py), onboard
After=dexi-rosbridge.service dexi-agent.service
StartLimitIntervalSec=0

[Service]
ExecStart=$ROOT/.venv/bin/python $ROOT/backend/main.py
WorkingDirectory=$ROOT/backend
Environment=DEXI_ONBOARD=1 PX4_LINK=tcp:127.0.0.1:5760 PYTHONUNBUFFERED=1
Restart=always
RestartSec=2
TimeoutStopSec=5
User=$USER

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
        cat <<'EOF'
prefix=$(ros2 pkg prefix rosbridge_server)
python3 -c "from px4_msgs.msg import VehicleOdometry, VehicleStatus, VehicleControlMode, VehicleLandDetected, FailsafeFlags, VehicleLocalPosition, DistanceSensor, VehicleCommand, OffboardControlMode, TrajectorySetpoint; from sensor_msgs.msg import CameraInfo, CompressedImage"
[ "${1:-}" = "--check" ] && exit 0
# rosbridge runs everything on one event loop. a service call that blocks it (the dashboard hits
# rosapi on a timer) freezes it: no new handshakes, dead clients never cleaned up (seen
# 2026-11-02: "Tried to write to a closed websocket" every second, local handshake timing out).
# calls get their own thread + timeout; pings drop dead clients. only args this build declares.
args=()
for arg in call_services_in_new_thread:=true default_call_service_timeout:=5.0 send_action_goals_in_new_thread:=true websocket_ping_interval:=5.0 websocket_ping_timeout:=10.0; do
    grep -qs "name=\"${arg%%:=*}\"" "$prefix/share/rosbridge_server/launch/rosbridge_websocket_launch.xml" && args+=("$arg")
done
echo "rosbridge args: ${args[*]:-none supported by this build}"
ros2 launch rosbridge_server rosbridge_websocket_launch.xml "${args[@]}" &
launch=$!
# watchdog: a frozen loop still accepts TCP but never answers. a plain GET gets a 400 when alive
# (and isn't a websocket client, so /client_count stays 1). exit -> systemd restarts the lot
age=0; misses=0
while kill -0 "$launch" 2>/dev/null; do
    sleep 1; age=$((age + 1))
    if [ "$age" -ge 30 ] && [ $((age % 5)) -eq 0 ]; then
        if curl -s -o /dev/null -m 3 http://127.0.0.1:9090/; then misses=0; else misses=$((misses + 1)); fi
        if [ "$misses" -ge 3 ]; then echo "rosbridge stopped answering for 15 s - restarting it" >&2; exit 1; fi
    fi
done
wait "$launch"
EOF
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
Restart=always
RestartSec=2
# a frozen rosbridge ignores SIGTERM; don't make restart wait the default 90 s for SIGKILL
TimeoutStopSec=5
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
# --update (update.sh) skips this: it restarts the XRCE agent and needs a power cycle after
if [ -f "$BRINGUP" ] && [ "${1:-}" != "--update" ]; then
    STOCK_ROSBRIDGE=true
    [ -f /etc/systemd/system/dexi-rosbridge.service ] && STOCK_ROSBRIDGE=false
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
    # colours, so dexi-agent's route colours never stick. there's no config switch - comment out the
    # include. -R/--follow-symlinks: colcon symlink installs point install/share at src
    for launch_file in $(grep -RlF --include='dexi_bringup_*.launch.py' 'ld.add_action(led_launch)' "$HOME/dexi_ws/src" "$HOME/dexi_ws/install" 2>/dev/null); do
        sudo sed -i --follow-symlinks 's/^\(\s*\)ld\.add_action(led_launch)\s*$/\1pass  # led ring owned by dexi-agent (Dexi\/setup.sh)/' "$launch_file"
    done
    sudo systemctl restart dexi.service 2>/dev/null || true
    sleep 30   # bringup takes ~25 s to reach the offboard manager
    if pgrep -f px4_offboard_manager >/dev/null; then
        echo "[setup] WARNING: stock px4_offboard_manager still running - check $BRINGUP and /home/dexi/.dexi-config.yaml" >&2
    fi
    if pgrep -f 'led_service_cm4|led_flight_mode_status' >/dev/null; then
        echo "[setup] WARNING: stock LED nodes still running - they'll fight dexi-agent for the ring" >&2
    fi
    # the restart above also restarts the XRCE agent, and PX4's DDS client doesn't rejoin a
    # restarted agent (seen 2026-10-17: every /fmu/out topic gone until a reboot)
    echo "[setup] >>> POWER-CYCLE THE DRONE NOW (battery off/on) - PX4 telemetry stays dead until you do <<<"
fi

sudo systemctl daemon-reload
sudo systemctl enable dexi-agent.service
sudo systemctl restart dexi-agent.service
if [ -f /etc/systemd/system/dexi-rosbridge.service ]; then
    sudo systemctl enable dexi-rosbridge.service
    sudo systemctl restart dexi-rosbridge.service
fi

sudo systemctl enable dexi-brain.service
sudo systemctl restart dexi-brain.service

echo "[setup] hardware agent listening on port $PI_PORT"
echo "[setup] Pi: $(tr -d '\0' </proc/device-tree/model), $(nproc) cores, $(free -m | awk '/Mem:/{print $2" MB RAM"}'), $(python3 -V), $(df -h "$ROOT" | awk 'NR==2{print $4" free"}'), load $(cut -d' ' -f1-3 /proc/loadavg)"
# Flight commands use the dashboard's one controller over rosbridge. Remove the
# abandoned second owner so it cannot publish competing Offboard messages.
sudo systemctl disable --now dexi-flight.service 2>/dev/null || true
sudo rm -f /etc/systemd/system/dexi-flight.service
sudo systemctl daemon-reload
sudo systemctl --no-pager --lines=2 status dexi-agent.service || true
