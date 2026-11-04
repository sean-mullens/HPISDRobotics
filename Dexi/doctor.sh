#!/usr/bin/env bash
# "Can't fly / position stale" -> run this from the laptop on DEXI Wi-Fi.
# Walks laptop -> Wi-Fi -> Pi agent -> rosbridge -> micro-ROS agent -> PX4 topics -> camera.
# Fixes what's safe (code sync, service restarts), prints what only you can fix
# (power-cycle, wiring). Never arms, never moves anything. Ported from AVR/doctor.sh.
#
#   ./doctor.sh
cd "$(dirname "$0")"

PI_SSH=$(python3 -c 'from config import PI_SSH; print(PI_SSH)')
PI_HOST=$(python3 -c 'from config import PI_ADDRESS; print(PI_ADDRESS)')
SSH_OPTS="-o ControlMaster=auto -o ControlPath=/tmp/dexi-ssh-%C -o ControlPersist=60 -o ConnectTimeout=5 -o BatchMode=yes"
ssh() { command ssh $SSH_OPTS "$@"; }

FIXES=()
ok()  { printf '  \033[32mOK \033[0m %s\n' "$*"; }
fix() { printf '  \033[31mFIX\033[0m %s\n' "$*"; FIXES+=("$*"); }
done_() {
    echo; echo "========== summary =========="
    if [ ${#FIXES[@]} -eq 0 ]; then
        echo "all green - start the dashboard: python3 main.py"
    else
        for f in "${FIXES[@]}"; do echo " - $f"; done
        echo "fix those top to bottom (earlier ones cause later ones), then rerun ./doctor.sh"
    fi
    exit 0
}

echo "== laptop"
[ -x .venv/bin/python ] && .venv/bin/python -c 'import flask, roslibpy, cv2, numpy' 2>/dev/null \
    && ok "venv has flask/roslibpy/opencv" || fix "laptop packages missing - run ./install.sh on normal internet"
pgrep -f 'Dexi/main.py|Dexi/backend/main.py' >/dev/null && echo "  (note: a dashboard is running - restart it after this so it reconnects clean)"

echo "== Wi-Fi"
if ! nc -z -G 3 "$PI_HOST" 22 2>/dev/null; then
    fix "can't reach the Pi at $PI_HOST: power the drone, wait 60 s, join the DEXI Wi-Fi"
    done_
fi
ok "Pi answers on $PI_HOST"
if ! ssh "$PI_SSH" true 2>/dev/null; then
    fix "ssh $PI_SSH needs a password - run: ssh-copy-id $PI_SSH"
    done_
fi
ok "ssh works"

echo "== Pi code"
ssh "$PI_SSH" 'systemctl list-unit-files dexi-agent.service --no-legend | grep -q dexi-agent' \
    || { fix "dexi-agent isn't installed - run ./setup.sh once"; done_; }
./update.sh >/dev/null 2>&1 && ok "Pi code synced, dexi-agent + dexi-rosbridge restarted" || fix "./update.sh failed - run it by hand and read the error"
echo "  waiting 10 s for rosbridge to come up..."
sleep 10

echo "== Pi"
remote=$(ssh "$PI_SSH" 'bash -s' <<'EOF'
ok()  { echo "OK  $*"; }
fix() { echo "FIX $*"; }
for s in /opt/ros/*/setup.bash "$HOME"/ros2_jazzy/install/setup.bash "$HOME"/*_ws/install/setup.bash; do [ -f "$s" ] && . "$s"; done

curl -s -m 2 localhost:8090/ | grep -q ok && ok "dexi-agent answering (LED/GPIO)" \
    || fix "dexi-agent not answering: journalctl -u dexi-agent -n 40"
systemctl is-active -q dexi.service && ok "dexi.service (camera + PX4 DDS agent)" \
    || fix "dexi.service not running: sudo systemctl restart dexi.service, then POWER-CYCLE THE DRONE"
pgrep -f micro_ros_agent >/dev/null && ok "micro-ROS agent running (PX4 <-> ROS)" \
    || fix "micro_ros_agent not running - PX4 can't reach ROS: sudo systemctl restart dexi.service, then POWER-CYCLE THE DRONE"
pgrep -f px4_offboard_manager >/dev/null && fix "stock offboard manager is running - rerun ./setup.sh"
pgrep -f 'led_service|led_flight_mode_status' >/dev/null && fix "stock LED nodes running (fight dexi-agent for the ring) - rerun ./setup.sh"

if systemctl is-active -q dexi-rosbridge && curl -s -o /dev/null -m 3 http://127.0.0.1:9090/; then
    ok "rosbridge answering on 9090"
else
    fix "rosbridge not answering: journalctl -u dexi-rosbridge -n 40"
fi
n=$(journalctl -u dexi-rosbridge -b --no-pager 2>/dev/null | grep -c "stopped answering")
[ "$n" -eq 0 ] || fix "rosbridge froze $n time(s) this boot (watchdog restarted it) - send journalctl -u dexi-rosbridge -b"

topics=$(timeout 15 ros2 topic list --no-daemon 2>/dev/null)
if ! echo "$topics" | grep -q '^/fmu/out/'; then
    fix "no PX4 topics on the Pi. POWER-CYCLE THE DRONE (battery off/on) - PX4 won't rejoin a restarted agent. Still none after? the FC<->Pi link is down: journalctl -u dexi -b | grep -i -E 'agent|serial|session'"
elif timeout 8 ros2 topic echo /fmu/out/vehicle_odometry --qos-reliability best_effort --once >/dev/null 2>&1; then
    ok "PX4 odometry flowing on the Pi ($(echo "$topics" | grep -c '^/fmu/out/') /fmu/out topics)"
else
    fix "PX4 topics listed but no odometry arrives - PX4 stopped publishing: POWER-CYCLE THE DRONE"
fi
echo "$topics" | grep -q '^/cam0/image_raw/compressed' && ok "camera topic /cam0/image_raw/compressed" \
    || fix "no camera topic - sudo systemctl restart dexi.service, then POWER-CYCLE THE DRONE"
EOF
)
echo "$remote" | while IFS= read -r line; do
    case "$line" in OK*) ok "${line#OK  }";; FIX*) printf '  \033[31mFIX\033[0m %s\n' "${line#FIX }";; *) echo "  $line";; esac
done
while IFS= read -r line; do FIXES+=("${line#FIX }"); done < <(echo "$remote" | grep '^FIX')

echo "== laptop -> Pi"
nc -z -G 3 "$PI_HOST" 9090 2>/dev/null && ok "laptop reaches rosbridge :9090" \
    || fix "laptop can't reach $PI_HOST:9090 (rosbridge) - camera and telemetry stay blank"
grep -q '^ENABLE_PX4 = True' config.py || echo "  (note: ENABLE_PX4 = False in config.py - flight buttons stay locked on purpose)"
done_
