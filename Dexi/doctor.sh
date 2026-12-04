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
        echo "all green - watch the dashboard: ./watch.sh  (the brain already runs on the Pi)"
    else
        for f in "${FIXES[@]}"; do echo " - $f"; done
        echo "fix those top to bottom (earlier ones cause later ones), then rerun ./doctor.sh"
    fi
    exit 0
}

echo "== laptop"
[ -x .venv/bin/python ] && .venv/bin/python -c 'import flask, roslibpy, cv2, numpy' 2>/dev/null \
    && ok "venv has flask/roslibpy/opencv" || fix "laptop packages missing - run ./install.sh on normal internet"
# Nov 23: the brain runs on the Pi. a laptop main.py is a 2nd rosbridge client and both refuse to fly
pgrep -f 'Dexi/main.py|Dexi/backend/main.py' >/dev/null && fix "a laptop dashboard (main.py) is running - stop it, the brain is on the Pi now: use ./watch.sh"

echo "== Wi-Fi"
if ! nc -z -G 3 "$PI_HOST" 22 2>/dev/null; then
    fix "can't reach the Pi at $PI_HOST: power the drone, wait 60 s, join the DEXI Wi-Fi"
    done_
fi
ok "Pi answers on $PI_HOST"
# Nov 23: competitions = dozens of networks. crowded 2.4 GHz is the classic way the link dies mid-flight
air=$(system_profiler SPAirPortDataType 2>/dev/null)
read -r chan band < <(echo "$air" | awk '/Current Network Information:/{f=1} f&&/Channel:/{gsub(/[(,]/,"",$3); print $2, $3; exit}')
sig=$(echo "$air" | awk '/Current Network Information:/{f=1} f&&/Signal \/ Noise:/{print $4; exit}')
same=$(echo "$air" | awk '/Other Local Wi-Fi Networks:/{f=1} f&&/Channel:/{print $2}' | grep -cx "${chan:-x}")
echo "  DEXI Wi-Fi: channel ${chan:-?} ${band:-?}, signal ${sig:-?} dBm, $same other networks on this channel"
[ "$band" = 2GHz ] && echo "  (note: 2.4 GHz - at a venue move the DEXI AP to a quiet 5 GHz channel; keep the laptop within ~5 m of the field)"
[ "${sig:-0}" -lt -70 ] 2>/dev/null && echo "  (note: signal under -70 dBm - move the laptop closer to the drone)"
# ControlPath=none: update.sh's password login stays open 60 s and hid a missing key (Nov 23 watch.sh denied)
if ! command ssh -o ControlPath=none -o ConnectTimeout=5 -o BatchMode=yes "$PI_SSH" true 2>/dev/null; then
    fix "the Pi doesn't have this laptop's key - run ./watch.sh once (asks the Pi password one time)"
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

systemctl is-active -q dexi-brain && curl -s -o /dev/null -m 2 http://127.0.0.1:1881/ && ok "dexi-brain flying code up (dashboard :1881 on the Pi)" \
    || fix "dexi-brain not running: journalctl -u dexi-brain -n 40 (never set up? ./setup.sh)"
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
elif timeout 25 ros2 topic echo /fmu/out/vehicle_odometry --qos-reliability best_effort --once >/dev/null 2>&1; then   # Nov 23: 8 s false-alarmed - CLI start on a CM4 busy restarting the brain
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
    || echo "  (note: laptop can't reach $PI_HOST:9090 rosbridge - fine, the brain talks to it on the Pi)"
grep -q '^ENABLE_PX4 = True' config.py || echo "  (note: ENABLE_PX4 = False in config.py - flight buttons stay locked on purpose)"
done_
