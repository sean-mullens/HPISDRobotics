#!/usr/bin/env bash
# "Nothing on the dashboard works" -> run this from the laptop with the Ethernet cable in.
# Walks the chain laptop -> cable -> Pi agent -> LED/servo drivers -> rosbridge -> PX4 -> camera.
# Fixes what's safe to fix on its own (code sync, Pi clock, LED driver, service restarts) and
# prints what only you can fix (wiring, power-cycle, camera). Never arms, never moves a servo.
# The only thing it touches is the LED ring: it flashes white once to prove the whole path.
#
#   ./doctor.sh
cd "$(dirname "$0")"

PI_SSH=$(python3 -c 'from config import PI_SSH; print(PI_SSH)')
PI_HOST=$(python3 -c 'from config import PI_ADDRESS; print(PI_ADDRESS)')
PI_URL=$(python3 -c 'from config import PI_URL; print(PI_URL)')
SSH_OPTS="-o ControlMaster=auto -o ControlPath=/tmp/avr-ssh-%C -o ControlPersist=60 -o ConnectTimeout=5 -o BatchMode=yes"
ssh() { command ssh $SSH_OPTS "$@"; }
export RSYNC_RSH="ssh $SSH_OPTS"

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
if [ -x .venv/bin/python ] && .venv/bin/python -c 'import flask, roslibpy, cv2, numpy' 2>/dev/null; then
    ok "venv has flask/roslibpy/opencv"
else
    echo "  installing laptop packages (needs normal internet)..."
    ./install.sh >/dev/null && ok "installed .venv" || fix "./install.sh failed - run it by hand and read the error"
fi
# grab the Pi's LED driver while we still have internet - on the drone's Wi-Fi there is none
ls .wheels/pi5neo* >/dev/null 2>&1 || python3 -m pip download -q pi5neo spidev --no-deps -d .wheels 2>/dev/null
pgrep -f 'AVR/main.py|AVR/backend/main.py' >/dev/null && echo "  (note: a dashboard is already running - restart it after this so it picks up the fixes)"

echo "== cable"
if ! nc -z -G 3 "$PI_HOST" 22 2>/dev/null; then
    case "$PI_HOST" in
        192.168.4.1) fix "can't reach the Pi at $PI_HOST: power the drone, wait 60 s, join the Wi-Fi 'AVR Electronic Dysfunction' (password in wifi.local)";;
        *) fix "can't reach the Pi at $PI_HOST: plug the Ethernet cable into the Compute Kit, power the drone, wait 60 s. Mac side: System Settings > Network > the USB-Ethernet adapter should say Connected with a 10.42.0.x address. No cable? set PI_ADDRESS = \"192.168.4.1\" in config.py and use the drone's Wi-Fi";;
    esac
    done_
fi
ok "Pi answers on $PI_HOST"
if ! ssh "$PI_SSH" true 2>/dev/null; then
    fix "ssh $PI_SSH needs a password or key - run: ssh-copy-id -i ~/.ssh/id_ed25519_avr $PI_SSH"
    done_
fi
ok "ssh works"

echo "== Pi clock + code"
# no internet on the Pi -> no NTP -> clock drifts to 2025 and ROS timestamps go weird
ssh "$PI_SSH" "sudo date -u -s @$(date +%s) >/dev/null" && ok "Pi clock set to laptop time"
if ! ssh "$PI_SSH" 'systemctl list-unit-files avr-agent.service --no-legend | grep -q avr-agent'; then
    fix "avr-agent isn't installed on this Pi - run ./setup.sh once (it copies the Pi code and installs the services)"
    done_
fi
# the agent runs as root on the system python; the Pi 5 ring needs pi5neo (SPI). No internet on
# the Pi, so fetch the wheel here and push it over
if ! ssh "$PI_SSH" 'sudo python3 -c "import pi5neo"' 2>/dev/null; then
    echo "  pi5neo missing on the Pi - installing it offline..."
    want=".wheels/pi5neo*"; ssh "$PI_SSH" 'sudo python3 -c "import spidev"' 2>/dev/null || want="$want .wheels/spidev*"
    if ls $want >/dev/null 2>&1 \
        && ssh "$PI_SSH" 'rm -rf /tmp/avr-wheels; mkdir -p /tmp/avr-wheels' \
        && rsync -az $want "$PI_SSH:/tmp/avr-wheels/" \
        && ssh "$PI_SSH" 'sudo python3 -m pip install -q --no-index --no-build-isolation --break-system-packages /tmp/avr-wheels/*'; then
        ok "installed pi5neo"
    else
        fix "couldn't install pi5neo on the Pi - LED ring stays dark. If .wheels/ is empty, run ./doctor.sh once on normal internet first"
    fi
fi
./update.sh >/dev/null && ok "Pi code synced, avr-agent + avr-rosbridge restarted" || fix "./update.sh failed - run it by hand"
echo "  waiting 10 s for rosbridge to come up..."
sleep 10

echo "== Pi"
# runs on the Pi; prints the same OK/FIX lines
remote=$(ssh "$PI_SSH" 'bash -s' <<'EOF'
ok()  { echo "OK  $*"; }
fix() { echo "FIX $*"; }
for s in /opt/ros/*/setup.bash "$HOME"/*_ws/install/setup.bash; do [ -f "$s" ] && . "$s"; done

systemctl is-active -q avr-agent && curl -s -m 2 localhost:8090/ | grep -q ok \
    && ok "avr-agent running (LED/servo/GPIO)" \
    || fix "avr-agent not running: on the Pi run  journalctl -u avr-agent -n 40  and read the last error"

[ -e /dev/spidev1.0 ] && ok "SPI for the LED ring (/dev/spidev1.0)" \
    || fix "no /dev/spidev1.0 - add  dtparam=spi=on  and  dtoverlay=spi1-1cs  to /boot/firmware/config.txt, reboot"
pgrep -f 'led_service|led_flight_mode_status' >/dev/null \
    && fix "stock DEXI LED nodes are running and repaint the ring over ours - rerun ./setup.sh" \
    || ok "no stock LED node fighting the ring"

if ! command -v i2cdetect >/dev/null; then
    echo "  (i2cdetect missing - can't tell if a PCA9685 is fitted; payload servos fall back to GPIO PWM without one)"
elif sudo i2cdetect -y 1 2>/dev/null | grep -q '^40: 40'; then
    sudo python3 -c 'import adafruit_servokit' 2>/dev/null && ok "PCA9685 at 0x40 + ServoKit (payload servos)" \
        || fix "PCA9685 found but adafruit_servokit isn't installed for root - payload buttons will fail"
else
    ok "no PCA9685 - payload servos use GPIO PWM: port 0 = BCM 12 (pin 32), port 1 = BCM 13 (pin 33)"
fi

systemctl is-active -q dexi.service && ok "dexi.service (camera + PX4 DDS agent)" \
    || fix "dexi.service not running: sudo systemctl restart dexi.service, then POWER-CYCLE THE DRONE"
pgrep -f micro_ros_agent >/dev/null && ok "micro-ROS agent (PX4 <-> ROS)" \
    || fix "micro_ros_agent not running - PX4 telemetry can't reach ROS (check dexi.service)"
pgrep -f px4_offboard_manager >/dev/null && fix "stock offboard manager is running - rerun ./setup.sh"

if systemctl is-active -q avr-rosbridge && ss -ltn | grep -q ':9090 '; then
    ok "rosbridge listening on 9090"
else
    fix "rosbridge not up: journalctl -u avr-rosbridge -n 40 (no unit at all = rerun ./setup.sh)"
fi

if command -v ros2 >/dev/null; then
    topics=$(timeout 15 ros2 topic list 2>/dev/null)
    if echo "$topics" | grep -q '^/fmu/out/vehicle_status'; then
        ok "PX4 topics present ($(echo "$topics" | grep -c '^/fmu/out/') /fmu/out topics)"
    else
        fix "no PX4 topics. 1) Wire Pixhawk TELEM2 -> Pi: TELEM2 pin 2 (TX) -> Pi pin 21, pin 3 (RX) -> Pi pin 24, pin 6 (GND) -> Pi pin 25. 2) Power-cycle the drone (battery off/on) - PX4 won't rejoin a restarted agent"
    fi
    echo "$topics" | grep -q '^/cam0/image_raw/compressed' && ok "camera topic /cam0/image_raw/compressed" \
        || fix "no camera topic - see the camera line below"
else
    fix "no ros2 on the Pi - this isn't the stock DroneBlocks image"
fi

usbcam=""
for d in /sys/class/video4linux/video*; do readlink -f "$d" | grep -q usb && usbcam="$usbcam $(basename "$d")"; done
[ -n "$usbcam" ] && ok "USB camera:$usbcam" \
    || fix "no USB camera - plug the Arducam into a blue USB 3 port, then: sudo systemctl restart dexi.service and POWER-CYCLE THE DRONE"
EOF
)
echo "$remote" | while IFS= read -r line; do
    case "$line" in OK*) ok "${line#OK  }";; FIX*) printf '  \033[31mFIX\033[0m %s\n' "${line#FIX }";; *) echo "  $line";; esac
done
while IFS= read -r line; do FIXES+=("${line#FIX }"); done < <(echo "$remote" | grep '^FIX')

echo "== laptop -> Pi"
nc -z -G 3 "$PI_HOST" 9090 2>/dev/null && ok "laptop reaches rosbridge :9090" \
    || fix "laptop can't reach $PI_HOST:9090 (rosbridge) - camera and telemetry stay blank"
code=$(curl -s -m 3 -o /dev/null -w '%{http_code}' -X POST -H 'Content-Type: application/json' \
    -d '{"cmd":"led","color":"white"}' "$PI_URL/hw")
if [ "$code" = 200 ]; then
    sleep 1
    curl -s -m 3 -o /dev/null -X POST -H 'Content-Type: application/json' -d '{"cmd":"led","color":"black"}' "$PI_URL/hw"
    ok "LED test command delivered (the ring should have flashed white for 1 s)"
else
    fix "LED test command -> HTTP $code. 500 = driver problem: on the Pi run  journalctl -u avr-agent -n 40"
fi

grep -q '^ENABLE_PX4 = True' config.py || echo "  (note: ENABLE_PX4 = False in config.py - flight buttons stay locked on purpose; telemetry still shows)"
done_
