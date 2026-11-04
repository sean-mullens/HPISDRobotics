#!/usr/bin/env bash
# Phase 0: what does THIS drone actually expose? Run on the AVR's Compute Kit Pi
# and paste the output back. Everything the port had to guess is checked here:
# service names, request field names, topic names, the LED/servo backends, and
# what is still autostarting Node-RED.
#
#   bash ~/AVR/pi/probe.sh 2>&1 | tee ~/AVR/pi/probe.txt
#
# Read-only. Touches no hardware, changes no config.
set -u
sec() { printf '\n========== %s ==========\n' "$*"; }

sec "host"
uname -a; cat /proc/device-tree/model 2>/dev/null; echo
echo "user=$(whoami)  home=$HOME  checkout=$(cd "$(dirname "$0")/.." && pwd)"

sec "ROS 2"
for s in /opt/ros/*/setup.bash "$HOME"/*_ws/install/setup.bash /opt/*_ws/install/setup.bash; do
    [ -f "$s" ] && { echo "sourcing $s"; . "$s"; }
done
echo "ROS_DISTRO=${ROS_DISTRO:-<unset>}"
command -v ros2 >/dev/null || echo "!! no ros2 on PATH - camera/telemetry/PX4 widgets cannot work"

if command -v ros2 >/dev/null; then
    sec "dexi services (expected: led_service, servo_control, gpio_writer_service)"
    ros2 service list 2>/dev/null | grep -i dexi || echo "(none - fine: LED/servo/GPIO go through the Pi agent)"

    sec "service request shapes (confirm the field names backend/dexi.py sends)"
    for t in dexi_interfaces/srv/LEDRingColor dexi_interfaces/srv/LEDEffect \
             dexi_interfaces/srv/ServoControl dexi_interfaces/srv/GPIOSend; do
        echo "--- $t"; ros2 interface show "$t" 2>&1 | sed 's/^/    /'
    done

    sec "topics the flows subscribe to"
    ros2 topic list 2>/dev/null | grep -E 'apriltag|detections|yolo|cam0|image|fmu|battery|gpio_input' \
        || echo "(none matched)"

    sec "rosbridge"
    ros2 pkg prefix rosbridge_server 2>/dev/null || echo "!! rosbridge_server NOT installed"
    ss -ltnp 2>/dev/null | grep -E ':9090' || echo "(nothing listening on :9090)"
fi

sec "python hardware libs (pi/hardware.py backends)"
for m in gpiozero lgpio rpi_ws281x board neopixel adafruit_raspberry_pi5_neopixel_write adafruit_servokit; do
    python3 -c "import $m" 2>/dev/null && echo "  $m: yes" || echo "  $m: NO"
done

sec "i2c (PCA9685 for the Compute Kit servo ports shows up at 0x40)"
command -v i2cdetect >/dev/null && sudo i2cdetect -y 1 2>&1 | sed 's/^/    /' \
    || echo "  i2cdetect not installed (sudo apt install i2c-tools)"

sec "what is autostarting Node-RED"
systemctl list-unit-files 2>/dev/null | grep -i 'node-\?red' || echo "  no system unit"
command -v docker >/dev/null && sudo docker ps -a --format '  {{.Names}} {{.Image}} restart={{.Status}}' 2>/dev/null | grep -i 'node-\?red' || echo "  no docker container"
pgrep -af 'node-red' | grep -v probe.sh || echo "  no running process"

sec "ports in use (8090 = our agent, 8080 = code-server, 1880 = Node-RED)"
ss -ltnp 2>/dev/null | grep -E ":(1880|8080|8088|8090|9090)" || echo "  none of those are listening"

sec "avr-agent + avr-rosbridge services"
systemctl --no-pager --lines=5 status avr-agent avr-rosbridge 2>&1 | sed 's/^/    /' || true

printf '\n========== done - paste this whole output back ==========\n'
