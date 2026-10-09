#!/usr/bin/env bash
# Copy Pi-side changes and restart the services. Run from the laptop.
set -e
cd "$(dirname "$0")"

PI_SSH=$(python3 -c 'from config import PI_SSH; print(PI_SSH)')
# one ssh login per run - every ssh/rsync below reuses this connection
SSH_OPTS="-o ControlMaster=auto -o ControlPath=/tmp/dexi-ssh-%C -o ControlPersist=60"
ssh() { command ssh $SSH_OPTS "$@"; }
export RSYNC_RSH="ssh $SSH_OPTS"
echo "[update] copying Pi code to $PI_SSH"
ssh "$PI_SSH" 'mkdir -p ~/Dexi/pi'
rsync -az pi/*.py "$PI_SSH:~/Dexi/pi/"
rsync -az config.py "$PI_SSH:~/Dexi/config.py"
ssh "$PI_SSH" 'rm -f ~/Dexi/pi/flight_owner.py ~/Dexi/pi/stability.py ~/Dexi/pi/run_flight.sh ~/Dexi/pi/test_flight_transport.py ~/Dexi/pi/test_hardware_safety.py ~/Dexi/pi/test_setup.py; sudo systemctl restart dexi-agent.service; if systemctl list-unit-files dexi-rosbridge.service --no-legend 2>/dev/null | grep -q dexi-rosbridge; then sudo systemctl restart dexi-rosbridge.service; fi; sudo systemctl disable --now dexi-flight.service 2>/dev/null || true; sudo rm -f /etc/systemd/system/dexi-flight.service; sudo systemctl daemon-reload'
echo "[update] done"
