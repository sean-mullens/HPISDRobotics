#!/usr/bin/env bash
# Copy Pi-side changes and restart the services. Run from the laptop.
set -e
cd "$(dirname "$0")"

PI_SSH=$(python3 -c 'from config import PI_SSH; print(PI_SSH)')
# one ssh login per run - every ssh/rsync below reuses this connection
SSH_OPTS="-o ControlMaster=auto -o ControlPath=/tmp/avr-ssh-%C -o ControlPersist=60"
ssh() { command ssh $SSH_OPTS "$@"; }
export RSYNC_RSH="ssh $SSH_OPTS"
echo "[update] copying Pi code to $PI_SSH"
ssh "$PI_SSH" 'mkdir -p ~/AVR/pi'
rsync -az pi/*.py pi/probe.sh "$PI_SSH:~/AVR/pi/"
rsync -az config.py "$PI_SSH:~/AVR/config.py"
ssh "$PI_SSH" 'sudo systemctl restart avr-agent.service; if systemctl list-unit-files avr-rosbridge.service --no-legend 2>/dev/null | grep -q avr-rosbridge; then sudo systemctl restart avr-rosbridge.service; fi'
echo "[update] done"
