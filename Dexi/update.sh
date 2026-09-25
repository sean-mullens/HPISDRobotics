#!/usr/bin/env bash
# Copy Pi-side changes and restart the services. Run from the laptop.
set -e
cd "$(dirname "$0")"

PI_SSH=$(python3 -c 'from config import PI_SSH; print(PI_SSH)')
echo "[update] copying Pi code to $PI_SSH"
ssh "$PI_SSH" 'mkdir -p ~/Dexi/pi'
rsync -az pi/*.py "$PI_SSH:~/Dexi/pi/"
rsync -az config.py "$PI_SSH:~/Dexi/config.py"
ssh "$PI_SSH" 'sudo systemctl restart dexi-agent.service; if systemctl list-unit-files dexi-rosbridge.service --no-legend 2>/dev/null | grep -q dexi-rosbridge; then sudo systemctl restart dexi-rosbridge.service; fi'
echo "[update] done"
