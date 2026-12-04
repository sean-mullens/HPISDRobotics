#!/usr/bin/env bash
# Move the backend onto the Pi. Run from the laptop on drone Wi-Fi or Ethernet:  ./topi.sh
# Or hop for it:  ./hop.sh ./topi.sh
# Keeps the Pi's own pi/ folder (servo edits made on the Pi) - grabs a copy into pi_onpi/ first.
set -e
cd "$(dirname "$0")"
PI=${1:-dexi@192.168.4.1}

echo "[topi] saving the Pi's pi/ into pi_onpi/"
rsync -az "$PI:~/AVR/pi/" pi_onpi/
echo "[topi] pushing backend, frontend, wheels"
rsync -az --exclude .venv --exclude .git --exclude '__pycache__' --exclude log.txt --exclude flight_logs \
    --exclude pi/ --exclude pi_onpi/ --exclude wifi.local --exclude .DS_Store ./ "$PI:~/AVR/"
ssh "$PI" "sudo date -u -s @$(date +%s) >/dev/null; bash ~/AVR/onpi.sh"
echo "[topi] done - dashboard: ssh -L 1880:127.0.0.1:1880 $PI  then http://127.0.0.1:1880"
