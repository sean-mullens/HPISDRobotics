#!/usr/bin/env bash
# Run the backend ON the Pi so Wi-Fi drops can't stall flights. Run once, on the Pi:
#   bash ~/AVR/onpi.sh
# Deps come from .wheels/backend (Pi has no internet). View the dashboard from the laptop with
#   ssh -L 1880:127.0.0.1:1880 dexi@192.168.4.1   then open http://127.0.0.1:1880
# (actions stay localhost-only; a Wi-Fi drop only loses the view, not the flight)
set -e
ROOT="$(cd "$(dirname "$0")" && pwd)"

python3 -m pip install --no-index --find-links "$ROOT/.wheels/backend" --break-system-packages \
    flask roslibpy opencv-contrib-python-headless numpy

sudo tee /etc/systemd/system/avr-backend.service >/dev/null <<EOF
[Unit]
Description=AVR backend (dashboard + flights) on the Pi
After=network.target avr-agent.service

[Service]
ExecStart=/usr/bin/python3 $ROOT/main.py
WorkingDirectory=$ROOT
User=$(id -un)
Restart=always
RestartSec=2

[Install]
WantedBy=multi-user.target
EOF
sudo systemctl daemon-reload
sudo systemctl enable --now --no-block avr-backend.service
sleep 4; systemctl --no-pager status avr-backend.service | head -5
echo "[onpi] done - log: $ROOT/backend/log.txt"
