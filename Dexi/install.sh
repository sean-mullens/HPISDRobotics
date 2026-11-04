#!/usr/bin/env bash
# Install the laptop side once. Safe to re-run after requirements change.
set -e
cd "$(dirname "$0")"

python3 -m venv .venv
.venv/bin/python -m pip install --upgrade pip
.venv/bin/python -m pip install -r backend/requirements.txt
chmod +x install.sh setup.sh update.sh doctor.sh main.py

echo
echo "[install] done - run: python3 main.py"
