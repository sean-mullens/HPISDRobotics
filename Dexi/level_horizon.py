#!/usr/bin/env python3
"""QGC's Sensors > Level Horizon, without QGC.

    cd ~/Projects/HPISDRobotics/Dexi && python3 level_horizon.py

Drone powered, NOT armed, sitting on something truly flat (check with a phone level app, not the
game mats). Laptop on DEXI Wi-Fi. Takes ~10 s; don't touch the drone while it runs.

Why (Nov 4): sitting still, PX4 read roll +0.7 deg on Nov 2, +1.2 on Nov 3, +2.0-2.5 today at every spot
and heading - so it's the drone, not the floor. In the air PX4 levels to that wrong zero and slides sideways.
"""
import math, sys, time
from datetime import datetime

# ===== SETTINGS =====
WAIT_S = 30                   # PX4 level calibration normally finishes in a few seconds
OFFSETS = ["SENS_BOARD_X_OFF", "SENS_BOARD_Y_OFF"]   # what the calibration changes (roll, pitch trim)

try:
    import pymavlink  # noqa: F401
except ImportError:
    sys.exit("pymavlink missing - run:  python3 -m pip install pymavlink  (needs internet), then rerun")
import px4_mcp as px4
sys.stdout.reconfigure(line_buffering=True)

def say(msg): print(f"[{datetime.now():%H:%M:%S}] {msg}")

def tilt():
    m = px4.link.recv_match(type="ATTITUDE", blocking=True, timeout=3)
    return (math.degrees(m.roll), math.degrees(m.pitch)) if m else None

try:
    px4.connect()
    if px4.armed(): sys.exit("Drone is ARMED - disarm and rerun")
    before = px4.get_params(OFFSETS)
    t = tilt()
    say(f"PX4 thinks it's tilted roll {t[0]:+.1f}, pitch {t[1]:+.1f} deg" if t else "no attitude message - carrying on")
    input("Drone on a flat surface and still? Press Enter to calibrate (Ctrl+C to quit) ")

    px4.link.mav.command_long_send(*px4.target, 241, 0, 0, 0, 0, 0, 2, 0, 0)   # MAV_CMD_PREFLIGHT_CALIBRATION, param5 2 = level
    end, result = time.time() + WAIT_S, None
    while time.time() < end and result is None:
        m = px4.link.recv_match(type="STATUSTEXT", blocking=True, timeout=1)
        if m and "[cal]" in m.text:
            say(f"PX4: {m.text}")
            result = "done" if "done" in m.text else "failed" if "fail" in m.text else None
    if result != "done":
        sys.exit("\nNOT DONE - PX4 didn't finish the level calibration. Send Claude this output.")

    after = px4.get_params(OFFSETS)
    with px4.LOG.open("a") as f: f.write(f"{datetime.now():%Y-%m-%d %H:%M:%S}  level horizon: {before} -> {after}\n")
    for k in OFFSETS: say(f"  {k}: {before[k]} -> {after[k]}")
    t = tilt()
    say(f"now PX4 reads roll {t[0]:+.1f}, pitch {t[1]:+.1f} deg (should be ~0)" if t else "")
    print("\nDONE - restart the dashboard and fly. The dashboard's 'sits tilted' warning should be gone on flat ground.")
except RuntimeError as e:
    sys.exit(f"\nFAILED: {e}")
