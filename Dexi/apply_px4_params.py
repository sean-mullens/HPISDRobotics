#!/usr/bin/env python3
"""Puts Dexi's PX4 params where Claude wants them - no QGC needed (QGC can stay open).

    cd ~/Projects/HPISDRobotics/Dexi && python3 apply_px4_params.py

Laptop on DEXI Wi-Fi, drone powered, NOT armed. Saves every param first (px4_params_<time>.params),
sets CHANGES, reboots PX4, reads them back. Changes also go to px4_param_changes.log.
"""
import sys, time
from datetime import datetime
from pathlib import Path

# ===== SETTINGS =====
CHANGES = {                    # Nov 6: baro OFF. Nov 3's "weak backup" (CTRL 1, NOISE 15) still dragged PX4's height
    "EKF2_BARO_CTRL": 0,       # 1.3-2x high in every flight after (18:06: PX4 1.4 m, tag + rangefinder 0.7 m)
}
MUST_BE = {"EKF2_HGT_REF": 2, "EKF2_RNG_CTRL": 2}    # range height reference, range always on - only checked
REBOOT_WAIT_S = 15

try:
    import pymavlink  # noqa: F401
except ImportError:
    sys.exit("pymavlink missing - run:  python3 -m pip install pymavlink  (needs internet), then rerun")
import px4_mcp as px4
sys.stdout.reconfigure(line_buffering=True)

def say(msg): print(f"[{datetime.now():%H:%M:%S}] {msg}")

try:
    px4.connect()
    if px4.armed(): sys.exit("Drone is ARMED - disarm and rerun")

    say("saving every param first...")
    everything = px4.read_all()
    snap = Path(__file__).with_name(f"px4_params_{datetime.now():%Y%m%d-%H%M%S}.params")
    snap.write_text("".join(f"{k}\t{px4.decode(m)}\n" for k, m in sorted(everything.items())))
    say(f"{len(everything)} params -> {snap.name}")

    for name, value in CHANGES.items():
        r = px4.set_param(name, value)
        say(f"{name}: {r['old']} -> {r['new']}" + ("" if r["accepted"] else "   !! PX4 DIDN'T TAKE IT"))

    say(px4.reboot())
    time.sleep(REBOOT_WAIT_S)
    for _ in range(4):                                  # PX4 can take a bit longer to come back
        try:
            now = px4.get_params(list(CHANGES) + list(MUST_BE))
            break
        except RuntimeError:
            px4.link = None
            time.sleep(5)
    else:
        sys.exit("PX4 didn't come back after the reboot - power-cycle the drone and rerun")

    bad = {k: v for k, v in now.items() if abs(float(v) - float({**CHANGES, **MUST_BE}[k])) > 1e-4}
    for k, v in now.items(): say(f"  {k} = {v}" + ("   <-- WRONG" if k in bad else ""))
    with px4.LOG.open("a") as f: f.write(f"{datetime.now():%Y-%m-%d %H:%M:%S}  after reboot: {now}\n")
    print("\nDONE - all set. Restart the dashboard and fly." if not bad else f"\nNOT RIGHT: {bad} - send Claude this output")
except RuntimeError as e:
    sys.exit(f"\nFAILED: {e}")
