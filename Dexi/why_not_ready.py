#!/usr/bin/env python3
"""Why won't PX4 arm? QGC's "Not Ready" list, without QGC.

    cd ~/Projects/HPISDRobotics/Dexi && python3 why_not_ready.py

Drone powered, laptop on DEXI Wi-Fi. Works with the dashboard running (it logs the same Preflight Fail lines).
Runs PX4's own pre-arm check ("commander check" in PX4's shell) and prints every reason PX4 gives, plus the
sensors PX4 marks unhealthy.

Why (Nov 6 19:25): "Arming denied: Resolve system health failures first" right after the tower crash. The
reason itself only goes to QGC, and QGC's link had been stuck since 18:15.
"""
import sys, time
from datetime import datetime

# ===== SETTINGS =====
LISTEN_S = 6                  # PX4 sends its Preflight Fail lines within a second or two of the check
SHELL = 10                    # SERIAL_CONTROL_DEV_SHELL - PX4's nsh, same thing QGC's MAVLink Console talks to

def say(msg): print(f"[{datetime.now():%H:%M:%S}] {msg}")

def unhealthy(msg, sensor_names):
    """sensors PX4 has switched on but calls unhealthy, from one SYS_STATUS"""
    return [name for bit, name in sensor_names.items()
            if msg.onboard_control_sensors_enabled & bit and not msg.onboard_control_sensors_health & bit]

def shell(text, flags=6):     # 6 = RESPOND | EXCLUSIVE
    data = list(text.encode())[:70]
    px4.link.mav.serial_control_send(SHELL, flags, 0, 0, len(data), data + [0] * (70 - len(data)))

if "--test" in sys.argv:
    S = lambda en, ok: type("S", (), {"onboard_control_sensors_enabled": en, "onboard_control_sensors_health": ok})()
    assert unhealthy(S(0b111, 0b101), {1: "GYRO", 2: "ACCEL", 4: "MAG"}) == ["ACCEL"]
    assert unhealthy(S(0b001, 0b000), {1: "GYRO", 2: "ACCEL"}) == ["GYRO"]          # ACCEL not enabled -> not reported
    sys.exit(print("why_not_ready self-check OK"))

try:
    from pymavlink import mavutil
except ImportError:
    sys.exit("pymavlink missing - run:  python3 -m pip install pymavlink  (needs internet), then rerun")
import px4_mcp as px4
sys.stdout.reconfigure(line_buffering=True)
SENSORS = {bit: e.name.replace("MAV_SYS_STATUS_", "") for bit, e in mavutil.mavlink.enums["MAV_SYS_STATUS_SENSOR"].items()}

try:
    px4.connect()
    say("asking PX4: commander check")
    shell("\n")
    shell("commander check\n")
    end, console, sick = time.time() + LISTEN_S, "", None
    while time.time() < end:
        m = px4.link.recv_match(type=["STATUSTEXT", "SERIAL_CONTROL", "SYS_STATUS"], blocking=True, timeout=0.5)
        if m is None:
            shell("")                                                   # empty poll keeps the shell replying
            continue
        if m.get_srcComponent() != 1: continue                         # QGC's traffic comes through the router too
        kind = m.get_type()
        if kind == "STATUSTEXT": say(f"PX4 says: {m.text}")
        if kind == "SERIAL_CONTROL": console += bytes(m.data[:m.count]).decode(errors="replace")
        if kind == "SYS_STATUS": sick = unhealthy(m, SENSORS)
    shell("", flags=0)                                                  # let go of the shell
    console = "\n".join(line for line in console.replace("\r", "").splitlines() if line.strip() and "nsh>" not in line)
    print("\n--- PX4 shell ---\n" + (console or "(no reply - old PX4 or shell busy; the PX4 says lines above still count)"))
    print("\n--- unhealthy sensors ---\n" + (", ".join(sick) if sick else "none" if sick is not None else "(no SYS_STATUS heard)"))
    print("\nSend Claude this output if it isn't obvious.")
except RuntimeError as e:
    sys.exit(f"\nFAILED: {e}")
