"""Listen-only MAVLink tap: what PX4 itself says, and what its flow sensor sees.

ROS only bridges PX4's *estimate*. What explains a bad estimate - optical flow quality, vibration,
EKF test ratios, PX4's own text ("Preflight Fail: ...") - only comes over MAVLink, and PX4 already
streams it on mavlink-router's TCP port (Oct 17 field report: OPTICAL_FLOW_RAD 10 Hz, ESTIMATOR_STATUS
1 Hz, VIBRATION 0.5 Hz). Nov 6: three "arm not accepted" with no reason, and drift we could only
blame on the flow sensor by elimination. This puts that evidence in log.txt and every ticks.csv row.

Sends nothing: no HEARTBEAT (PX4 can't count us as a GCS and failsafe when we leave), no commands.
Reconnects forever. Pi off or no pymavlink -> the dashboard runs without it, blank columns.
"""
import math
import os
import socket
import threading
import time

from config import PI_ADDRESS
from logsetup import get_logger

log = get_logger("mav")

# ------==== [MAVLINK TAP SETTINGS] ====------
ENABLED = True                    # off if "pose stall" warnings show up - this adds ~10-20 KB/s on the Wi-Fi
LINK = f"tcp:{PI_ADDRESS}:5760"   # mavlink-router's tcp server on the Pi, works with QGC open
RETRY_S = 5.0                     # between reconnect attempts
SILENT_S = 5.0                    # nothing from PX4 this long -> drop the socket and reconnect (Pi rebooted)
STALE_S = {                       # a reading older than this goes in ticks.csv as blank. ~2.5x each stream's rate
    "OPTICAL_FLOW_RAD": 0.5,
    "ESTIMATOR_STATUS": 2.5,
    "VIBRATION":        4.5,
}
FLOW_BAD_Q = 50                   # flow quality (0-255) under this gets logged. Oct 17 bench, sitting still: 98-115
FLOW_BAD_S = 0.5                  # ...once it stays under this long, so one bad frame isn't news
# --------------------------------------------

latest = {}                                             # message type -> (monotonic, msg)
state = {"clip": None, "flow_bad_since": None, "flow_bad_logged": False, "chunks": {}}


def num(value, digits=3):
    return round(value, digits) if isinstance(value, (int, float)) and math.isfinite(value) else ""


def on_statustext(msg):
    text = (msg.text if isinstance(msg.text, str) else msg.text.decode(errors="replace")).rstrip("\0")
    if getattr(msg, "id", 0):                               # long text comes as 50-char chunks sharing an id
        state["chunks"].setdefault(msg.id, []).append(text)
        if len(text) >= 50:
            return                                          # full chunk -> more coming
        text = "".join(state["chunks"].pop(msg.id))
    (log.warning if msg.severity <= 4 else log.info)(f"PX4 says: {text.strip()}")    # 4 = MAV_SEVERITY_WARNING


def on_flow(msg):
    now = time.monotonic()
    if msg.quality >= FLOW_BAD_Q:
        if state["flow_bad_logged"]:
            log.info(f"flow quality back to {msg.quality}")
        state["flow_bad_since"], state["flow_bad_logged"] = None, False
        return
    state["flow_bad_since"] = state["flow_bad_since"] or now
    if not state["flow_bad_logged"] and now - state["flow_bad_since"] >= FLOW_BAD_S:
        state["flow_bad_logged"] = True
        log.warning(f"flow quality {msg.quality} for {FLOW_BAD_S:.1f} s+ (still on the bench: ~100) - PX4 can't trust its sideways speed")


def on_vibration(msg):
    clip = msg.clipping_0 + msg.clipping_1 + msg.clipping_2     # running totals since boot
    if state["clip"] is not None and clip > state["clip"]:
        log.warning(f"accelerometer clipping: +{clip - state['clip']} (vibration {max(msg.vibration_x, msg.vibration_y, msg.vibration_z):.1f} m/s/s) - props/motor mounts")
    state["clip"] = clip


HANDLERS = {
    "STATUSTEXT":       on_statustext,
    "OPTICAL_FLOW_RAD": on_flow,
    "VIBRATION":        on_vibration,
    "ESTIMATOR_STATUS": lambda msg: None,               # only needed for ticks.csv
}


def row():
    """ticks.csv columns. Every key, every time - the csv header comes from the first row."""
    now = time.monotonic()
    fresh = {k: m for k, (t, m) in list(latest.items()) if now - t < STALE_S.get(k, 1.0)}
    flow, vib, est = (fresh.get(k) for k in ("OPTICAL_FLOW_RAD", "VIBRATION", "ESTIMATOR_STATUS"))
    dt = flow.integration_time_us / 1e6 if flow and flow.integration_time_us > 0 else None
    # gyro-compensated flow, rad/s in the sensor frame. x height ~= the sideways speed the sensor sees
    return {
        "of_q": flow.quality if flow else "",
        "of_x": num((flow.integrated_x - flow.integrated_xgyro) / dt) if dt else "",
        "of_y": num((flow.integrated_y - flow.integrated_ygyro) / dt) if dt else "",
        "of_dist": num(flow.distance) if flow else "",
        "vib": num(max(vib.vibration_x, vib.vibration_y, vib.vibration_z), 2) if vib else "",
        "clip": state["clip"] if vib else "",
        "est_vel": num(est.vel_ratio, 2) if est else "",              # EKF test ratios: over 1 = measurement rejected
        "est_pos": num(est.pos_horiz_ratio, 2) if est else "",
        "est_hagl": num(est.hagl_ratio, 2) if est else "",
        "est_eph": num(est.pos_horiz_accuracy, 2) if est else "",
    }


def range_reading():
    """(metres, monotonic) from the flow module's rangefinder, or None. Nov 6: PX4's dist_bottom_valid stayed
    False the whole flight and distance_sensor isn't bridged, so this is the only rangefinder the laptop gets."""
    t, flow = latest.get("OPTICAL_FLOW_RAD", (0.0, None))
    if not flow or time.monotonic() - t >= STALE_S["OPTICAL_FLOW_RAD"] or not flow.distance > 0:
        return None                                         # 0 = under its minimum (on the pad), -1 = unknown
    return float(flow.distance), t


def link_age():
    """Seconds since PX4 last said anything on this (separate) connection, None = never. Next to a rosbridge stall it tells
    the Wi-Fi from the Pi: both stale = the Wi-Fi itself; this one fresh = rosbridge/the Pi choking (Nov 12 16:16: couldn't tell)."""
    return time.monotonic() - state["heard"] if state.get("heard") else None


def range_raw():
    """(metres, monotonic) straight off the sensor, 0 included: 0-0.015 = sitting on the ground (under its ~4 cm minimum)."""
    t, flow = latest.get("OPTICAL_FLOW_RAD", (0.0, None))
    return (float(flow.distance), t) if flow and time.monotonic() - t < STALE_S["OPTICAL_FLOW_RAD"] else None


def listen(link):
    heard = time.monotonic()
    while time.monotonic() - heard < SILENT_S:
        msg = link.recv_match(blocking=True, timeout=1.0)
        if msg is None or msg.get_srcComponent() != 1:      # 1 = autopilot. QGC's own traffic comes through the router too
            continue
        heard = state["heard"] = time.monotonic()
        kind = msg.get_type()
        if kind not in HANDLERS:
            continue
        latest[kind] = (heard, msg)
        try:
            HANDLERS[kind](msg)
        except Exception as exc:                           # a weird message never kills the tap
            log.debug(f"{kind} handler: {exc}")


def run():
    os.environ["MAVLINK20"] = "1"
    try:
        from pymavlink import mavutil
    except ImportError:
        log.warning("pymavlink missing - no PX4 MAVLink log (pip install -r requirements.txt)")
        return
    host, port = LINK[4:].rsplit(":", 1)
    reachable = None
    while True:
        try:
            socket.create_connection((host, int(port)), timeout=3).close()     # pymavlink's own connect hangs ~7 min off DEXI Wi-Fi
            link = mavutil.mavlink_connection(LINK, source_system=254, source_component=191)
        except OSError as exc:
            if reachable is not False:
                log.info(f"PX4 MAVLink tap: can't reach {LINK} ({exc}) - retrying quietly")
            reachable = False
            time.sleep(RETRY_S)
            continue
        reachable = True
        log.info(f"PX4 MAVLink tap: listening on {LINK}")
        try:
            listen(link)
            log.warning(f"PX4 MAVLink tap: nothing from PX4 for {SILENT_S:.0f} s - reconnecting")
        except Exception as exc:
            log.warning(f"PX4 MAVLink tap dropped: {exc}")
        try:
            link.close()
        except Exception:
            pass
        time.sleep(RETRY_S)


def start():
    if ENABLED:
        threading.Thread(target=run, daemon=True, name="mavlink-tap").start()
