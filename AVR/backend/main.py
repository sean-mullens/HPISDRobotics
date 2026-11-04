"""AVR (DEXI-10) flow, ported from Node-RED. Run it through ../main.py.

Same 2026 stack as Dexi/: AprilTag Scanner, Mission Image Scanner, Flash LED
Controller, Telemetry UI and the supervised PX4 controller (ENABLE_PX4 in
config.py), plus Payload - DEXI-10 is the logistics aircraft (Seeds, Barrels,
Hay Bales).

The backup's Laser, LED Demo, YOLO and AVR 2024 Mission 1 tabs are not ported -
none of them appear in the 2026 "From Runway to Roots" manual.
"""
import os
import signal
import sys
import threading
from pathlib import Path

# launched straight as backend/main.py (IDE run button) skips ../main.py's venv
# hop, and the system python has no cv2 -> vision silently off. Hop here too.
VENV_PYTHON = Path(__file__).resolve().parent.parent / ".venv" / "bin" / "python"
if (__name__ == "__main__" and VENV_PYTHON.exists()
        and Path(sys.prefix).resolve() != VENV_PYTHON.parent.parent.resolve()):
    os.execv(VENV_PYTHON, [str(VENV_PYTHON), __file__, *sys.argv[1:]])

# config.py sits one level up - lets `python3 backend/main.py` still work
sys.path.insert(1, str(Path(__file__).resolve().parent.parent))
import time
import urllib.request
import webbrowser

from context import Bus, FlowContext
from dashboard import Dashboard
from dexi import DEFAULT_PI_URL, Dexi
from logsetup import LOG_PATH, get_logger
from recorder import Recorder
from rosbridge import RosBridge
from flows.april_tag_scanner import AprilTagScanner
from flows.flash_led_controller import FlashLedController
from flows.mission_image_scanner import MissionImageScanner
from flows.payload import Payload
from flows.px4_raw_offboard import PX4RawOffboard
from flows.px4_telemetry import PX4Telemetry
from flows.telemetry_ui import TelemetryUI
from flows.vision_pipeline import VisionPipeline
from config import DASHBOARD_HOST, DASHBOARD_PORT, ENABLE_PX4, OPEN_BROWSER, PI_URL

log = get_logger("main")


def build():
    bus = Bus()
    ros = RosBridge()
    dexi = Dexi(ros)

    flash = FlashLedController(FlowContext(bus), dexi)
    scanner = AprilTagScanner(FlowContext(bus), ros, flash)
    mission_scanner = MissionImageScanner(FlowContext(bus), flash)
    vision = VisionPipeline(FlowContext(bus), scanner, mission_scanner)
    telemetry = TelemetryUI(FlowContext(bus), ros, frame_sink=vision.submit)
    px4_tel = PX4Telemetry(FlowContext(bus), ros)
    cargo = Payload(FlowContext(bus), dexi)
    px4_off = PX4RawOffboard(FlowContext(bus), dexi, ros, scanner.route, flash, enabled=ENABLE_PX4)
    # The laptop detector owns navigation geometry. Native detections still drive
    # the dashboard/LED, but must not advance the controller's single freshness clock.
    scanner.tag_sink = lambda payload: px4_off.on_tags(payload) if payload.get("_navigation_source") == "laptop" else None
    scanner.navigation_owns_progress = True  # only confirmed centering completes navigation checkpoints

    # last, so on shutdown it closes the video after the controller's final "stopped"
    tabs = [flash, scanner, mission_scanner, telemetry, vision, px4_tel, cargo, px4_off, Recorder(bus)]

    def kill_all():
        """Request force disarm through PX4, then stop lights.
        Requires a working link; the RC kill switch remains the fallback."""
        log.warning("KILL ALL pressed - force disarm")
        px4_off.kill()
        flash.master_off()

    def fly_route():
        vision.set_scan_mode("apriltag")
        return px4_off.run_route()

    handlers = {
        "kill_all": lambda v: kill_all(),
        # AprilTag Scanner
        "scan_mode": lambda v: vision.set_scan_mode(v),
        "scan_threshold": lambda v: vision.set_threshold(v),
        "route_reset": lambda v: px4_off.reset_route(),
        # Flash LED Controller
        "flash_red": lambda v: flash.set_color_toggle("manual_red_state", "red", bool(v)),
        "flash_green": lambda v: flash.set_color_toggle("manual_green_state", "green", bool(v)),
        "flash_blue": lambda v: flash.set_color_toggle("manual_blue_state", "blue", bool(v)),
        "flash_yellow": lambda v: flash.set_color_toggle("manual_yellow_state", "yellow", bool(v)),
        "flash_orange": lambda v: flash.set_color_toggle("manual_orange_state", "orange", bool(v)),
        "flash_purple": lambda v: flash.set_color_toggle("manual_purple_state", "purple", bool(v)),
        "flash_magenta": lambda v: flash.set_color_toggle("manual_aura_state", "magenta", bool(v)),
        "flash_period": lambda v: flash.set_period(int(v)),
        "flash_master_off": lambda v: flash.master_off(),
        "flash_restart": lambda v: flash.restart(),
        # Payload (DEXI-10 logistics): always live, like the LED - no flight command
        "payload_release": lambda v: cargo.set("release", True),
        "payload_hold": lambda v: cargo.set("release", False),
        "payload_seed_drop": lambda v: cargo.drop_seed(),
        "payload_seed_open": lambda v: cargo.set("seed", True),
        "payload_seed_close": lambda v: cargo.set("seed", False),
        "payload_seed_reset": lambda v: cargo.reset_count(),
        # PX4 offboard owns the whole sequence; split control paths race each other
        "ro_arm": lambda v: px4_off.arm(),
        "ro_disarm": lambda v: px4_off.disarm(),
        "ro_level": lambda v: px4_off.calibrate_level(),
        "ro_offboard": lambda v: px4_off.prepare(),
        "ro_takeoff": lambda v: px4_off.takeoff(),
        "ro_land": lambda v: px4_off.land(),
        "ro_move": lambda v: px4_off.move(v),
        # the route steers off tag fixes, so make sure April Tag mode is on
        "ro_run_route": lambda v: fly_route(),
        "ro_stop_route": lambda v: px4_off.stop_route(),
        "route_climb": lambda v: px4_off.set_climb(v),
        "hover_time": lambda v: px4_off.set_hover_time(v),
        "route_tune": lambda v: px4_off.set_tuning(v),
    }

    # Emergency cancellation remains available even in camera-only sessions.
    emergency = {"kill_all", "ro_land", "ro_stop_route"}
    def flight_gate(handler):
        def guarded(value):
            if not ENABLE_PX4:
                raise PermissionError("flight controls disabled by ENABLE_PX4")
            return handler(value)
        return guarded
    for action in handlers:
        if (action.startswith("ro_") or action in {"route_climb", "hover_time", "route_tune"}) and action not in emergency:
            handlers[action] = flight_gate(handlers[action])
    bus.emit("flight_enabled", ENABLE_PX4)

    dash = Dashboard(bus, handlers, host=DASHBOARD_HOST, port=DASHBOARD_PORT)
    return ros, tabs, dash


LINK_POLL_S = 2.0


def _link_watch(ros, bus, vision, flight):
    """Feed the dashboard's link chips. A control panel that can't tell you
    whether the bridge and the Pi are reachable makes every other widget a
    guess - a blank camera means 'no rosbridge', not 'no camera'."""
    pi_url = PI_URL.rstrip("/")
    seen = {}
    while True:
        why = flight._telemetry_error()
        bus.emit("telemetry_error", why or "")   # shown even while flight is locked off
        bus.emit("flight_ready", bool(ENABLE_PX4 and not why and not ros.flight_error()))
        links = {"link_ros": bool(ros.connected), "link_vision": bool(vision.ready)}
        try:
            urllib.request.urlopen(pi_url + "/", timeout=1).read()
            links["link_pi"] = True
        except Exception:
            links["link_pi"] = False
        for topic, up in links.items():
            bus.emit(topic, up)
            if seen.get(topic) != up:       # changes go in the log/recording: a dead link explains a frozen flight
                (log.info if up else log.warning)(f"{topic[5:]} link {'up' if up else 'DOWN'}")
                seen[topic] = up
        time.sleep(LINK_POLL_S)


def main():
    log.info(f"log file: {LOG_PATH}")
    log.info(f"Pi agent: {DEFAULT_PI_URL}")
    ros, tabs, dash = build()
    vision = next(t for t in tabs if t.name == "Vision")
    ros.start()
    log.info(f"rosbridge connected: {ros.connected}")
    for tab in tabs:
        if getattr(tab, "ENABLED", True) or ENABLE_PX4:
            tab.start()
        else:
            log.info(f"{tab.name}: widgets only (set ENABLE_PX4 in config.py to run it)")

    def shutdown(*_):
        for tab in tabs:
            if hasattr(tab, "stop"):
                tab.stop()
        ros.stop()
        raise SystemExit(0)

    signal.signal(signal.SIGINT, shutdown)
    signal.signal(signal.SIGTERM, shutdown)
    flight = next(t for t in tabs if isinstance(t, PX4RawOffboard))
    threading.Thread(target=_link_watch, args=(ros, dash.bus, vision, flight), daemon=True).start()
    open_host = "127.0.0.1" if dash.host in ("0.0.0.0", "") else dash.host
    url = f"http://{open_host}:{dash.port}/"
    log.info(f"AVR dashboard: {url}  (ROS {ros.host}:{ros.port})")
    if OPEN_BROWSER:
        threading.Timer(1.0, lambda: webbrowser.open(url)).start()
    dash.run()


if __name__ == "__main__":
    main()
