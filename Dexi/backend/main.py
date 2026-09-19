"""DEXI flow, ported from Node-RED. Entry point.

    python main.py                 # dashboard on http://127.0.0.1:1881/ (opens a browser)
    ROS2_WEBSOCKET_URL=ws://SIM_IP:9090 python main.py
    DEXI_PI_URL=http://192.168.4.1:8088 python main.py  # LED/GPIO via pi_agent.py on the Pi
    DEXI_YOLO=1 python main.py      # also run YOLO (needs ultralytics)
    DEXI_VISION=0 python main.py    # camera feed only, no detection
    DEXI_ALL=1 python main.py       # also start the 4 tabs disabled in the backup

Ports all 9 tabs of "DEXI FINAL BACKUP DECEMBER 5.json". Enabled: April Tag/YOLO
Scanner, Flash LED Controller, Telemetry UI. Disabled (widgets shown, flow
started only with DEXI_ALL=1): PX4 Telemetry, PX4 Arm/Takeoff/Land, PX4 Raw
Offboard Demo, AVR 2024 Mission 1.

The backup's Laser and Laser Demo tabs are not ported - no laser appears
anywhere in the 2026 "From Runway to Roots" manual.
"""
import os
import signal
import threading
import time
import urllib.request
import webbrowser

from context import Bus, FlowContext
from dashboard import Dashboard
from dexi import Dexi
from logsetup import LOG_PATH, get_logger
from rosbridge import RosBridge
from flows.april_tag_yolo_scanner import AprilTagYoloScanner
from flows.avr_mission1 import AvrMission1
from flows.flash_led_controller import FlashLedController
from flows.mission_image_scanner import MissionImageScanner
from flows.px4_arm_takeoff_land import PX4ArmTakeoffLand
from flows.px4_raw_offboard import PX4RawOffboard
from flows.px4_telemetry import PX4Telemetry
from flows.telemetry_ui import TelemetryUI
from flows.vision_pipeline import VisionPipeline

log = get_logger("main")


def build():
    bus = Bus()
    ros = RosBridge()
    dexi = Dexi(ros)

    flash = FlashLedController(FlowContext(bus), dexi)
    scanner = AprilTagYoloScanner(FlowContext(bus), ros, flash)
    mission_scanner = MissionImageScanner(FlowContext(bus), ros, flash)
    vision = VisionPipeline(FlowContext(bus), scanner, mission_scanner)
    telemetry = TelemetryUI(FlowContext(bus), ros, frame_sink=vision.submit)
    px4_tel = PX4Telemetry(FlowContext(bus), ros)
    px4_atl = PX4ArmTakeoffLand(FlowContext(bus), dexi, ros)
    px4_off = PX4RawOffboard(FlowContext(bus), dexi, ros, scanner.route)
    avr = AvrMission1(FlowContext(bus), dexi, ros)

    tabs = [flash, scanner, mission_scanner, telemetry, vision,
            px4_tel, px4_atl, px4_off, avr]

    handlers = {
        # April Tag / YOLO Scanner
        "scan_apriltag_enable": lambda v: scanner.set_apriltag_enabled(bool(v)),
        "scan_yolo_enable": lambda v: scanner.set_yolo_enabled(bool(v)),
        "scan_threshold": lambda v: scanner.set_threshold(int(v)),
        "route_reset": lambda v: scanner.reset_route(),
        "route_mark_manual": lambda v: scanner.mark_route_manual(),
        # Mission Image Scanner
        "mission_scan_enable": lambda v: mission_scanner.set_enabled(bool(v)),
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
        # Telemetry UI
        "tui_capture": lambda v: telemetry.capture(),
        # PX4 Arm/Takeoff/Land
        "atl_arm": lambda v: px4_atl.arm(),
        "atl_takeoff": lambda v: px4_atl.takeoff(),
        "atl_land": lambda v: px4_atl.land(),
        "atl_disarm": lambda v: px4_atl.disarm(),
        # PX4 Raw Offboard Demo
        "ro_hb": lambda v: px4_off.start_heartbeat(),
        "ro_loop": lambda v: px4_off.start_control_loop(),
        "ro_arm": lambda v: px4_off.arm(),
        "ro_offboard": lambda v: px4_off.offboard_mode(),
        "ro_takeoff": lambda v: px4_off.takeoff(),
        "ro_land": lambda v: px4_off.land(),
        "ro_move": lambda v: px4_off.move(v),
        "ro_run_route": lambda v: px4_off.run_route(),
        "ro_stop_route": lambda v: px4_off.stop_route(),
    }

    dash = Dashboard(bus, handlers,
                     host=os.environ.get("DEXI_UI_HOST", "127.0.0.1"),
                     port=int(os.environ.get("DEXI_UI_PORT", "1881")))
    return ros, tabs, dash


LINK_POLL_S = 2.0


def _link_watch(ros, bus):
    """Feed the dashboard's two link chips. A control panel that can't tell you
    whether the bridge and the Pi are reachable makes every other widget a
    guess - a blank camera means 'no rosbridge', not 'no camera'."""
    pi_url = os.environ.get("DEXI_PI_URL", "").rstrip("/") or None
    while True:
        bus.emit("link_ros", bool(ros.connected))
        if pi_url is None:
            bus.emit("link_pi", None)          # -> chip reads "not set"
        else:
            try:
                urllib.request.urlopen(pi_url + "/", timeout=1).read()
                bus.emit("link_pi", True)
            except Exception:
                bus.emit("link_pi", False)
        time.sleep(LINK_POLL_S)


def main():
    log.info(f"log file: {LOG_PATH}")
    log.info("env: "
          f"DEXI_PI_URL={os.environ.get('DEXI_PI_URL') or '(unset -> LED/GPIO go to rosbridge!)'}  "
          f"ROS2_WEBSOCKET_URL={os.environ.get('ROS2_WEBSOCKET_URL') or 'ws://192.168.4.1:9090 (default)'}  "
          f"DEXI_ALL={os.environ.get('DEXI_ALL') or '0'}  "
          f"DEXI_DEBUG={os.environ.get('DEXI_DEBUG', '1')}")
    ros, tabs, dash = build()
    run_all = os.environ.get("DEXI_ALL") == "1"
    ros.start()
    log.info(f"rosbridge connected: {ros.connected}")
    for tab in tabs:
        if getattr(tab, "ENABLED", True) or run_all:
            tab.start()
        else:
            log.info(f"{tab.name}: widgets only (DEXI_ALL=1 to run it)")

    def shutdown(*_):
        for tab in tabs:
            if hasattr(tab, "stop"):
                tab.stop()
        ros.stop()
        raise SystemExit(0)

    signal.signal(signal.SIGINT, shutdown)
    signal.signal(signal.SIGTERM, shutdown)
    threading.Thread(target=_link_watch, args=(ros, dash.bus), daemon=True).start()
    open_host = "127.0.0.1" if dash.host in ("0.0.0.0", "") else dash.host
    url = f"http://{open_host}:{dash.port}/"
    log.info(f"DEXI dashboard: {url}  (ROS {ros.host}:{ros.port})")
    if os.environ.get("DEXI_NO_BROWSER") != "1":
        threading.Timer(1.0, lambda: webbrowser.open(url)).start()
    dash.run()


if __name__ == "__main__":
    main()
