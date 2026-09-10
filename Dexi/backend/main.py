"""DEXI flow, ported from Node-RED. Entry point.

    python main.py                 # dashboard on http://127.0.0.1:1881/ (opens a browser)
    ROS2_WEBSOCKET_URL=ws://SIM_IP:9090 python main.py
    DEXI_PI_URL=http://192.168.4.1:8088 python main.py  # LED/GPIO via pi_agent.py on the Pi
    DEXI_ALL=1 python main.py       # also start the 4 tabs disabled in the backup

Ports all 9 tabs of "DEXI FINAL BACKUP DECEMBER 5.json". Enabled: April Tag/YOLO
Scanner, Flash LED Controller, Telemetry UI, Laser. Disabled (widgets shown, flow
started only with DEXI_ALL=1): PX4 Telemetry, PX4 Arm/Takeoff/Land, PX4 Raw
Offboard Demo, AVR 2024 Mission 1, Laser Demo.
"""
import os
import signal
import threading
import webbrowser

from context import Bus, FlowContext
from dashboard import Dashboard
from dexi import Dexi
from rosbridge import RosBridge
from flows.april_tag_yolo_scanner import AprilTagYoloScanner
from flows.avr_mission1 import AvrMission1
from flows.flash_led_controller import FlashLedController
from flows.laser import Laser
from flows.laser_demo import LaserDemo
from flows.px4_arm_takeoff_land import PX4ArmTakeoffLand
from flows.px4_raw_offboard import PX4RawOffboard
from flows.px4_telemetry import PX4Telemetry
from flows.telemetry_ui import TelemetryUI


def build():
    bus = Bus()
    ros = RosBridge()
    dexi = Dexi(ros)

    flash = FlashLedController(FlowContext(bus), dexi)
    scanner = AprilTagYoloScanner(FlowContext(bus), ros, flash)
    telemetry = TelemetryUI(FlowContext(bus), ros)
    laser = Laser(FlowContext(bus), dexi)
    laser_demo = LaserDemo(FlowContext(bus), dexi)
    px4_tel = PX4Telemetry(FlowContext(bus), ros)
    px4_atl = PX4ArmTakeoffLand(FlowContext(bus), dexi, ros)
    px4_off = PX4RawOffboard(FlowContext(bus), dexi, ros)
    avr = AvrMission1(FlowContext(bus), dexi, ros)

    tabs = [flash, scanner, telemetry, laser, laser_demo,
            px4_tel, px4_atl, px4_off, avr]

    handlers = {
        # April Tag / YOLO Scanner
        "scan_apriltag_enable": lambda v: scanner.set_apriltag_enabled(bool(v)),
        "scan_yolo_enable": lambda v: scanner.set_yolo_enabled(bool(v)),
        "scan_threshold": lambda v: scanner.set_threshold(int(v)),
        # Flash LED Controller
        "flash_red": lambda v: flash.set_color_toggle("manual_red_state", "red", bool(v)),
        "flash_green": lambda v: flash.set_color_toggle("manual_green_state", "green", bool(v)),
        "flash_blue": lambda v: flash.set_color_toggle("manual_blue_state", "blue", bool(v)),
        "flash_magenta": lambda v: flash.set_color_toggle("manual_aura_state", "magenta", bool(v)),
        "flash_period": lambda v: flash.set_period(int(v)),
        "flash_master_off": lambda v: flash.master_off(),
        "flash_restart": lambda v: flash.restart(),
        # Laser
        "laser_toggle": lambda v: laser.set_toggle(bool(v)),
        "laser_on": lambda v: laser.laser_on(),
        "laser_off": lambda v: laser.laser_off(),
        "laser_fire": lambda v: laser.fire_repeatedly(),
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
    }

    dash = Dashboard(bus, handlers,
                     host=os.environ.get("DEXI_UI_HOST", "127.0.0.1"),
                     port=int(os.environ.get("DEXI_UI_PORT", "1881")))
    return ros, tabs, dash


def main():
    print("[main] env: "
          f"DEXI_PI_URL={os.environ.get('DEXI_PI_URL') or '(unset -> LED/GPIO go to rosbridge!)'}  "
          f"ROS2_WEBSOCKET_URL={os.environ.get('ROS2_WEBSOCKET_URL') or 'ws://192.168.4.1:9090 (default)'}  "
          f"DEXI_ALL={os.environ.get('DEXI_ALL') or '0'}  "
          f"DEXI_DEBUG={os.environ.get('DEXI_DEBUG', '1')}",
          flush=True)
    ros, tabs, dash = build()
    run_all = os.environ.get("DEXI_ALL") == "1"
    ros.start()
    print(f"[main] rosbridge connected: {ros.connected}", flush=True)
    for tab in tabs:
        if getattr(tab, "ENABLED", True) or run_all:
            tab.start()
        else:
            print(f"[main] {tab.name}: widgets only (DEXI_ALL=1 to run it)")

    def shutdown(*_):
        for tab in tabs:
            if hasattr(tab, "stop"):
                tab.stop()
        ros.stop()
        raise SystemExit(0)

    signal.signal(signal.SIGINT, shutdown)
    signal.signal(signal.SIGTERM, shutdown)
    open_host = "127.0.0.1" if dash.host in ("0.0.0.0", "") else dash.host
    url = f"http://{open_host}:{dash.port}/"
    print(f"DEXI dashboard: {url}  (ROS {ros.host}:{ros.port})")
    if os.environ.get("DEXI_NO_BROWSER") != "1":
        threading.Timer(1.0, lambda: webbrowser.open(url)).start()
    dash.run()


if __name__ == "__main__":
    main()
