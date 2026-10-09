"""AVR flow, ported from Node-RED. Entry point.

    python3 main.py                 # dashboard on http://127.0.0.1:1880/ (opens a browser)
    AVR_PI_URL=http://192.168.4.1:8088 python3 main.py   # LED/GPIO/servo via pi_agent.py
    ROS2_WEBSOCKET_URL=ws://SIM_IP:9090 python3 main.py
    AVR_ALL=1 python3 main.py       # also start the tabs disabled in the backup

Ports AVRNodeBackup.json. Enabled: LED Demo, April Tag Scanner, Flash LED New,
Container Pusher Motors, Telemetry UI. Disabled (widgets shown, flow started
only with AVR_ALL=1): Laser, Laser Demo, PX4 Telemetry, PX4 Arm/Takeoff/Land,
PX4 Raw Offboard Demo, AVR 2024 Mission 1, the three Compute Kit bring-up tabs.
Plus Mission Image Scanner, new for the 2026 game.
"""
import os
import signal
import threading
import webbrowser

from context import Bus, FlowContext
from dashboard import Dashboard
from dexi import Dexi
from logsetup import LOG_PATH, get_logger
from rosbridge import RosBridge
from flows.april_tag_yolo_scanner import AprilTagYoloScanner
from flows.avr_mission1 import AvrMission1
from flows.compute_kit import ComputeKit
from flows.container_pusher import ContainerPusher
from flows.flash_led_controller import FlashLedController
from flows.laser import Laser
from flows.laser_demo import LaserDemo
from flows.led_demo import LedDemo
from flows.mission_image_scanner import MissionImageScanner
from flows.px4_arm_takeoff_land import PX4ArmTakeoffLand
from flows.px4_raw_offboard import PX4RawOffboard
from flows.px4_telemetry import PX4Telemetry
from flows.telemetry_ui import TelemetryUI

log = get_logger("main")


def build():
    bus = Bus()
    ros = RosBridge()
    dexi = Dexi(ros)

    led_demo = LedDemo(FlowContext(bus), dexi)
    flash = FlashLedController(FlowContext(bus), dexi)
    scanner = AprilTagYoloScanner(FlowContext(bus), ros, flash)
    mission_scanner = MissionImageScanner(FlowContext(bus), ros, flash)
    container = ContainerPusher(FlowContext(bus), dexi, ros)
    telemetry = TelemetryUI(FlowContext(bus), ros)
    laser = Laser(FlowContext(bus), dexi)
    laser_demo = LaserDemo(FlowContext(bus), dexi)
    compute_kit = ComputeKit(FlowContext(bus), dexi)
    px4_tel = PX4Telemetry(FlowContext(bus), ros)
    px4_atl = PX4ArmTakeoffLand(FlowContext(bus), dexi, ros)
    px4_off = PX4RawOffboard(FlowContext(bus), dexi, ros, scanner.route)
    avr = AvrMission1(FlowContext(bus), dexi, ros)

    tabs = [led_demo, flash, scanner, mission_scanner, container, telemetry,
            laser, laser_demo, compute_kit, px4_tel, px4_atl, px4_off, avr]

    handlers = {
        # LED Demo
        "led_demo_purple": lambda v: led_demo.action("led_demo_purple"),
        "led_demo_teal": lambda v: led_demo.action("led_demo_teal"),
        "led_demo_pink": lambda v: led_demo.action("led_demo_pink"),
        "led_demo_rainbow": lambda v: led_demo.action("led_demo_rainbow"),
        "led_demo_galaxy": lambda v: led_demo.action("led_demo_galaxy"),
        "led_demo_off": lambda v: led_demo.action("led_demo_off"),
        # April Tag / YOLO Scanner
        "scan_apriltag_enable": lambda v: scanner.set_apriltag_enabled(bool(v)),
        "scan_yolo_enable": lambda v: scanner.set_yolo_enabled(bool(v)),
        "scan_threshold": lambda v: scanner.set_threshold(int(v)),
        "route_reset": lambda v: scanner.reset_route(),
        "route_mark_manual": lambda v: scanner.mark_route_manual(),
        # Mission Image Scanner
        "mission_scan_enable": lambda v: mission_scanner.set_enabled(bool(v)),
        # Flash LED New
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
        # Container Pusher Motors
        "servo_extend": lambda v: container.set_extended(True),
        "servo_retract": lambda v: container.set_extended(False),
        "servo_show_vars": lambda v: container.show_flow_vars(),
        # Telemetry UI
        "tui_capture": lambda v: telemetry.capture(),
        # Laser
        "laser_toggle": lambda v: laser.set_toggle(bool(v)),
        "laser_on": lambda v: laser.laser_on(),
        "laser_off": lambda v: laser.laser_off(),
        "laser_fire": lambda v: laser.fire_repeatedly(),
        # Compute Kit bring-up
        "ck_servo_open": lambda v: compute_kit.servo_open(),
        "ck_servo_close": lambda v: compute_kit.servo_close(),
        "ck_servo_slider": lambda v: compute_kit.servo_slider(int(v)),
        "ck_gpio_high": lambda v: compute_kit.gpio_high(),
        "ck_gpio_low": lambda v: compute_kit.gpio_low(),
        "ck_laser_pulse": lambda v: compute_kit.pulse_laser(),
        # PX4 Arm/Takeoff/Land
        "atl_arm": lambda v: px4_atl.arm(),
        "atl_takeoff": lambda v: px4_atl.takeoff(),
        "atl_land": lambda v: px4_off.land(),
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

    # Disabled tabs must not be executable merely because their widgets exist.
    def require_all(handler):
        def guarded(value):
            if os.environ.get("AVR_ALL") != "1":
                raise PermissionError("This AVR action is disabled (AVR_ALL is not 1)")
            return handler(value)
        return guarded

    for name in list(handlers):
        if name.startswith(("laser_", "ck_", "atl_", "ro_")) and name not in ("atl_land", "ro_land", "ro_stop_route"):
            handlers[name] = require_all(handlers[name])
    bus.emit("flight_enabled", False)
    bus.emit("ro_status", "AVR flight disabled: legacy controller lacks required safety supervision")

    dash = Dashboard(bus, handlers,
                     host=os.environ.get("AVR_UI_HOST", "127.0.0.1"),
                     port=int(os.environ.get("AVR_UI_PORT", "1880")))
    return ros, tabs, dash


def main():
    log.info(f"log file: {LOG_PATH}")
    log.info("env: "
             f"AVR_PI_URL={os.environ.get('AVR_PI_URL') or '(unset -> LED/GPIO/servo go to rosbridge!)'}  "
             f"ROS2_WEBSOCKET_URL={os.environ.get('ROS2_WEBSOCKET_URL') or 'ws://192.168.4.1:9090 (default)'}  "
             f"AVR_ALL={os.environ.get('AVR_ALL') or '0'}  "
             f"AVR_DEBUG={os.environ.get('AVR_DEBUG', '1')}")
    ros, tabs, dash = build()
    run_all = os.environ.get("AVR_ALL") == "1"
    ros.start()
    log.info(f"rosbridge connected: {ros.connected}")
    for tab in tabs:
        if getattr(tab, "ENABLED", True) or run_all:
            tab.start()
        else:
            log.info(f"{tab.name}: widgets only (AVR_ALL=1 to run it)")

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
    log.info(f"AVR dashboard: {url}  (ROS {ros.host}:{ros.port})")
    if os.environ.get("AVR_NO_BROWSER") != "1":
        threading.Timer(1.0, lambda: webbrowser.open(url)).start()
    dash.run()


if __name__ == "__main__":
    main()
