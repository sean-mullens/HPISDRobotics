"""AVR flow, ported from Node-RED. Entry point.

    python main.py              # dashboard on http://127.0.0.1:1880/
    ROS2_WEBSOCKET_URL=ws://SIM_IP:9090 python main.py
    AVR_LOCAL_HW=1 python main.py   # drive Pi servos/LEDs directly, not via DEXI ROS

Ports the 5 enabled tabs of flows.json: LED Demo, April Tag Scanner,
Flash LED New, Container Pusher Motors, Telemetry UI.
"""
import os
import signal

from context import Bus, FlowContext
from dashboard import Dashboard
from dexi import Dexi
from rosbridge import RosBridge
from flows.april_tag import AprilTagScanner
from flows.container_pusher import ContainerPusher
from flows.flash_led import FlashLed
from flows.led_demo import LedDemo
from flows.telemetry import TelemetryUI


def build():
    bus = Bus()
    ros = RosBridge()
    dexi = Dexi(ros)

    led_demo = LedDemo(FlowContext(bus), dexi)
    flash = FlashLed(FlowContext(bus), dexi)
    april = AprilTagScanner(FlowContext(bus), ros, flash)
    container = ContainerPusher(FlowContext(bus), dexi, ros)
    telemetry = TelemetryUI(FlowContext(bus), ros)
    tabs = [led_demo, flash, april, container, telemetry]

    handlers = {
        "led_demo_purple": lambda v: led_demo.action("led_demo_purple"),
        "led_demo_teal": lambda v: led_demo.action("led_demo_teal"),
        "led_demo_off": lambda v: led_demo.action("led_demo_off"),
        "flash_red": lambda v: flash.set_color_toggle("red", v),
        "flash_green": lambda v: flash.set_color_toggle("green", v),
        "flash_blue": lambda v: flash.set_color_toggle("blue", v),
        "flash_magenta": lambda v: flash.set_color_toggle("magenta", v),
        "flash_master_off": lambda v: flash.master_off(),
        "flash_period": lambda v: flash.set_period(int(v)),
        "apriltag_enable": lambda v: april.set_enabled(bool(v)),
        "servo_extend": lambda v: container.set_extended(True),
        "servo_retract": lambda v: container.set_extended(False),
    }

    dash = Dashboard(bus, handlers,
                     host=os.environ.get("AVR_UI_HOST", "127.0.0.1"),
                     port=int(os.environ.get("AVR_UI_PORT", "1880")))
    return ros, tabs, dash


def main():
    ros, tabs, dash = build()
    ros.start()
    for tab in tabs:
        tab.start()

    def shutdown(*_):
        for tab in tabs:
            if hasattr(tab, "stop"):
                tab.stop()
        ros.stop()
        raise SystemExit(0)

    signal.signal(signal.SIGINT, shutdown)
    signal.signal(signal.SIGTERM, shutdown)
    print(f"AVR dashboard: http://{dash.host}:{dash.port}/  (ROS {ros.host}:{ros.port})")
    dash.run()


if __name__ == "__main__":
    main()
