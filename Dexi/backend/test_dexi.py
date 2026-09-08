"""Self-checks for the ported logic. Run: python test_dexi.py  (no framework)."""
import time

import dexi as dexi_mod
from context import Bus, FlowContext
from dexi import Dexi, led_ring_color, vehicle_command, write_gpio
from flows.april_tag_yolo_scanner import apriltag_detections, yolo_detections, \
    AprilTagYoloScanner
from flows.avr_mission1 import AvrMission1
from flows.flash_led_controller import FlashLedController
from flows.laser import Laser
from flows.px4_raw_offboard import PX4RawOffboard
from flows.telemetry_ui import convert_to_timestamp, round_voltage


class FakeDexi:
    def __init__(self):
        self.calls = []

    def led_color(self, c):
        self.calls.append(("led", c))

    def gpio(self, pin, state, board="dexi5"):
        self.calls.append(("gpio", pin, state))

    def arm(self):
        self.calls.append(("arm",))

    def disarm(self):
        self.calls.append(("disarm",))

    def land(self):
        self.calls.append(("land",))

    def set_mode(self, *a):
        self.calls.append(("set_mode", a))

    def vehicle_command(self, cmd, **p):
        self.calls.append(("cmd", cmd, p))


class FakeRos:
    def __init__(self):
        self.subs = {}
        self.published = []

    def subscribe(self, name, cb, message_type="", throttle_rate=0):
        self.subs[name] = cb

    def publish(self, name, mtype, msg):
        self.published.append((name, msg))

    def call_dexi(self, payload, cb=None):
        pass


def ctx():
    return FlowContext(Bus())


# -- dexi request builders --------------------------------------------------
assert led_ring_color("magenta")["serviceRequest"] == {"color": "magenta"}
assert write_gpio("21", "true")["serviceRequest"] == {"pin": 21, "state": True, "board": "dexi5"}
assert vehicle_command(400, param1=1, param2=0) == {"command": 400, "param1": 1.0, "param2": 0.0}

# -- Dexi routing: DEXI_PI_URL sends LED/GPIO to the Pi agent, not rosbridge --
sent = []
dexi_mod._post = lambda base, payload: sent.append((base, payload))
d = Dexi(FakeRos())
d.pi_url = "http://192.168.4.1:8080"
d.led_color("red")
d.gpio("21", True)
assert sent == [("http://192.168.4.1:8080", {"cmd": "led", "color": "red"}),
                ("http://192.168.4.1:8080", {"cmd": "gpio", "pin": 21, "state": True})], sent

# -- april tag "get detections" -------------------------------------------
assert apriltag_detections({"detections": []}) == ("no april tags detected", "black")
assert apriltag_detections({"detections": [{"id": 2}]}) == ("blue", "blue")
assert apriltag_detections({"detections": [{"id": 1}, {"id": 2}]}) == ("multiple april tags detected", "black")

# -- yolo "get detections" ----------------------------------------------
s, c = yolo_detections({"detections": [{"class_name": "car", "confidence": 0.9},
                                       {"class_name": "tree", "confidence": 0.99}]}, 0.3)
assert c == "red" and s.startswith("Detected: car"), (s, c)
s, c = yolo_detections({"detections": [{"class_name": "car", "confidence": 0.5}]}, 0.9)
assert c == "black" and s.startswith("Not confident enough"), (s, c)
assert yolo_detections({"detections": []}, 0.3) == ("No valid objects detected", "black")

# -- telemetry function nodes -------------------------------------------
assert convert_to_timestamp({"time_remaining_s": 3661}) == "1 hrs, 1 min, 1 sec"
assert round_voltage({"voltage_v": 12.3456}) == 12.35

# -- laser: GPIO pins + fire toggle ------------------------------------
d = FakeDexi()
laser = Laser(ctx(), d)
laser.set_toggle(True)
laser.set_toggle(False)
assert d.calls == [("gpio", 21, True), ("gpio", 24, False)], d.calls

# -- flash controller: arbitration + flashing --------------------------
d = FakeDexi()
flash = FlashLedController(ctx(), d)
flash.start()
flash.set_color_toggle("manual_red_state", "red", True)
assert flash.ctx.get("active_led_caller_count") == 1
assert flash.ctx.get("led_loop_state") is True
flash.set_color_toggle("manual_blue_state", "blue", True)
assert flash.pick_color() == "blue"                 # last manual caller wins
flash.set_color_toggle("manual_blue_state", "blue", False)
assert flash.pick_color() == "red"
flash.set_period(20)
time.sleep(0.12)
assert ("led", "red") in d.calls, d.calls
flash.master_off()
time.sleep(0.05)
assert flash.ctx.get("active_led_caller_count") == 0
assert flash.ctx.get("led_loop_state") is False
assert d.calls[-1] == ("led", "black"), d.calls
before = len(d.calls)
time.sleep(0.1)
assert len(d.calls) == before, "flashing should stop after master_off"
flash.stop()

# -- scanner only drives flash when its toggle is on --------------------
class SpyFlash:
    def __init__(self):
        self.seen = []

    def set_external(self, source, color):
        self.seen.append((source, color))


spy = SpyFlash()
sc = AprilTagYoloScanner(ctx(), FakeRos(), spy)
sc._on_apriltag({"detections": [{"id": 1}]})
assert spy.seen == []                                # toggle off
sc.set_apriltag_enabled(True)
sc._on_apriltag({"detections": [{"id": 3}]})
sc._on_apriltag({"detections": []})
assert spy.seen == [("aprilTagState", "green"), ("aprilTagState", "black")], spy.seen

# -- avr mission: beam arms white, then tag id sets colour -------------
d = FakeDexi()
r = FakeRos()
avr = AvrMission1(ctx(), d, r)
avr.start()
r.subs["/dexi/gpio_input_22"]({"data": True})
assert d.calls[-1] == ("led", "white"), d.calls
r.subs["/detections"]({"detections": [{"id": 1}]})
assert d.calls[-1] == ("led", "red"), d.calls
avr.stop()

# -- px4 raw offboard: relative move math ------------------------------
r = FakeRos()
off = PX4RawOffboard(ctx(), FakeDexi(), r)
off.ctx.set("current_x", 10.0)
off.ctx.set("current_y", 5.0)
off.ctx.set("current_heading", 0.0)
off.move("forward")
assert round(off.ctx.get("setpoint_x"), 3) == 11.0
assert round(off.ctx.get("setpoint_y"), 3) == 5.0
off.move("up")
off.ctx.set("current_z", 0.0)
off.move("up")
assert off.ctx.get("setpoint_z") == -1.0

print("PASS: all self-checks")
