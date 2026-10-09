"""Self-checks for the ported logic. Run: python3 test_avr.py  (no framework).

Covers the pure functions, the flow state machines, and the two seams that
produce "I pressed the button and nothing happened": the dashboard -> handler
wiring and the laptop -> Pi agent command vocabulary.
"""
import os
import re
import sys
import time
from pathlib import Path

os.environ.setdefault("AVR_NO_LED", "1")        # keep the Pi drivers quiet here
os.environ.setdefault("AVR_NO_SERVOKIT", "1")

import dexi as dexi_mod
from context import Bus, FlowContext
from dexi import Dexi, led_effect, led_ring_color, servo_control, vehicle_command, write_gpio
from flows.april_tag_yolo_scanner import apriltag_detections, yolo_detections, \
    AprilTagYoloScanner
from flows.avr_mission1 import AvrMission1
from flows.compute_kit import ComputeKit
from flows.container_pusher import ContainerPusher, threshold
from flows.flash_led_controller import FlashLedController
from flows.game_config import ROUTE_COLOR_BY_ID, RouteProgress
from flows.laser import Laser
from flows.led_demo import LedDemo
from flows.mission_image_scanner import mission_image_detection
from flows.px4_raw_offboard import PX4RawOffboard
from flows.telemetry_ui import convert_to_timestamp, round_voltage

HERE = Path(__file__).resolve().parent


class FakeDexi:
    def __init__(self):
        self.calls = []

    def led_color(self, c):
        self.calls.append(("led", c))

    def led_effect(self, name):
        self.calls.append(("effect", name))

    def servo(self, pin, angle):
        self.calls.append(("servo", pin, angle))

    def gpio(self, pin, state, board="computekit"):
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
        self.published.append((payload["serviceName"], payload.get("serviceRequest")))


def ctx():
    return FlowContext(Bus())


# -- dexi request builders (1:1 with the Node-RED nodes) -------------------
assert led_ring_color("magenta")["serviceRequest"] == {"color": "magenta"}
assert led_effect("rainbow")["serviceRequest"] == {"effect_name": "rainbow"}
assert servo_control("1", "130")["serviceRequest"] == {"pin": 1, "angle": 130}
# the AVR's write-gpio nodes carry boardtype "computekit", not the DEXI-5's "dexi5"
assert write_gpio("15", "true")["serviceRequest"] == {"pin": 15, "state": True,
                                                      "board": "computekit"}
command = vehicle_command(400, param1=1, param2=0)
assert command["command"] == 400 and command["param1"] == 1 and command["param2"] == 0
assert command["from_external"] and command["target_system"] == 1 and command["timestamp"] > 0

# -- Dexi routing: AVR_PI_URL sends LED/GPIO/servo to the Pi agent ---------
sent = []
real_post = dexi_mod._post
dexi_mod._post = lambda base, payload: sent.append((base, payload))
d = Dexi(FakeRos())
d.pi_url = "http://192.168.4.1:8088"
d.led_color("red")
d.gpio("15", True)
d.servo("0", 130)
assert sent == [("http://192.168.4.1:8088", {"cmd": "led", "color": "red"}),
                ("http://192.168.4.1:8088", {"cmd": "gpio", "pin": 15, "state": True}),
                ("http://192.168.4.1:8088", {"cmd": "servo", "pin": 0, "angle": 130})], sent

# led-effect has no Pi-agent path: it must still go to rosbridge even with a Pi URL
r = FakeRos()
d = Dexi(r)
d.pi_url = "http://192.168.4.1:8088"
before = len(sent)
d.led_effect("galaxy")
assert len(sent) == before, "led_effect must not be POSTed to the agent"
assert r.published == [("/dexi/led_service/set_led_effect", {"effect_name": "galaxy"})], r.published

# -- seam: every cmd the laptop can POST is one the Pi agent knows ---------
sys.path.insert(0, str(HERE.parent / "pi"))
import pi_agent  # noqa: E402  (needs the pi/ dir on the path)

sent.clear()
d = Dexi(FakeRos())
d.pi_url = "http://x"
d.led_color("red"); d.gpio(1, True); d.servo(0, 90)
laptop_cmds = {payload["cmd"] for _, payload in sent}
assert laptop_cmds <= set(pi_agent.COMMANDS), \
    f"laptop sends {laptop_cmds - set(pi_agent.COMMANDS)} which pi_agent.py rejects"
assert set(pi_agent.COMMANDS) == {"led", "gpio", "servo"}, sorted(pi_agent.COMMANDS)

# -- seam: every dashboard button maps to a handler, and vice versa -------
import main  # noqa: E402

_, _, dash = main.build()
page = (HERE.parent / "frontend" / "dashboard.html").read_text()
in_page = set(re.findall(r"act\('([a-z0-9_]+)'", page))
in_code = set(dash.handlers)
assert not in_page - in_code, f"dashboard buttons with no handler: {sorted(in_page - in_code)}"
assert not in_code - in_page, f"handlers with no dashboard button: {sorted(in_code - in_page)}"
for name in ("atl_arm", "atl_takeoff", "atl_disarm", "ro_hb", "ro_loop", "ro_arm", "ro_move", "ro_run_route", "ck_gpio_high", "laser_on"):
    with __import__("unittest").TestCase().assertRaises(PermissionError):
        dash.handlers[name](None)

# -- 2026 game_config: route/Hangar tag -> LED colour map -----------------
assert ROUTE_COLOR_BY_ID == {0: "yellow", 1: "red", 2: "green", 3: "blue",
                             4: "purple", 5: "orange", 6: "magenta"}

# -- RouteProgress: ordered checkpoints, no skipping (Rule 5.3.6) ----------
route = RouteProgress()
assert route.next_id == 0 and not route.done
assert route.advance(2) is False               # skip ahead -> rejected
assert route.next_id == 0
assert route.advance(0) is True
for tag_id in (1, 2, 3, 4, 5, 6):
    assert route.advance(tag_id) is True
assert route.done and route.next_id is None
assert route.autonomous is True
route.mark_manual()
assert route.autonomous is False
route.reset()
assert route.next_id == 0 and route.autonomous is True

# -- april tag "get detections" (2026 route/Hangar mapping) ----------------
assert apriltag_detections({"detections": []}) == ("no april tags detected", "black")
assert apriltag_detections({"detections": [{"id": 2}]}) == ("green", "green")
assert apriltag_detections({"detections": [{"id": 1}, {"id": 2}]}) == ("multiple april tags detected", "black")

# -- mission image scanner: Wheat/Water/Gas/Toxic/Bridge -> LED colour -----
assert mission_image_detection({"detections": []}) == ("no mission image detected", "black")
s, c = mission_image_detection({"detections": [{"label": "wheat", "confidence": 0.95}]})
assert c == "green" and s.startswith("wheat detected"), (s, c)
s, c = mission_image_detection({"detections": [{"label": "bridge_3", "confidence": 0.8}]})
assert c == "blue", (s, c)
assert mission_image_detection({"detections": [{"label": "blackout", "confidence": 1.0}]}) \
    == ("blackout (inactive location)", "black")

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

# -- LED Demo: colours vs effects take different service calls ------------
d = FakeDexi()
demo = LedDemo(ctx(), d)
demo.action("led_demo_pink")
demo.action("led_demo_rainbow")
demo.action("nonsense")                    # unknown button must be a no-op
assert d.calls == [("led", "pink"), ("effect", "rainbow")], d.calls

# -- container pusher: de-bounce + both servo ports ----------------------
assert threshold({"aux6": 0.9}) is False
assert threshold({"aux6": 0.1}) is True
assert threshold({"aux6": 0.5}) is None     # dead band -> no change
assert threshold({}) is None
d = FakeDexi()
pusher = ContainerPusher(ctx(), d, FakeRos())
pusher.set_extended(True)
pusher.set_extended(True)                   # explicit buttons retry; RC remains debounced
pusher.set_extended(False)
ports = pusher.ctx.get("container_servo_pin_numbers")
assert d.calls == [("servo", ports[0], 130), ("servo", ports[1], 130),
                   ("servo", ports[0], 130), ("servo", ports[1], 130),
                   ("servo", ports[0], 45), ("servo", ports[1], 45)], d.calls

# -- compute kit bring-up: KY-008 pulse loop toggles and stops ------------
d = FakeDexi()
ck = ComputeKit(ctx(), d)
ck.servo_open()
ck.gpio_high()
assert d.calls == [("servo", 0, 0), ("gpio", 0, True)], d.calls
ck.pulse_laser()
time.sleep(0.6)
assert ck.ctx.get("laser_pulsing") is True
ck.pulse_laser()                            # second press stops it
assert ck.ctx.get("laser_pulsing") is False
assert d.calls[-1] == ("gpio", 15, False), d.calls
before = len(d.calls)
time.sleep(0.3)
assert len(d.calls) == before, "pulse loop should stop after the second press"
ck.stop()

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
assert spy.seen == [("aprilTagState", "blue"), ("aprilTagState", "black")], spy.seen

# -- scanner also advances Phase 1 RouteProgress as tags come in -----------
sc2 = AprilTagYoloScanner(ctx(), FakeRos(), SpyFlash())
assert sc2.route.next_id == 0
sc2._on_apriltag({"detections": [{"id": 0}]})
assert sc2.route.next_id == 1
sc2._on_apriltag({"detections": [{"id": 5}]})   # out of order -> ignored
assert sc2.route.next_id == 1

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

# -- legacy AVR flight must fail closed, even with AVR_ALL enabled ------
for enabled in ("0", "1"):
    os.environ["AVR_ALL"] = enabled
    d, r = FakeDexi(), FakeRos()
    off = PX4RawOffboard(ctx(), d, r, RouteProgress())
    for action in (off.arm, off.offboard_mode, off.takeoff, off.start_heartbeat,
                   off.start_control_loop, off.run_route, lambda: off.move("forward")):
        try:
            action()
        except PermissionError:
            pass
        else:
            raise AssertionError("unsupervised AVR flight must be refused")
    assert not d.calls and not r.published
    off._running = {"heartbeat": True, "setpoints": True}
    off.ctx.set("route_running", True)
    off.land()
    assert d.calls == [("land",)]
    assert not any(off._running.values()) and not off.ctx.get("route_running")
os.environ.pop("AVR_ALL", None)

# -- actuator delivery: failures reach the caller; servo state stays unknown until sent --
from unittest.mock import Mock, patch
with patch.object(dexi_mod.urllib.request, "urlopen", side_effect=OSError("offline")):
    try:
        real_post("http://not-used", {"cmd": "led"})
        raise AssertionError("failed Pi POST must raise")
    except RuntimeError:
        pass
response = Mock(status=200)
response.read.return_value = b""
with patch.object(dexi_mod.urllib.request, "urlopen", return_value=response):
    real_post("http://not-used", {"cmd": "led"})
response.close.assert_called_once()

servo_dexi = Mock()
pusher = ContainerPusher(ctx(), servo_dexi, Mock())
assert pusher.ctx.get("previous_aux_state") is None
pusher.set_extended(False)
pusher.set_extended(False)
assert servo_dexi.servo.call_count == 4, "initial and repeated Retract must send both ports"
servo_dexi.servo.side_effect = [None, OSError("second servo failed")]
try:
    pusher.set_extended(True)
    raise AssertionError("partial servo failure must raise")
except OSError:
    pass
assert pusher.ctx.get("previous_aux_state") is None
servo_dexi.servo.side_effect = None
pusher.set_extended(True)
assert pusher.ctx.get("previous_aux_state") is True
before = servo_dexi.servo.call_count
pusher._on_rc({"aux6": 0.1})
assert servo_dexi.servo.call_count == before, "only RC repeats debounce"

led_dexi = Mock()
flash = FlashLedController(ctx(), led_dexi)
led_dexi.led_color.side_effect = OSError("ring disconnected")
try:
    flash.set_external("aprilTagState", "red")
    raise AssertionError("LED failure must raise")
except OSError:
    pass
assert "failed" in flash.delivery_error()
led_dexi.led_color.side_effect = None
flash.set_external("aprilTagState", "red")
assert not flash.delivery_error()
before = led_dexi.led_color.call_count
flash.set_external("aprilTagState", "red")
assert led_dexi.led_color.call_count == before, "repeat camera frames do not flood HTTP"
flash._delivered_at -= 4
assert "stale" in flash.delivery_error()

# -- a callback's blocking service call cannot hang the ROS reactor ---------
# roslibpy calls handlers on its reactor; blocking actuator calls need that same
# thread, so a scanner/RC handler driving an LED or servo used to park it forever.
import threading
from types import SimpleNamespace
from unittest.mock import patch
from twisted.internet import reactor, threads
import rosbridge
threading.Thread(target=reactor.run, kwargs={"installSignalHandlers": False}, daemon=True).start()
while not reactor.running:
    time.sleep(.01)
bridge = rosbridge.RosBridge.__new__(rosbridge.RosBridge)
bridge._client, bridge._lock, bridge._topics, bridge._type_cache = SimpleNamespace(is_connected=True), threading.Lock(), {}, {}
wired, done = [], threading.Event()
topic = SimpleNamespace(subscribe=wired.append)
with patch.object(rosbridge.roslibpy, "Topic", lambda *args, **kwargs: topic):
    bridge.subscribe("/apriltag_detections", lambda payload: done.set() if threads.blockingCallFromThread(reactor, lambda: True) else None,
                     message_type="apriltag_msgs/msg/AprilTagDetectionArray")
reactor.callFromThread(wired[0], {"detections": []})
assert done.wait(2), "subscription callback hung the ROS reactor"
reactor.callFromThread(reactor.stop)

print("PASS: all self-checks")
