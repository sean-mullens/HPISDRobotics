"""Self-checks for the ported logic. Run: python test_avr.py  (no framework)."""
import time

from context import Bus, FlowContext
from dexi import led_ring_color, servo_control, write_gpio
from flows.april_tag import AprilTagScanner, get_detections
from flows.container_pusher import ContainerPusher, threshold
from flows.flash_led import FlashLed
from flows.led_demo import LedDemo
from flows.telemetry import convert_to_timestamp


class FakeDexi:
    def __init__(self):
        self.calls = []

    def led_color(self, c):
        self.calls.append(("led", c))

    def servo(self, pin, angle):
        self.calls.append(("servo", pin, angle))

    def gpio(self, pin, state):
        self.calls.append(("gpio", pin, state))


class FakeRos:
    def __init__(self):
        self.subs = {}

    def subscribe(self, name, cb, message_type=""):
        self.subs[name] = cb

    def call_dexi(self, payload, cb=None):
        pass


def ctx():
    return FlowContext(Bus())


# -- get detections ----------------------------------------------------------
assert get_detections({"detections": []}) == ("no april tags detected", "black")
assert get_detections({"detections": [{"id": 1}]}) == ("red", "red")
assert get_detections({"detections": [{"id": 2}]}) == ("blue", "blue")
assert get_detections({"detections": [{"id": 3}]}) == ("green", "green")
assert get_detections({"detections": [{"id": 1}, {"id": 2}]}) == ("multiple april tags detected", "black")

# -- threshold -------------------------------------------------------------
assert threshold({"aux6": 0.9}) is False
assert threshold({"aux6": 0.1}) is True
assert threshold({"aux6": 0.5}) is None
assert threshold({}) is None

# -- timestamp -----------------------------------------------------------
assert convert_to_timestamp({"time_remaining_s": 3661}) == "1 hrs, 1 min, 1 sec"
assert convert_to_timestamp({"time_remaining_s": 0}) == "0 hrs, 0 min, 0 sec"

# -- dexi request builders ------------------------------------------------
assert led_ring_color("teal")["serviceRequest"] == {"color": "teal"}
assert servo_control("2", "130")["serviceRequest"] == {"pin": 2, "angle": 130}
assert write_gpio(4, "true")["serviceRequest"] == {"pin": 4, "state": True}

# -- LED demo ----------------------------------------------------------
d = FakeDexi()
LedDemo(ctx(), d).action("led_demo_teal")
assert d.calls == [("led", "teal")], d.calls

# -- container pusher: debounce + both servos --------------------------------
d = FakeDexi()
cp = ContainerPusher(ctx(), d, FakeRos())
cp.set_extended(True)
cp.set_extended(True)            # no state change -> ignored
cp.set_extended(False)
assert d.calls == [("servo", 1, 130), ("servo", 2, 130),
                   ("servo", 1, 45), ("servo", 2, 45)], d.calls

# -- flash controller: flashes while on, stops when off --------------------
d = FakeDexi()
fl = FlashLed(ctx(), d)
fl.start()
fl.set_color_toggle("blue", True)
fl.set_period(20)
time.sleep(0.15)
fl.master_off()
time.sleep(0.05)
assert ("led", "blue") in d.calls, d.calls
assert d.calls[-1] == ("led", "black"), d.calls
before = len(d.calls)
time.sleep(0.1)
assert len(d.calls) == before, "flashing should stop after master_off"
fl.stop()

# -- april tag scanner: only drives flash when enabled --------------------
class SpyFlash:
    def __init__(self):
        self.seen = []

    def flash(self, c):
        self.seen.append(c)


sf = SpyFlash()
sc = AprilTagScanner(ctx(), FakeRos(), sf)
sc._on_detections({"detections": [{"id": 1}]})
assert sf.seen == []                     # toggle off
sc.set_enabled(True)
sc._on_detections({"detections": [{"id": 3}]})
sc._on_detections({"detections": []})
assert sf.seen == ["green", "off"], sf.seen

print("PASS: all self-checks")
