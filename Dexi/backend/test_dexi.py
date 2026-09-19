"""Self-checks for the ported logic. Run: python test_dexi.py  (no framework)."""
import re
import time
from pathlib import Path

import dexi as dexi_mod
from context import Bus, FlowContext
from dexi import Dexi, led_ring_color, vehicle_command, write_gpio
from flows.april_tag_yolo_scanner import apriltag_detections, yolo_detections, \
    AprilTagYoloScanner
from flows.avr_mission1 import AvrMission1
from flows.flash_led_controller import FlashLedController
from flows.game_config import ROUTE_COLOR_BY_ID, RouteProgress
from flows.mission_image_scanner import mission_image_detection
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


# -- seam: every dashboard button maps to a handler, and vice versa -------
# The cheapest catch for "I pressed the button and nothing happened": a widget
# whose action was renamed, or a handler nobody can reach.
import main  # noqa: E402

HERE = Path(__file__).resolve().parent
_, _, _dash = main.build()
_page = (HERE.parent / "frontend" / "dashboard.html").read_text()
_in_page = set(re.findall(r"act\('([a-z0-9_]+)'", _page))
_in_code = set(_dash.handlers)
assert not _in_page - _in_code, f"dashboard buttons with no handler: {sorted(_in_page - _in_code)}"
assert not _in_code - _in_page, f"handlers with no dashboard button: {sorted(_in_code - _in_page)}"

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

# -- 2026 game_config: route/Hangar tag -> LED colour map -----------------
assert ROUTE_COLOR_BY_ID == {0: "yellow", 1: "red", 2: "green", 3: "blue",
                             4: "purple", 5: "orange", 6: "magenta"}

# -- RouteProgress: ordered checkpoints, no skipping (Rule 5.3.6) ----------
route = RouteProgress()
assert route.next_id == 0 and not route.done
assert route.advance(2) is False               # skip ahead -> rejected
assert route.next_id == 0
assert route.advance(0) is True
assert route.next_id == 1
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
sc.on_apriltag({"detections": [{"id": 1}]})
assert spy.seen == []                                # toggle off
sc.set_apriltag_enabled(True)
sc.on_apriltag({"detections": [{"id": 3}]})
sc.on_apriltag({"detections": []})
assert spy.seen == [("aprilTagState", "blue"), ("aprilTagState", "black")], spy.seen

# -- scanner also advances Phase 1 RouteProgress as tags come in -----------
sc2 = AprilTagYoloScanner(ctx(), FakeRos(), SpyFlash())
assert sc2.route.next_id == 0
sc2.on_apriltag({"detections": [{"id": 0}]})
assert sc2.route.next_id == 1
sc2.on_apriltag({"detections": [{"id": 5}]})   # out of order -> ignored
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

# -- px4 raw offboard: run_route drives RouteProgress + lands on completion --
import flows.px4_raw_offboard as offboard_mod
offboard_mod.CHECKPOINT_TIMEOUT_S = 0.05   # ponytail: shrink the dwell just for this test
d = FakeDexi()
route = RouteProgress()
off = PX4RawOffboard(ctx(), d, FakeRos(), route)
off.run_route()
for tag_id in range(7):
    time.sleep(0.02)
    route.advance(tag_id)
time.sleep(0.3)
assert route.done, route.next_id
assert ("land",) in d.calls, d.calls
assert off.ctx.get("route_running") is False

# -- vision: the detectors the 2026 scan-and-signal job depends on --------
# Synthetic scenes built from the same Game Manual templates the detector
# matches against. This proves the plumbing and the discrimination logic, NOT
# that detection survives real lighting or motion blur - only the field does.
try:
    import cv2  # noqa: E402
    import numpy as np  # noqa: E402
    from vision.detector import Detector  # noqa: E402
    from vision.fakecam import FakeCamera  # noqa: E402
except ImportError as exc:
    print(f"SKIP vision checks ({exc}) - pip install -r requirements.txt")
else:
    _TPL = HERE / "vision" / "templates"

    def _scene(paste=(), tag_id=None):
        img = np.full((480, 640, 3), 235, np.uint8)
        if tag_id is not None:
            m = cv2.aruco.generateImageMarker(
                cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11),
                tag_id, 90)
            img[40:130, 40:130] = cv2.cvtColor(m, cv2.COLOR_GRAY2BGR)
        for name, (x, y), sc in paste:
            t = cv2.resize(cv2.imread(str(_TPL / name)), None, fx=sc, fy=sc)
            h, w = t.shape[:2]
            img[y:y + h, x:x + w] = t
        return img

    det = Detector()

    # April Tags: tag36h11, the family the manual's Figure 13 actually uses
    for _id in (0, 3, 6):
        found = det.april_tags(_scene(tag_id=_id))
        assert [d["id"] for d in found] == [_id], (_id, found)

    # every printed target, at a scale the drone would plausibly see
    for _name, _label in [("wheat.png", "wheat"), ("water.png", "water"),
                          ("gasoline.png", "gasoline"), ("toxic_fluid.png", "toxic_fluid"),
                          ("bridge_1.png", "bridge_1"), ("bridge_2.png", "bridge_2"),
                          ("bridge_3.png", "bridge_3")]:
        got = det.mission_images(_scene([(_name, (250, 150), 0.8)]))
        assert got and got[0]["label"] == _label, (_label, got[:2])

    # water is the regression that matters: 12% ink, so its TRUE greyscale score
    # (~0.41) sits BELOW gasoline's FALSE score (~0.44) on the same patch. Only
    # the hue term separates them, so the floor must apply after it, not before.
    _w = det.mission_images(_scene([("water.png", (250, 150), 0.8)]))
    assert _w[0]["label"] == "water" and _w[0]["confidence"] > 0.5, _w

    # an April Tag is a black square full of white bars - it must not read as a
    # bridge image (bar count) or as an icon (template texture)
    _tag_scene = _scene(tag_id=5)
    _tags = det.april_tags(_tag_scene)
    assert det.mission_images(_tag_scene, exclude=[d["bbox"] for d in _tags]) == []

    # mission_image_detection maps what the detector emits to the right signal
    _s, _c = mission_image_detection({"detections": det.mission_images(
        _scene([("gasoline.png", (250, 150), 0.8)]))})
    assert _c == "red", (_s, _c)

    # the synthetic camera feeds the same shape the ROS topic does
    from vision.detector import decode_jpeg  # noqa: E402
    _frame = decode_jpeg(FakeCamera().frame())
    assert _frame is not None and _frame.shape[:2] == (480, 640)
    assert [d["id"] for d in det.april_tags(_frame)] == [2]

print("PASS: all self-checks")
