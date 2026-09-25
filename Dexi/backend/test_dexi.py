"""Self-checks for the ported logic. Run: python test_dexi.py  (no framework)."""
import json
import re
import shutil
import subprocess
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))

import dexi as dexi_mod
from context import Bus, FlowContext
from dexi import DEFAULT_PI_URL, Dexi, vehicle_command
from flows.april_tag_scanner import AprilTagScanner, apriltag_detections
from flows.flash_led_controller import FlashLedController
from flows.game_config import ROUTE_COLOR_BY_ID, RouteProgress
from flows.mission_image_scanner import MissionImageScanner
from flows.px4_raw_offboard import PX4RawOffboard
from flows.telemetry_ui import convert_to_timestamp, round_voltage


class FakeDexi:
    def __init__(self):
        self.calls = []

    def led_color(self, c):
        self.calls.append(("led", c))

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


def ctx():
    return FlowContext(Bus())


# -- public interface: one obvious command for each lifecycle step ----------
for script in ("install.sh", "setup.sh", "update.sh"):
    check = subprocess.run(["bash", "-n", str(HERE.parent / script)], capture_output=True, text=True)
    assert check.returncode == 0, check.stderr
assert (HERE.parent / "main.py").is_file()
assert (HERE.parent / "config.py").is_file()

# -- seam: every dashboard button maps to a handler, and vice versa -------
# The cheapest catch for "I pressed the button and nothing happened": a widget
# whose action was renamed, or a handler nobody can reach.
from backend import main  # noqa: E402

_, _, _dash = main.build()
_page = (HERE.parent / "frontend" / "dashboard.html").read_text()
_in_page = set(re.findall(r"act\('([a-z0-9_]+)'", _page))
_in_code = set(_dash.handlers)
assert not _in_page - _in_code, f"dashboard buttons with no handler: {sorted(_in_page - _in_code)}"
assert not _in_code - _in_page, f"handlers with no dashboard button: {sorted(_in_code - _in_page)}"
assert _dash.app.test_client().get("/debug").status_code == 200

# -- dexi request builders --------------------------------------------------
assert vehicle_command(400, param1=1, param2=0) == {"command": 400, "param1": 1.0, "param2": 0.0}

# -- Dexi routing sends LED/GPIO to the configured Pi agent, not rosbridge --
sent = []
dexi_mod._post = lambda base, payload: sent.append((base, payload))
d = Dexi(FakeRos())
assert d.pi_url == DEFAULT_PI_URL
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
sc = AprilTagScanner(ctx(), FakeRos(), spy)
assert sc.ctx.get("aprilTagToggle") is True          # scanning is live on launch
sc.set_apriltag_enabled(False)
sc.on_apriltag({"detections": [{"id": 1}]})
assert spy.seen == []                                # toggled off -> no LED
sc.set_apriltag_enabled(True)
sc.on_apriltag({"detections": [{"id": 3}]})
sc.on_apriltag({"detections": []})
assert spy.seen == [("aprilTagState", "blue"), ("aprilTagState", "black")], spy.seen

# -- scanner also advances Phase 1 RouteProgress as tags come in -----------
sc2 = AprilTagScanner(ctx(), FakeRos(), SpyFlash())
assert sc2.route.next_id == 0
sc2.on_apriltag({"detections": [{"id": 0}]})
assert sc2.route.next_id == 1
sc2.on_apriltag({"detections": [{"id": 5}]})   # out of order -> ignored
assert sc2.route.next_id == 1

# -- mission scanner: two-frame lock, short dropout hold, then release -------
spy2 = SpyFlash()
mission = MissionImageScanner(ctx(), spy2)
assert mission.ctx.get("missionImageToggle") is False
mission.set_enabled(True)
mission.on_detections({"detections": [{"label": "wheat", "confidence": 0.9}]})
assert spy2.seen == []
mission.on_detections({"detections": [{"label": "wheat", "confidence": 0.9}]})
assert spy2.seen == [("missionImageState", "green")]
for _ in range(3):
    mission.on_detections({"detections": []})
assert spy2.seen[-1] == ("missionImageState", "green")
mission.on_detections({"detections": []})
assert spy2.seen[-1] == ("missionImageState", "black")
mission.on_detections({"detections": [{"label": "water", "confidence": 0.9}]})
mission.on_detections({"detections": [{"label": "water", "confidence": 0.9}]})
assert spy2.seen[-1] == ("missionImageState", "blue")
mission.set_enabled(False)
assert spy2.seen[-1] == ("missionImageState", "black")
# a motion-blurred frame between two sharp ones still acquires
mission.set_enabled(True)
mission.on_detections({"detections": [{"label": "gasoline", "confidence": 0.9}]})
mission.on_detections({"detections": []})
mission.on_detections({"detections": [{"label": "gasoline", "confidence": 0.9}]})
assert spy2.seen[-1] == ("missionImageState", "red"), spy2.seen
mission.set_enabled(False)

# -- one scan mode owns the LED at a time ------------------------------------
from flows.vision_pipeline import VisionPipeline  # noqa: E402
mode_april = AprilTagScanner(ctx(), FakeRos(), SpyFlash())
mode_mission = MissionImageScanner(ctx(), SpyFlash())
pipeline = VisionPipeline(ctx(), mode_april, mode_mission)
pipeline.set_scan_mode("mission")
assert mode_april.ctx.get("aprilTagToggle") is False
assert mode_mission.ctx.get("missionImageToggle") is True
pipeline.set_scan_mode("off")
assert mode_april.ctx.get("aprilTagToggle") is False
assert mode_mission.ctx.get("missionImageToggle") is False

# -- only the selected mode's detector runs, and it gets the live threshold --
class _CountDet:
    calls = []
    def april_tags(self, img): self.calls.append("tag"); return []
    def mission_images(self, img, min_score): self.calls.append(("img", min_score)); return []
class _Frame:
    shape = (480, 640)
pipeline._det, pipeline.ready = _CountDet(), True
for _mode, _want in [("apriltag", ["tag"]), ("mission", [("img", 0.8)])]:
    pipeline.set_scan_mode(_mode)
    pipeline.set_threshold(80)
    _CountDet.calls = []
    pipeline._dispatch(_Frame, None, "x")
    assert _CountDet.calls == _want, (_mode, _CountDet.calls)
pipeline.set_scan_mode("off")
assert pipeline.submit("x") is False     # off: no decode, no detection
pipeline.ready = False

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

    # ORB and the Bridge component counter must not care which way DEXI is yawed.
    def _rotated(name, degrees):
        source = cv2.imread(str(_TPL / name))
        h, w = source.shape[:2]
        matrix = cv2.getRotationMatrix2D((w / 2, h / 2), degrees, 0.8)
        target = cv2.warpAffine(source, matrix, (w, h), borderValue=(235, 235, 235))
        image = np.full((480, 640, 3), 235, np.uint8)
        image[150:150 + h, 250:250 + w] = target
        return image

    for _name in ("wheat", "water", "gasoline", "toxic_fluid"):
        _got = det.mission_images(_rotated(f"{_name}.png", 45))
        assert _got and _got[0]["label"] == _name, (_name, _got)

        _source = cv2.imread(str(_TPL / f"{_name}.png"))
        _h, _w = _source.shape[:2]
        _src = np.float32([[0, 0], [_w - 1, 0], [_w - 1, _h - 1], [0, _h - 1]])
        _dst = np.float32([[12, 5], [_w - 8, 0], [_w - 1, _h - 12], [3, _h - 1]])
        _warped = cv2.warpPerspective(
            _source, cv2.getPerspectiveTransform(_src, _dst), (_w, _h),
            borderValue=(235, 235, 235))
        _warped = cv2.GaussianBlur(cv2.convertScaleAbs(_warped, alpha=0.7, beta=25),
                                  (5, 5), 0)
        _scene_warped = np.full((480, 640, 3), 235, np.uint8)
        _scene_warped[150:150 + _h, 250:250 + _w] = _warped
        _got = det.mission_images(_scene_warped)
        assert _got and _got[0]["label"] == _name, (_name, _got)
    for _bars in (1, 2, 3):
        _got = det.mission_images(_rotated(f"bridge_{_bars}.png", 90))
        assert _got and _got[0]["label"] == f"bridge_{_bars}", (_bars, _got)

    # motion blur: a moving drone streaks everything. Icons, bridges and tags must
    # survive a 12px streak (icons 16px), and a streaked bridge must never be misread
    from vision.detector import _streak  # noqa: E402
    for _name, _label, _px in [("wheat.png", "wheat", 16), ("toxic_fluid.png", "toxic_fluid", 16),
                               ("bridge_2.png", "bridge_2", 12), ("bridge_3.png", "bridge_3", 12)]:
        for _angle in (0, 60, 90):
            _g = _streak(cv2.cvtColor(_scene([(_name, (250, 150), 0.8)]), cv2.COLOR_BGR2GRAY),
                         _px, _angle)
            _got = det.mission_images(_g)
            assert _got and _got[0]["label"] == _label, (_label, _angle, _got)
    _tag = cv2.aruco.generateImageMarker(
        cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11), 4, 90)
    _centred = np.full((480, 640), 235, np.uint8)
    _centred[195:285, 275:365] = _tag           # the drone lines targets up centre-frame
    for _angle in (0, 45, 90):
        _g = _streak(_centred, 12, _angle)
        assert [d["id"] for d in det.april_tags(_g)] == [4], _angle

    _blackout = np.full((480, 640, 3), 235, np.uint8)
    cv2.circle(_blackout, (320, 240), 55, (0, 0, 0), -1)
    assert det.mission_images(_blackout)[0]["label"] == "blackout"

    _decoys = np.full((480, 640, 3), 235, np.uint8)
    for _x, _color in zip((80, 200, 320, 440), ((0, 0, 255), (0, 180, 0),
                                                   (255, 120, 0), (0, 220, 255))):
        cv2.rectangle(_decoys, (_x, 180), (_x + 70, 260), _color, -1)
    assert det.mission_images(_decoys) == []

    # water has little ink; weak wrong-template hypotheses must still lose.
    _w = det.mission_images(_scene([("water.png", (250, 150), 0.8)]))
    assert _w[0]["label"] == "water" and _w[0]["confidence"] > 0.5, _w

    # an April Tag is a black square full of white bars - it must not read as a
    # bridge image (bar count) or as an icon (template texture)
    # (mission mode runs without the tag detector, so no masking helps here)
    for _id in range(7):
        assert det.mission_images(_scene(tag_id=_id)) == [], _id

    # the synthetic camera feeds the same shape the ROS topic does
    from vision.detector import decode_jpeg  # noqa: E402
    _frame = decode_jpeg(FakeCamera().frame())
    assert _frame is not None and _frame.shape[:2] == (480, 640)
    assert [d["id"] for d in det.april_tags(_frame)] == [2]

    # full camera resolution still has a complete 125 ms budget at 8 FPS
    _large = cv2.resize(_scene([("wheat.png", (250, 150), 0.8)]), (1280, 720))
    det.mission_images(_large)
    _times = []
    for _ in range(10):
        _start = time.perf_counter()
        det.april_tags(_large)
        det.mission_images(_large)
        _times.append((time.perf_counter() - _start) * 1000)
    assert sorted(_times)[9] < 125, _times

    _targets = [{"label": "wheat", "confidence": 0.8, "bbox": [300, 200, 60, 60]},
                {"label": "water", "confidence": 0.99, "bbox": [10, 10, 80, 80]}]
    assert VisionPipeline._target_detection(_targets, 640, 480)["label"] == "wheat"


# -- overlay geometry: boxes must land on the target, not left/high of it ----
# The <img> is object-fit:contain AND centred in a larger .box, while the
# canvas is inset:0 on that .box. Ignoring the image's offset inside the box
# is exactly the bug this pins; the stub therefore models a non-zero offset.
def _overlay_rect():
    """Run the shipped drawOverlay against a stub DOM, return the first rect."""
    src = re.search(r"function drawOverlay\(\)\{.*?\n\}", _page, re.S)
    assert src, "drawOverlay not found in dashboard.html"
    harness = """
    const box={left:100,top:50,width:400,height:300};      // .box
    const im ={left:150,top:50,width:300,height:300};      // <img> centred in it
    const out=[];
    const g={setTransform(){},clearRect(){},beginPath(){},moveTo(){},lineTo(){},stroke(){},
             strokeRect(x,y,w,h){out.push([x,y,w,h]);},
             fillRect(){},fillText(){},measureText:()=>({width:10}),font:'',textBaseline:''};
    const els={cam:{hidden:false,naturalWidth:600,naturalHeight:600,
                    getBoundingClientRect:()=>im},
               ovl:{getContext:()=>g,style:{},parentElement:{getBoundingClientRect:()=>box}}};
    const $=id=>els[id], LED={green:'#0f0'}, devicePixelRatio=1;
    let overlay={w:600,h:600,dets:[{x:300,y:300,w:60,h:60,label:'t',conf:1,color:'green'}]};
    %s
    drawOverlay();
    console.log(JSON.stringify(out[0]));
    """ % src.group(0)
    p = subprocess.run(["node", "-e", harness], capture_output=True, text=True)
    assert p.returncode == 0, p.stderr
    return json.loads(p.stdout)

if shutil.which("node"):
    # img spans box x 50..350 (offset 50), y 0..300; a det at source 300/600
    # sits at the image's centre -> 50+150=200 across, 150 down.
    x, y, w, h = _overlay_rect()
    assert (round(x), round(y)) == (200, 150), f"overlay offset wrong: {x},{y}"
    assert (round(w), round(h)) == (30, 30), f"overlay scale wrong: {w},{h}"

print("PASS: all self-checks")
