"""Self-checks + read-only DEXI flight diagnostics. Never arms or moves it.

Run: python test_dexi.py
Use --offline only when the drone is intentionally unavailable.
Use --native to include the Pi's private DDS serialization loopback over SSH.
"""
import json
import math
import os
import platform
import re
import shutil
import socket
import subprocess
import sys
import threading
import time
import urllib.request
from pathlib import Path
from urllib.parse import urlparse

LIVE_CONNECT_S = 3.0       # fail fast when the laptop is not on DEXI Wi-Fi
LIVE_SAMPLE_S = 3.0        # enough time to prove the 2 Hz Offboard minimum

HERE = Path(__file__).resolve().parent
VENV_PYTHON = HERE.parent / ".venv" / "bin" / "python"
if (__name__ == "__main__" and VENV_PYTHON.exists()
        and Path(sys.prefix).resolve() != VENV_PYTHON.parent.parent.resolve()):
    os.execv(VENV_PYTHON, [str(VENV_PYTHON), __file__, *sys.argv[1:]])
sys.path.insert(0, str(HERE.parent))

import dexi as dexi_mod
import roslibpy
from config import ENABLE_PX4, ENABLE_VISION, PI_URL, ROSBRIDGE_URL, PI_SSH
from context import Bus, FlowContext
from dexi import DEFAULT_PI_URL, Dexi, vehicle_command
from flows.april_tag_scanner import AprilTagScanner, apriltag_detections
from flows.flash_led_controller import FlashLedController
from flows.game_config import ROUTE_COLOR_BY_ID, RouteProgress
from flows.mission_image_scanner import MissionImageScanner
import flows.px4_raw_offboard as offboard_mod
from flows.px4_raw_offboard import PX4RawOffboard
from flows.telemetry_ui import convert_to_timestamp, round_voltage
from rosbridge import PX4_QOS, subscribe_topic


class FakeDexi:
    def __init__(self):
        self.calls = []

    def led_color(self, c):
        self.calls.append(("led", c))

    def arm(self):
        self.calls.append(("arm",))

    def disarm(self):
        self.calls.append(("disarm",))

    def calibrate_level(self):
        self.calls.append(("calibrate_level",))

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


# -- read-only hardware report ---------------------------------------------
LIVE_TOPICS = {
    "/fmu/out/vehicle_status": [
        "timestamp", "arming_state", "nav_state", "failsafe", "pre_flight_checks_pass",
        "failure_detector_status"],
    "/fmu/out/vehicle_status_v1": [
        "timestamp", "arming_state", "nav_state", "failsafe", "pre_flight_checks_pass",
        "failure_detector_status"],
    "/fmu/out/vehicle_local_position": [
        "timestamp", "x", "y", "z", "heading", "vx", "vy", "vz", "xy_valid", "z_valid",
        "v_xy_valid", "v_z_valid", "eph", "epv", "dist_bottom", "dist_bottom_valid"],
    "/fmu/out/vehicle_command_ack": ["timestamp", "command", "result", "result_param1"],
    "/fmu/out/vehicle_land_detected": ["timestamp", "landed", "ground_contact", "maybe_landed"],
    "/fmu/out/estimator_status_flags": [],
    "/fmu/out/failsafe_flags": [],
    "/fmu/out/health_report": [],
    "/fmu/out/vehicle_control_mode": [],
    "/fmu/out/vehicle_odometry": ["timestamp", "position", "velocity", "quality"],
    "/fmu/out/distance_sensor": [
        "timestamp", "current_distance", "min_distance", "max_distance", "orientation", "signal_quality"],
    "/fmu/out/sensor_optical_flow": [
        "timestamp", "pixel_flow", "delta_angle", "distance_m", "quality"],
    "/fmu/out/battery_status": ["timestamp", "voltage_v", "remaining", "warning", "data"],
    "/cam0/camera_info": ["width", "height", "distortion_model", "d", "k"],
    "/cam0/image_raw/compressed": ["format", "data"],
    "/apriltag_detections": ["detections"],
}
PX4_INPUTS = (
    "/fmu/in/vehicle_command",
    "/fmu/in/offboard_control_mode",
    "/fmu/in/trajectory_setpoint",
)
REQUIRED_LIVE_TOPICS = {
    "/fmu/out/failsafe_flags",
    "/fmu/out/vehicle_control_mode",
    "/fmu/out/vehicle_odometry",
    "/cam0/image_raw/compressed",
}
EVENT_TOPICS = {"/fmu/out/vehicle_command_ack"}


def _line(state, text):
    print(f"[{state}] {text}")


def _finite(payload, fields):
    return all(isinstance(payload.get(field), (int, float)) and math.isfinite(payload[field])
               for field in fields)


def _sample_summary(topic, payload):
    fields = LIVE_TOPICS[topic]
    summary = {field: payload.get(field) for field in fields if field in payload}
    if topic == "/cam0/image_raw/compressed" and "data" in summary:
        summary["data"] = f"{len(summary['data'])} encoded bytes"
    if topic == "/apriltag_detections":
        summary["detections"] = [d.get("id") for d in summary.get("detections") or []]
    if not fields:
        summary = payload
    summary["message_fields"] = sorted(payload)
    return summary


def _rosapi_peers(ros, service_name, topic):
    try:
        service = roslibpy.Service(ros, f"/rosapi/{service_name}", f"rosapi/{service_name.title()}")
        result = service.call(roslibpy.ServiceRequest({"topic": topic}), timeout=2)
        return result.get(service_name, [])
    except Exception:
        return []


def live_diagnostics():
    print("\n=== READ-ONLY FLIGHT READINESS ===")
    print(f"time={time.strftime('%Y-%m-%d %H:%M:%S %Z')} python={platform.python_version()} "
          f"platform={platform.platform()}")
    print(f"rosbridge={ROSBRIDGE_URL} pi={PI_URL} ENABLE_PX4={ENABLE_PX4} "
          f"ENABLE_VISION={ENABLE_VISION}")

    pi_ready = True
    try:
        response = urllib.request.urlopen(PI_URL.rstrip("/") + "/", timeout=LIVE_CONNECT_S)
        _line("PASS", f"Pi agent HTTP {response.status}")
    except Exception as exc:
        _line("FAIL", f"Pi agent unreachable: {type(exc).__name__}: {exc}")
        pi_ready = False

    parsed = urlparse(ROSBRIDGE_URL)
    try:
        with socket.create_connection((parsed.hostname, parsed.port or 9090), LIVE_CONNECT_S):
            pass
    except Exception as exc:
        _line("BLOCK", f"rosbridge unreachable: {type(exc).__name__}: {exc}")
        print("NEXT: join DEXI Wi-Fi, power the flight controller, then rerun this file.")
        return False

    ros = roslibpy.Ros(host=parsed.hostname, port=parsed.port or 9090)
    subscriptions = []
    try:
        ros.run(timeout=LIVE_CONNECT_S)
        _line("PASS", "rosbridge WebSocket connected")
        topics = set(ros.get_topics())
        relevant = sorted(topic for topic in topics
                          if topic.startswith("/fmu/") or "cam" in topic or "apriltag" in topic)
        print("relevant_topics=" + json.dumps(relevant))

        types = {}
        for topic in sorted(set(LIVE_TOPICS) | set(PX4_INPUTS)):
            if topic not in topics:
                continue
            try:
                types[topic] = ros.get_topic_type(topic)
            except Exception as exc:
                types[topic] = f"TYPE ERROR: {exc}"
        print("topic_types=" + json.dumps(types, sort_keys=True))

        samples = {}
        counts = {}
        lock = threading.Lock()

        def receive(topic):
            def save(payload):
                with lock:
                    counts[topic] = counts.get(topic, 0) + 1
                    samples[topic] = dict(payload or {})
            return save

        for topic in LIVE_TOPICS:
            if topic not in types or types[topic].startswith("TYPE ERROR"):
                continue
            sub = roslibpy.Topic(ros, topic, types[topic], throttle_rate=100, queue_length=1)
            subscribe_topic(sub, receive(topic), PX4_QOS if topic.startswith("/fmu/out/") else None)
            subscriptions.append(sub)
        time.sleep(LIVE_SAMPLE_S)

        required_missing = False
        for topic in LIVE_TOPICS:
            if topic not in topics:
                state = "BLOCK" if topic in REQUIRED_LIVE_TOPICS else "INFO"
                _line(state, f"missing topic {topic}")
                required_missing |= topic in REQUIRED_LIVE_TOPICS
                continue
            if topic not in samples:
                state = "BLOCK" if topic in REQUIRED_LIVE_TOPICS else "INFO"
                detail = "event-driven; no recent command" if topic in EVENT_TOPICS else \
                    f"no message received in {LIVE_SAMPLE_S:.0f}s"
                _line(state, f"{topic}: {detail}")
                required_missing |= topic in REQUIRED_LIVE_TOPICS
                continue
            _line("PASS", f"{topic}: {counts[topic]} messages sampled")
            print("  " + json.dumps(_sample_summary(topic, samples[topic]), sort_keys=True,
                                    default=str))

        position = samples.get("/fmu/out/vehicle_local_position")
        odometry = samples.get("/fmu/out/vehicle_odometry") or {}
        status = (samples.get("/fmu/out/vehicle_status_v1")
                  or samples.get("/fmu/out/vehicle_status"))
        control_mode = samples.get("/fmu/out/vehicle_control_mode")
        failsafe = samples.get("/fmu/out/failsafe_flags") or {}
        camera = samples.get("/cam0/image_raw/compressed")
        ready = pi_ready and ENABLE_PX4 and ENABLE_VISION and not required_missing
        if not ENABLE_PX4:
            _line("BLOCK", "ENABLE_PX4 is false")
        if not ENABLE_VISION:
            _line("BLOCK", "ENABLE_VISION is false")
        odom_position = odometry.get("position") or []
        if (not position and len(odom_position) >= 3
                and all(isinstance(v, (int, float)) and math.isfinite(v)
                        for v in odom_position[:3])):
            position = dict(zip(("x", "y", "z"), odometry["position"][:3]))
            position["heading"] = 0.0
            _line("PASS", "using live vehicle_odometry as the position fallback")
        if not position:
            _line("BLOCK", "takeoff has no local-position telemetry")
            ready = False
        elif not _finite(position, ("x", "y", "z", "heading")):
            _line("BLOCK", "local position contains missing/non-finite x, y, z, or heading")
            ready = False
        elif (failsafe.get("local_position_invalid", False)
              or failsafe.get("local_altitude_invalid", False)):
            _line("BLOCK", "PX4 estimator is not position-valid; inspect optical flow/range flags above")
            ready = False
        else:
            _line("READY", "PX4 local position is finite and valid")
        if not status and control_mode:
            _line("PASS", "using vehicle_control_mode for armed and Offboard confirmation")
        elif not status and not control_mode:
            _line("BLOCK", "no vehicle status or vehicle_control_mode")
            ready = False
        if not camera or not camera.get("data"):
            _line("BLOCK", "no camera frame; autonomous tag navigation cannot run")
            ready = False

        for topic in PX4_INPUTS:
            subscribers = _rosapi_peers(ros, "subscribers", topic)
            publishers = _rosapi_peers(ros, "publishers", topic)
            print(f"peers {topic}: subscribers={subscribers} publishers={publishers}")
            competitors = [node for node in publishers
                           if node != "/dexi/px4_offboard_manager"]
            if topic != "/fmu/in/vehicle_command" and competitors:
                _line("BLOCK", f"competing Offboard publishers on {topic}: {competitors}")
                ready = False
            elif topic != "/fmu/in/vehicle_command" and publishers:
                _line("PASS", "stock DEXI manager found; dashboard pauses it while flying")

        try:
            nodes = sorted(ros.get_nodes())
            print("offboard_nodes=" + json.dumps(
                [node for node in nodes if any(word in node.lower()
                                               for word in ("px4", "offboard", "micro", "agent"))]))
        except Exception as exc:
            _line("INFO", f"node inventory unavailable: {exc}")

        _line("READY" if ready else "BLOCK", "flight inputs look usable" if ready else
              "fix BLOCK lines, then rerun before a props-on test")
        return ready
    except Exception as exc:
        _line("BLOCK", f"rosbridge diagnostic failed: {type(exc).__name__}: {exc}")
        return False
    finally:
        for sub in subscriptions:
            try:
                sub.unsubscribe()
            except Exception:
                pass
        try:
            ros.terminate()
        except Exception:
            pass


assert _finite({"x": 0.0, "y": 1.0, "z": -1.0}, ("x", "y", "z"))
assert not _finite({"x": 0.0, "y": None, "z": -1.0}, ("x", "y", "z"))

LIVE_READY = None
if "--offline" not in sys.argv:
    LIVE_READY = live_diagnostics()

print("\n=== OFFLINE SELF-CHECKS (MOCKS; NO AIRCRAFT COMMANDS) ===", flush=True)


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

_, _tabs, _dash = main.build()
_pages = [(HERE.parent / "frontend" / name).read_text() for name in ("dashboard.html", "debug.html")]
_page = _pages[0]
_in_page = set().union(*(set(re.findall(r"act\('([a-z0-9_]+)'", page)) for page in _pages))
_in_code = set(_dash.handlers)
assert not _in_page - _in_code, f"dashboard buttons with no handler: {sorted(_in_page - _in_code)}"
assert not _in_code - _in_page, f"handlers with no dashboard button: {sorted(_in_code - _in_page)}"
assert _dash.app.test_client().get("/debug").status_code == 200

assert sum(isinstance(tab, PX4RawOffboard) for tab in _tabs) == 1
_flight = next(tab for tab in _tabs if isinstance(tab, PX4RawOffboard))
_scanner = next(tab for tab in _tabs if isinstance(tab, AprilTagScanner))
assert _scanner.tag_sink == _flight.on_tags
assert not {'ro_hb', 'ro_loop', 'atl_arm', 'atl_takeoff', 'atl_land'} & _in_code
assert {'ro_arm', 'ro_disarm', 'ro_offboard', 'ro_takeoff', 'ro_land', 'ro_move',
        'ro_run_route', 'ro_stop_route', 'route_climb', 'route_tune'} <= _in_code
assert all('request feed' not in page.lower() for page in _pages)
assert all('>Hover test</button>' in page and 'center over AprilTag 0' in page
           for page in _pages)

# Browser JavaScript must at least parse. The DOM behavior gets its focused
# geometry check below; this catches a missing brace that would disable every button.
if shutil.which("node"):
    for page in _pages:
        script = "\n".join(re.findall(r"<script[^>]*>(.*?)</script>", page, re.S))
        check = subprocess.run(["node", "--check", "-"], input=script,
                               capture_output=True, text=True)
        assert check.returncode == 0, check.stderr

# Deployment must remove the abandoned second owner and keep one controller.
_setup = (HERE.parent / "setup.sh").read_text()
_update = (HERE.parent / "update.sh").read_text()
assert "disable --now dexi-flight.service" in _setup
assert "dexi-flight.service" in _update and "rsync -az pi/*.py " in _update
assert not (HERE / "flows" / "stability_control.py").exists()
assert not (HERE.parent / "pi" / "flight_owner.py").exists()
assert "FLIGHT_TOKEN" not in (HERE.parent / "config.py").read_text()
print("PASS: dashboard wiring, single flight controller and deployment contracts")

# -- dexi request builders --------------------------------------------------
_kill_ros = FakeRos()
Dexi(_kill_ros).kill()
assert [msg["confirmation"] for _, msg in _kill_ros.published] == [0, 1, 2]
_kill = _kill_ros.published[-1][1]
assert _kill["command"] == 400 and _kill["param1"] == 0.0 and _kill["param2"] == 21196.0
assert _kill["timestamp"] > 0 and _kill["target_system"] == 1 and _kill["from_external"] is True
_arm = vehicle_command(400, param1=1, param2=0)
assert _arm["command"] == 400 and _arm["param1"] == 1.0 and _arm["param2"] == 0.0
assert _arm["source_component"] == 1 and _arm["confirmation"] == 0

# PX4's best-effort DDS outputs need their QoS carried over the websocket.
class _Wire:
    id_counter = 1
    def on(self, *_): pass
class _Topic:
    name = "/fmu/out/vehicle_local_position"
    message_type = "px4_msgs/msg/VehicleLocalPosition"
    compression = None
    throttle_rate = 50
    queue_length = 1
    _subscribe_id = None
    ros = _Wire()
    def _connect_topic(self, message): self.message = message
_topic = _Topic()
subscribe_topic(_topic, lambda _: None, PX4_QOS)
assert _topic.message["qos"] == PX4_QOS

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
off._on_local_pos({"x": 10.0, "y": 5.0, "z": 0.0, "heading": 0.0})
off._on_status({"nav_state": 14, "arming_state": 2})
off._control_running = True
off.move("forward")
assert round(off.ctx.get("setpoint_x"), 3) == 10.1
assert round(off.ctx.get("setpoint_y"), 3) == 5.0
off.move("up")
off.ctx.set("current_z", 0.0)
off.move("up")
assert off.ctx.get("setpoint_z") == -0.05
off.stop()

# PX4 installations that expose only vehicle_control_mode still provide the
# armed/offboard bits needed by the dashboard lifecycle waits.
off = PX4RawOffboard(ctx(), FakeDexi(), FakeRos())
off._on_control_mode({"flag_armed": True, "flag_control_offboard_enabled": True})
assert off.ctx.get("current_armed") is True
assert off.ctx.get("current_flight_mode") == offboard_mod.OFFBOARD_NAV_STATE

# arming cannot depend on optical flow becoming valid after arming
d = FakeDexi()
off = PX4RawOffboard(ctx(), d, FakeRos())
old_prestream = offboard_mod.PRESTREAM_S
offboard_mod.PRESTREAM_S = 0
threading.Timer(0.05, lambda: off._on_status({"nav_state": 0, "arming_state": 2})).start()
assert off.arm() is True
assert ("arm",) in d.calls
assert off.ctx.get("pos_stamp") == 0.0
offboard_mod.PRESTREAM_S = old_prestream
off.stop()

# PX4, not the dashboard, decides whether its estimator can enter Offboard.
# Missing telemetry must still send the command instead of hanging on position.
d = FakeDexi()
off = PX4RawOffboard(ctx(), d, FakeRos())
offboard_mod.PRESTREAM_S = 0
threading.Timer(0.05, lambda: off._on_status({"nav_state": 14, "arming_state": 2})).start()
assert off.offboard_mode() is True
assert any(call[0] == "set_mode" for call in d.calls)
assert off.ctx.get("pos_stamp") == 0.0
offboard_mod.PRESTREAM_S = old_prestream
off.stop()

# finite telemetry is usable for setpoints even while estimator flags warm up
off = PX4RawOffboard(ctx(), FakeDexi(), FakeRos())
off._on_local_pos({"x": 1.0, "y": 2.0, "z": 0.0, "xy_valid": False, "z_valid": False})
assert off.ctx.get("pos_stamp") > 0
assert off.ctx.get("position_valid") is False
assert off.ctx.bus.last["ro_position"] == "warming up"

# PX4 1.17 odometry is a complete fallback when local_position is silent.
off = PX4RawOffboard(ctx(), FakeDexi(), FakeRos())
off._on_failsafe_flags({"local_position_invalid": False, "local_altitude_invalid": False})
off._on_odometry({"position": [3.0, 4.0, -1.0], "velocity": [0.1, 0.2, 0.0],
                  "q": [1.0, 0.0, 0.0, 0.0]})
assert (off.ctx.get("current_x"), off.ctx.get("current_y"), off.ctx.get("current_z")) == (3.0, 4.0, -1.0)
assert off.ctx.get("pos_stamp") > 0 and off.ctx.get("position_valid") is True

# heartbeat and setpoint are one stamped stream, as PX4 and DEXI require
r = FakeRos()
off = PX4RawOffboard(ctx(), FakeDexi(), r)
off._on_local_pos({"x": 1.0, "y": 2.0, "z": -0.5, "heading": 0.2})
off.start_heartbeat()
time.sleep(0.08)
off.stop()
topics = {name for name, _ in r.published}
assert {"/fmu/in/offboard_control_mode", "/fmu/in/trajectory_setpoint"} <= topics
assert all(msg.get("timestamp", 0) > 0 for name, msg in r.published if name.startswith("/fmu/in/"))
assert any(name == "/dexi/pause_setpoints" and msg["data"] is True
           for name, msg in r.published)

# -- route: camera pixels -> metres -> PX4 local frame ------------------------
import math  # noqa: E402
from flows.game_config import TAG_SPACING_M  # noqa: E402
from flows.px4_raw_offboard import RouteMap, body_to_ned, tag_offset_body  # noqa: E402

_mounted_rot = offboard_mod.CAM_ROT_DEG
offboard_mod.CAM_ROT_DEG = 180                           # as mounted: top of frame = behind
fwd, right = tag_offset_body(320, 0, 640, 480, 1.0)
assert fwd < 0 and abs(right) < 1e-9, (fwd, right)
offboard_mod.CAM_ROT_DEG = 0                             # the checks and sims below model image-up = nose
fwd, right = tag_offset_body(320, 0, 640, 480, 1.0)      # top-centre of frame = ahead
assert fwd > 0 and abs(right) < 1e-9, (fwd, right)
fwd, right = tag_offset_body(640, 240, 640, 480, 1.0)    # right edge = right, half-HFOV out
assert abs(fwd) < 1e-9 and abs(right - math.tan(math.radians(31.1))) < 1e-6, (fwd, right)
n, e = body_to_ned(1.0, 0.0, math.pi / 2)                # facing east, ahead = east
assert abs(n) < 1e-9 and abs(e - 1.0) < 1e-9

route_map = RouteMap(0.0, 0.0, 0.0)                      # nose north, ID 0 guessed 1.5 m ahead
assert route_map.target(2) == (offboard_mod.HELIPAD_TO_TAG0_M + 2 * TAG_SPACING_M, 0.0)
route_map.fix(0, 1.6, 0.1)                               # ID 0 is really here
route_map.fix(1, 1.6 + TAG_SPACING_M, 0.2)               # ...and the line leans east a bit
t6 = route_map.target(6)
assert abs(t6[1] - (0.1 + 6 * 0.1)) < 0.02, t6          # later tags follow the measured line
assert route_map.has_fix(1) and not route_map.has_fix(2)
route_map.fix(2, 0.0, 5.0)                               # nonsense 90 deg turn -> axis kept
assert abs(route_map.axis[1]) < 0.1, route_map.axis

# Hover test is one press: arm/offboard, climb by the selected height, then
# center on HOVER_TAG_ID (0) and only report settled after a full SETTLE_S of stillness.
# Runs only against mocks.
def hover_sim(fault=None, seconds=3.0):
    d = FakeDexi()
    off = PX4RawOffboard(ctx(), d, FakeRos())
    off.arm = lambda: True
    off.offboard_mode = lambda: True
    off.climb_m = 0.4
    off._arm_z = 0.0                                          # armed on the ground by Hover test itself
    off.ctx.set("current_armed", True)
    off.ctx.set("current_flight_mode", offboard_mod.OFFBOARD_NAV_STATE)
    off._on_failsafe_flags({"local_position_invalid": False, "local_altitude_invalid": False})
    q, resets = [1.0, 0.0, 0.0, 0.0], 0
    assert off.takeoff() is False                             # no telemetry yet: refuse, don't arm
    off._on_odometry({"position": [1.0, 2.0, 0.0], "velocity": [0.0, 0.0, 0.0], "q": q})
    assert off.takeoff() is True
    started = time.time()
    while time.time() < started + seconds and ("land",) not in d.calls:
        settled = off.ctx.bus.last.get("route_state") == "hover settled"
        if fault and settled and fault["at"] is None:
            fault["at"] = time.time()
        if fault and fault["at"] is not None:
            q = fault.get("q", q)
            resets = fault.get("reset", resets)
            if "mode" in fault:
                off.ctx.set("current_flight_mode", fault["mode"])
        elif settled:
            break
        off._on_odometry({"position": [1.0, 2.0, off.ctx.get("setpoint_z")], "velocity": [0.0, 0.0, 0.0],
                          "angular_velocity": [0.0, 0.0, 0.0], "q": q, "reset_counter": resets})
        off.on_tags({"detections": [{"id": offboard_mod.HOVER_TAG_ID,
                                      "bbox": [300, 220, 40, 40]}], "w": 640, "h": 480})
        time.sleep(0.01)
    return off, d


old_tick = offboard_mod.TICK_S
offboard_mod.TICK_S = 0.01
off, d = hover_sim()
assert off.ctx.get("setpoint_z") == -0.4
assert off.ctx.bus.last.get("route_state") == "hover settled", off.ctx.bus.last.get("route_state")
off.land()
# hover-time slider: lands on its own that long after settling (well before stale position would)
offboard_mod.HOVER_TIME_S = 0.1
off, d = hover_sim()
off._hover_thread.join(0.5)
assert ("land",) in d.calls and not off._hover_thread.is_alive()
offboard_mod.HOVER_TIME_S = 10.0
tilt = math.radians(30)
for fault, why in (({"q": [math.cos(tilt / 2), math.sin(tilt / 2), 0.0, 0.0]}, "tilt"),
                   ({"reset": 1}, "estimator reset")):
    fault["at"] = None
    off, d = hover_sim(fault)
    assert ("land",) in d.calls, why
off, d = hover_sim({"at": None, "mode": 2}, seconds=2.0)  # pilot flips to position mode
assert ("land",) not in d.calls and off._hover_running is False
assert off.ctx.bus.last["ro_command"] == "pilot took control - autonomy stopped"
# Pilot took off in Position mode (armed by RC, so no _arm_z) and pressed Hover test
# at 0.7 m: hold that height and center from there - never climb another climb_m.
d = FakeDexi()
off = PX4RawOffboard(ctx(), d, FakeRos())
off.arm = lambda: True
off.offboard_mode = lambda: True
off.ctx.set("current_armed", True)
off.ctx.set("current_flight_mode", offboard_mod.OFFBOARD_NAV_STATE)
off._on_failsafe_flags({"local_position_invalid": False, "local_altitude_invalid": False})
off._on_odometry({"position": [0.0, 0.0, -0.7], "velocity": [0.0, 0.0, 0.0], "q": [1.0, 0.0, 0.0, 0.0]})
assert off.takeoff() is True
time.sleep(0.1)
assert abs(off.ctx.get("setpoint_z") - (-0.7)) < 1e-9, off.ctx.get("setpoint_z")
off.set_climb(off.climb_m + 0.05)                            # Up nudge still works relative to that
assert abs(off.ctx.get("setpoint_z") - (-0.75)) < 1e-9, off.ctx.get("setpoint_z")
off.land()
# PX4 auto-disarms ~10 s after Arm with no takeoff (seen on hardware
# 2026-10-03 13:38): the climb must stop at once, not wait it out and send Land.
d = FakeDexi()
off = PX4RawOffboard(ctx(), d, FakeRos())
off.arm = lambda: True
off.offboard_mode = lambda: True
off._arm_z = 0.0                                             # Hover test armed it on the ground
off.ctx.set("current_armed", True)
off.ctx.set("current_flight_mode", offboard_mod.OFFBOARD_NAV_STATE)
off._on_odometry({"position": [0.0, 0.0, 0.0], "velocity": [0.0, 0.0, 0.0], "q": [1.0, 0.0, 0.0, 0.0]})
assert off.takeoff() is True
time.sleep(0.05)
off.ctx.set("current_armed", False)
off._hover_thread.join(1.0)
assert not off._hover_thread.is_alive() and ("land",) not in d.calls
assert "PX4 disarmed" in off.ctx.bus.last["ro_command"]
offboard_mod.TICK_S = old_tick

# Settle gate: drift seen by the camera or by PX4, heading, rates, or a
# dropout each reset the 1 s timer. Duplicate / reordered / NaN fixes are refused.
from flows.px4_raw_offboard import Settle  # noqa: E402
gate = Settle(0.0)
still = dict(velocity=(0.0, 0.0), rates=(0.0, 0.0, 0.0), roll=0.0, pitch=0.0, yaw=0.0)
for i in range(30):
    assert gate.observe((0.02, 0.0), i * 0.05)
    done = gate.check(i * 0.05, **still)
assert done and gate.why == "settled"
assert not gate.observe((0.0, 0.0), 1.0)                  # duplicate stamp
assert not gate.observe((0.0, 0.0), 0.5)                  # out of order
assert not gate.observe((float("nan"), 0.0), 2.0)
for bad in (dict(velocity=(0.2, 0.0)), dict(yaw=math.radians(10)),
            dict(rates=(0.0, 0.0, math.radians(20))), dict(roll=math.radians(25))):
    gate = Settle(0.0)
    for i in range(30):
        gate.observe((0.02, 0.0), i * 0.05)
        assert not gate.check(i * 0.05, **dict(still, **bad)), bad
gate = Settle(0.0)
for i in range(30):                                        # tag sliding 0.12 m/s under the camera
    gate.observe((0.08 - 0.006 * i, 0.0), i * 0.05)
    assert not gate.check(i * 0.05, **still)
gate = Settle(0.0)
gate.observe((0.12, 0.0), 0.0)
gate.observe((0.12, 0.0), 0.05)
gate.observe((0.12, 0.0), 0.10)
gate.check(0.10, **still)
assert gate.why.startswith("centering")                    # 12 cm: above CENTER_IN_M
assert not gate.check(5.0, **still) and gate.why == "tag not fresh"

# Disarm from the dashboard only once back near the arming height.
off = PX4RawOffboard(ctx(), FakeDexi(), FakeRos())
off.ctx.set("current_armed", True)
off._arm_z = 0.0
off.ctx.set("current_z", -0.8)
assert off.disarm() is False and ("disarm",) not in off.dexi.calls
off.ctx.set("current_z", -0.05)
assert off.disarm() is not False


# Overlay arrows use the inverse camera transform: a tag seen in some pixel
# direction maps to NED and back to that same pixel direction, at every
# camera rotation, mirror and heading - so the yellow arrow points at the tag.
from flows.px4_raw_offboard import ned_to_image  # noqa: E402
_cam = (offboard_mod.CAM_ROT_DEG, offboard_mod.CAM_MIRROR)
for rot in (0, 90, 180, 270):
    for mirror in (False, True):
        offboard_mod.CAM_ROT_DEG, offboard_mod.CAM_MIRROR = rot, mirror
        for yaw in (0.0, 1.0, -2.5):
            for u, v in ((500, 240), (320, 60), (100, 400)):
                n, e = body_to_ned(*tag_offset_body(u, v, 640, 480, 1.0), yaw)
                dx, dy = ned_to_image(n, e, yaw)
                k = math.hypot(u - 320, v - 240) / math.hypot(dx, dy)
                assert abs(dx * k - (u - 320)) < 1e-6 and abs(dy * k - (v - 240)) < 1e-6
offboard_mod.CAM_ROT_DEG, offboard_mod.CAM_MIRROR = _cam
off = PX4RawOffboard(ctx(), FakeDexi(), FakeRos())
off._control_running = True
off.ctx.set("setpoint_x", 1.0)                             # pulled 1 m north, nose north
off._on_local_pos({"x": 0.0, "y": 0.0, "z": -1.0, "heading": 0.0, "vx": 0.0, "vy": 0.4})
_arrows = off.ctx.bus.last["flight_arrows"]
assert _arrows["cmd"] == [0.0, -1.0] or offboard_mod.CAM_ROT_DEG or offboard_mod.CAM_MIRROR, _arrows
assert _arrows["vel"] is not None and abs(math.hypot(*_arrows["vel"]) - 0.8) < 1e-3
off._control_running = False


# Tag offsets scale by camera height. Absolute PX4 z wandered 1.6-2.9 m on the
# floor (2026-10-05 log), so: rangefinder first, else height above the stream start,
# and odometry (no rangefinder field) must not wipe local_position's dist_bottom.
off = PX4RawOffboard(ctx(), FakeDexi(), FakeRos())
off._on_odometry({"position": [0.0, 0.0, -2.5], "q": [1.0, 0.0, 0.0, 0.0]})     # drifted z, sitting on the floor
assert off._altitude_src() == (2.5, "z-abs")
off.start_heartbeat()
off.stop()
off._on_odometry({"position": [0.0, 0.0, -3.5], "q": [1.0, 0.0, 0.0, 0.0]})     # lifted 1 m
assert off._altitude_src() == (1.0, "z-start"), off._altitude_src()
off._on_local_pos({"x": 0.0, "y": 0.0, "z": -3.5, "dist_bottom": 0.9, "dist_bottom_valid": True})
off._on_odometry({"position": [0.0, 0.0, -3.5], "q": [1.0, 0.0, 0.0, 0.0]})
assert off._altitude_src() == (0.9, "dist_bottom"), off._altitude_src()
off._on_distance({"current_distance": 0.95, "min_distance": 0.08, "max_distance": 8.0})
assert off._altitude_src() == (0.95, "range")
assert off.ctx.bus.last["flight_tick"]["alt_src"] == "dist_bottom"      # the tick reports the source live
off._range = (0.95, time.monotonic() - 5)                                # rangefinder went quiet
assert off._altitude_src()[1] == "dist_bottom"

# The tag is its own ruler: with corners (side px) the offset comes from TAG_SIZE_M,
# not PX4 height - z here claims 5 m, the tag says ~1 m, the tag wins.
off = PX4RawOffboard(ctx(), FakeDexi(), FakeRos())
off._on_odometry({"position": [0.0, 0.0, -5.0], "q": [1.0, 0.0, 0.0, 0.0]})
_focal = 320 / math.tan(math.radians(offboard_mod.CAM_HFOV_DEG) / 2)
_side = _focal * offboard_mod.TAG_SIZE_M / 1.0                          # what a tag looks like from 1.0 m
off.on_tags({"detections": [{"id": 0, "bbox": [0, 0, 1, 1], "side": _side, "center": [320 + _side, 240]}],
             "w": 640, "h": 480})
_fix = off._last_fix
assert abs(math.hypot(_fix["fwd"], _fix["right"]) - offboard_mod.TAG_SIZE_M) < 1e-6, _fix   # one tag-width away
assert off._altitude_src()[1] == "tag" and abs(off._altitude() - 1.0) < 1e-6

# Hover steers off the tag from the first fresh sighting - during the climb too
# (10-05: PX4 drifted the tag out of view before reaching height). Stale fixes never steer.
off = PX4RawOffboard(ctx(), FakeDexi(), FakeRos())
off._carrot = (0.0, 0.0)
off._fixes[offboard_mod.HOVER_TAG_ID] = ((0.3, 0.0), (0.3, 0.0), time.monotonic())
assert off._steer_to_tag() and 0 < off.ctx.get("setpoint_x") <= offboard_mod.HOVER_SPEED_MS * offboard_mod.TICK_S + 1e-9
off._fixes[offboard_mod.HOVER_TAG_ID] = ((0.3, 0.0), (0.3, 0.0), time.monotonic() - 5)
assert not off._steer_to_tag()

# Yaw sent to PX4 never strays more than YAW_STEP_DEG from the nose (no whipping round
# on an estimator yaw reset), and the hover setpoint stays leashed to the drone.
off = PX4RawOffboard(ctx(), FakeDexi(), FakeRos())
off.ctx.set("current_heading", math.radians(170))
off.ctx.set("setpoint_heading", math.radians(-170))                    # 20 deg away, across the +-180 seam
assert abs(math.degrees(off._yaw_command()) - 173) < 1e-6, math.degrees(off._yaw_command())
off.ctx.set("setpoint_heading", math.radians(171))
assert abs(math.degrees(off._yaw_command()) - 171) < 1e-6
off._carrot = (0.0, 0.0)
off._fixes[offboard_mod.HOVER_TAG_ID] = ((5.0, 0.0), (0.4, 0.0), time.monotonic())   # PX4 thinks the tag is far off
for _ in range(100):
    off._steer_to_tag()
assert math.hypot(off.ctx.get("setpoint_x"), off.ctx.get("setpoint_y")) <= offboard_mod.HOVER_LEASH_M + 1e-9

# Flight recorder: one folder per flight with ticks, tag sightings, the backend
# log and an annotated video; it keeps rolling after the stream stops until disarm.
import base64  # noqa: E402
import tempfile  # noqa: E402
import recorder as recorder_mod  # noqa: E402
from recorder import Recorder  # noqa: E402
recorder_mod.DISARM_TAIL_S = 0.2
_bus = Bus()
rec = Recorder(_bus, root=tempfile.mkdtemp())
rec.start()
off = PX4RawOffboard(FlowContext(_bus), FakeDexi(), FakeRos())
off._on_odometry({"position": [1.0, 2.0, 0.0], "q": [1.0, 0.0, 0.0, 0.0]})
off.start_heartbeat()                                                    # -> ro_control streaming -> session opens
time.sleep(0.1)
_frame = None
if recorder_mod.cv2 is not None:
    _ok, _jpg = recorder_mod.cv2.imencode(".jpg", recorder_mod.np.full((240, 320, 3), 90, recorder_mod.np.uint8))
    _frame = "data:image/jpeg;base64," + base64.b64encode(_jpg.tobytes()).decode()
for i in range(5):
    off._on_odometry({"position": [1.0, 2.0, -0.5], "q": [1.0, 0.0, 0.0, 0.0]})
    off.on_tags({"detections": [{"id": 0, "bbox": [300, 220, 40, 40]}], "w": 640, "h": 480})
    _bus.emit("vision_overlay", {"w": 320, "h": 240, "dets": [{"x": 150, "y": 110, "w": 20, "h": 20, "label": "tag 0"}]})
    if _frame:
        _bus.emit("camera_frame", _frame)
    time.sleep(0.12)
off._state("hover climb")
off.stop()                                                               # stream stops, still armed -> keeps recording
time.sleep(0.3)
assert rec.dir is not None, "recorder stopped before disarm"
_session = rec.dir
off._on_control_mode({"flag_armed": False})                              # disarmed -> closes DISARM_TAIL_S later
off._on_control_mode({"flag_armed": False})
time.sleep(0.5)
off._on_control_mode({"flag_armed": False})
time.sleep(0.6)
assert rec.dir is None, "recorder never closed after disarm"
rec.stop()
_ticks = (_session / "ticks.csv").read_text().splitlines()
assert len(_ticks) >= 6 and "alt_src" in _ticks[0] and "settle" in _ticks[0], _ticks[:2]
_tags = (_session / "tags.csv").read_text().splitlines()
assert len(_tags) == 6 and _tags[0].startswith("t,tag,fwd,right,x,y,z,vx,vy,yaw,alt"), _tags[:2]
_events = (_session / "events.txt").read_text()
assert "state: hover climb" in _events and "offboard stream started" in _events, _events
assert _bus.last["log_line"] and _bus.last["rec_status"].startswith("saved ")
if _frame:
    _video = recorder_mod.cv2.VideoCapture(str(_session / "video.mp4"))
    assert _video.get(recorder_mod.cv2.CAP_PROP_FRAME_COUNT) >= 4, "video has no frames"
import flight_check  # noqa: E402
assert len(flight_check.load(_session / "tags.csv")[1]) == 5           # the analyzer reads recorder output
flight_check.selftest()


# -- route: full sim - drifting optical flow, crooked placement, fake camera --
class SimFlash:
    def __init__(self):
        self.route = []

    def set_external(self, source, color):
        if source == "routeState" and color != "black":
            self.route.append(color)


def sim_route(hide=()):
    """10x time-scaled so it runs in seconds: every knob in m/s or s is scaled
    together, so the geometry per tick is exactly the real 10 Hz flight."""
    for knob, value in {"TICK_S": 0.01, "SPEED_MS": 4.0, "MEASURE_SPEED_MS": 2.5,
                        "SEARCH_WAIT_S": 0.15, "SEARCH_HOLD_S": 0.12,
                        "POS_STALE_S": 0.5, "LAND_LED_S": 0.0, "SETTLE_S": 0.1,
                        "SETTLE_SPEED_MS": 1.0, "CENTER_S": 1.5, "VISION_AGE_S": 0.075}.items():
        setattr(offboard_mod, knob, value)
    d, flash = FakeDexi(), SimFlash()
    off = PX4RawOffboard(ctx(), d, FakeRos(), RouteProgress(), flash)
    lean = math.radians(10)                               # route runs 10 deg off the nose
    tags = {i: (math.cos(lean) * (1.6 + i * TAG_SPACING_M) - math.sin(lean) * 0.2,
                math.sin(lean) * (1.6 + i * TAG_SPACING_M) + math.cos(lean) * 0.2)
            for i in range(7) if i not in hide}
    world = {"true": [0.0, 0.0], "z": 0.0, "drift": [0.0, 0.0], "landed_at": None}

    def physics():
        focal = 320 / math.tan(math.radians(offboard_mod.CAM_HFOV_DEG) / 2)
        tick = 0
        while world["landed_at"] is None:
            time.sleep(0.005)
            tick += 1
            armed = ("arm",) in d.calls
            offboard = any(call[0] == "set_mode" for call in d.calls)
            off._on_status({"nav_state": 14 if offboard else 0,
                            "arming_state": 2 if armed else 1})
            if ("land",) in d.calls:
                world["landed_at"] = tuple(world["true"])
                break
            est = [world["true"][0] + world["drift"][0], world["true"][1] + world["drift"][1]]
            step = [0.0, 0.0]
            if ("arm",) in d.calls:
                step = [(off.ctx.get("setpoint_x") - est[0]) * 0.1, (off.ctx.get("setpoint_y") - est[1]) * 0.1]
                world["z"] += (off.ctx.get("setpoint_z") - world["z"]) * 0.1
            world["true"][0] += step[0]
            world["true"][1] += step[1]
            moved = math.hypot(*step)
            world["drift"][0] += 0.03 * moved             # optical flow creeps 3 cm per metre, sideways + along
            world["drift"][1] += 0.05 * moved
            off._on_local_pos({"x": est[0], "y": est[1], "z": world["z"], "heading": 0.0,
                               "vx": step[0] / 0.05, "vy": step[1] / 0.05,       # 0.005 s tick, 10x time
                               "dist_bottom": 1.2, "dist_bottom_valid": True})
            if tick % 3 or off.map is None:
                continue
            dets = []
            for tag_id, (tn, te) in tags.items():
                fwd, right = tn - world["true"][0], te - world["true"][1]
                if abs(fwd) > 0.65 or abs(right) > 0.5:
                    continue
                u, v = 320 + right / 1.2 * focal, 240 - fwd / 1.2 * focal
                dets.append({"id": tag_id, "bbox": [u - 40, v - 40, 80, 80]})
            off.on_tags({"detections": dets, "w": 640, "h": 480})

    threading.Thread(target=physics, daemon=True).start()
    off.run_route()
    deadline = time.time() + 20
    while world["landed_at"] is None and time.time() < deadline:
        time.sleep(0.05)
    off.stop()
    world["landed_at"] = world["landed_at"] or "never"
    return d, flash.route, world["landed_at"], tags


COLORS = [ROUTE_COLOR_BY_ID[i] for i in range(7)]

# -- estimator heading reset mid-hover (10-08 15:58: 40 -> -10 deg, then it spun to chase 40) --
off = PX4RawOffboard(ctx(), FakeDexi(), FakeRos())
yaw_q = lambda deg: [math.cos(math.radians(deg) / 2), 0.0, 0.0, math.sin(math.radians(deg) / 2)]
off._on_odometry({"position": [0.0, 0.0, -1.0], "q": yaw_q(40), "reset_counter": 4})
off._control_running = True
off._settle = offboard_mod.Settle(math.radians(40))
off.ctx.set("setpoint_heading", math.radians(40))
off._on_odometry({"position": [0.0, 0.0, -1.0], "q": yaw_q(-10), "reset_counter": 5})
assert abs(math.degrees(off.ctx.get("setpoint_heading")) + 10) < 0.1, math.degrees(off.ctx.get("setpoint_heading"))
assert abs(math.degrees(off._settle.yaw_hold) + 10) < 0.1
assert abs(math.degrees(off._yaw_command()) + 10) < 0.1     # PX4 is told to hold the nose, not turn it
off._control_running = False

# -- Level horizon: one calibration command, never while armed or streaming --
d = FakeDexi()
off = PX4RawOffboard(ctx(), d, FakeRos())
assert off.calibrate_level() and ("calibrate_level",) in d.calls
off.ctx.set("current_armed", True)
d.calls.clear()
assert not off.calibrate_level() and not d.calls
off.ctx.set("current_armed", False)

# -- failsafe flags log only what matters indoors: no GPS/QGC/mission noise --
off = PX4RawOffboard(ctx(), FakeDexi(), FakeRos())
indoor = {k: True for k in offboard_mod.INDOOR_NORMAL_FLAGS}
off._on_failsafe_flags({**indoor, "offboard_control_signal_lost": True})     # landed, not streaming
assert off._noted["PX4 failsafe flags"] == "none", off._noted
off._control_running = True                                                 # streaming: a lost signal is real
off._on_failsafe_flags({**indoor, "offboard_control_signal_lost": True, "local_position_invalid": True})
assert off._noted["PX4 failsafe flags"] == "local_position_invalid, offboard_control_signal_lost", off._noted
off._control_running = False

# -- won't arm on a drifting height estimate (10-08 16:36: 0.12 m/s sitting on the pad) --
off = PX4RawOffboard(ctx(), FakeDexi(), FakeRos())
off.ctx.set("current_vz", 0.12)
assert "drifting" in off._preflight()
off.ctx.set("current_vz", 0.03)
assert off._preflight() is None

# -- hover-height slider: clamped, and live once the route took off itself --
off = PX4RawOffboard(ctx(), FakeDexi(), FakeRos())
off.set_climb(9)
assert off.climb_m == offboard_mod.CLIMB_RANGE_M[1]      # ceiling guard holds
off._ground_z = 0.0
off.set_climb(0.5)
assert off.ctx.get("setpoint_z") == -0.5
off.set_tuning({"key": "cam_rotation", "value": 107})
assert offboard_mod.CAM_ROT_DEG == 90
off.set_tuning({"key": "route_speed", "value": 9})
assert offboard_mod.SPEED_MS == 1.0
off.ctx.set("current_armed", True)                       # camera flips mid-air would invert the hold
off.set_tuning({"key": "cam_rotation", "value": 270})
assert offboard_mod.CAM_ROT_DEG == 90 and "refused" in off.ctx.bus.last["ro_command"]
off.ctx.set("current_armed", False)
offboard_mod.CAM_ROT_DEG = 0
offboard_mod.SPEED_MS = 0.4

d, leds, landed, tags = sim_route()
assert leds == COLORS, leds                              # every checkpoint, in order, no gaps
assert d.calls.index(("arm",)) < next(i for i, call in enumerate(d.calls) if call[0] == "set_mode")
assert landed != "never", "route never landed"
miss = math.hypot(landed[0] - tags[6][0], landed[1] - tags[6][1])
assert miss < 0.2, f"landed {miss:.2f} m from ID 6 despite drift correction"

d, leds, landed, _ = sim_route(hide=(3,))                # unseen tag never counts: land at it
assert leds == COLORS[:3], leds
assert landed != "never"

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
    const out=[], lines=[];
    const g={setTransform(){},clearRect(){},beginPath(){},moveTo(){},lineTo(x,y){lines.push([x,y]);},stroke(){},fill(){},
             strokeRect(x,y,w,h){out.push([x,y,w,h]);},
             fillRect(){},fillText(){},measureText:()=>({width:10}),font:'',textBaseline:''};
    const els={cam:{hidden:false,naturalWidth:600,naturalHeight:600,
                    getBoundingClientRect:()=>im},
               ovl:{getContext:()=>g,style:{},parentElement:{getBoundingClientRect:()=>box}}};
    const $=id=>els[id], LED={green:'#0f0'}, devicePixelRatio=1;
    let overlay={w:600,h:600,dets:[{x:300,y:300,w:60,h:60,label:'t',conf:1,color:'green'}]};
    let arrows={cmd:[1,0],vel:null};
    %s
    drawOverlay();
    console.log(JSON.stringify([...out[0], lines]));
    """ % src.group(0)
    p = subprocess.run(["node", "-e", harness], capture_output=True, text=True)
    assert p.returncode == 0, p.stderr
    return json.loads(p.stdout)

if shutil.which("node"):
    # img spans box x 50..350 (offset 50), y 0..300; a det at source 300/600
    # sits at the image's centre -> 50+150=200 across, 150 down.
    x, y, w, h, _lines = _overlay_rect()
    # cmd arrow (1, 0) = straight right from the image centre (200, 150),
    # 0.4 of the shorter image side (600 px at scale 0.5) long
    assert [round(v) for v in _lines[2]] == [320, 150], _lines
    assert (round(x), round(y)) == (200, 150), f"overlay offset wrong: {x},{y}"
    assert (round(w), round(h)) == (30, 30), f"overlay scale wrong: {w},{h}"

if "--native" in sys.argv:
    import runpy
    try:
        import rclpy  # noqa: F401
    except ImportError:
        remote = ("bash -lc 'cd ~/Dexi/pi && "
                  "for f in /opt/ros/*/setup.bash ~/ros2_jazzy/install/setup.bash "
                  "~/*_ws/install/setup.bash /opt/*_ws/install/setup.bash; do "
                  "[ -f \"$f\" ] && . \"$f\"; done; python3 test_flight_transport.py'")
        check = subprocess.run(["ssh", PI_SSH, remote])
        assert check.returncode == 0, "native DDS transport check failed"
    else:
        sys.path.insert(0, str(HERE.parent / "pi"))
        runpy.run_path(str(HERE.parent / "pi" / "test_flight_transport.py"))
else:
    print("SKIP: native DDS loopback (rerun with --native to test it on the Pi)")
print("PASS: all self-checks")
if LIVE_READY is False:
    print("BLOCK: live flight readiness failed; share the READ-ONLY FLIGHT READINESS section above")
    raise SystemExit(2)
if LIVE_READY is True:
    print("PASS: live flight readiness")
