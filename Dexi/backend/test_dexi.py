"""Self-checks + read-only DEXI flight diagnostics. Never arms or moves it.

Run: python test_dexi.py
Use --offline only when the drone is intentionally unavailable.
Use --native to include the Pi's private DDS serialization loopback over SSH.
"""
import json
import inspect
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
from rosbridge import PX4_QOS, ROSBRIDGE_NODE, subscribe_topic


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

    def kill(self):
        self.calls.append(("kill",))

    def set_mode(self, *a):
        self.calls.append(("set_mode", *a))

    def vehicle_command(self, cmd, **p):
        self.calls.append(("cmd", cmd, p))


class FakeRos:
    def __init__(self):
        self.subs = {}
        self.published = []
        self.error = None

    def subscribe(self, name, cb, message_type="", throttle_rate=0):
        self.subs[name] = cb

    def publish(self, name, mtype, msg):
        self.published.append((name, msg))

    def flight_error(self):
        return self.error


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
            # the laptop (through rosbridge) must be the ONLY heartbeat/setpoint publisher:
            # a paused stock manager still sends heartbeats and keeps Offboard alive
            competitors = [node for node in publishers if node != ROSBRIDGE_NODE]
            if topic != "/fmu/in/vehicle_command" and competitors:
                _line("BLOCK", f"competing Offboard publishers on {topic}: {competitors} - stop the stock DEXI manager")
                ready = False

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
            ros.close()     # not terminate(): that stops the reactor the transport checks reuse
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
assert "_navigation_source" in inspect.getsource(main.build)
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
assert "s/offboard:=true/offboard:=false/g" in _setup  # stock DEXI manager off
assert "setup.sh\" --update" in _update and "rsync -az pi/*.py " in _setup  # update = setup minus bringup patch
assert not (HERE / "flows" / "stability_control.py").exists()
assert not (HERE.parent / "pi" / "flight_owner.py").exists()
assert "FLIGHT_TOKEN" not in (HERE.parent / "config.py").read_text()
print("PASS: dashboard wiring, single flight controller and deployment contracts")

# -- ENABLE_PX4=False refuses every flight action with 403; emergencies stay live --
import queue  # noqa: E402
from unittest.mock import patch as _patch  # noqa: E402
_emergency = {"kill_all", "ro_land", "ro_stop_route"}
_gated = {a for a in _in_code if a.startswith("ro_") or a in {"route_climb", "hover_time", "route_tune"}} - _emergency
_client = _dash.app.test_client()
with _patch.object(main, "ENABLE_PX4", False):
    for _action in sorted(_gated):
        _resp = _client.post("/action", json={"action": _action, "value": "forward"})
        assert _resp.status_code == 403, (_action, _resp.status_code)
assert all(_dash.handlers[a].__name__ != "guarded" for a in _emergency)
assert _client.post("/action", json={"action": "kill_all"}, environ_overrides={"REMOTE_ADDR": "10.0.0.2"}).status_code == 403
assert _client.post("/action", data='{"action":"kill_all"}', content_type="text/plain").status_code == 400

# -- a slow browser's stream is closed (EventSource reconnects), never silently dropped --
_slow = queue.Queue(maxsize=1)
_dash._clients.append(_slow)
_dash._fanout("ro_armed", True)
_dash._fanout("ro_armed", False)
assert _slow not in _dash._clients and _slow.get_nowait() is None
print("PASS: flight gate (403, emergencies exempt) and slow-stream reconnect")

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
real_post = dexi_mod._post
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

# -- LED delivery: a failed Pi POST reaches the caller and the route watchdog --
from unittest.mock import Mock, patch as _mock_patch  # noqa: E402
with _mock_patch.object(dexi_mod.urllib.request, "urlopen", side_effect=OSError("offline")):
    try:
        real_post("http://not-used", {"cmd": "led"})
        raise AssertionError("failed Pi POST must raise")
    except RuntimeError:
        pass
_response = Mock(status=200)
_response.read.return_value = b""
with _mock_patch.object(dexi_mod.urllib.request, "urlopen", return_value=_response):
    real_post("http://not-used", {"cmd": "led"})
_response.close.assert_called_once()
_led = Mock()
_flash = FlashLedController(ctx(), _led)
_led.led_color.side_effect = OSError("ring disconnected")
try:
    _flash.set_external("aprilTagState", "red")
    raise AssertionError("LED failure must raise")
except OSError:
    pass
assert "failed" in _flash.delivery_error()
_led.led_color.side_effect = None
_flash.set_external("aprilTagState", "red")
assert not _flash.delivery_error()
assert _flash.ctx.get("led_loop_state"), "a recovered active LED must restart its flash loop"
_sent = _led.led_color.call_count
_flash.set_external("aprilTagState", "red")
assert _led.led_color.call_count == _sent, "repeat camera frames do not flood HTTP"
_flash.set_external("routeState", "yellow")
_flash.set_color_toggle("manual_red_state", "red", True)
assert _flash.pick_color() == "yellow"            # the route's checkpoint colour beats manual

# Nov 2 17:11:35: one 1 s LED POST held the LED lock; the flight watchdog's delivery_error()
# waited on it inside the controller lock and the whole controller froze -> "navigation worker stalled"
_slow = Mock()
_slow.led_color.side_effect = lambda color: time.sleep(0.5)
_slow_flash = FlashLedController(ctx(), _slow)
threading.Thread(target=_slow_flash.set_external, args=("aprilTagState", "yellow"), daemon=True).start()
time.sleep(0.05)
_t0 = time.monotonic()
_slow_flash.delivery_error(); _slow_flash.pick_color()
assert time.monotonic() - _t0 < 0.05, "LED state reads must not wait on a POST to the Pi"
# Nov 2 17:20:54: the loop switching on with its first POST still in flight read as "LED delivery stale"
assert not _slow_flash.delivery_error(), _slow_flash.delivery_error()
_flash._delivered_at -= 4; _flash._loop_on_at -= 4
assert "stale" in _flash.delivery_error()

# -- a lost tag clears the LED at once - no hold ------------------------
_lost = FlashLedController(ctx(), Mock())
_lost.set_external("aprilTagState", "blue")
_lost.set_external("aprilTagState", "black")
assert _lost.pick_color() == "black", "lost tag must stop flashing immediately"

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
sc.on_apriltag({"detections": [{"id": 3}]})
sc.on_apriltag({"detections": [{"id": 3}, {"id": 5}]})            # second tag joins the frame
assert spy.seen[-1] == ("aprilTagState", "blue"), "keep the tag we had when another joins"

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

# -- px4 raw offboard -------------------------------------------------------
# Cancellation, fresh coherent telemetry, the publisher watchdog, landing evidence,
# map/projection geometry and a delayed/noisy closed-loop route (unittest classes,
# run together below with the transport checks).
import random  # noqa: E402
import unittest  # noqa: E402
from collections import deque  # noqa: E402
from types import SimpleNamespace  # noqa: E402
from unittest.mock import patch  # noqa: E402
import rosbridge  # noqa: E402
from flows.game_config import TAG_SPACING_M  # noqa: E402
from flows.telemetry_ui import TelemetryUI  # noqa: E402
from flows.vision_pipeline import VisionPipeline  # noqa: E402
flight = offboard_mod


HEALTH = {key: False for key in ("local_position_invalid", "local_altitude_invalid", "local_velocity_invalid",
                               "attitude_invalid", "angular_velocity_invalid")}
CAMERA = {"width": 640, "height": 480, "k": [500.0, 0.0, 320.0, 0.0, 500.0, 240.0, 0.0, 0.0, 1.0],
          "d": [], "distortion_model": "plumb_bob"}


def quaternion(roll=0.0, pitch=0.0, yaw=0.0):
    cr, sr, cp, sp, cy, sy = math.cos(roll / 2), math.sin(roll / 2), math.cos(pitch / 2), math.sin(pitch / 2), math.cos(yaw / 2), math.sin(yaw / 2)
    return [cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy]


def pose(stamp=None, position=(0.0, 0.0, 0.0), velocity=(0.0, 0.0, 0.0), angles=(0.0, 0.0, 0.0), reset=0, **changes):
    return dict({"_sample_time": flight.time.monotonic() if stamp is None else stamp,
                 "position": list(position), "velocity": list(velocity), "q": quaternion(*angles),
                 "angular_velocity": [0.0, 0.0, 0.0], "pose_frame": 1, "velocity_frame": 1,
                 "reset_counter": reset}, **changes)


def feed(off, armed=False, mode=0, landed=True, **changes):
    sample = pose(**changes)
    stamp = sample["_sample_time"]
    off._on_odometry(sample)
    off._on_failsafe_flags(dict(HEALTH, _sample_time=stamp))
    off._on_status({"_sample_time": stamp, "arming_state": 2 if armed else 1, "nav_state": mode})
    off._on_control_mode({"_sample_time": stamp, "flag_armed": armed, "flag_control_offboard_enabled": mode == 14})
    off._on_landed({"_sample_time": stamp, "landed": landed})
    return sample


class FakeFlash:
    def __init__(self):
        self.colors = []
        self.error = None

    def set_external(self, source, color):
        if self.error:
            raise RuntimeError(self.error)
        if color != "black":
            self.colors.append(color)

    def delivery_error(self):
        return self.error


class ControllerSafety(unittest.TestCase):
    def make(self, ready=True, **kwargs):
        off = flight.PX4RawOffboard(FlowContext(Bus()), FakeDexi(), FakeRos(), **kwargs)
        off._aiding = "opt_flow rng_hgt tilt_align"   # a healthy indoor estimator (baro off)
        self.addCleanup(off.stop)
        off._on_camera_info(dict(CAMERA))
        if ready:
            feed(off)
        return off

    def test_missing_pose_arm_and_offboard_refused(self):
        off = self.make(ready=False)
        self.assertFalse(off.arm())
        self.assertFalse(off.offboard_mode())
        self.assertFalse(off.prepare())
        self.assertEqual(off.dexi.calls, [])
        self.assertEqual(off.ros.published, [])

    def test_disabled_direct_actions_but_emergency_available(self):
        off = self.make(enabled=False, route=RouteProgress())
        for action in (off.arm, off.offboard_mode, off.prepare, off.takeoff, off.run_route, off.calibrate_level, off.disarm):
            self.assertFalse(action())
        self.assertEqual(off.dexi.calls, [])
        off.kill()
        self.assertEqual(off.dexi.calls, [("kill",)])

    def test_invalid_coherent_pose_fails_closed(self):
        for bad in ({"q": [float("nan"), 0, 0, 0]}, {"velocity": []}, {"pose_frame": 2},
                    {"velocity_frame": 3}, {"angular_velocity": None}, {"q": [0, 0, 0, 0]},
                    {"position": "bad"}, {"reset_counter": True}):
            with self.subTest(bad=bad):
                off = self.make()
                off._on_odometry(pose(**bad))
                self.assertFalse(off.ctx.get("pose_valid"))
                self.assertFalse(off.arm())

    def test_duplicate_and_old_pose_never_renew_freshness(self):
        off = self.make()
        stamp = off._sample_stamps["pose"]
        off._on_odometry(pose(stamp=stamp, position=(9, 9, 9)))
        off._on_odometry(pose(stamp=stamp - 5, position=(9, 9, 9)))
        self.assertEqual(off._sample_stamps["pose"], stamp)
        self.assertEqual(off.ctx.get("current_x"), 0)

    def test_malformed_mode_landed_cannot_refresh_valid_cache(self):
        off = self.make()
        stamps = dict(off._sample_stamps)
        for handler in (off._on_status, off._on_control_mode, off._on_landed):
            handler({"_sample_time": flight.time.monotonic()})
        for key in ("status", "control", "mode", "landed"):
            self.assertEqual(off._sample_stamps[key], stamps[key])

    def test_all_health_fields_must_be_explicitly_valid(self):
        off = self.make()
        off._on_failsafe_flags({"_sample_time": flight.time.monotonic(), "local_position_invalid": False})
        self.assertFalse(off.arm())
        feed(off)
        self.assertIsNone(off._preflight())

    def test_armed_arm_still_checks_freshness(self):
        off = self.make()
        feed(off, armed=True)
        off._sample_stamps["pose"] -= 10
        self.assertFalse(off.arm())

    def test_status_topics_tolerate_px4_rates(self):
        off = self.make()
        for key in ("landed", "mode", "health", "status", "control"):
            off._sample_stamps[key] -= 1.2        # 1 Hz land_detected, or one lost 2 Hz status packet
        self.assertIsNone(off._preflight())
        off._sample_stamps["landed"] -= 0.4
        self.assertEqual(off._preflight(), "landed state stale")
        off._sample_stamps["pose"] -= 1.1         # 20 Hz pose keeps the tight window
        self.assertIsNotNone(off._telemetry_error())

    def test_ground_armed_nudge_never_requests_offboard(self):
        off = self.make()
        feed(off, armed=True, landed=True)
        self.assertFalse(off.move("forward"))
        self.assertEqual(off.dexi.calls, [])
        self.assertEqual(off.ros.published, [])

    def test_reset_source_is_odometry_only(self):
        off = self.make()
        off._on_odometry(pose(reset=1))
        off._on_local_pos({"_sample_time": flight.time.monotonic(), "x": 90, "y": 90, "z": 90,
                           "xy_reset_counter": 1, "z_reset_counter": 1, "heading_reset_counter": 1})
        self.assertEqual(off.ctx.get("reset_count"), 1)
        self.assertEqual(off.ctx.get("current_x"), 0)

    def lpos(self, off, xy=0, z=0, heading=0, vxy=0, dxy=(0.0, 0.0), dz=0.0):
        off._on_local_pos({"_sample_time": flight.time.monotonic(), "heading_reset_counter": heading,
                           "vxy_reset_counter": vxy, "vz_reset_counter": 0, "xy_reset_counter": xy,
                           "z_reset_counter": z, "delta_xy": list(dxy), "delta_z": dz})

    def flying(self):
        off = self.make()
        feed(off, armed=True, mode=14, landed=False, reset=58, position=(1.0, 2.0, -1.0))
        self.lpos(off, xy=20, z=30, vxy=8)
        off._control_running = off._offboard_seen = True
        off._reset_hold = 58
        off.ctx.set("setpoint_x", 1.0); off.ctx.set("setpoint_y", 2.0); off.ctx.set("setpoint_z", -1.0)
        off._carrot, off._ground_z = (1.0, 2.0), 0.0
        off._fixes[0] = ((1.5, 2.5), (0.5, 0.5), 0.0)
        return off

    def test_liftoff_flow_reset_reanchors_instead_of_landing(self):
        # Nov 2 hover tests: opt_flow starts fusing after liftoff, EKF resets xy (+ velocity),
        # odometry resets 58 -> 60. Hold the same physical spot, don't land.
        for local_first in (True, False):
            with self.subTest(local_first=local_first):
                off = self.flying()
                odom = lambda: off._on_odometry(pose(reset=60, position=(1.3, 1.8, -1.0)))
                if not local_first:
                    odom()
                    self.assertTrue(off._watchdog(off._generation))   # inside the grace window
                self.lpos(off, xy=21, z=30, vxy=9, dxy=(0.3, -0.2))
                if local_first:
                    odom()
                self.assertTrue(off._watchdog(off._generation))
                off._reset_mismatch = None if off._reset_mismatch is None else off._reset_mismatch - 5
                self.assertTrue(off._watchdog(off._generation))
                self.assertEqual(off.dexi.calls, [])
                self.assertAlmostEqual(off.ctx.get("setpoint_x"), 1.3)
                self.assertAlmostEqual(off.ctx.get("setpoint_y"), 1.8)
                self.assertAlmostEqual(off.ctx.get("setpoint_z"), -1.0)
                self.assertEqual(off._carrot, (1.3, 1.8))
                self.assertAlmostEqual(off._fixes[0][0][0], 1.8)
                self.lpos(off, xy=21, z=31, vxy=9, dxy=(0.3, -0.2), dz=-0.1)   # height reset too
                off._on_odometry(pose(reset=61, position=(1.3, 1.8, -1.1)))
                self.assertTrue(off._watchdog(off._generation))
                self.assertAlmostEqual(off.ctx.get("setpoint_z"), -1.1)
                self.assertAlmostEqual(off._ground_z, -0.1)

    def test_resets_that_cant_be_reanchored_land(self):
        for fault in ("heading", "double", "no_delta"):
            with self.subTest(fault=fault):
                off = self.flying()
                if fault == "heading": self.lpos(off, xy=20, z=30, vxy=8, heading=1)
                if fault == "double": self.lpos(off, xy=22, z=30, vxy=8, dxy=(0.3, 0.0))
                if fault == "no_delta": off._on_local_pos({"_sample_time": flight.time.monotonic(), "heading_reset_counter": 0,
                                                           "vxy_reset_counter": 8, "vz_reset_counter": 0, "xy_reset_counter": 21,
                                                           "z_reset_counter": 30, "delta_xy": None, "delta_z": 0.0})
                self.assertFalse(off._watchdog(off._generation))
                self.assertEqual(off.dexi.calls, [("land",)])

    def test_kill_land_stop_cancel_delayed_arm_and_mode(self):
        for request in ("arm", "offboard_mode"):
            for emergency in ("kill", "land", "stop"):
                with self.subTest(request=request, emergency=emergency):
                    off = self.make()
                    entered, release = threading.Event(), threading.Event()
                    original = off._prestream
                    def delayed(generation=None):
                        entered.set()
                        release.wait(1)
                        return original(generation)
                    off._prestream = delayed
                    worker = threading.Thread(target=getattr(off, request))
                    with patch.object(flight, "PRESTREAM_S", 0):
                        worker.start()
                        self.assertTrue(entered.wait(1))
                        getattr(off, emergency)()
                        release.set()
                        worker.join(1)
                    self.assertFalse(worker.is_alive())
                    self.assertFalse(off._control_running)
                    self.assertFalse(any(c[0] in ("arm", "set_mode") for c in off.dexi.calls))
                    self.assertEqual(off.ros.published, [])

    def test_cancelled_worker_cannot_mutate_new_attempt(self):
        off = self.make()
        old = off._generation
        off.kill()
        off._carrot = (2, 3)
        off._init_setpoints()
        def late_worker():
            off._carrot_to_speed((99, 99), 100)
            off.land()
            off.stop()
        off._run_worker(late_worker, old)
        self.assertEqual(off._carrot, (2, 3))
        self.assertEqual(off.dexi.calls, [("kill",)])

    def test_move_cancel_cannot_change_target_or_reenter_mode(self):
        off = self.make()
        feed(off, armed=True, mode=14, landed=False, position=(1, 2, -1))
        off._init_setpoints()
        original = off.offboard_mode
        def cancel_first(generation=None):
            off.kill()
            return original(generation)
        off.offboard_mode = cancel_first
        self.assertFalse(off.move("forward"))
        self.assertEqual(off.ctx.get("setpoint_x"), 1)
        self.assertFalse(off._control_running)

    def test_prepare_target_refreshed_before_mode_handoff(self):
        off = self.make()
        off._control_running = True
        off._control_started = 0
        off._init_setpoints()
        feed(off, armed=True, landed=True, position=(3, 4, 0))
        def accept(*args):
            off.dexi.calls.append(("set_mode", *args))
            feed(off, armed=True, mode=14)
        off.dexi.set_mode = accept
        self.assertTrue(off.offboard_mode())
        self.assertEqual((off.ctx.get("setpoint_x"), off.ctx.get("setpoint_y")), (3, 4))

    def test_failed_offboard_request_stops_prestream(self):
        off = self.make()
        off._prestream = lambda generation=None: setattr(off, "_control_running", True) or True
        with patch.object(flight, "MODE_WAIT_S", 0):
            self.assertFalse(off.offboard_mode())
        self.assertFalse(off._control_running)
        self.assertFalse(off._offboard_seen)

    def test_ground_armed_still_checks_attitude_and_vertical_drift(self):
        off = self.make()
        feed(off, armed=True, landed=True, angles=(math.radians(6), 0, 0))
        self.assertEqual(off._preflight(), "ground attitude outside tested envelope")
        feed(off, armed=True, landed=True, velocity=(0, 0, 0.2))
        self.assertEqual(off._preflight(), "height estimate is drifting while on the ground")

    def test_climb_envelope_is_checked_by_watchdog(self):
        off = self.make()
        feed(off, armed=True, mode=14, landed=False, position=(0, 3, -1))
        off._control_running = off._offboard_seen = off._navigation_started = True
        off._flight_origin = (0, 0, 0)
        self.assertFalse(off._watchdog(off._generation))
        self.assertIn(("land",), off.dexi.calls)

    def test_route_reset_refuses_while_control_active(self):
        route = RouteProgress()
        route.advance(0)
        off = self.make(route=route)
        off._control_running = True
        self.assertFalse(off.reset_route())
        self.assertEqual(route.next_id, 1)
        off._control_running = False
        self.assertTrue(off.reset_route())
        self.assertEqual(route.next_id, 0)

    def test_stop_route_lands_and_stops_stream(self):
        off = self.make(route=RouteProgress())
        feed(off, armed=True, mode=14, landed=False)
        off._control_running = True
        off.ctx.set("route_running", True)
        off.stop_route()
        self.assertFalse(off._control_running)
        self.assertFalse(off.ctx.get("route_running"))
        self.assertIn(("land",), off.dexi.calls)

    def test_watchdog_covers_stale_hold_navigation_reset_and_led(self):
        for fault in ("stale", "stalled", "reset", "health", "owner", "led"):
            with self.subTest(fault=fault):
                flash = FakeFlash()
                off = self.make(flash=flash)
                feed(off, armed=True, mode=14, landed=False)
                off._control_running = off._offboard_seen = True
                off._reset_hold = 0
                if fault == "stale": off._sample_stamps["pose"] -= 5
                if fault == "stalled": off._navigation_started = True
                if fault == "reset":   # unexplained by local_position: lands once the grace runs out
                    off._on_odometry(pose(reset=1, position=(1, 2, -6)))
                    self.assertTrue(off._watchdog(off._generation))
                    off._reset_mismatch -= flight.RESET_GRACE_S + .1
                if fault == "health": off.ctx.set("position_valid", False)
                if fault == "owner": off.ros.error = "foreign heartbeat"
                if fault == "led":
                    off._navigation_started = True
                    off.ctx.set("route_running", True)
                    off._nav_stamp = flight.time.monotonic()
                    flash.error = "LED failed"
                self.assertFalse(off._watchdog(off._generation))
                self.assertFalse(off._control_running)
                self.assertEqual(off.dexi.calls, [("land",)])

    def test_hover_test_does_not_land_for_an_led_fault(self):
        flash = FakeFlash()
        off = self.make(flash=flash)
        feed(off, armed=True, mode=14, landed=False)
        off._control_running = off._offboard_seen = off._navigation_started = True
        off._reset_hold = 0
        off._nav_stamp = flight.time.monotonic()
        flash.error = "LED delivery stale"
        self.assertTrue(off._watchdog(off._generation))
        self.assertEqual(off.dexi.calls, [])

    def test_takeoff_refused_without_estimator_status(self):
        off = self.make()
        feed(off)
        off._aiding = ""
        self.assertIsNotNone(off._takeoff_height_error())
        off._aiding = "opt_flow rng_hgt tilt_align"     # baro off is the working indoor setup
        self.assertIsNone(off._takeoff_height_error())
        off._aiding = "baro_hgt opt_flow rng_hgt tilt_align"   # baro allowed: liftoff-gap backup
        self.assertIsNone(off._takeoff_height_error())

    def test_hover_lands_when_px4_height_drifts_off_the_rangefinder(self):
        # Nov 2 baro-on flights: PX4 z ran 1-3 m off the rangefinder in the air -> dives and runaways
        off = self.flying()                      # PX4 z -1.0
        off._ground_z, off._hover_running = 0.0, True
        def rng(agl):
            off._on_local_pos({"_sample_time": flight.time.monotonic(), "heading_reset_counter": 0, "vxy_reset_counter": 8,
                               "vz_reset_counter": 0, "xy_reset_counter": 20, "z_reset_counter": 30,
                               "delta_xy": [0.0, 0.0], "delta_z": 0.0, "z": -1.0, "dist_bottom": agl, "dist_bottom_valid": True})
        rng(0.9)
        self.assertTrue(off._watchdog(off._generation))       # 0.1 m: agree
        rng(0.3)
        self.assertTrue(off._watchdog(off._generation))       # 0.7 m off, but only just
        off._height_off = (0.7, off._height_off[1] - flight.PX4_HEIGHT_BAD_S - 0.1)
        rng(0.3)
        self.assertFalse(off._watchdog(off._generation))      # still off a second later -> land
        self.assertIn(("land",), off.dexi.calls)

    def test_estimate_dying_at_liftoff_cuts_motors_not_blind_land(self):
        # Nov 2 18:24: fake_hgt at liftoff, PX4 thought it fell 3 m/s and shot the drone up
        for height, expect in ((0.1, "kill"), (1.2, "land")):
            off = self.flying()
            off._ground_z = -1.0 + height          # flying() sits at z = -1.0
            off._climbing = True
            self.assertTrue(off._watchdog(off._generation))
            self.assertAlmostEqual(off._valid_agl, height)
            off.ctx.set("position_valid", False)
            self.assertFalse(off._watchdog(off._generation))
            self.assertIn((expect,), off.dexi.calls)
            self.assertNotIn(("land" if expect == "kill" else "kill",), off.dexi.calls)
        off = self.flying()                    # Nov 2 18:24: fake_hgt showed 0.1 s before the estimate went invalid
        off._ground_z, off._climbing = -1.0, True
        self.assertTrue(off._watchdog(off._generation))
        off._aiding = "fake_hgt gnd_effect in_air tilt_align"
        self.assertFalse(off._watchdog(off._generation))
        self.assertIn(("kill",), off.dexi.calls)

    def test_pilot_takeover_stops_without_commanding_land(self):
        off = self.make()
        feed(off, armed=True, mode=2, landed=False)
        off._control_running = off._offboard_seen = True
        self.assertFalse(off._watchdog(off._generation))
        self.assertFalse(off._control_running)
        self.assertEqual(off.dexi.calls, [])

    def test_stale_mode_is_not_evidence_of_pilot_takeover(self):
        off = self.make()
        feed(off, armed=True, mode=2, landed=False)
        off._control_running = off._offboard_seen = True
        off._sample_stamps["mode"] -= 5
        self.assertFalse(off._watchdog(off._generation))
        self.assertEqual(off.dexi.calls, [("land",)])

    def test_publisher_checks_reset_inside_publication_lock(self):
        off = self.make()
        feed(off, armed=True, mode=14, landed=False)
        off._control_running = off._offboard_seen = True
        off._reset_hold = 0
        off._on_odometry(pose(reset=1, position=(0, 0, -6)))
        off._reset_mismatch = flight.time.monotonic() - flight.RESET_GRACE_S - .1
        off._control_loop()
        self.assertEqual(off.ros.published, [])
        self.assertEqual(off.dexi.calls, [("land",)])

    def test_failed_stream_publish_lands(self):
        off = self.make()
        feed(off, armed=True, mode=14, landed=False)
        off._control_running = off._offboard_seen = True
        off.ros.publish = lambda *args: (_ for _ in ()).throw(TimeoutError("send expired"))
        off._control_loop()
        self.assertEqual(off.dexi.calls, [("land",)])
        self.assertFalse(off._control_running)
        off = self.make()
        feed(off, armed=True, mode=14, landed=False)
        off._control_running = True
        off.ros.publish = off.dexi.land = lambda *args: (_ for _ in ()).throw(ConnectionError("link down"))
        off._control_loop()
        self.assertFalse(off._control_running)
        self.assertIn("Land NOT sent", off.ctx.bus.last["ro_command"])

    def test_landing_does_not_confirm_manual_mode(self):
        off = self.make()
        feed(off, armed=True, mode=0, landed=False)
        with patch.object(flight, "LAND_CONFIRM_S", 0):
            off._confirm_land()
        self.assertIn("NOT confirmed", off.ctx.bus.last["ro_command"])
        feed(off, armed=False, mode=18, landed=True)
        off._confirm_land()
        self.assertEqual(off.ctx.bus.last["ro_command"], "landed + disarmed")

    def test_disarm_needs_landed_not_estimated_height(self):
        off = self.make()
        feed(off, armed=True, landed=False, position=(0, 0, -0.01))
        self.assertFalse(off.disarm())
        feed(off, armed=True, landed=True)
        self.assertTrue(off.disarm())
        self.assertEqual(off.dexi.calls, [("disarm",)])

    def test_ground_armed_route_still_climbs(self):
        off = self.make(route=RouteProgress())
        feed(off, armed=True, mode=14, landed=True)
        off.ctx.set("route_running", True)
        off.arm = lambda: True
        off.offboard_mode = lambda: True
        observed = []
        def observe_climb(*args):
            observed.append(off.ctx.get("setpoint_z"))
            off.stop()
            return False
        off._wait = observe_climb
        off._fly_route()
        self.assertEqual(observed, [-off.climb_m])

    def test_rejected_fix_keeps_whole_map_unchanged(self):
        route = flight.RouteMap(0, 0, 0)
        self.assertIsNotNone(route.fix(0, 1.6, 0.1))
        before = (route.anchor, route.axis, route.anchor_id, set(route.fixed))
        self.assertIsNone(route.fix(1, 1.6, 5))
        self.assertEqual((route.anchor, route.axis, route.anchor_id, route.fixed), before)
        self.assertIsNone(route.fix(1, 1.8, 0.1))  # impossible marker spacing
        self.assertEqual((route.anchor, route.axis, route.anchor_id, route.fixed), before)

    def test_settle_requires_continuous_fresh_frames(self):
        settle = flight.Settle(0)
        still = dict(velocity=(0, 0), rates=(0, 0, 0), roll=0, pitch=0, yaw=0)
        for n in range(30):
            settle.observe((0, 0), n * .05)
            settled = settle.check(n * .05, **still)
        self.assertTrue(settled)
        for n in range(3):
            settle.observe((0, 0), 3 + n * .05)
        self.assertFalse(settle.check(3.1, **still))
        self.assertEqual(settle.since, 3.1)
        self.assertFalse(settle.observe((float("nan"), 0), 4))
        self.assertFalse(settle.observe((0, 0), 3))

    def test_capture_interpolates_wrap_and_rejects_reset_or_sparse_history(self):
        off = self.make(ready=False)
        now = flight.time.monotonic()
        off._on_odometry(pose(stamp=now - .1, position=(1, 0, -1), angles=(0, 0, math.radians(179))))
        off._on_odometry(pose(stamp=now, position=(3, 0, -1), angles=(0, 0, math.radians(-179))))
        captured = off._capture_at(now - .05)
        self.assertAlmostEqual(captured[0], 2)
        self.assertAlmostEqual(abs(captured[8]), math.pi)
        self.assertIsNone(off._capture_at(now - .3))
        self.assertIsNone(off._capture_at(now + .3))
        off._on_odometry(pose(reset=1))
        self.assertIsNone(off._capture_at(now - .05))

    def test_calibrated_projection_removes_tilt_and_mount_rotation(self):
        import numpy as np
        off = self.make()
        square = np.array([[-.0635, -.0635], [-.0635, .0635], [.0635, .0635], [.0635, -.0635]])
        for rotation in (0, 90, 180, 270):
            for mirror in (False, True):
                angles = (.12, -.10, .5)
                corners = image_corners(square + [.2, -.1], 1.2, angles, rotation, mirror)
                with patch.object(flight, "CAM_ROT_DEG", rotation), patch.object(flight, "CAM_MIRROR", mirror):
                    measured = off._project_tag({"corners": corners}, {"w": 640, "h": 480}, angles)
                self.assertIsNotNone(measured)
                for value, expected in zip(measured, (.2, -.1, 1.2)):
                    self.assertAlmostEqual(value, expected, places=6)

    def test_camera_fix_uses_capture_pose_and_duplicate_is_ignored(self):
        off = self.make(ready=False)
        now = flight.time.monotonic()
        off._on_odometry(pose(stamp=now - .1, position=(1, 2, -1)))
        off._on_odometry(pose(stamp=now, position=(3, 2, -1)))
        frame = tag_frame(0, (0, 0), 1, now - .05)
        off.on_tags(frame)
        self.assertAlmostEqual(off._fixes[0][0][0], 2)
        self.assertEqual(off.ctx.bus.last["tag_fix"]["x"], "2.0000")
        old = off._fixes[0]
        frame["detections"][0]["corners"] = [[0, 0]] * 4
        off.on_tags(frame)
        self.assertEqual(off._fixes[0], old)

    def test_malformed_calibration_and_corners_fail_closed(self):
        off = self.make()
        frame = {"w": 640, "h": 480}
        for corners in (None, "bad", [[1, 2]] * 3, [[float("nan"), 2]] * 4):
            self.assertIsNone(off._project_tag({"corners": corners}, frame, (0, 0, 0)))
        off._on_camera_info(dict(CAMERA, k=[0] * 9))
        self.assertIsNone(off._camera_info)
        self.assertFalse(off.takeoff())

    def test_nonfinite_tuning_and_cancelled_ground_reference(self):
        off = self.make()
        original = (off.climb_m, off.hover_s, flight.SPEED_MS)
        for value in (float("nan"), float("inf"), None, "bad"):
            off.set_climb(value)
            off.set_hover_time(value)
            off.set_tuning({"key": "route_speed", "value": value})
        self.assertEqual((off.climb_m, off.hover_s, flight.SPEED_MS), original)
        off._ground_z = 10
        off.stop()
        off.set_climb(.5)
        self.assertEqual(off.ctx.get("setpoint_z"), 0)

    def test_nudge_math_and_yaw_leash(self):
        off = self.make()
        feed(off, armed=True, mode=14, landed=False, position=(10, 5, -1))
        off._control_running = True
        self.assertTrue(off.move("forward"))
        self.assertAlmostEqual(off.ctx.get("setpoint_x"), 10.1)
        self.assertAlmostEqual(off.ctx.get("setpoint_y"), 5)
        self.assertTrue(off.move("up"))
        self.assertAlmostEqual(off.ctx.get("setpoint_z"), -1.05)
        off.ctx.set("current_heading", math.radians(170))
        off.ctx.set("setpoint_heading", math.radians(-170))
        self.assertAlmostEqual(math.degrees(off._yaw_command()), 173)

    def test_seek_and_search_timeout_even_when_vehicle_never_reaches_target(self):
        off = self.make(route=RouteProgress())
        off.map = flight.RouteMap(0, 0, 0)
        off.ctx.set("route_running", True)
        clock = Clock()
        off._tick = lambda: clock.sleep(.05) or True
        with patch.object(flight, "time", clock):
            self.assertFalse(off._fly_to_tag(0))
            self.assertLess(clock.now, 100 + flight.TRANSIT_TIMEOUT_S + .2)
            started = clock.now
            self.assertFalse(off._search(0))
            self.assertLess(clock.now - started, flight.SEARCH_TIMEOUT_S + .2)


def image_corners(points, altitude, angles=(0, 0, 0), rotation=0, mirror=False):
    import numpy as np
    roll, pitch, yaw = angles
    cr, sr, cp, sp, cy, sy = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch), math.cos(yaw), math.sin(yaw)
    matrix = np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                       [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr], [-sp, cp * sr, cp * cr]])
    body = np.column_stack((points, np.full(4, altitude))) @ matrix
    rot = math.radians(rotation)
    right = -body[:, 0] * math.sin(rot) + body[:, 1] * math.cos(rot)
    up = body[:, 0] * math.cos(rot) + body[:, 1] * math.sin(rot)
    if mirror:
        right = -right
    return np.column_stack((320 + 500 * right / body[:, 2], 240 - 500 * up / body[:, 2])).tolist()


def tag_frame(tag, error, altitude, stamp):
    import numpy as np
    half = flight.TAG_SIZE_M / 2
    square = np.array([[-half, -half], [-half, half], [half, half], [half, -half]]) + error
    return {"_sample_time": stamp, "w": 640, "h": 480,
            "detections": [{"id": tag, "corners": image_corners(square, altitude, rotation=flight.CAM_ROT_DEG, mirror=flight.CAM_MIRROR)}]}


class Clock:
    def __init__(self):
        self.now = 100.0
        self.step = None

    def monotonic(self): return self.now
    def time(self): return self.now + 1000
    def time_ns(self): return int(self.time() * 1e9)
    def sleep(self, seconds):
        self.now += seconds
        if self.step:
            self.step(seconds)


class RouteSim:
    """Closed-loop route on a fake clock. Not PX4: a lagged, tilting point mass with a
    drifting estimator, delayed telemetry/setpoints and late, noisy, dropped camera frames.
    Good enough to catch timing/geometry regressions; SITL still owns the real transport."""
    SUB_S, TELEMETRY_S, FRAME_S = .01, .02, 1 / 15
    TELEMETRY_DELAY_S, SETPOINT_DELAY_S = .04, .08

    def __init__(self, off, hide=(), camera_delay=.12, lean=math.radians(2), layout=None):
        self.off, self.camera_delay = off, camera_delay
        self.clock, self.rng = Clock(), random.Random(7)
        layout = layout or {i: i * TAG_SPACING_M for i in range(7)}       # tag id -> metres past the first tag
        self.tags = {i: (math.cos(lean) * (1.6 + d) - math.sin(lean) * .1,
                         math.sin(lean) * (1.6 + d) + math.cos(lean) * .1)
                     for i, d in layout.items() if i not in hide}
        self.t = self.clock.now
        self.pos, self.vel, self.drift, self.tilt = [0.0] * 3, [0.0] * 3, [0.0, 0.0], (0.0, 0.0)
        self.armed, self.nav, self.seen_calls = False, 0, 0
        self.setpoints, self.inbox = deque([(self.t, 0.0, 0.0, 0.0)]), []
        self.next_telemetry = self.next_frame = self.t
        self.max_tilt = self.max_side = 0.0
        self.clock.step = self.step

    def step(self, seconds):
        while self.t + self.SUB_S <= self.clock.now:
            self.t += self.SUB_S
            self._physics(self.SUB_S)
        due = sorted((m for m in self.inbox if m[0] <= self.clock.now), key=lambda m: m[0])
        self.inbox = [m for m in self.inbox if m[0] > self.clock.now]
        for _, handler, payload in due:
            handler(payload)

    def _commands(self):
        for call in self.off.dexi.calls[self.seen_calls:]:
            if call[0] == "arm" and self.pos[2] >= -.03:
                self.armed = True
            elif call[0] == "set_mode" and self.armed:
                self.nav = 14
            elif call[0] == "land":
                self.nav = 18
            elif call[0] in ("kill", "disarm"):
                self.armed, self.nav = False, 0
        self.seen_calls = len(self.off.dexi.calls)

    def _physics(self, dt):
        self._commands()
        c = self.off.ctx
        self.setpoints.append((self.t, c.get("setpoint_x"), c.get("setpoint_y"), c.get("setpoint_z")))
        while len(self.setpoints) > 1 and self.setpoints[1][0] <= self.t - self.SETPOINT_DELAY_S:
            self.setpoints.popleft()
        est = (self.pos[0] + self.drift[0], self.pos[1] + self.drift[1], self.pos[2])
        accel = [0.0, 0.0, 0.0]
        if self.armed and self.nav == 14:
            target = self.setpoints[0][1:]
            accel = [2.0 * (target[i] - est[i]) - 2.2 * self.vel[i] for i in range(2)]
            accel.append(4.0 * (target[2] - est[2]) - 4.0 * self.vel[2])
            scale = min(1.0, 2.0 / max(math.hypot(*accel[:2]), 1e-9))
            accel[:2] = [a * scale for a in accel[:2]]
        elif self.armed and self.nav == 18:
            accel = [-2.2 * self.vel[0], -2.2 * self.vel[1], 4.0 * (.4 - self.vel[2])]
        elif self.pos[2] < -.03:
            accel = [0.0, 0.0, 9.0]          # disarmed in the air: fall (should never happen here)
        for i in range(3):
            self.vel[i] += accel[i] * dt
            self.pos[i] += self.vel[i] * dt
        if self.pos[2] >= 0:
            self.pos[2], self.vel = 0.0, [0.0, 0.0, 0.0]
            if self.nav == 18:
                self.armed, self.nav = False, 0
        moved = math.hypot(self.vel[0], self.vel[1]) * dt
        self.drift[0] += .03 * moved                     # optical flow creeps a few cm per metre
        self.drift[1] += .05 * moved
        previous, self.tilt = self.tilt, (math.atan2(accel[1], 9.81), -math.atan2(accel[0], 9.81))
        rates = [(self.tilt[i] - previous[i]) / dt for i in range(2)] + [0.0]
        self.max_tilt = max(self.max_tilt, *map(abs, self.tilt))
        self.max_side = max(self.max_side, abs(self.pos[1] - self.pos[0] * math.tan(math.radians(2))))
        if self.t >= self.next_telemetry:
            self.next_telemetry += self.TELEMETRY_S
            self._telemetry(est, rates)
        if self.t >= self.next_frame:
            self.next_frame += self.FRAME_S
            if self.rng.random() > .1:                   # 10% of frames never arrive
                self.inbox.append((self.t + self.camera_delay, self.off.on_tags, self._frame()))

    def _telemetry(self, est, rates):
        noise = lambda sigma: self.rng.gauss(0, sigma)
        sample = pose(stamp=self.t, position=(est[0] + noise(.005), est[1] + noise(.005), est[2] + noise(.005)),
                      velocity=tuple(v + noise(.01) for v in self.vel), angles=(*self.tilt, 0.0),
                      angular_velocity=rates)
        landed = self.pos[2] >= -.03
        deliver = self.t + self.TELEMETRY_DELAY_S
        for handler, payload in (
                (self.off._on_odometry, sample),
                (self.off._on_failsafe_flags, dict(HEALTH, _sample_time=self.t)),
                (self.off._on_status, {"_sample_time": self.t, "arming_state": 2 if self.armed else 1, "nav_state": self.nav}),
                (self.off._on_control_mode, {"_sample_time": self.t, "flag_armed": self.armed,
                                             "flag_control_offboard_enabled": self.nav == 14}),
                (self.off._on_landed, {"_sample_time": self.t, "landed": landed})):
            self.inbox.append((deliver, handler, payload))

    def _frame(self):
        import numpy as np
        altitude, half = -self.pos[2], flight.TAG_SIZE_M / 2
        detections = []
        for tag, (n, e) in self.tags.items():
            if altitude < .15:
                break
            square = np.array([[-half, -half], [-half, half], [half, half], [half, -half]]) + [n - self.pos[0], e - self.pos[1]]
            corners = [[u + self.rng.gauss(0, .7), v + self.rng.gauss(0, .7)]
                       for u, v in image_corners(square, altitude, (*self.tilt, 0.0))]
            if all(0 <= u <= 640 and 0 <= v <= 480 for u, v in corners):
                detections.append({"id": tag, "corners": corners})
        return {"_sample_time": self.t, "w": 640, "h": 480, "detections": detections}

    def fly(self, real_timeout=60):
        with patch.object(flight, "time", self.clock):
            self.clock.sleep(.2)                         # fresh telemetry before the button press
            if not self.off.run_route():
                return False
            self.off._route_thread.join(real_timeout)
            deadline = time.time() + real_timeout       # real clock: the landing worker drives the fake one
            while self.armed and time.time() < deadline:
                time.sleep(.01)
            time.sleep(.05)
        return True


class ClosedLoopRoute(unittest.TestCase):
    def make_sim(self, **kwargs):
        off = flight.PX4RawOffboard(FlowContext(Bus()), FakeDexi(), FakeRos(), RouteProgress(), FakeFlash())
        off._aiding = "opt_flow rng_hgt tilt_align"   # a healthy indoor estimator (baro off)
        off._on_camera_info(dict(CAMERA))
        self.addCleanup(off.stop)
        return RouteSim(off, **kwargs)

    def test_delayed_noisy_route_lights_every_checkpoint_and_lands_on_last(self):
        sim = self.make_sim()
        self.assertTrue(sim.fly())
        self.assertEqual(sim.off.flash.colors, [ROUTE_COLOR_BY_ID[i] for i in range(7)], sim.off.ctx.bus.last.get("ro_command"))
        self.assertFalse(sim.armed)
        self.assertLess(math.dist(sim.pos[:2], sim.tags[6]), .2)
        self.assertLess(math.degrees(sim.max_tilt), flight.TILT_LIMIT_DEG)
        self.assertLess(sim.max_side, flight.MAX_LATERAL_M)
        self.assertEqual([c[0] for c in sim.off.dexi.calls], ["arm", "set_mode", "land"])

    def test_unseen_checkpoint_lands_there_without_skipping(self):
        sim = self.make_sim(hide=(3,))
        self.assertTrue(sim.fly())
        self.assertEqual(sim.off.flash.colors, [ROUTE_COLOR_BY_ID[i] for i in range(3)])
        self.assertFalse(sim.armed)
        self.assertLess(abs(sim.pos[0] - (1.6 + 3 * TAG_SPACING_M)), flight.MAX_SEGMENT_M)

    def test_practice_route_flies_only_the_tags_on_the_floor(self):
        # Nov 3: only tags 0 and 5 printed - route "0,5", 1.2 m apart; a stray tag 3 nearby must not move the map
        off = self.make_sim().off
        off._fresh = lambda key: True
        off.set_tuning({"key": "route_tags", "value": "0, 5"})
        off.set_tuning({"key": "tag_gap", "value": 1.2})
        self.addCleanup(setattr, flight, "ROUTE_TAGS", list(flight.ROUTE_ORDER))
        self.addCleanup(setattr, flight, "TAG_GAP_M", flight.TAG_SPACING_M)
        self.assertEqual((flight.ROUTE_TAGS, flight.TAG_GAP_M), ([0, 5], 1.2))
        del off._fresh
        sim = RouteSim(off, layout={0: 0.0, 5: 1.2})
        self.assertTrue(sim.fly())
        self.assertEqual(sim.off.flash.colors, [ROUTE_COLOR_BY_ID[0], ROUTE_COLOR_BY_ID[5]])
        self.assertFalse(sim.armed)
        self.assertLess(math.dist(sim.pos[:2], sim.tags[5]), .2)
        self.assertIsNone(flight.RouteMap(0, 0, 0).fix(3, 1.6, 0))     # off-route tag: ignored

    def test_route_tags_box_rejects_junk_and_view_report_needs_height(self):
        off = self.make_sim().off
        off._fresh = lambda key: True
        self.addCleanup(setattr, flight, "ROUTE_TAGS", list(flight.ROUTE_ORDER))
        for junk in ("5", "0,0", "0,9", "a,b"):
            off.set_tuning({"key": "route_tags", "value": junk})
            self.assertEqual(flight.ROUTE_TAGS, list(flight.ROUTE_ORDER), junk)
        off.climb_m = 1.0
        self.assertIn("never sees both", off._view_report())
        off.climb_m = 3.0
        self.assertNotIn("never", off._view_report())

    def test_tag0_behind_the_pad_flies_back_to_it_not_off_along_the_nose(self):
        # Nov 3 16:33: tag 0 0.7 m behind takeoff, tag 5 ahead. The 1.5 m-ahead guess rejected the real tag 0,
        # the drone flew forward past tag 5 and landed "lost at tag 0"
        off = self.make_sim().off
        off._fresh = lambda key: True
        off.set_tuning({"key": "route_tags", "value": "0,5"})
        self.addCleanup(setattr, flight, "ROUTE_TAGS", list(flight.ROUTE_ORDER))
        del off._fresh
        off.climb_m = 2.0
        sim = RouteSim(off, layout={0: -2.3, 5: -2.3 + TAG_SPACING_M})     # tag 0 at -0.7 m, tag 5 at +0.8 m
        self.assertTrue(sim.fly())
        self.assertEqual(sim.off.flash.colors, [ROUTE_COLOR_BY_ID[0], ROUTE_COLOR_BY_ID[5]], sim.off.ctx.bus.last.get("ro_command"))
        self.assertLess(math.dist(sim.pos[:2], sim.tags[5]), .2)
        self.assertFalse(sim.armed)

    def test_first_tag_far_from_guess_is_taken_later_tags_still_gated(self):
        route = flight.RouteMap(0, 0, 0, order=[0, 5], gap=1.5)       # guess: tag 0 at 1.5 m ahead
        self.assertIsNone(route.fix(5, -0.7, 0))                         # not the first tag: still gated
        self.assertIn("from where the map expects", route.rejected)
        self.assertIsNotNone(route.fix(0, -0.7, 0))                      # the real tag 0, 2.2 m off the guess
        self.assertEqual(route.target(5), (0.8, 0.0))
        self.assertIsNone(route.fix(5, 2.5, 0))                          # once confirmed, a jump is a bad reading

    def test_tags_further_apart_than_typed_are_used_and_learned(self):
        # Nov 3 16:47: gap typed 1.4 m, tags measured 1.77-1.91 m apart -> tag 4 rejected 60+ times in view, "lost at tag 4"
        off = self.make_sim().off
        off._fresh = lambda key: True
        off.set_tuning({"key": "route_tags", "value": "0,5,4"})
        off.set_tuning({"key": "tag_gap", "value": 1.4})
        self.addCleanup(setattr, flight, "ROUTE_TAGS", list(flight.ROUTE_ORDER))
        self.addCleanup(setattr, flight, "TAG_GAP_M", flight.TAG_SPACING_M)
        del off._fresh
        off.climb_m = 2.3
        sim = RouteSim(off, layout={0: 0.0, 5: 1.85, 4: 3.75})
        self.assertTrue(sim.fly())
        self.assertEqual(sim.off.flash.colors, [ROUTE_COLOR_BY_ID[i] for i in (0, 5, 4)], sim.off.ctx.bus.last.get("ro_command"))
        self.assertLess(math.dist(sim.pos[:2], sim.tags[4]), .2)
        self.assertAlmostEqual(sim.off.map.gap, 1.9, delta=.15)

    def test_camera_backlog_is_never_treated_as_fresh(self):
        sim = self.make_sim(camera_delay=flight.VISION_AGE_S + .2)
        self.assertTrue(sim.fly())
        self.assertEqual(sim.off.flash.colors, [])
        self.assertEqual(sim.off._seen, set())
        self.assertFalse(sim.armed)


# -- laptop -> PX4 transport: timestamps, ownership, no replay, reactor isolation --
def bridge():
    ros = rosbridge.RosBridge.__new__(rosbridge.RosBridge)
    sent = []
    proto = SimpleNamespace(sendMessage=lambda data: sent.append(json.loads(data)))
    ros._client = SimpleNamespace(is_connected=True, factory=SimpleNamespace(_proto=proto))
    ros._clock_offset = time.monotonic() - 1_800_000_000
    ros._clock_at = ros._health_at = time.monotonic()
    ros._clock_uncertainty = .005
    ros._client_count = 1
    ros._flight_error = None
    ros._epoch = 0
    ros._pubs = {}
    return ros, sent


class TransportSafety(unittest.TestCase):
    def test_capture_stamps_survive_delay_and_replay_is_invalid(self):
        ros, _ = bridge()
        samples = []
        receive = ros._timed(samples.append)
        stamp = int((time.monotonic() - ros._clock_offset - .2) * 1e6)
        receive({"timestamp_sample": stamp, "timestamp": stamp + 100_000})
        first = samples[-1]
        self.assertAlmostEqual(time.monotonic() - first["_sample_time"], .205, delta=.02)
        # A new clock estimate cannot turn a repeated source stamp into a new frame.
        ros._clock_offset += .01
        receive({"timestamp_sample": stamp})
        self.assertIsNone(samples[-1]["_sample_time"])
        receive({"timestamp_sample": stamp - 1})
        self.assertIsNone(samples[-1]["_sample_time"])

    def test_untrusted_clocks_do_not_get_arrival_timestamps(self):
        ros, _ = bridge()
        samples = []
        receive = ros._timed(samples.append)
        remote = time.monotonic() - ros._clock_offset
        malformed = [None, True, "1", float("nan"), float("inf"), -1, 0,
                     123_000_000, int((remote - 10) * 1e6), int((remote + 10) * 1e6)]
        for stamp in malformed:
            receive({"timestamp_sample": stamp, "timestamp": int(remote * 1e6)})
            self.assertIsNone(samples[-1]["_sample_time"], stamp)
        for stamp in [None, [], {}, {"sec": True, "nanosec": 1}, {"sec": 10, "nanosec": -1},
                      {"sec": 10, "nanosec": 1_000_000_000}, {"sec": 0, "nanosec": 0}]:
            receive({"header": {"stamp": stamp}})
            self.assertIsNone(samples[-1]["_sample_time"], stamp)
        receive(None)
        ros._clock_at = time.monotonic() - rosbridge.HEALTH_AGE_S - 1
        receive({"timestamp": int(remote * 1e6)})
        self.assertIsNone(samples[-1]["_sample_time"])

    def test_telemetry_callback_cannot_block_kill(self):
        # Real reactor: a locked controller callback arriving while Kill holds that
        # lock used to park the reactor, so Kill's send expired unsent.
        from twisted.internet import reactor
        if not reactor.running:
            threading.Thread(target=reactor.run, kwargs={"installSignalHandlers": False}, daemon=True).start()
            for _ in range(100):
                if reactor.running:
                    break
                time.sleep(.01)
        ros, sent = bridge()
        ros._lock, ros._topics, ros._type_cache, ros._stop_event = threading.Lock(), {}, {}, threading.Event()
        lock, handled, wired = threading.Lock(), threading.Event(), []
        with patch.object(rosbridge, "subscribe_topic", lambda topic, callback, qos: wired.append(callback)), \
                patch.object(rosbridge.roslibpy, "Topic", lambda *args, **kwargs: None):
            ros.subscribe("/fmu/out/vehicle_odometry", lambda payload: (lock.acquire(), lock.release(), handled.set()),
                          message_type="px4_msgs/msg/VehicleOdometry")
        receive = wired[0]
        with lock:
            reactor.callFromThread(receive, {"timestamp": int((time.monotonic() - ros._clock_offset) * 1e6)})
            time.sleep(.02)
            ros.publish("/fmu/in/vehicle_command", "px4_msgs/msg/VehicleCommand", {"command": 400, "param1": 0})
        self.assertEqual(sent[-1]["msg"]["command"], 400)
        self.assertTrue(handled.wait(1))

    def test_publisher_fault_does_not_blind_telemetry(self):
        ros, _ = bridge()
        def service(name, kind, request):
            if name.endswith("get_time"):
                remote = time.monotonic() - ros._clock_offset
                return {"time": {"sec": int(remote), "nanosec": int(remote % 1 * 1e9)}}
            return {"publishers": ["/px4_offboard_manager"]}
        ros._service = service
        with self.assertRaisesRegex(RuntimeError, "competing"):
            ros._check_flight_transport()
        ros._health_at = 0
        samples = []
        ros._timed(samples.append)({"timestamp": int((time.monotonic() - ros._clock_offset - .01) * 1e6)})
        self.assertIsNotNone(samples[-1]["_sample_time"])
        self.assertIsNotNone(ros.flight_error())

    def test_clock_jump_and_reconnect_fail_closed(self):
        for fault in ("jump", "reconnect", "slow", "malformed"):
            ros, _ = bridge()
            def service(name, kind, request):
                remote = time.monotonic() - ros._clock_offset
                if fault == "jump": remote += 10
                if fault == "reconnect": ros._disconnected()
                if fault == "slow": time.sleep(.02)
                return {"time": {} if fault == "malformed" else {"sec": int(remote), "nanosec": int(remote % 1 * 1e9)}}
            ros._service = service
            if fault == "slow":
                ros._clock_at -= rosbridge.HEALTH_AGE_S + 1   # no good sample recently
            with patch.object(rosbridge, "CLOCK_RTT_S", .01), self.assertRaises(RuntimeError):
                ros._check_flight_transport()

    def test_wifi_rtt_clock_still_times_px4_samples(self):
        # Nov 2: every rosapi reply took ~160 ms, the 100 ms limit rejected them all, no offset
        # was ever set and every PX4 sample came out untimed -> "telemetry stale" forever
        ros, _ = bridge()
        truth = ros._clock_offset
        ros._clock_offset, ros._clock_at = None, 0.0
        def service(name, kind, request):
            if name.endswith("get_time"):
                time.sleep(.08)
                remote = time.monotonic() - truth
                time.sleep(.08)
                return {"time": {"sec": int(remote), "nanosec": int(remote % 1 * 1e9)}}
            return {"publishers": []}
        ros._service = service
        ros._check_flight_transport()
        self.assertIsNone(ros.flight_error())
        self.assertAlmostEqual(ros._clock_offset, truth, delta=.02)
        samples = []
        ros._timed(samples.append)({"timestamp": int((time.monotonic() - truth - .05) * 1e6)})
        self.assertIsNotNone(samples[-1]["_sample_time"])
        ros._check_flight_transport()   # second noisy sample isn't a "jump"
        self.assertIsNone(ros.flight_error())

    def test_missed_rosapi_reply_keeps_flying_but_findings_ground(self):
        # Nov 2 17:12:08: one "No service response received" mid-hover landed the drone
        ros, _ = bridge()
        ros._stop_event = threading.Event()
        calls = []
        def check():
            calls.append(1)
            ros._stop_event.set()
            raise Exception("No service response received")
        ros._check_flight_transport = check
        ros._monitor()
        self.assertIsNone(ros.flight_error())
        ros._stop_event.clear()
        def finding():
            ros._stop_event.set()
            raise RuntimeError("competing flight publisher on /fmu/in/trajectory_setpoint: ['/x']")
        ros._check_flight_transport = finding
        ros._monitor()
        self.assertIn("competing", ros.flight_error())
        ros, _ = bridge()   # a miss that outlives HEALTH_AGE_S grounds too
        ros._stop_event = threading.Event()
        ros._health_at -= rosbridge.HEALTH_AGE_S + 1
        ros._check_flight_transport = check
        ros._monitor()
        self.assertIsNotNone(ros.flight_error())

    def test_one_slow_clock_sample_keeps_last_good_offset(self):
        ros, _ = bridge()
        offset = ros._clock_offset
        def service(name, kind, request):
            if name.endswith("get_time"):
                time.sleep(.02)
                remote = time.monotonic() - offset + 5   # would be a jump if it were used
                return {"time": {"sec": int(remote), "nanosec": int(remote % 1 * 1e9)}}
            return {"publishers": []}
        ros._service = service
        with patch.object(rosbridge, "CLOCK_RTT_S", .01):
            ros._check_flight_transport()
        self.assertEqual(ros._clock_offset, offset)
        self.assertIsNone(ros.flight_error())

    def test_slow_but_consistent_clock_samples_stay_fresh_in_flight(self):
        # Nov 2 18:15/18:19: video loaded the Wi-Fi, every get_time was >300 ms for 12 s -> stale -> landed
        for skew, fresh in ((0.0, True), (5.0, False)):
            ros, _ = bridge()
            offset = ros._clock_offset
            ros._clock_at -= rosbridge.HEALTH_AGE_S - 1           # last fast sample 11 s ago
            def service(name, kind, request):
                if name.endswith("get_time"):
                    time.sleep(.02)
                    remote = time.monotonic() - .01 - offset + skew
                    return {"time": {"sec": int(remote), "nanosec": int(remote % 1 * 1e9)}}
                return {"publishers": []}
            ros._service = service
            with patch.object(rosbridge, "CLOCK_RTT_S", .01):
                ros._check_flight_transport()
            time.sleep(1.1)
            self.assertEqual(ros._clock_offset, offset)
            self.assertEqual(ros.flight_error() is None, fresh, ros.flight_error())

    def test_publisher_and_client_checks_reject_ambiguity(self):
        for publishers in (["/other"], ["/rosbridge_websocket"] * 2, None, "rosbridge", [1]):
            ros, _ = bridge()
            def service(name, kind, request):
                remote = time.monotonic() - ros._clock_offset
                return {"time": {"sec": int(remote), "nanosec": int(remote % 1 * 1e9)}} if name.endswith("get_time") else {"publishers": publishers}
            ros._service = service
            with self.assertRaises(RuntimeError):
                ros._check_flight_transport()
        ros, _ = bridge()
        for count in (True, None, -1, 2, "1"):
            ros._on_client_count({"data": count})
            self.assertIsNotNone(ros.flight_error())

    def test_clock_aligned_commands_and_no_reconnect_queue(self):
        ros, sent = bridge()
        with patch.object(rosbridge, "isInIOThread", return_value=True):
            ros.publish("/fmu/in/trajectory_setpoint", "px4_msgs/msg/TrajectorySetpoint", {"timestamp": 123, "position": [float("nan"), 0, -1]})
            self.assertEqual([m["op"] for m in sent], ["advertise", "publish"])
            self.assertAlmostEqual(sent[-1]["msg"]["timestamp"] / 1e6, time.monotonic() - ros._clock_offset, delta=.02)
            ros._client.is_connected = False
            with self.assertRaises(ConnectionError):
                ros.publish("/fmu/in/vehicle_command", "type", {"command": 400, "param1": 1})
            self.assertEqual(len(sent), 2)

    def test_send_failure_and_event_loop_backlog_expire(self):
        ros, sent = bridge()
        ros._client.factory._proto.sendMessage = lambda data: (_ for _ in ()).throw(OSError("broken pipe"))
        with patch.object(rosbridge, "isInIOThread", return_value=True), self.assertRaisesRegex(ConnectionError, "broken pipe"):
            ros.publish("/fmu/in/vehicle_command", "type", {"command": 400, "param1": 1})
        ros, sent = bridge()
        queued = []
        with patch.object(rosbridge, "isInIOThread", return_value=False), patch.object(rosbridge.reactor, "callFromThread", side_effect=queued.append), patch.object(rosbridge, "SEND_TIMEOUT_S", .005):
            with self.assertRaises(TimeoutError):
                ros.publish("/fmu/in/vehicle_command", "type", {"command": 400, "param1": 1})
        queued[0]()
        self.assertEqual(sent, [])

    def test_connection_changed_before_reactor_send(self):
        ros, sent = bridge()
        def reconnect(callback):
            ros._disconnected()
            ros._client.factory._proto = SimpleNamespace(sendMessage=lambda data: sent.append(data))
            callback()
        with patch.object(rosbridge, "isInIOThread", return_value=False), patch.object(rosbridge.reactor, "callFromThread", side_effect=reconnect), self.assertRaises(ConnectionError):
            ros.publish("/fmu/in/vehicle_command", "type", {"command": 400, "param1": 1})
        self.assertEqual(sent, [])

    def test_clockless_emergency_only(self):
        ros, sent = bridge()
        ros._clock_offset = None
        ros._clock_at = 0
        with patch.object(rosbridge, "isInIOThread", return_value=True):
            with self.assertRaises(ConnectionError):
                ros.publish("/fmu/in/vehicle_command", "type", {"command": 400, "param1": 1})
            for cmd in ({"command": 21}, {"command": 400, "param1": 0}):
                ros.publish("/fmu/in/vehicle_command", "type", cmd)
                self.assertEqual(sent[-1]["msg"]["timestamp"], 0)


class VisionBoundary(unittest.TestCase):
    def test_capture_and_corners_reach_scanner(self):
        import numpy as np
        import cv2
        results = []
        ctx = SimpleNamespace(bus=SimpleNamespace(emit=lambda *args: None))
        scanner = SimpleNamespace(on_apriltag=results.append)
        mission = SimpleNamespace(on_detections=lambda payload: None)
        pipeline = VisionPipeline(ctx, scanner, mission)
        pipeline.width = 100
        pipeline.ready = True
        pipeline._det = SimpleNamespace(april_tags=lambda image: [{"id": 0, "bbox": [10, 20, 10, 10],
            "side": 10, "center": [15, 25], "corners": [[10, 20], [20, 20], [20, 30], [10, 30]]}])
        ui = TelemetryUI(ctx, None, pipeline.submit)
        captured = time.monotonic() - .25
        ui._on_frame({"data": "jpeg", "_sample_time": captured, "_received_time": captured + .05, "_source_time": 123})
        self.assertEqual(pipeline._frame, ("jpeg", captured, captured + .05, 123))
        pipeline._dispatch(np.zeros((100, 200), dtype=np.uint8), cv2, *pipeline._frame)
        result = results[-1]
        self.assertEqual(result["_sample_time"], captured)
        self.assertEqual(result["_source_time"], 123)
        self.assertGreater(result["_processed_time"], result["_received_time"])
        self.assertEqual(result["detections"][0]["corners"], [[20, 40], [40, 40], [40, 60], [20, 60]])
        # Synthetic/unstamped frames remain visible, never gain flight freshness.
        pipeline._dispatch(np.zeros((100, 200), dtype=np.uint8), cv2, "jpeg")
        self.assertIsNone(results[-1]["_sample_time"])


_result = unittest.TextTestRunner(stream=open(os.devnull, "w"), verbosity=0).run(unittest.TestSuite(
    unittest.defaultTestLoader.loadTestsFromTestCase(case)
    for case in (ControllerSafety, ClosedLoopRoute, TransportSafety, VisionBoundary)))
assert _result.wasSuccessful(), "\n".join(f"{test}: {trace}" for test, trace in _result.failures + _result.errors)
print(f"PASS: flight controller, closed-loop route and transport ({_result.testsRun} tests)")

# PX4 installations that expose only vehicle_control_mode still provide the
# armed/offboard bits needed by the dashboard lifecycle waits.
off = PX4RawOffboard(ctx(), FakeDexi(), FakeRos())
off._on_control_mode({"_sample_time": time.monotonic(), "flag_armed": True, "flag_control_offboard_enabled": True})
assert off.ctx.get("current_armed") is True
assert off.ctx.get("current_flight_mode") == offboard_mod.OFFBOARD_NAV_STATE

# -- camera transforms: the overlay arrows invert pixel -> NED at every mount --
from flows.px4_raw_offboard import body_to_ned, ned_to_image, tag_offset_body  # noqa: E402
_cam = (offboard_mod.CAM_ROT_DEG, offboard_mod.CAM_MIRROR)
offboard_mod.CAM_ROT_DEG = 180                           # top of frame = behind
fwd, right = tag_offset_body(320, 0, 640, 480, 1.0)
assert fwd < 0 and abs(right) < 1e-9, (fwd, right)
offboard_mod.CAM_ROT_DEG = 0
fwd, right = tag_offset_body(640, 240, 640, 480, 1.0)    # right edge = right, half-HFOV out
assert abs(fwd) < 1e-9 and abs(right - math.tan(math.radians(31.1))) < 1e-6, (fwd, right)
n, e = body_to_ned(1.0, 0.0, math.pi / 2)                # facing east, ahead = east
assert abs(n) < 1e-9 and abs(e - 1.0) < 1e-9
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
off.ctx.set("setpoint_x", 1.0)                           # pulled 1 m north, nose north
feed(off, position=(0.0, 0.0, -1.0), velocity=(0.0, 0.4, 0.0))
_arrows = off.ctx.bus.last["flight_arrows"]
assert _arrows["cmd"] == [0.0, -1.0] or offboard_mod.CAM_ROT_DEG or offboard_mod.CAM_MIRROR, _arrows
assert _arrows["vel"] is not None and abs(math.hypot(*_arrows["vel"]) - 0.8) < 1e-3
off._control_running = False

# -- route map: fixes move the line, a nonsense fix moves nothing ------------
from flows.game_config import TAG_SPACING_M  # noqa: E402
from flows.px4_raw_offboard import RouteMap, Settle  # noqa: E402
route_map = RouteMap(0.0, 0.0, 0.0)                      # nose north, ID 0 guessed 1.5 m ahead
assert route_map.target(2) == (offboard_mod.HELIPAD_TO_TAG0_M + 2 * TAG_SPACING_M, 0.0)
route_map.fix(0, 1.6, 0.1)                               # ID 0 is really here
route_map.fix(1, 1.6 + TAG_SPACING_M, 0.2)               # ...and the line leans east a bit
t6 = route_map.target(6)
assert abs(t6[1] - (0.1 + 6 * 0.1)) < 0.02, t6          # later tags follow the measured line
assert route_map.has_fix(1) and not route_map.has_fix(2)
assert route_map.fix(2, 0.0, 5.0) is None and route_map.target(6) == t6

# -- settle gate: drift, heading, rates or a dropout each reset the 1 s timer --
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
for i in range(3):
    gate.observe((0.12, 0.0), i * 0.05)
gate.check(0.10, **still)
assert gate.why.startswith("centering")                    # 12 cm: above CENTER_IN_M
assert not gate.check(5.0, **still) and gate.why == "tag not fresh"

# -- Level horizon: one calibration command, only on fresh disarmed telemetry --
d = FakeDexi()
off = PX4RawOffboard(ctx(), d, FakeRos())
assert not off.calibrate_level() and not d.calls          # no telemetry: refuse
feed(off)
assert off.calibrate_level() and ("calibrate_level",) in d.calls
d.calls.clear()
feed(off, armed=True)
assert not off.calibrate_level() and not d.calls

# -- failsafe flags log only what matters indoors: no GPS/QGC/mission noise --
off = PX4RawOffboard(ctx(), FakeDexi(), FakeRos())
indoor = {k: True for k in offboard_mod.INDOOR_NORMAL_FLAGS}
off._on_failsafe_flags({**indoor, "offboard_control_signal_lost": True, "_sample_time": time.monotonic()})
assert off._noted["PX4 failsafe flags"] == "none", off._noted
off._control_running = True                                                 # streaming: a lost signal is real
off._on_failsafe_flags({**indoor, "offboard_control_signal_lost": True, "local_position_invalid": True,
                        "_sample_time": time.monotonic()})
assert off._noted["PX4 failsafe flags"] == "local_position_invalid, offboard_control_signal_lost", off._noted
off._control_running = False

# -- won't arm on a drifting height estimate (10-08 16:36: 0.12 m/s sitting on the pad) --
off = PX4RawOffboard(ctx(), FakeDexi(), FakeRos())
feed(off, velocity=(0.0, 0.0, 0.12))
assert "drifting" in off._preflight()
feed(off, velocity=(0.0, 0.0, 0.03))
assert off._preflight() is None

# -- hover-height slider clamps; camera tuning only on the ground, disarmed --
off = PX4RawOffboard(ctx(), FakeDexi(), FakeRos())
feed(off)
off.set_climb(9)
assert off.climb_m == offboard_mod.CLIMB_RANGE_M[1]      # ceiling guard holds
off.set_tuning({"key": "cam_rotation", "value": 107})
assert offboard_mod.CAM_ROT_DEG == 90
off.set_tuning({"key": "route_speed", "value": 9})
assert offboard_mod.SPEED_MS == 1.0
feed(off, armed=True)                                    # camera flips mid-air would invert the hold
off.set_tuning({"key": "cam_rotation", "value": 270})
assert offboard_mod.CAM_ROT_DEG == 90 and "refused" in off.ctx.bus.last["ro_command"]
offboard_mod.CAM_ROT_DEG = 0
offboard_mod.SPEED_MS = 0.4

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
off._on_camera_info(dict(CAMERA))
feed(off, armed=True, mode=14, landed=False, position=(1.0, 2.0, -0.5))
assert off.start_heartbeat() is True                                     # -> ro_control streaming -> session opens
time.sleep(0.1)
_frame = None
if recorder_mod.cv2 is not None:
    _ok, _jpg = recorder_mod.cv2.imencode(".jpg", recorder_mod.np.full((240, 320, 3), 90, recorder_mod.np.uint8))
    _frame = "data:image/jpeg;base64," + base64.b64encode(_jpg.tobytes()).decode()
for i in range(5):
    _sample = feed(off, armed=True, mode=14, landed=False, position=(1.0, 2.0, -0.5))
    off.on_tags(tag_frame(0, (0.05, 0.0), 0.5, _sample["_sample_time"]))
    _bus.emit("vision_overlay", {"w": 320, "h": 240, "dets": [{"x": 150, "y": 110, "w": 20, "h": 20, "label": "tag 0"}]})
    if _frame:
        _bus.emit("camera_frame", _frame)
    time.sleep(0.12)
off._state("hover climb")
off.stop()                                                               # stream stops, still armed -> keeps recording
time.sleep(0.3)
assert rec.dir is not None, "recorder stopped before disarm"
_session = rec.dir
feed(off, armed=False, landed=True)                                      # disarmed -> closes DISARM_TAIL_S later
time.sleep(0.5)
feed(off, armed=False, landed=True)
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
                  "[ -f \"$f\" ] && . \"$f\"; done; python3 test_pi.py --native'")
        check = subprocess.run(["ssh", PI_SSH, remote])
        assert check.returncode == 0, "native DDS transport check failed"
    else:
        runpy.run_path(str(HERE.parent / "pi" / "test_pi.py"))["native_check"]()
else:
    print("SKIP: native DDS loopback (rerun with --native to test it on the Pi)")
print("PASS: all self-checks")
if LIVE_READY is False:
    print("BLOCK: live flight readiness failed; share the READ-ONLY FLIGHT READINESS section above")
    raise SystemExit(2)
if LIVE_READY is True:
    print("PASS: live flight readiness")
