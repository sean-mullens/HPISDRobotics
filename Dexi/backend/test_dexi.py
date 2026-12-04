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
import logging
# fake flights (SAFETY LAND, flapping flags...) must not land in the real log.txt - Nov 6 they read like live drone events
for _h in [h for h in logging.getLogger("dexi").handlers if isinstance(h, logging.FileHandler)]:
    logging.getLogger("dexi").removeHandler(_h)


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
assert "setup.sh\" --update" in _update and "rsync -az --exclude .venv" in _setup  # update = setup minus bringup patch
assert "DEXI_ONBOARD=1" in _setup and "--no-index" in _setup  # Nov 23: brain flies onboard, venv offline from pi/wheels
assert not (HERE / "flows" / "stability_control.py").exists()
assert not (HERE.parent / "pi" / "flight_owner.py").exists()
assert "FLIGHT_TOKEN" not in (HERE.parent / "config.py").read_text()
print("PASS: dashboard wiring, single flight controller and deployment contracts")

from unittest.mock import patch as _p  # noqa: E402
_patch_saved = lambda mod, path: _p.object(mod, "SAVED_TUNING", path)
# Pi keeps debug-page knobs across brain restarts; the beep fits PLAY_TUNE
import tempfile  # noqa: E402
import px4_mavlink_tap  # noqa: E402
assert len(px4_mavlink_tap.BEEP_TUNE.replace(" ", "")) < 230 and "beep" in _in_code   # PLAY_TUNE: 30 + 200 chars
_sent = []
px4_mavlink_tap.state["link"] = type("L", (), {"mav": type("M", (), {"play_tune_send": lambda *a: _sent.append(a)})()})()
px4_mavlink_tap.play_tune()
px4_mavlink_tap.state["link"] = None
# Dec 2: flow check - 0.2 rad/s at 0.5 m for 5 s of 10 Hz messages = 0.5 m seen; all-zero counts = BLIND
for _rate, _want in ((0.2, "saw 0.50 m"), (0.0, "BLIND")):
    _said = []
    px4_mavlink_tap.state["link"], _real_sleep, _real_thread = object(), px4_mavlink_tap.time.sleep, px4_mavlink_tap.threading.Thread
    px4_mavlink_tap.threading.Thread = lambda target, **k: type("T", (), {"start": lambda self: target()})()
    px4_mavlink_tap.time.sleep = lambda s: px4_mavlink_tap.state["check"].extend(
        (i * 0.1, type("F", (), dict(integrated_x=_rate * 0.008, integrated_y=0.0, integrated_xgyro=0.0, integrated_ygyro=0.0,
                                     integration_time_us=8000, distance=0.5, quality=100))()) for i in range(51))
    px4_mavlink_tap.flow_check(_said.append)
    px4_mavlink_tap.time.sleep, px4_mavlink_tap.threading.Thread, px4_mavlink_tap.state["link"] = _real_sleep, _real_thread, None
    assert _want in _said[-1] and px4_mavlink_tap.state["check"] is None, _said
assert (_sent[0][3] + _sent[0][4]).decode() == px4_mavlink_tap.BEEP_TUNE.replace(" ", "") and len(_sent[0][3]) == 30
_was = {"tower_height": offboard_mod.TOWER_H_M, "route_tags": ",".join(map(str, ["tower"] * offboard_mod.ROUTE_FROM_TOWER + offboard_mod.ROUTE_TAGS))}
with tempfile.TemporaryDirectory() as _tmp:
    _file = Path(_tmp) / "tuning.json"
    _file.write_text(json.dumps({"tower_height": 1.45, "route_tags": "tower,0"}))
    with _patch_saved(offboard_mod, _file):
        _flight._replay_tuning()
        assert offboard_mod.TOWER_H_M == 1.45 and offboard_mod.ROUTE_TAGS == [0] and offboard_mod.ROUTE_FROM_TOWER
for _k, _v in _was.items():
    _flight.set_tuning({"key": _k, "value": _v}, saved=True)
assert offboard_mod.TOWER_H_M == _was["tower_height"]
print("PASS: beep tune and saved tuning")

# -- ENABLE_PX4=False refuses every flight action with 403; emergencies stay live --
import queue  # noqa: E402
from unittest.mock import patch as _patch  # noqa: E402
_emergency = {"kill_all", "ro_land", "ro_stop_route"}
_gated = {a for a in _in_code if a.startswith("ro_") or a in {"route_climb", "hover_time", "hover_tag", "route_tune"}} - _emergency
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

# -- glare: a real frame from Nov 12 18:33 (paper saturated, tag black washed to 170) still reads tag 0 ----
import cv2  # noqa: E402
from vision import detector as tag_detector  # noqa: E402
glare_frame = cv2.imread(str(HERE / "vision" / "glare_tag.png"), cv2.IMREAD_GRAYSCALE)
glare_detector = tag_detector.Detector()
assert [d["id"] for d in glare_detector.april_tags(glare_frame)] == [0]
tag_detector.APRILTAG_GLARE_DROP = 0        # and it is the glare pass that reads it
assert glare_detector.april_tags(glare_frame) == []
tag_detector.APRILTAG_GLARE_DROP = 8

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
flight.ROUTE_FROM_TOWER = False   # the practice-floor takeoffs below. tower tests build their own tower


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

    def test_hover_climb_lands_when_tag_slides_in_px4_frame(self):
        # Nov 23 12:26: flow blind over bare cardboard, drone slid 0.5 m, PX4 saw 0.07 m, still in "hover climb"
        off = self.flying()
        off._hover_running = True
        def spot(n, tag=0):
            off._fixes[tag] = ((n, 2.5), (0.5, 0.5), flight.time.monotonic())
            flight.time.sleep(0.002)                               # a new camera fix each time
            return off._hover_slid()
        for n in (1.5, 1.5, 1.5, 1.5, 1.5):
            self.assertEqual(spot(n), "")
        self.assertEqual(spot(1.95), "")                           # one 0.45 m fix = camera wobble (Nov 3, Nov 13 19:41), not a slide
        self.assertEqual(spot(2.05), "")
        self.assertEqual(spot(2.05), "")                           # 0.45: median not past HOVER_SLIDE_M yet
        self.assertIn("slid 0.55 m", spot(2.05))                    # median of the latest 5 moved -> the drone did
        off._tag_home = None
        for n in (1.5,) * 5 + (2.05,) * 3:
            spot(n)
        self.assertFalse(off._wait_hover(lambda: False, 5.0))
        self.assertIn(("land",), off.dexi.calls)

    def test_on_the_pad_setpoint_follows_px4_until_liftoff(self):
        # Dec 1: Sep 30 20:32 - PX4 dead-reckoned 11 cm on the pad, fixed setpoint -> flew it off at liftoff
        off = self.flying()
        rng = lambda d: flight.mavtap.latest.__setitem__("OPTICAL_FLOW_RAD", (flight.time.monotonic(), type("Flow", (), {"distance": d})))
        try:
            off._off_pad = False
            off.ctx.set("current_z", 0.0)
            rng(0.04)
            off.ctx.set("current_x", 1.1); off.ctx.set("current_y", 2.05)     # phantom drift while sitting still
            self.assertTrue(off._pad_follow())
            self.assertEqual((off.ctx.get("setpoint_x"), off.ctx.get("setpoint_y")), (1.1, 2.05))
            rng(0.20)                                                        # off the pad: hold where it lifted
            self.assertFalse(off._pad_follow())
            off.ctx.set("current_x", 1.3); rng(0.04)                         # a bounce / dropout doesn't restart it
            self.assertFalse(off._pad_follow())
            self.assertEqual(off._carrot, (1.1, 2.05))
            off._off_pad = False; flight.mavtap.latest.clear()               # no rangefinder: PX4 z clearly up counts
            off.ctx.set("current_z", -0.6)
            self.assertFalse(off._pad_follow())
        finally:
            flight.mavtap.latest.clear()

    def test_hover_climb_lands_when_tag_never_shows(self):
        # Nov 23 20:01: slid off tag 0 in the first 0.5 m, climbed to 0.9 m blind, user hit Land
        off = self.flying()
        off._hover_running = True
        off._fixes.clear()
        off.ctx.set("current_z", -0.5)                             # 0.5 m up: tag may still be out of view
        self.assertFalse(off._wait_hover(lambda: False, 0.3))      # (deadline, not an abort)
        self.assertNotIn(("land",), off.dexi.calls)
        off.ctx.set("current_z", -0.9)
        with patch.object(flight, "HOVER_TAG_TIMEOUT_S", 0.05):
            self.assertFalse(off._wait_hover(lambda: False, 2.0))
        self.assertIn(("land",), off.dexi.calls)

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
                self.assertAlmostEqual(off.ctx.get("setpoint_z"), -1.1)    # no rangefinder: trust PX4's delta
                self.assertAlmostEqual(off._ground_z, -0.1)

    def test_height_reset_re_anchors_the_pad_on_the_rangefinder(self):
        # Nov 6: both kinds of z reset happen with baro off, only the rangefinder tells them apart
        def reset(off, dz, new_z, rng):
            flight.mavtap.latest["OPTICAL_FLOW_RAD"] = (flight.time.monotonic(), type("Flow", (), {"distance": rng}))
            off._on_local_pos({"_sample_time": flight.time.monotonic(), "heading_reset_counter": 0, "vxy_reset_counter": 8,
                               "vz_reset_counter": 0, "xy_reset_counter": 20, "z_reset_counter": 31,
                               "delta_xy": [0.0, 0.0], "delta_z": dz, "z": new_z, "dist_bottom": 0.0, "dist_bottom_valid": False})
            flight.mavtap.latest.clear()
        try:
            off = self.flying()                                     # pad z 0.0, PX4 z -1.0, target -1.0
            reset(off, 1.03, 0.03, 1.0)                             # 18:28: origin moved onto the floor, drone really 1.0 up
            self.assertAlmostEqual(off._ground_z, 1.03)             # pad moved with it...
            self.assertAlmostEqual(off.ctx.get("setpoint_z"), 0.03)  # ...and so does the target: no 1 m climb
            off = self.flying()
            reset(off, -0.15, -1.15, 1.15)                          # 18:17: PX4 fixing itself, drone really 1.15 up
            self.assertAlmostEqual(off._ground_z, 0.0)              # pad didn't move
            self.assertAlmostEqual(off.ctx.get("setpoint_z"), -1.0)  # target stays 1.0 above it
        finally:
            flight.mavtap.latest.clear()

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

    def test_abort_before_telemetry_shows_the_arm_still_disarms(self):
        # Nov 12 19:01: stream died 0.4 s after the arm command, telemetry still "disarmed" -> stopped, left armed on the pad
        off = self.make()
        off._control_running = True
        off._abort("control stream failed")
        self.assertFalse(off._control_running)
        self.assertEqual(off.dexi.calls[-1][0], "disarm")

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

    def test_route_lands_when_px4_height_drifts_off_the_tap_rangefinder(self):
        # Nov 6 18:06: dist_bottom_valid False all flight, so only the MAVLink tap had the rangefinder. PX4 1.4 m, real 0.7
        off = self.flying()                      # PX4 z -1.0
        off._ground_z, off._navigation_started = 0.0, True
        def rng(agl):
            off._nav_stamp = flight.time.monotonic()          # navigation worker alive
            flight.mavtap.latest["OPTICAL_FLOW_RAD"] = (flight.time.monotonic(), type("Flow", (), {"distance": agl}))
        try:
            rng(0.0)
            self.assertTrue(off._watchdog(off._generation))   # under its minimum: no reading, no verdict
            rng(0.9)
            self.assertTrue(off._watchdog(off._generation))   # agrees
            rng(0.35)
            self.assertTrue(off._watchdog(off._generation))   # 0.65 m off, but only just
            off._height_off = (0.65, off._height_off[1] - flight.PX4_HEIGHT_BAD_S - 0.1)
            flight.time.sleep(0.01)
            rng(0.35)
            self.assertFalse(off._watchdog(off._generation))  # still off a second later -> land
            self.assertIn(("land",), off.dexi.calls)
        finally:
            flight.mavtap.latest.clear()

    def test_over_the_tower_a_height_reset_onto_the_floor_is_told_apart(self):
        # Nov 6 19:14: over a narrow stand-in the rangefinder hit the floor, PX4 re-zeroed onto it. pad + target must
        # move with PX4's frame, not snap the helipad down to the floor (= dive 1.45 m into it)
        def reset(off, dz, new_z, rng):
            flight.mavtap.latest["OPTICAL_FLOW_RAD"] = (flight.time.monotonic(), type("Flow", (), {"distance": rng}))
            off._on_local_pos({"_sample_time": flight.time.monotonic(), "heading_reset_counter": 0, "vxy_reset_counter": 8,
                               "vz_reset_counter": 0, "xy_reset_counter": 20, "z_reset_counter": 31,
                               "delta_xy": [0.0, 0.0], "delta_z": dz, "z": new_z, "dist_bottom": 0.0, "dist_bottom_valid": False})
            flight.mavtap.latest.clear()
        try:
            for dz, new_z, rng, shift in ((-1.45, -2.45, 2.45, -1.45),      # rangefinder hit the floor: PX4 frame moved 1.45
                                          (-0.15, -1.15, 1.00, -0.15)):     # hit the helipad: PX4 fixing its own error
                with self.subTest(dz=dz):
                    off = self.flying()                     # PX4 z -1.0 = 1.0 m over the helipad (z 0), floor at z 1.45
                    off._over_tower, off._floor_ref_z = True, 1.45
                    reset(off, dz, new_z, rng)
                    self.assertAlmostEqual(off._ground_z, shift)
                    self.assertAlmostEqual(off._floor_ref_z, 1.45 + shift)
                    self.assertAlmostEqual(off.ctx.get("setpoint_z"), -1.0 + shift)
        finally:
            flight.mavtap.latest.clear()

    def test_takeoff_allowed_while_px4_height_origin_is_off(self):
        # Dec 4: was refused ("power-cycle"). the liftoff snap (~ -(z at arm)) is a height reset we follow - logged, not refused
        off = self.make()
        off._aiding = "rng_hgt tilt_align"
        feed(off, position=(0.0, 0.0, 9.57))
        with self.assertLogs("dexi.route", "INFO") as logs:
            self.assertIsNone(off._takeoff_height_error())
        self.assertIn("expect a ~9.6 m PX4 height reset", "\n".join(logs.output))

    def test_no_takeoff_on_a_flat_battery(self):
        # Nov 13 19:07: took off at 20.4 V (15%), critical by the land, drifted off the tag and flew off in PX4 Land
        off = self.make()
        off._aiding = "rng_hgt tilt_align"
        feed(off, position=(0.0, 0.0, 0.05))
        off.ctx.bus.last["battery_voltage"] = 20.4
        self.assertIn("battery", off._takeoff_height_error())
        off.ctx.bus.last["battery_voltage"] = 23.1
        self.assertIsNone(off._takeoff_height_error())

    def test_planned_landing_descends_slowly_then_hands_to_px4_land(self):
        # Nov 6 18:17: PX4 Land came down at 0.65 m/s to the floor (no crawl: dist_bottom_valid never True)
        off = self.flying()                      # PX4 z -1.0, pad 0.0
        flow = lambda agl: flight.mavtap.latest.__setitem__("OPTICAL_FLOW_RAD", (flight.time.monotonic(), type("Flow", (), {"distance": agl})))
        old_timeout = flight.DESCEND_TIMEOUT_S
        try:
            flight.DESCEND_TIMEOUT_S = 0.3
            flow(1.0)
            self.assertTrue(off._soft_land())
            self.assertAlmostEqual(off.ctx.get("setpoint_z"), -1.0 + flight.DESCEND_LEAD_M)   # was flying down, not dropped
            self.assertEqual(off.dexi.calls, [("land",)])                                     # stuck too long -> PX4 Land anyway
            flight.mavtap.latest.clear()                                                       # fake flow has no ticks.csv fields
            off = self.flying()
            flow(0.12)                                                                         # rangefinder says nearly down
            self.assertTrue(off._soft_land())
            self.assertAlmostEqual(off.ctx.get("setpoint_z"), -1.0)                            # PX4 says 1 m, rangefinder wins: no more pushing
            self.assertEqual(off.dexi.calls, [("land",)])
        finally:
            flight.DESCEND_TIMEOUT_S = old_timeout
            flight.mavtap.latest.clear()

    def test_lands_when_px4_position_stops_following_its_velocity(self):
        # Nov 4 16:38: x/y frozen, velocity 0.3 m/s -> it flew into the net with every envelope check happy
        off = self.flying()
        def poses(speed_seen_in_position):
            off._capture_poses.clear()
            now = flight.time.monotonic()
            for k in range(21):
                t = now - 2.0 + k * 0.1
                off._capture_poses.append((t, 57, k * 0.1 * speed_seen_in_position, 0.0, -1.5, 0.4, 0.0, 0.0, 0.0, 0.0, 0.0))
        poses(0.4)
        self.assertTrue(off._watchdog(off._generation))       # moving and the position follows: fine
        poses(0.0)
        self.assertFalse(off._watchdog(off._generation))      # velocity 0.4 m/s, position stuck -> land
        self.assertIn(("land",), off.dexi.calls)

    def test_mavlink_tap_logs_px4_text_flow_and_clipping_and_fills_ticks(self):
        import px4_mavlink_tap as tap
        from types import SimpleNamespace as M
        self.addCleanup(tap.latest.clear)
        self.addCleanup(tap.state.update, {"clip": None, "flow_bad_since": None, "flow_bad_logged": False, "chunks": {}})
        self.assertTrue(all(v == "" for v in tap.row().values()))          # nothing heard: blank, every key
        msg = lambda kind, **f: M(get_type=lambda: kind, get_srcComponent=lambda: 1, **f)
        flow = dict(quality=20, integration_time_us=10000, integrated_x=.003, integrated_xgyro=.001,
                    integrated_y=0.0, integrated_ygyro=0.0, distance=-1.0)
        vib = dict(vibration_x=3.0, vibration_y=9.5, vibration_z=4.0, clipping_1=0, clipping_2=0)
        class Link:
            queue = [msg("STATUSTEXT", severity=3, text="Preflight Fail: ekf2 missing data\0"),
                     msg("STATUSTEXT", severity=3, id=7, text="Arming denied: Resolve system health failures firs"),
                     msg("STATUSTEXT", severity=3, id=7, text="t\t    "),
                     msg("VIBRATION", clipping_0=5, **vib), msg("OPTICAL_FLOW_RAD", **flow),
                     msg("VIBRATION", clipping_0=9, **vib), msg("ESTIMATOR_STATUS", vel_ratio=1.4, pos_horiz_ratio=float("nan"),
                                                               hagl_ratio=.2, pos_horiz_accuracy=.3)]
            def recv_match(self, **_):
                if self.queue:
                    return self.queue.pop(0)
                tap.state["flow_bad_since"] = time.monotonic() - 1         # quality low long enough
                tap.on_flow(M(**flow))
                raise OSError("link gone")
        with self.assertLogs("dexi.mav", "INFO") as logs, self.assertRaises(OSError):
            tap.listen(Link())
        text = "\n".join(logs.output)
        self.assertIn("PX4 says: Preflight Fail: ekf2 missing data", text)
        self.assertIn("PX4 says: Arming denied: Resolve system health failures first\n", text + "\n")    # Nov 6: came out as two lines
        self.assertIn("accelerometer clipping: +4", text)
        self.assertIn("flow quality 20", text)
        row = tap.row()
        self.assertEqual((row["of_q"], row["of_x"], row["vib"], row["clip"], row["est_vel"], row["est_pos"]), (20, .2, 9.5, 9, 1.4, ""))
        off = self.flying()
        self.assertTrue(set(row) <= set(off._snapshot()))                  # and they reach ticks.csv

    def test_ground_at_rest_flapping_explains_the_refusal(self):
        # Nov 6 17:41: "at rest" dropped every ~3 s on the ground, every Fly refused with a bare "estimate invalid"
        off = self.make()
        feed(off)
        resting = {"cs_tilt_align": True, "cs_vehicle_at_rest": True}
        with self.assertLogs("dexi.route", "INFO") as logs:
            for _ in range(flight.REST_DROPS_BAD):
                off._on_estimator_flags(dict(resting))
                off._on_estimator_flags({"cs_tilt_align": True})
        self.assertIn("stopped calling the drone at rest", "\n".join(logs.output))
        off.ctx.set("position_valid", False)
        self.assertIn("isn't sitting still (3x", off._telemetry_error())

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

    def test_liftoff_kill_still_on_the_pad_retries_by_itself(self):
        # Nov 9 16:33: fake_hgt 0.33 s after liftoff began, killed sitting on the pad (range 0.005) - nothing wrong yet
        with patch.object(flight, "PAD_SETTLE_S", 0.3):
            for rng, kills_before, retried in ((0.005, 0, True), (0.30, 0, False), (0.005, 2, False)):
                off = self.flying()                                   # 0.30: already up - a real problem, no retry
                off._ground_z, off._climbing = -1.0, True
                off._pad_kills = [flight.time.monotonic()] * kills_before
                off.ctx.set("route_running", True)
                flight.mavtap.latest["OPTICAL_FLOW_RAD"] = (flight.time.monotonic(), type("F", (), {"distance": rng, "quality": 100})())
                self.addCleanup(flight.mavtap.latest.clear)
                self.assertTrue(off._watchdog(off._generation))
                off._aiding = "fake_hgt gnd_effect in_air tilt_align"
                calls = []
                off.run_route = lambda: calls.append("route")
                self.assertFalse(off._watchdog(off._generation))
                self.assertIn(("kill",), off.dexi.calls)
                time.sleep(0.5)
                self.assertEqual(calls, [])                           # still armed / fake_hgt: waits
                feed(off, armed=False, mode=14, landed=True)
                off._aiding, off._noted["PX4 pre-arm checks"] = "opt_flow rng_hgt tilt_align", "FAILING"   # 16:49: idle, no RC = FAILING till offboard streams
                deadline = time.time() + 3
                while not calls and time.time() < deadline:
                    feed(off, armed=False, mode=14, landed=True)
                    time.sleep(0.05)
                self.assertEqual(calls, ["route"] if retried else [], (rng, kills_before))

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

    def test_tower_steering_drops_a_stale_height_disagreement(self):
        # Nov 9 17:48: the last check before rangefinder steering caught PX4's pad snap (-1.0 m); steering stopped the
        # checks, the stale value sat there and the watchdog safety-landed 1 s later, 0.7 m over the board -> off the edge
        off = self.make(route=RouteProgress())
        feed(off, armed=True, mode=14, landed=False)
        off._control_running, off._ground_z = True, 0.0
        off._height_off = (-1.0, flight.time.monotonic() - 5)
        off._rng_steer = True
        off._measure_agl(0.7, flight.time.monotonic(), "range")
        self.assertIsNone(off._height_off)

    def test_ground_armed_route_still_climbs(self):
        off = self.make(route=RouteProgress())
        feed(off, armed=True, mode=14, landed=True)
        off.ctx.set("route_running", True)
        off.arm = lambda: True
        off.offboard_mode = lambda: True
        observed = []
        def observe_climb(*args, **kwargs):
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

    def test_native_onboard_tags_fix_like_python_ones(self):
        # Nov 23: onboard, the Pi's C apriltag node steers. its message has no w/h and x/y corner dicts
        from flows.april_tag_scanner import from_native
        off = self.make(ready=False)
        now = flight.time.monotonic()
        off._on_odometry(pose(stamp=now - .1, position=(1, 2, -1)))
        off._on_odometry(pose(stamp=now, position=(3, 2, -1)))
        corners = tag_frame(0, (0, 0), 1, now - .05)["detections"][0]["corners"]
        det = {"id": 0, "hamming": 0, "decision_margin": 80, "centre": {"x": 320, "y": 240},
               "corners": [{"x": x, "y": y} for x, y in corners]}
        native = from_native({"_sample_time": now - .05, "detections": [dict(det, id=1, hamming=1), det]})
        self.assertEqual([d["id"] for d in native["detections"]], [0])
        self.assertEqual(native["_navigation_source"], "native")
        off.on_tags(native)
        self.assertAlmostEqual(off._fixes[0][0][0], 2)

    def test_malformed_calibration_and_corners_fail_closed(self):
        off = self.make()
        frame = {"w": 640, "h": 480}
        for corners in (None, "bad", [[1, 2]] * 3, [[float("nan"), 2]] * 4):
            self.assertIsNone(off._project_tag({"corners": corners}, frame, (0, 0, 0)))
        off._on_camera_info(dict(CAMERA, k=[0] * 9))
        self.assertIsNone(off._camera_info)
        self.assertFalse(off.takeoff())

    def test_hover_tag_box(self):
        off = self.make()
        self.assertTrue(off.set_hover_tag("4"))
        for bad in ("x", None, -1, 7, 587):   # 7+ = on_tags never passes it on
            self.assertFalse(off.set_hover_tag(bad))
        off._hover_running = True
        self.assertFalse(off.set_hover_tag(2))                   # mid-hover would false-trip the slide check
        self.assertEqual(off.hover_tag, 4)
        off._fixes[0] = ((9.0, 9.0), (0.5, 0.5), flight.time.monotonic())
        for n in (1.5,) * 5 + (2.1,) * 3:
            off._fixes[4] = ((n, 2.5), (0.5, 0.5), flight.time.monotonic())
            flight.time.sleep(0.002)
            slid = off._hover_slid()
        self.assertIn("tag 4 slid 0.60 m", slid)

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

    def __init__(self, off, hide=(), camera_delay=.12, lean=math.radians(2), layout=None, climb_slide=0.0, tower=None, tower_slide=False, ground_z=0.0, hole=None, sag=0.0, edge_sink=0.0, noaid=None, vz_lie=0.0, vz_bias=0.0, land_slide=0.0, xy_gain=(2.0, 2.2), sticky=False, edge_blend=0, tower_short=0.0):
        self.edge_blend = edge_blend                       # Nov 12 18:41: this many readings past the edge are part board, part floor
        self.sticky, self.kill_height = sticky, None      # 11-11: PX4 Land never disarmed on the floor (every flight ended on Kill)
        self.tower_short = tower_short                     # Nov 12 19:46/19:58: PX4 parked 0.25-0.33 m short of the tower-start carrot
        self.xy_gain = xy_gain                             # (position, damping). 11-11 16:25: real PX4 trails its setpoint ~1.5 s -> softer
        self.off, self.camera_delay, self.climb_slide = off, camera_delay, climb_slide
        self.land_slide, self.trace = land_slide, []     # 11-11 15:53: slid off tag 6 on the way down; trace = (t, state, sent z, height)
        # tower = (height, edge x): start on a helipad that high, floor (and tags) below once x passes the edge.
        # PX4 model at the edge: drops rng_hgt, dead-reckons 2 s, then resets its height onto the floor
        self.tower_h, self.edge = tower or (0.0, -1e9)
        self.z_offset, self.resets, self.step_at, self.lowest_after_edge = 0.0, 0, None, 99.0
        self.next_range, self.tower_slide, self.edge_clearance = 0.0, tower_slide, 99.0      # slide: PX4 eases onto the floor over 1 s, no reset
        self.ground_off, self.max_sink = ground_z, 0.0     # PX4's z on the pad (Nov 9 +1.32): snaps to 0 once the rangefinder fuses ~0.2 m up
        self.sag, self.edge_sink, self.sink, self.peak = sag, edge_sink, 0.0, 0.0     # 16:21: PX4 short of thrust after liftoff / sank 0.8 m it never saw at the edge
        # noaid = s until PX4's first 5 s height reset (Nov 9: it snaps height onto the rangefinder every 5.0 s, armed or not).
        # takeoff ramp (Nov 9 16:xx): in_air 1.7 s after the climb starts, lifts at 2.6, rangefinder back 0.5 s after - a 5 s mark
        # in between = fake_hgt. horizontal: fake position ends 0.8 s after arming, flow fuses 0.8 s after lifting, >5.5 s = lost (17:10)
        self.noaid, self.faked, self.want_at, self.lift_at, self.armed_at = noaid, None, None, None, None
        self.low_3s = 99.0
        self.max_pass_lead = 0.0                           # setpoint ahead of PX4's position during fly-through
        self.vz_bias = vz_bias                             # 18:29: PX4's vz ~0.13 m/s "up" vs real all flight -> holds that far low
        self.vz_lie, self.lie = vz_lie, 0.0              # 17:34: past the edge PX4's vz said "climbing 1.6 m/s too fast" for ~3 s (fades 1.5 s)
        self.hole = hole                                   # (x0, x1, y0, y1) open middle of a stand-in frame: rangefinder sees the floor
        self.clock, self.rng = Clock(), random.Random(7)
        layout = layout or {i: i * TAG_SPACING_M for i in range(7)}       # tag id -> metres past the first tag
        self.tags = {i: (math.cos(lean) * (1.6 + d) - math.sin(lean) * .1,
                         math.sin(lean) * (1.6 + d) + math.cos(lean) * .1)
                     for i, d in layout.items() if i not in hide}
        self.t = self.clock.now
        self.hgt_reset_at = self.t + noaid - 5.0 if noaid is not None else None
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
            if call[0] == "arm" and self.pos[2] - self.surface() >= -.03:
                self.armed, self.armed_at = True, self.armed_at or self.t
                assert self.nav == 14, "armed outside offboard - RC stick has the thrust (Nov 6 19:53/20:00 liftoff kills)"
            elif call[0] == "set_mode":
                self.nav = 14                     # real PX4 takes offboard on the pad while the stream runs
            elif call[0] == "land":
                self.nav = 18
            elif call[0] in ("kill", "disarm"):
                self.kill_height = self.surface() - self.pos[2] if self.armed else self.kill_height
                self.armed, self.nav = False, 0
        self.seen_calls = len(self.off.dexi.calls)

    def _physics(self, dt):
        self._commands()
        c = self.off.ctx
        self.setpoints.append((self.t, c.get("setpoint_x"), c.get("setpoint_y"), self.off._out_z()))      # what the control loop sends
        while len(self.setpoints) > 1 and self.setpoints[1][0] <= self.t - self.SETPOINT_DELAY_S:
            self.setpoints.popleft()
        self._tower_estimator()
        if self.ground_off and self.armed and self.surface() - self.pos[2] > .2:      # rng_hgt back: PX4 re-zeroes on it
            was, self.ground_off, self.resets = self.ground_off, 0.0, self.resets + 1
            self.inbox.append((self.t + self.TELEMETRY_DELAY_S, self.off._on_local_pos, self._lpos(-was)))
        est = (self.pos[0] + self.drift[0], self.pos[1] + self.drift[1], self.pos[2] + self.z_offset + self.ground_off - self.sink)
        self.lie = (self.vz_bias if self.armed and self.pos[2] < self.surface() - .3 else 0.0) + (self.vz_lie * math.exp(-(self.t - self.step_at) / 1.5) if self.step_at is not None else 0.0)
        accel = [0.0, 0.0, 0.0]
        if self.armed and self.nav == 14:
            target = self.setpoints[0][1:]
            err = [target[i] - est[i] for i in range(2)]
            short = self.tower_short if str(c.bus.last.get("route_state")).startswith("tower") else 0.0
            keep = max(0.0, math.hypot(*err) - short) / max(math.hypot(*err), 1e-9)
            accel = [self.xy_gain[0] * err[i] * keep - self.xy_gain[1] * self.vel[i] for i in range(2)]
            accel.append(min(8.0, 4.0 * (target[2] - est[2]) - 4.0 * (self.vel[2] - self.lie)) + self.sag)     # props can't pull down harder than ~g
            scale = min(1.0, 2.0 / max(math.hypot(*accel[:2]), 1e-9))
            accel[:2] = [a * scale for a in accel[:2]]
        elif self.armed and self.nav == 18:
            accel = [-2.2 * self.vel[0], -2.2 * self.vel[1], 4.0 * (.4 - self.vel[2])]
        elif self.armed and self.nav == 2:                # RC pilot in Position mode, sticks centred: holds where it is
            accel = [-2.2 * v for v in self.vel]
        elif self.pos[2] - self.surface() < -.03:
            accel = [0.0, 0.0, 9.0]          # disarmed in the air: fall (should never happen here)
        if self.noaid is not None:
            self._liftoff_gap(est, accel)
        for i in range(3):
            self.vel[i] += accel[i] * dt
            self.pos[i] += self.vel[i] * dt
        if self.armed:
            self.peak = max(self.peak, self.tower_h - self.pos[2])   # over the floor
            self.sag *= math.exp(-dt / 5.0)              # PX4's integrator / hover-thrust estimate catches up in seconds
        if self.edge_sink and self.step_at is not None and self.t < self.step_at + 1.5:
            self.pos[2] += self.edge_sink / 1.5 * dt
            self.sink += self.edge_sink / 1.5 * dt
        if self.climb_slide:
            self.vel[2] = max(self.vel[2], -.35)          # Nov 6 climbs went up at ~0.3 m/s, not the sim's usual dart
        if self.vel[2] < -.05 and self.pos[2] < 0:         # ...and slid sideways at 0.13-0.15 m/s, PX4 saw none
            slip = self.climb_slide * dt
            self.pos[1] += slip
            self.drift[1] -= slip                        # estimate stays put: only the camera can tell
        state = str(self.off.ctx.bus.last.get("route_state"))
        if self.land_slide and self.armed and state.startswith("descend"):
            self.pos[1] += self.land_slide * dt
            self.drift[1] -= self.land_slide * dt
        if self.armed:
            self.trace.append((self.t, state, self.setpoints[-1][3], self.surface() - self.pos[2]))
        if self.pos[2] >= self.surface():
            self.pos[2], self.vel = self.surface(), [0.0, 0.0, 0.0]
            if self.nav == 18 and not self.sticky:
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
        if self.armed and self.step_at is None and self.pos[2] < self.surface() - .05:
            self.max_sink = max(self.max_sink, self.vel[2])                # downward speed before the edge = yanked by a z snap
        if self.tower_h and self.armed and self.edge - .3 <= self.pos[0] <= self.edge + .3:
            self.edge_clearance = min(self.edge_clearance, -self.pos[2])   # above helipad-top level, near its edge
        if self.t >= self.next_range:                    # rangefinder via the MAVLink tap, 10 Hz
            self.next_range += .1
            rng = self.surface(seen=True) - self.pos[2]
            if self.edge_blend and self.step_at is not None:
                rng, self.edge_blend = rng - self.tower_h * self.edge_blend / 3, self.edge_blend - 1
            flow = type("Flow", (), {"distance": rng if rng > .1 else 0.0, "quality": 100, "integration_time_us": 0})
            self.inbox.append((self.t + .05, lambda f, t=self.t: flight.mavtap.latest.__setitem__("OPTICAL_FLOW_RAD", (t + .05, f)), flow))
        if self.armed and self.nav == 14 and self.step_at is not None and not str(self.off.ctx.bus.last.get("route_state")).startswith(("descend", "land")):
            self.lowest_after_edge = min(self.lowest_after_edge, self.tower_h - self.pos[2])
            if self.t < self.step_at + 3.0:
                self.low_3s = min(self.low_3s, self.tower_h - self.pos[2])     # over the floor, while PX4's estimate is off
        c = self.off.ctx
        if str(c.bus.last.get("route_state")).startswith("pass"):
            self.max_pass_lead = max(self.max_pass_lead, math.dist((c.get("setpoint_x"), c.get("setpoint_y")), (c.get("current_x"), c.get("current_y"))))
        if self.t >= self.next_frame:
            self.next_frame += self.FRAME_S
            if self.rng.random() > .1:                   # 10% of frames never arrive
                self.inbox.append((self.t + self.camera_delay, self.off.on_tags, self._frame()))

    def _liftoff_gap(self, est, accel):
        height = self.surface() - self.pos[2]
        if self.armed and self.want_at is None and height < .01 and self.setpoints[0][3] < est[2] - .2:
            self.want_at = self.t                        # setpoint above: PX4's takeoff ramp starts
        if self.armed and height < .01 and (self.want_at is None or self.t - self.want_at < 2.6):
            accel[2] = max(accel[2], 0.0)                # ramping thrust, still on the pad
        if self.lift_at is None and height > .05:
            self.lift_at = self.t
        if self.armed and not self.faked and self.t - self.armed_at > 5.5 and (self.lift_at is None or self.t < self.lift_at + .8):
            self.faked = "position invalid"
        gap = self.want_at is not None and self.t >= self.want_at + 1.7 and (self.lift_at is None or self.t < self.lift_at + .5)
        if gap and not self.faked:
            self.off._aiding = "gnd_effect in_air tilt_align"          # rng_hgt dropped at in_air
        elif self.off._aiding == "gnd_effect in_air tilt_align":
            self.off._aiding = "opt_flow rng_hgt tilt_align"
        if self.t - self.hgt_reset_at >= 5.0 and not self.faked:
            if gap:
                self.faked, self.off._aiding = "fake_hgt", "fake_hgt gnd_effect in_air tilt_align"
            else:
                self.hgt_reset_at, self.resets = self.t, self.resets + 1
                self.inbox.append((self.t + self.TELEMETRY_DELAY_S, self.off._on_local_pos, self._lpos(0.0)))

    def surface(self, seen=False):
        x, y = self.pos[:2]
        if seen and self.hole and self.hole[0] <= x <= self.hole[1] and self.hole[2] <= y <= self.hole[3]:
            return self.tower_h                          # rangefinder looks through the frame at the floor
        return self.tower_h if x >= self.edge else 0.0

    def _tower_estimator(self):
        if self.tower_h and self.step_at is None and self.armed and self.pos[0] >= self.edge:
            self.step_at, self.edge_height = self.t, -self.pos[2]
            self.off._aiding = "opt_flow tilt_align inertial_dead_reckoning"
        if self.step_at is not None and self.tower_slide:
            self.z_offset = -self.tower_h * min(1.0, max(0.0, self.t - self.step_at - 1.0))
            self.off._aiding = "opt_flow rng_hgt tilt_align" if self.z_offset == -self.tower_h else self.off._aiding
        elif self.step_at is not None and self.z_offset == 0.0 and self.t >= self.step_at + 2.0:
            self.z_offset, self.resets = -self.tower_h, self.resets + 1     # PX4 now thinks 0 = the floor
            self.off._aiding = "opt_flow rng_hgt tilt_align"
            self.inbox.append((self.t + self.TELEMETRY_DELAY_S, self.off._on_local_pos, self._lpos(-self.tower_h)))

    def _lpos(self, dz=0.0):
        return {"_sample_time": self.t, "heading_reset_counter": 0, "vxy_reset_counter": 0, "vz_reset_counter": 0,
                "xy_reset_counter": 0, "z_reset_counter": self.resets, "delta_xy": [0.0, 0.0], "delta_z": dz,
                "z": self.pos[2] + self.z_offset + self.ground_off - self.sink, "dist_bottom": 0.0, "dist_bottom_valid": False}

    def _telemetry(self, est, rates):
        noise = lambda sigma: self.rng.gauss(0, sigma)
        sample = pose(stamp=self.t, position=(est[0] + noise(.005), est[1] + noise(.005), est[2] + noise(.005)),
                      velocity=tuple(v + noise(.01) - (self.lie if i == 2 else 0.0) for i, v in enumerate(self.vel)), angles=(*self.tilt, 0.0),
                      angular_velocity=rates, reset=self.resets)
        landed = self.pos[2] - self.surface() >= -.03
        deliver = self.t + self.TELEMETRY_DELAY_S
        for handler, payload in (
                (self.off._on_odometry, sample),
                (self.off._on_failsafe_flags, dict(HEALTH, _sample_time=self.t)),
                (self.off._on_status, {"_sample_time": self.t, "arming_state": 2 if self.armed else 1, "nav_state": self.nav}),
                (self.off._on_control_mode, {"_sample_time": self.t, "flag_armed": self.armed,
                                             "flag_control_offboard_enabled": self.nav == 14}),
                (self.off._on_landed, {"_sample_time": self.t, "landed": landed}),
                (self.off._on_local_pos, self._lpos())):
            self.inbox.append((deliver, handler, payload))

    def _frame(self):
        import numpy as np
        altitude, half = self.tower_h - self.pos[2], flight.TAG_SIZE_M / 2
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
        with patch.object(flight, "time", self.clock), patch.object(flight.mavtap, "time", self.clock):
            self.clock.sleep(.2)                         # fresh telemetry before the button press
            self.off.ctx.set("camera_at", self.clock.monotonic())     # camera feed live
            if not self.off.run_route():
                return False
            self.off._route_thread.join(real_timeout)
            deadline = time.time() + real_timeout       # real clock: the landing worker drives the fake one
            while self.armed and time.time() < deadline:
                time.sleep(.01)
                self._commands()                         # a touchdown kill stops the worker that ticks the fake clock
            time.sleep(.05)
        return True


class ClosedLoopRoute(unittest.TestCase):
    def make_sim(self, **kwargs):
        off = flight.PX4RawOffboard(FlowContext(Bus()), FakeDexi(), FakeRos(), RouteProgress(), FakeFlash())
        off._aiding = "opt_flow rng_hgt tilt_align"   # a healthy indoor estimator (baro off)
        off._on_camera_info(dict(CAMERA))
        self.addCleanup(off.stop)
        self.addCleanup(flight.mavtap.latest.clear)
        return RouteSim(off, **kwargs)

    def test_tower_start_creeps_off_the_edge_waits_for_px4_then_flies_the_route(self):
        # manual: DEXI starts on the Tower Helipad (1.45 m, measured Nov 6), nothing under it. at the edge the
        # rangefinder jumps 1.45 m: PX4 rejects it, dead-reckons, then resets its height onto the floor
        for slide in (False, True):                                       # PX4 resets onto the floor / eases onto it
            with self.subTest(slide=slide), patch.object(flight, "TOWER_H_M", 1.45), patch.object(flight, "ROUTE_FROM_TOWER", True):
                sim = self.make_sim(tower=(1.45, 0.4), tower_slide=slide)
                self.assertTrue(sim.fly())
                self.assertEqual(sim.off.flash.colors, [ROUTE_COLOR_BY_ID[i] for i in range(7)], sim.off.ctx.bus.last.get("ro_command"))
                self.assertEqual(sim.resets, 0 if slide else 1)               # the PX4 reset really happened mid-flight
                self.assertGreater(sim.lowest_after_edge, 1.2)                # never sagged toward the floor through it
                self.assertGreater(sim.edge_clearance, 0.25)                  # and never dropped to helipad height near its edge
                self.assertLess(sim.peak, flight.CLIMB_RANGE_M[1] - 0.2)      # 1.0 m over a 1.45 m tower + overshoot: under the 3 m ceiling
                self.assertFalse(sim.armed)
                self.assertLess(math.dist(sim.pos[:2], sim.tags[6]), .25)
                self.assertEqual([c[0] for c in sim.off.dexi.calls], ["set_mode", "arm", "land"])

    def test_floor_takeoff_flies_whatever_px4_height_says_on_the_ground(self):
        # Dec 4: powered on, carried, landed elsewhere - PX4's z on the floor is anything (Nov 23 +1.35/+1.39 refused the hover).
        # it snaps onto the rangefinder just after liftoff as a height reset: followed, no yank, route + hover fly as from 0
        for gz, noaid in ((1.35, None), (-1.45, 2.0), (9.57, None), (3.0, 4.0)):
            with self.subTest(ground_z=gz, noaid=noaid), patch.object(flight, "ROUTE_FROM_TOWER", False), patch.object(flight, "TOWER_H_M", 0.0):
                sim = self.make_sim(ground_z=gz, noaid=noaid)
                self.assertTrue(sim.fly())
                sim.off.stop()
                self.assertEqual(sim.resets >= 1, True)                               # the snap really happened
                self.assertEqual(sim.off.flash.colors, [ROUTE_COLOR_BY_ID[i] for i in range(7)], sim.off.ctx.bus.last.get("ro_command"))
                self.assertLess(math.dist(sim.pos[:2], sim.tags[6]), .25)
                heights = [h for _, st, _, h in sim.trace if not st.startswith(("descend", "land"))]
                self.assertLess(max(heights), flight.CLIMB_M + .3)                    # never yanked up by the snap
                self.assertIsNone(sim.faked)
        with patch.object(flight, "ROUTE_FROM_TOWER", False), patch.object(flight, "TOWER_H_M", 0.0):    # hover test, tag 0 under it
            sim = self.make_sim(ground_z=1.39, layout={0: -1.6})
            with patch.object(flight, "time", sim.clock), patch.object(flight.mavtap, "time", sim.clock):
                sim.clock.sleep(.2)
                self.assertTrue(sim.off.takeoff())
                sim.off._hover_thread.join(60)
            sim.off.stop()
            self.assertGreaterEqual(sim.resets, 1)
            heights = [h for _, st, _, h in sim.trace if st.startswith("hover")]
            self.assertTrue(heights and max(heights) < flight.CLIMB_M + .3, sim.off.ctx.bus.last.get("ro_command"))
            self.assertNotIn("SAFETY", "".join(str(v) for v in sim.off.ctx.bus.last.values()))

    def test_pilot_takes_off_then_hands_over_mid_air(self):
        # Dec 3: takeoff is the flaky part - the pilot flies it off the tower on RC (Position mode), Fly route mid-air
        # takes over from wherever it hovers: no arm, finds the floor on the rangefinder, flies 0..6, lands on 6
        cases = {   # name: (tower, start x, height over the floor, PX4 z offset, PX4 already settled on the floor)
            "just off the edge, PX4 resets onto the floor later": (1.45, 0.7, 1.3, 0.0, False, False),
            "just off the edge, PX4 eases onto the floor": (1.45, 0.7, 1.3, 0.0, False, True),
            "over tag 0, low": (1.45, 1.6, 0.5, 0.0, True, False),
            "over tag 0, high": (1.45, 1.6, 2.6, 0.0, True, False),
            "floor practice, PX4 z drifted": (0.0, 1.0, 1.2, 0.6, True, False),
            "nose 12 deg off the tag line": (1.45, 1.6, 1.0, 0.0, True, False, dict(lean=math.radians(12)), [0.0, 0.0, 0.0]),
            "still flying forward, sluggish PX4 holding low": (1.45, 0.9, 1.0, 0.0, False, False, dict(xy_gain=(.5, .9), camera_delay=.4, vz_bias=.15), [.5, .1, .2]),
        }
        for name, (tower, x, height, z_off, settled, slide, *more) in cases.items():
            knobs, vel = more or ({}, [0.0, 0.0, 0.0])
            with self.subTest(name), patch.object(flight, "TOWER_H_M", tower), patch.object(flight, "ROUTE_FROM_TOWER", tower > 0):
                sim = self.make_sim(tower=(tower, 0.4) if tower else None, tower_slide=slide, **knobs)
                sim.armed, sim.armed_at, sim.nav = True, sim.t, 2
                sim.pos, sim.vel = [x, 0.0, tower - height], vel     # past the edge: over the helipad its top reads as the floor
                sim.z_offset = z_off - (tower if settled else 0.0)
                if settled and tower:
                    sim.step_at = sim.t - 10.0
                elif tower:                              # pilot just crossed the edge: PX4 dead-reckons, swallows the step mid-handover
                    sim.step_at, sim.off._aiding = sim.t + 1.5, "opt_flow tilt_align inertial_dead_reckoning"
                self.assertTrue(sim.fly())
                sim.off.stop()                           # its workers would run on the next case's fake clock
                self.assertEqual([c[0] for c in sim.off.dexi.calls], ["set_mode", "land"])     # never re-arms a flying drone
                self.assertEqual(sim.off.flash.colors, [ROUTE_COLOR_BY_ID[i] for i in range(7)], sim.off.ctx.bus.last.get("ro_command"))
                self.assertLess(math.dist(sim.pos[:2], sim.tags[6]), .25)
                self.assertFalse(sim.armed)
                self.assertEqual(sim.z_offset, z_off - tower, name)   # PX4 did swallow the step (tower starts)
                route = [(t, h) for t, s, _, h in sim.trace if s.startswith(("pass", "seek", "center"))]
                self.assertLess(max(abs(h - flight.CLIMB_M) for t, h in route if t > route[0][0] + 2.0), .25, name)  # route at hover height
                flying = [h for _, s, _, h in sim.trace if not s.startswith(("descend", "land"))]
                self.assertGreater(min(flying), min(height, 1.2) - .25, name)                # never dropped toward the floor
        # too high for the rangefinder band: refused BEFORE any mode switch, dashboard says why
        sim = self.make_sim()
        sim.armed, sim.armed_at, sim.nav, sim.pos = True, sim.t, 2, [1.0, 0.0, -3.1]
        self.assertTrue(sim.fly(real_timeout=3))
        sim.off.stop()
        self.assertEqual(sim.off.dexi.calls, [])                                  # pilot keeps it, nothing sent
        self.assertIn("route refused: 3.1", sim.off.ctx.bus.last.get("ro_command"))
        self.assertIn("mid-air start NOT ready: 3.1", sim.off.ctx.bus.last.get("ro_start"))
        # pilot changes their mind mid-handover: flight-mode switch back to Position (COM_RC_OVERRIDE 1 = sticks alone don't)
        sim = self.make_sim()
        sim.armed, sim.armed_at, sim.nav, sim.pos = True, sim.t, 2, [1.0, 0.0, -1.0]
        with patch.object(flight, "time", sim.clock), patch.object(flight.mavtap, "time", sim.clock):
            sim.clock.sleep(.3)
            sim.off.ctx.set("camera_at", sim.clock.monotonic())
            sim.clock.sleep(.1)
        self.assertIn("mid-air start READY (position, 1.0", sim.off.ctx.bus.last.get("ro_start"))
        step, flip_at = sim.clock.step, sim.t + 2.0
        sim.clock.step = lambda dt: (setattr(sim, "nav", 2) if sim.clock.now > flip_at and sim.nav == 14 and not setattr(sim, "flipped", 1) else None, step(dt))
        self.assertTrue(sim.fly(real_timeout=3))
        sim.off.stop()
        self.assertEqual([c[0] for c in sim.off.dexi.calls], ["set_mode"])      # no Land, no re-take of offboard
        self.assertTrue(getattr(sim, "flipped", 0) and sim.armed and sim.nav == 2)
        self.assertFalse(sim.off.ctx.get("route_running"))
        self.assertIn("pilot/PX4 left offboard", sim.off.ctx.bus.last.get("ro_command"))

    def test_tower_edge_seen_when_the_rangefinder_steps_off_it_in_two_readings(self):
        # Nov 12 18:41, slider 1.4: 0.87 -> 1.40 -> 2.08, no single step past 0.7 -> never "off the tower", sank to 0.9 m over the floor
        with patch.object(flight, "TOWER_H_M", 1.45), patch.object(flight, "ROUTE_FROM_TOWER", True):
            sim = self.make_sim(tower=(1.45, 0.4), edge_blend=2)
            self.assertTrue(sim.fly())
        self.assertEqual(sim.edge_blend, 0)
        self.assertGreater(sim.lowest_after_edge, 1.2)
        self.assertLess(math.dist(sim.pos[:2], sim.tags[6]), .25)

    def test_tower_edge_clears_when_px4_parks_short_of_the_carrot(self):
        # Nov 12 19:46/19:58: carrot parked on 'past', PX4 stopped 0.25-0.33 m short of it -> never 'cleared', hovered at 2-2.9 m till Land
        with patch.object(flight, "TOWER_H_M", 1.45), patch.object(flight, "ROUTE_FROM_TOWER", True), patch.object(flight, "ROUTE_TAGS", [0]):
            sim = self.make_sim(tower=(1.45, 0.4), tower_short=.3)
            self.assertTrue(sim.fly())
        self.assertEqual(sim.off.flash.colors, [ROUTE_COLOR_BY_ID[0]], {k: sim.off.ctx.bus.last.get(k) for k in ("ro_command", "route_state", "ro_status")})
        self.assertGreater(sim.lowest_after_edge, 1.2)
        self.assertGreater(sim.edge_clearance, 0.25)

    def test_tower_creep_carrot_never_outruns_px4(self):
        # Nov 13 19:12: the creep carrot ran 0.72 m ahead of a PX4 position that didn't move -> PX4 asked 0.69 m/s it never
        # saw (flow blind at 2+ m), the drone sped off unseen and Land braked it into the beams
        for short in (0.0, 0.3, 5.0):                                     # PX4 follows / parks short / never follows
            with self.subTest(short=short), patch.multiple(flight, TOWER_H_M=1.20, ROUTE_FROM_TOWER=True, ROUTE_TAGS=[0]):
                sim = self.make_sim(tower=(1.20, 0.4), tower_short=short)
                leads, step = [], sim.clock.step
                def watch(seconds):
                    step(seconds)
                    c = sim.off.ctx
                    if str(c.bus.last.get("route_state")).startswith("tower"):
                        leads.append(math.hypot(c.get("setpoint_x") - c.get("current_x"), c.get("setpoint_y") - c.get("current_y")))
                sim.clock.step = watch
                sim.fly()
                self.assertLess(max(leads), flight.TOWER_LEASH_M + 0.05)

    def test_tower_start_ignores_px4_height_offset_on_the_pad(self):
        # Nov 9: "PX4's height is +1.68 m sitting on the ground" refused the tower route; 16:08 sat at +1.32 and snapped
        # onto the rangefinder 0.2 m up; Nov 6 19:14 (+9.57) snapped 10.8 m. none of them may pull it down
        for ground_z in (0.0, 1.32, 2.0, 9.57, -0.8):      # 2.0: offset bigger than the 1.5 m liftoff aim
            with self.subTest(ground_z=ground_z), patch.object(flight, "TOWER_H_M", 1.45), patch.object(flight, "ROUTE_FROM_TOWER", True):
                sim = self.make_sim(tower=(1.45, 0.4), ground_z=ground_z)
                self.assertTrue(sim.fly())
                self.assertEqual(sim.resets, 1 + bool(ground_z))              # the pad snap (if any) AND the edge reset happened
                self.assertLess(sim.max_sink, .15)                            # ...and neither yanked it down
                self.assertGreater(sim.edge_clearance, 0.25)
                self.assertEqual(sim.off.flash.colors, [ROUTE_COLOR_BY_ID[i] for i in range(7)])
                self.assertFalse(sim.armed)
                self.assertLess(math.dist(sim.pos[:2], sim.tags[6]), .25)

    def test_open_frame_stand_in_never_descends_onto_it(self):
        # Nov 9 16:08: drifted 17 cm off the board over the stand-in's open middle; the rangefinder read the floor 1.22-1.33 m
        # down, the climb read that as "1.3 m over the helipad", went down onto the frame, props hit it, tilt land
        with patch.object(flight, "TOWER_H_M", 1.45), patch.object(flight, "ROUTE_FROM_TOWER", True):
            sim = self.make_sim(tower=(1.45, 0.6), ground_z=1.32, hole=(0.1, 0.4, -1, 1))
            self.assertTrue(sim.fly())
        self.assertLess(sim.max_sink, .15)
        self.assertGreater(sim.edge_clearance, 0.25)
        self.assertEqual(sim.off.flash.colors, [ROUTE_COLOR_BY_ID[i] for i in range(7)])

    def test_px4_sagging_and_sinking_off_the_tower_still_climbs_and_hands_off(self):
        # Nov 9 16:21 (stand-in, slider 1.20): PX4 short of thrust after liftoff - a 0.25 m lead held it 0.35 m over the
        # helipad, off the edge that low; then PX4 swallowed the 1.2 m step slowly and sank 0.8 m it never saw, to 0.75 m
        # over the floor, which read as "helipad" - held there, never handed off, Land pressed
        with patch.object(flight, "TOWER_H_M", 1.20), patch.object(flight, "ROUTE_FROM_TOWER", True):
            sim = self.make_sim(tower=(1.20, 0.4), ground_z=1.48, sag=1.5, edge_sink=1.3, tower_slide=True)   # unseen sink bigger than 0.8: the code fights it, PX4 did too
            self.assertTrue(sim.fly())
        self.assertGreater(sim.edge_height, 0.85)                         # 16:21 left at 0.36, 16:40 at 0.49 - and then lost 0.4-0.8 m
        self.assertEqual(sim.off.flash.colors, [ROUTE_COLOR_BY_ID[i] for i in range(7)])

    def test_px4_thinking_it_climbs_past_the_edge_never_gets_a_huge_lead(self):
        # Nov 9 17:56: chasing PX4's edge vz error with up to 2.5 m of lead = full throttle as PX4 recovered, 40 deg pitch
        with patch.multiple(flight, TOWER_H_M=1.20, ROUTE_FROM_TOWER=True, ROUTE_TAGS=[0]):
            sim = self.make_sim(tower=(1.20, 0.4), tower_slide=True, vz_lie=2.3)
            leads, step = [], sim.clock.step
            def watch(seconds):
                step(seconds)
                if sim.off._rng_steer:
                    leads.append(sim.off.ctx.get("current_z") - sim.off.ctx.get("setpoint_z"))
            sim.clock.step = watch
            self.assertTrue(sim.fly())
        self.assertLessEqual(max(leads), flight.TOWER_STEP_MAX_M + 0.1)    # + a tick of PX4 motion
        self.assertGreater(sim.low_3s, 1.0)                    # still clear of the 1.2 m stand-in
        self.assertEqual(sim.off.flash.colors, [ROUTE_COLOR_BY_ID[0]], {k: sim.off.ctx.bus.last.get(k) for k in ("ro_command", "route_state", "ro_status")})

    def test_camera_frames_from_another_tab_reach_the_route(self):
        # Nov 9 18:25: telemetry_ui set camera_at in its OWN ctx - Run route said "inf s" with a live feed
        bus = Bus()
        off = flight.PX4RawOffboard(FlowContext(bus), FakeDexi(), FakeRos())
        self.addCleanup(off.stop)
        TelemetryUI(FlowContext(bus), None)._on_frame({"data": "jpeg"})
        self.assertLess(time.monotonic() - off.ctx.get("camera_at"), 1.0)

    def test_height_trim_holds_route_height_when_px4_sags(self):
        # Nov 9 18:29: PX4 sat 0.15-0.25 m under its own setpoint (vz biased "up") - the trim brings the real height back
        with patch.multiple(flight, TOWER_H_M=1.20, ROUTE_FROM_TOWER=True, ROUTE_TAGS=[0, 1, 2]):
            sim = self.make_sim(tower=(1.20, 0.4), tower_slide=True, vz_bias=0.15)
            heights, step = [], sim.clock.step
            def watch(seconds):
                step(seconds)
                if str(sim.off.ctx.bus.last.get("route_state")).startswith(("center 1", "seek 2", "center 2")):
                    heights.append(sim.tower_h - sim.pos[2])     # over the floor
            sim.clock.step = watch
            self.assertTrue(sim.fly())
        self.assertTrue(heights)
        self.assertLess(abs(sum(heights) / len(heights) - flight.CLIMB_M), 0.07)
        self.assertLessEqual(abs(sim.off._height_trim), flight.HEIGHT_TRIM_MAX_M)

    def test_route_wont_start_on_a_dead_camera_feed(self):
        # Nov 9 18:06 + 18:10: camera stalled 5-9 s at a time, both routes took off blind and landed "lost at tag 3"
        sim = self.make_sim()
        with patch.object(flight, "time", sim.clock):
            sim.clock.sleep(.2)
            sim.off.ctx.set("camera_at", sim.clock.monotonic() - 5.0)
            self.assertFalse(sim.off.run_route())
            self.assertIsNone(sim.off._route_thread)

    def test_liftoff_waits_for_px4_height_reset_so_fake_hgt_never_lands_in_the_gap(self):
        # Nov 9 16:33/16:49/16:59: PX4 snaps its height every 5.0 s; a mark inside the liftoff rangefinder gap = fake_hgt = kill.
        # wherever the cycle is when Run route is pressed, the climb must start right after a reset
        # no sync: ~1 in 3 fake_hgt (16:33/16:49/16:59); syncing armed on the pad: position lost (17:10)
        for phase in (0.1, 0.9, 1.7, 2.5, 3.3, 4.1, 4.9):                 # no sync: 3.3 + 4.1 fake; 17:10 armed wait: 5 of 7 lost
            with self.subTest(phase=phase), patch.multiple(flight, TOWER_H_M=1.20, ROUTE_FROM_TOWER=True, ROUTE_TAGS=[0]):
                sim = self.make_sim(tower=(1.20, 0.4), noaid=phase)
                self.assertTrue(sim.fly())
                self.assertIsNone(sim.faked)
                self.assertEqual(sim.off.flash.colors, [ROUTE_COLOR_BY_ID[0]])   # off the tower, over tag 0, landed

    def test_tower_test_route_of_just_tag_0(self):
        # debug route box "tower,0": off the tower, over tag 0, land - the first thing to try on a stand-in tower
        with patch.object(flight, "TOWER_H_M", 1.45):
            sim = self.make_sim(tower=(1.45, 0.4))
            sim.off.ctx.set("current_armed", False)
            feed_ok = sim.off._fresh("mode")
            with patch.object(flight, "time", sim.clock):
                sim.clock.sleep(.2)
                sim.off.set_tuning({"key": "route_tags", "value": "Tower, 0"})
            self.addCleanup(setattr, flight, "ROUTE_TAGS", list(flight.ROUTE_ORDER))
            self.addCleanup(setattr, flight, "ROUTE_FROM_TOWER", False)
            self.assertEqual((flight.ROUTE_TAGS, flight.ROUTE_FROM_TOWER), ([0], True), feed_ok)
            self.assertEqual(sim.off.ctx.bus.last.get("tune_route_tags"), ["tower", 0])
            with self.assertLogs("dexi.route", "INFO") as logs:
                self.assertTrue(sim.fly())
        self.assertEqual(sim.off.flash.colors, [ROUTE_COLOR_BY_ID[0]], "\n".join(logs.output[-25:]))
        self.assertEqual(sim.off.flash.colors, [ROUTE_COLOR_BY_ID[0]], {k: sim.off.ctx.bus.last.get(k) for k in ("ro_command", "route_state", "ro_status")})
        self.assertFalse(sim.armed)
        self.assertLess(math.dist(sim.pos[:2], sim.tags[0]), .25)

    def test_tower_slider_set_but_no_tower_lands_instead_of_creeping_on(self):
        with patch.object(flight, "ROUTE_FROM_TOWER", True), self.assertLogs("dexi.route", "WARNING") as logs:
            sim = self.make_sim()                                         # floor takeoff, route still says tower
            sim.fly()
        self.assertEqual(sim.off.flash.colors, [])
        self.assertIn(("land",), sim.off.dexi.calls)
        self.assertTrue(any("take tower out of the route" in line for line in logs.output), logs.output)

    def test_delayed_noisy_route_lights_every_checkpoint_and_lands_on_last(self):
        sim = self.make_sim()
        self.assertTrue(sim.fly())
        self.assertEqual(sim.off.flash.colors, [ROUTE_COLOR_BY_ID[i] for i in range(7)], sim.off.ctx.bus.last.get("ro_command"))
        self.assertFalse(sim.armed)
        self.assertLess(math.dist(sim.pos[:2], sim.tags[6]), .2)
        self.assertLess(math.degrees(sim.max_tilt), flight.TILT_LIMIT_DEG)
        self.assertLess(sim.max_side, flight.MAX_LATERAL_M)
        self.assertEqual([c[0] for c in sim.off.dexi.calls], ["set_mode", "arm", "land"])

    def test_unseen_checkpoint_lands_there_without_skipping(self):
        sim = self.make_sim(hide=(3,))
        self.assertTrue(sim.fly())
        self.assertEqual(sim.off.flash.colors, [ROUTE_COLOR_BY_ID[i] for i in range(3)])
        self.assertFalse(sim.armed)
        self.assertLess(abs(sim.pos[0] - (1.6 + 3 * TAG_SPACING_M)), flight.MAX_SEGMENT_M)

    def test_route_flies_through_the_tags_climbs_smooth_and_lands_on_the_last_one(self):
        # 11-11 15:53: tower climb sp toggled 0.5 m every tick (rough), slid off tag 6 coming down. tags steer, lights check off
        with patch.object(flight, "TOWER_H_M", 1.2), patch.object(flight, "ROUTE_FROM_TOWER", True):
            sim = self.make_sim(tower=(1.2, 0.4), vz_bias=.15, land_slide=.12)
            self.assertTrue(sim.fly())
        self.assertEqual(sim.off.flash.colors, [ROUTE_COLOR_BY_ID[i] for i in range(7)])
        states = {s.split(":")[0] for _, s, _, _ in sim.trace}
        self.assertFalse({f"center {i}" for i in range(6)} & states, states)        # no stop until the last tag
        tower = [z for _, s, z, _ in sim.trace if s.startswith("tower: climb")]     # over the helipad
        jumps = [round(b - a, 2) for a, b in zip(tower, tower[1:]) if .3 < abs(b - a) < 1.0]   # PX4 resets jump ~1.2
        self.assertLessEqual(len(jumps), 1, jumps)            # one kick as the floor shows up is fine; 15:53 toggled every tick
        self.assertLess(math.dist(sim.pos[:2], sim.tags[6]), .1)
        self.assertFalse(sim.armed)

    def test_past_the_edge_the_climb_push_is_not_eased(self):
        # 11-11 16:16: push eased past the edge too (0.17 m, not 0.5) while PX4 read the step as a climb -> dipped 2.11 -> 1.33 m
        with patch.object(flight, "TOWER_H_M", 1.2), patch.object(flight, "ROUTE_FROM_TOWER", True), patch.object(flight, "CLIMB_M", 2.0):  # 1.82 = a 2 m route
            sim = self.make_sim(tower=(1.2, 0.4), vz_lie=1.2)
            self.assertTrue(sim.fly())
        self.assertGreater(sim.lowest_after_edge, 1.80)       # eased there: 1.78. Dec 1: 1.82 was inside the sim's own noise
                                                              # (2-4 mm start shift alone = 1.82-1.86), pad-follow landed 1.817
        self.assertEqual(sim.off.flash.colors[-1], ROUTE_COLOR_BY_ID[6])

    def test_pass_carrot_waits_for_a_slow_px4(self):
        # Nov 12 19:14/19:36: pass carrot = max(carrot, drone) + lookahead marched on at SPEED_MS while PX4 lagged
        with patch.object(flight, "ROUTE_TAGS", [4, 5, 6]):
            sim = self.make_sim(xy_gain=(.5, .9), layout={4: 0.0, 5: 1.5, 6: 3.0})
            self.assertTrue(sim.fly())
        self.assertEqual(sim.off.flash.colors[-1], ROUTE_COLOR_BY_ID[6])
        self.assertLess(sim.max_pass_lead, flight.PASS_LOOKAHEAD_M + .05)

    def test_landing_steer_does_not_swing_on_a_slow_px4(self):
        # 11-11 16:25: PX4 ~1.5 s behind its setpoint, camera 0.4 s late - the landing lean (tau 1 s) overshot every swing
        for slide in (0.0, .08):
            with self.subTest(slide=slide), patch.object(flight, "ROUTE_TAGS", [5, 6]):
                sim = self.make_sim(camera_delay=.4, land_slide=slide, xy_gain=(.5, .9), layout={5: 0.0, 6: 1.5})
                self.assertTrue(sim.fly())
                self.assertEqual(sim.off.flash.colors[-1], ROUTE_COLOR_BY_ID[6])
                self.assertLess(math.dist(sim.pos[:2], sim.tags[6]), .1)      # tau 1: 0.13 both ways

    def test_tower_hands_over_to_the_route_even_when_px4_parks_low(self):
        # 11-11 16:33: bobbed 1.77-2.37 m past the edge waiting to be within 0.15 m of route height, never started the route
        with patch.object(flight, "TOWER_H_M", 1.2), patch.object(flight, "ROUTE_FROM_TOWER", True):
            sim = self.make_sim(tower=(1.2, 0.4), vz_bias=.25)      # rangefinder steering alone sits ~0.25 m low
            self.assertTrue(sim.fly())
        settle = [t for t, s, _, _ in sim.trace if s.startswith("tower: down")]
        self.assertLess(settle[-1] - settle[0], 4.0)                # 0.15 m: the 10 s timeout, safety land
        self.assertEqual(sim.off.flash.colors[-1], ROUTE_COLOR_BY_ID[6])

    def test_descent_is_not_held_up_by_the_height_trim(self):
        # the trim (+0.3 here) came straight off the 0.25 m descent lead: no descent, timeout, PX4 Land from 0.30 m (higher with more)
        with patch.object(flight, "TOWER_H_M", 1.2), patch.object(flight, "ROUTE_FROM_TOWER", True), patch.object(flight, "ROUTE_TAGS", [3, 6]):
            sim = self.make_sim(tower=(1.2, 0.4), vz_bias=.3, layout={3: 0.0, 6: 1.5})
            self.assertTrue(sim.fly())
        down = [(t, h) for t, s, _, h in sim.trace if s == "descend" and sim.off.dexi.calls]
        handed = next(h for t, h in down if h < .2)             # got to DESCEND_TO_M under its own steam...
        self.assertLess(next(t for t, h in down if h < .2) - down[0][0], flight.DESCEND_TIMEOUT_S - 2)   # ...not by timing out
        self.assertFalse(sim.armed)

    def test_planned_landing_cuts_the_motors_on_touchdown_when_px4_land_never_disarms(self):
        # 11-11 16:52: on the floor 1 s with the motors running, hopped to 0.2 m, slammed down - user had to press Kill every flight
        with patch.object(flight, "ROUTE_TAGS", [5, 6]):
            sim = self.make_sim(layout={5: 0.0, 6: 1.5}, sticky=True)
            self.assertTrue(sim.fly())
        self.assertFalse(sim.armed)
        self.assertEqual(sim.off.dexi.calls[-1][0], "kill")
        self.assertLess(sim.kill_height, .03)                       # on the floor, not on the way down

    def test_tag_vanishing_while_centering_lands_instead_of_flying_blind(self):
        # Nov 4 16:51: PX4 slid away unseen, tag 5 left the frame and the drone kept steering on PX4's position
        sim = self.make_sim()
        state = sim.off._state
        def vanish(text):
            if text.startswith("center 6"):                 # fly-through: only the last tag is centred on
                sim.tags.pop(6, None)
            state(text)
        sim.off._state = vanish
        with self.assertLogs("dexi.route", "WARNING") as logs:
            sim.fly()
        self.assertIn("lost sight of tag 6", "\n".join(logs.output))     # within TAG_LOST_S, not the 15 s CENTER_S timeout
        self.assertEqual(sim.off.flash.colors, [ROUTE_COLOR_BY_ID[i] for i in range(6)])     # never claims tag 6
        self.assertFalse(sim.armed)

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
        for junk in ("", "0,0", "0,9", "a,b", "0,tower", "tower"):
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

    def test_climb_holds_over_the_pad_tag_while_px4_slides_unseen(self):
        # Nov 6 17:15 + 17:21: 0.6 m unseen slide in the climb, pad tag out of view before centering began
        def climb(steer):
            off = self.make_sim().off
            off._fresh = lambda key: True
            off.set_tuning({"key": "route_tags", "value": "0,5"})
            self.addCleanup(setattr, flight, "ROUTE_TAGS", list(flight.ROUTE_ORDER))
            del off._fresh
            if not steer:
                off._hold_pad_tag = lambda: None
            sim = RouteSim(off, layout={0: -1.6, 5: -1.6 + TAG_SPACING_M}, climb_slide=0.15)    # tag 0 under the pad
            at_top = []
            state = off._state
            off._state = lambda text: (at_top.append(math.dist(sim.pos[:2], sim.tags[0])) if text.startswith("seek") and not at_top else None, state(text))
            with self.assertLogs("dexi.route", "INFO") as logs:
                sim.fly()
            return sim, at_top[0], "\n".join(logs.output)
        sim, off_pad, logs = climb(steer=True)
        self.assertLess(off_pad, .25, logs)                              # ~0.15 m/s x PX4's lag: still well in view
        self.assertIn("climb: holding over tag 0", logs)
        self.assertIn("climb done", logs)
        self.assertEqual(sim.off.flash.colors, [ROUTE_COLOR_BY_ID[0], ROUTE_COLOR_BY_ID[5]], sim.off.ctx.bus.last.get("ro_command"))
        _, off_pad, logs = climb(steer=False)
        self.assertGreater(off_pad, .5, logs)                            # the old climb: 0.6 m off like the real ones

    def test_abort_logs_what_the_controller_saw(self):
        sim = self.make_sim()
        sim.off._flight_ok = lambda climbing=False: False                # die on the first climb tick
        with self.assertLogs("dexi.route", "WARNING") as logs:
            sim.fly()
        line = next(l for l in logs.output if "at abort:" in l)
        for part in ("alt", "PX4", "setpoint", "stuck", "flow q", "aiding"):
            self.assertIn(part, line)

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
        ctx = SimpleNamespace(bus=SimpleNamespace(emit=lambda *args: None), get=lambda *args: None, set=lambda *args: None)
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
speed0 = offboard_mod.SPEED_MS
off.set_tuning({"key": "route_speed", "value": 9})
assert offboard_mod.SPEED_MS == 1.0
feed(off, armed=True)                                    # camera flips mid-air would invert the hold
off.set_tuning({"key": "cam_rotation", "value": 270})
assert offboard_mod.CAM_ROT_DEG == 90 and "refused" in off.ctx.bus.last["ro_command"]
offboard_mod.CAM_ROT_DEG = 0
offboard_mod.SPEED_MS = speed0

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
# Record button: opens with no flight, ignores the stream-stop tail, closes on the second press
rec = Recorder(_bus, root=tempfile.mkdtemp())
rec.start()
rec.toggle()
time.sleep(0.2)
assert rec.dir is not None and _bus.last["rec_status"].startswith("REC"), "Record button didn't open a session"
_bus.emit("ro_control", "stopped")
time.sleep(0.2)
assert rec.dir is not None and rec._stop_at is None, "manual recording took the auto stop tail"
rec.toggle()
time.sleep(0.2)
assert rec.dir is None and _bus.last["rec_status"].startswith("saved "), "Record button didn't stop it"
rec.stop()
# Dec 3 pilot takeoff + mid-air Fly route: the RC arm opens it, the stream stopping (pilot takes back) doesn't close it, disarm does
rec = Recorder(_bus, root=tempfile.mkdtemp())
rec.start()
for _v in (True, True):
    _bus.emit("ro_armed", _v)
time.sleep(0.2)
assert rec.dir is not None, "pilot arm didn't start a recording"
_pilot = rec.dir
_bus.emit("ro_control", "streaming"); _bus.emit("ro_armed", True); _bus.emit("ro_control", "stopped")
time.sleep(0.3)
assert rec.dir == _pilot and rec._stop_at is None, "stream stop closed a recording while still armed"
rec.toggle(); time.sleep(0.2); _bus.emit("ro_armed", True); time.sleep(0.2)
assert rec.dir is None, "Record didn't stop it mid-air, or the next armed message reopened it"
_bus.emit("ro_armed", False); _bus.emit("ro_armed", True); time.sleep(0.2)
_bus.emit("ro_armed", False); time.sleep(0.5); _bus.emit("ro_armed", False); time.sleep(0.2)
assert rec.dir is None and len(list(Path(rec.root).iterdir())) == 2, "re-arm should record once, disarm close it"
rec.stop()
# end of a recording: PX4's .ulg named in events.txt goes into the same folder (get_ulogs.pull, MAVLink FTP)
_pulled, _fake = [], type(sys)("get_ulogs")
_fake.pull = lambda paths, folder, say, window=None: _pulled.append((paths, folder, window)) or []
with patch.dict(sys.modules, {"get_ulogs": _fake}), patch.object(recorder_mod, "ULOG_WAIT_S", 0.0):
    (_session / "events.txt").write_text(_events + "17:48:10.223 [dexi.mav] PX4 says: [logger] /fs/microsd/log/2026-09-14/10_48_47.ulg\n")
    recorder_mod.pull_ulogs(_session)
    # Nov 11: PX4 never named its log (no ground station connected) - an armed flight asks by time window instead
    (_session / "events.txt").write_text(_events + "16:16:41.3 [dexi.route] armed: True\n")
    recorder_mod.pull_ulogs(_session)
    (_session / "events.txt").write_text(_events.replace("armed: True", ""))     # never armed: nothing to fetch
    recorder_mod.pull_ulogs(_session)
assert _pulled[0] == (["/fs/microsd/log/2026-09-14/10_48_47.ulg"], _session, None), _pulled
assert len(_pulled) == 2 and _pulled[1][0] == [] and _pulled[1][2][1] - _pulled[1][2][0] < 3600, _pulled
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

    # tag confidence is measured, not a flat 100% (Nov 6: "all or nothing"). clean print reads near 1,
    # the same tag smeared and noisy still decodes but scores clearly lower, and the ranking holds turned
    _clean = det.april_tags(_scene(tag_id=5))[0]
    _noisy = cv2.GaussianBlur(_scene(tag_id=5), (0, 0), 5.0)     # about as smeared as still decodes
    _noisy = np.clip(_noisy + np.random.default_rng(1).normal(0, 12, _noisy.shape), 0, 255).astype(np.uint8)
    _rough = det.april_tags(_noisy)
    assert _clean["confidence"] > 0.9 and _clean["bad_bits"] == 0, _clean
    assert _rough and _rough[0]["confidence"] < 0.5 and _rough[0]["bad_bits"] > 0, (_clean["confidence"], _rough)
    _turned = cv2.warpAffine(_scene(tag_id=5), cv2.getRotationMatrix2D((85, 85), 30, 1.0), (640, 480), borderValue=(235, 235, 235))
    assert det.april_tags(_turned)[0]["confidence"] > 0.85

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
