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
from config import (ENABLE_PX4, ENABLE_VISION, PI_URL, ROSBRIDGE_URL, FLIGHT_PORT,
                    PI_ADDRESS, PI_SSH)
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
    "/fmu/out/vehicle_land_detected",
    "/fmu/out/failsafe_flags",
    "/fmu/out/vehicle_control_mode",
    "/fmu/out/vehicle_odometry",
    "/cam0/camera_info",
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
        if not status:
            _line("BLOCK", "no vehicle status; navigation and land-mode acceptance cannot be confirmed")
            ready = False
        if not camera or not camera.get("data"):
            _line("BLOCK", "no camera frame; autonomous tag navigation cannot run")
            ready = False

        for topic in PX4_INPUTS:
            subscribers = _rosapi_peers(ros, "subscribers", topic)
            publishers = _rosapi_peers(ros, "publishers", topic)
            print(f"peers {topic}: subscribers={subscribers} publishers={publishers}")
            competitors = [node for node in publishers if node != "/dexi_stability_owner"]
            if topic != "/fmu/in/vehicle_command" and competitors:
                _line("BLOCK", f"competing Offboard publishers on {topic}: {competitors}")
                ready = False
            elif topic != "/fmu/in/vehicle_command" and publishers:
                _line("PASS", "native Pi stability owner found")

        try:
            with urllib.request.urlopen(f"http://{PI_ADDRESS}:{FLIGHT_PORT}/status", timeout=2) as response:
                owner = json.load(response)
            print('flight_owner=' + json.dumps(owner))
            owner_fields = {'boot', 'ticket', 'state', 'reason', 'blockers', 'target', 'completed',
                            'tag_error', 'attitude', 'armed', 'position', 'height', 'speed',
                            'first_distance'}
            missing = sorted(owner_fields-set(owner))
            if missing:
                _line('BLOCK', f'onboard owner status missing fields: {missing}')
                ready = False
            blockers = owner.get('blockers')
            if not isinstance(blockers, list):
                blockers = ['owner did not report a blocker list']
            for reason in blockers:
                _line('BLOCK', reason)
                ready = False
            if not missing and not blockers:
                _line('PASS', 'onboard stability owner reports ready')
        except Exception as exc:
            _line('BLOCK', f'onboard flight owner unavailable: {exc}')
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

from flows.stability_control import StabilityControl  # noqa: E402

assert sum(isinstance(tab, StabilityControl) for tab in _tabs) == 1
assert not {'ro_hb', 'ro_loop', 'atl_arm', 'atl_takeoff', 'atl_land'} & _in_code
assert {'ro_arm', 'ro_disarm', 'ro_offboard', 'ro_takeoff', 'ro_land', 'ro_move',
        'ro_run_route', 'ro_stop_route', 'route_climb', 'route_tune'} <= _in_code
assert all('request feed' not in page.lower() for page in _pages)

# Browser JavaScript must at least parse. The DOM behavior gets its focused
# geometry check below; this catches a missing brace that would disable every button.
if shutil.which("node"):
    for page in _pages:
        script = "\n".join(re.findall(r"<script[^>]*>(.*?)</script>", page, re.S))
        check = subprocess.run(["node", "--check", "-"], input=script,
                               capture_output=True, text=True)
        assert check.returncode == 0, check.stderr

# The deploy scripts must install, launch and update the same onboard owner.
_setup = (HERE.parent / "setup.sh").read_text()
_update = (HERE.parent / "update.sh").read_text()
_run_flight = (HERE.parent / "pi" / "run_flight.sh").read_text()
assert "dexi-flight.service" in _setup and "pi/run_flight.sh" in _setup
assert "dexi-flight.service" in _update and "pi/*.py pi/*.sh" in _update
assert "flight_owner.py" in _run_flight and "setup.bash" in _run_flight

# Laptop -> owner protocol: ticketed start, session lease, commands, confirmed
# checkpoint progress, reboot invalidation and disarm without a live lease.
class _OwnerAPI:
    def __init__(self):
        self.calls = []
        self.fail = False
        self.status = dict(boot="boot-a", ticket="ticket-a", state="idle", reason="",
                           blockers=[], target=0, completed=[], velocity=[0.0, 0.0],
                           tag_error=None, attitude=[0.0, 0.0, 0.0], armed=False,
                           position=[0.0, 0.0, 0.0], height=1.0, speed=0.2,
                           first_distance=1.5)

    def __call__(self, action=None, **fields):
        self.calls.append((action, fields))
        if self.fail:
            raise ValueError("owner rejected command")
        if action in ("arm", "takeoff", "route"):
            return {"session": "session-a"}
        return {} if action else dict(self.status)


class _OwnerFlash:
    def __init__(self):
        self.seen = []

    def set_external(self, source, color):
        self.seen.append((source, color))


_api, _route, _flash = _OwnerAPI(), RouteProgress(), _OwnerFlash()
_control = StabilityControl(ctx(), _route, _flash)
import flows.stability_control as stability_control_mod  # noqa: E402
_enabled = stability_control_mod.ENABLE_PX4
stability_control_mod.ENABLE_PX4 = True
try:
    # Real request serializer: every mutating request carries auth, boot,
    # ticket, session and a fresh replay identifier.
    class _HTTPResponse:
        def __enter__(self): return self
        def __exit__(self, *_): pass
        def read(self): return b'{"ok": true}'

    _wire = []
    _urlopen = stability_control_mod.urllib.request.urlopen
    _token = stability_control_mod.FLIGHT_TOKEN
    stability_control_mod.FLIGHT_TOKEN = "test-token"
    stability_control_mod.urllib.request.urlopen = lambda request, timeout: (
        _wire.append((request, timeout)) or _HTTPResponse())
    _control.boot, _control.ticket, _control.session = "b", "t", "s"
    assert _control.request("move", direction="forward") == {"ok": True}
    _request, _timeout = _wire[-1]
    _body = json.loads(_request.data)
    assert _request.get_header("Authorization") == "Bearer test-token" and _timeout == 0.4
    assert (_body["boot"], _body["ticket"], _body["session"]) == ("b", "t", "s")
    assert _body["direction"] == "forward" and len(_body["request_id"]) == 32
    stability_control_mod.urllib.request.urlopen = _urlopen
    stability_control_mod.FLIGHT_TOKEN = _token
    _control.boot = _control.ticket = _control.session = None

    _control.request = _api
    assert _api.calls == []  # constructor never touches the network
    assert _control.run_route()
    assert [call[0] for call in _api.calls[-2:]] == [None, "route"]
    assert _control.session == "session-a" and _control.sequence == 0
    _control.poll_once()
    assert _api.calls[-2] == ("lease", {"sequence": 1})
    assert _control.sequence == 1
    _api.status.update(state="hold", completed=[0], tag_error=[0.02, -0.01],
                       position=[1.0, 2.0, -1.0], armed=True)
    _control.poll_once()
    assert _route.next_id == 1 and _flash.seen[-1] == ("routeState", "yellow")
    assert _control.ctx.bus.last["stability_error"] == "+0.02, -0.01 m"
    assert _control.ctx.bus.last["ro_z"] == -1.0
    assert _control.move("left") is not False
    assert _api.calls[-1] == ("move", {"direction": "left"})
    assert _control.stop_route() is not False and _api.calls[-1][0] == "stop"
    assert _control.offboard_mode() is not False and _api.calls[-1][0] == "prepare"
    assert _control.arm() is not False and _api.calls[-1][0] == "arm"
    assert _control.takeoff() is not False and _api.calls[-1][0] == "takeoff"
    assert _control.land() is not False and _api.calls[-1][0] == "land"
    assert _control.kill() is not False and _api.calls[-1][0] == "kill"
    assert _control.set_climb(1.2) is not False
    assert _api.calls[-1] == ("tune", {"key": "height", "value": 1.2})
    assert _control.set_tuning({"key": "route_speed", "value": 0.25}) is not False
    assert _api.calls[-1] == ("tune", {"key": "route_speed", "value": 0.25})
    _control.session = None
    assert _control.disarm() is not False
    assert _api.calls[-1][0] == "disarm"
    _control.session = "old-session"
    _api.status["boot"] = "boot-b"
    _control.poll_once()
    assert _control.session is None and _control.boot == "boot-b"
    _api.fail = True
    assert _control.move("right") is False
    assert _control.ctx.bus.last["ro_command"] == "owner rejected command"
finally:
    stability_control_mod.urllib.request.urlopen = _urlopen
    stability_control_mod.FLIGHT_TOKEN = _token
    stability_control_mod.ENABLE_PX4 = _enabled
print("PASS: dashboard wiring, owner protocol, controls and deployment contracts")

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
assert round(off.ctx.get("setpoint_x"), 3) == 11.0
assert round(off.ctx.get("setpoint_y"), 3) == 5.0
off.move("up")
off.ctx.set("current_z", 0.0)
off.move("up")
assert off.ctx.get("setpoint_z") == -1.0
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
                        "CENTER_TIMEOUT_S": 0.4, "SEARCH_WAIT_S": 0.15, "SEARCH_HOLD_S": 0.12,
                        "POS_STALE_S": 0.5, "LAND_LED_S": 0.0}.items():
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
offboard_mod.CAM_ROT_DEG = 0
offboard_mod.SPEED_MS = 0.4

d, leds, landed, tags = sim_route()
assert leds == COLORS, leds                              # every checkpoint, in order, no gaps
assert d.calls.index(("arm",)) < next(i for i, call in enumerate(d.calls) if call[0] == "set_mode")
assert landed != "never", "route never landed"
miss = math.hypot(landed[0] - tags[6][0], landed[1] - tags[6][1])
assert miss < 0.2, f"landed {miss:.2f} m from ID 6 despite drift correction"

d, leds, landed, _ = sim_route(hide=(3,))                # one glare-blind tag: pass it on the map
assert leds == COLORS, leds
d, leds, landed, _ = sim_route(hide=(3, 4))              # two in a row: land, don't fly on blind
assert leds == COLORS[:4], leds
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

import runpy
runpy.run_path(str(HERE / 'test_stability.py'))
if "--native" in sys.argv:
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
