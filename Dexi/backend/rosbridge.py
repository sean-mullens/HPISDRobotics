"""rosbridge websocket client.

The Node-RED backup reached ROS 2 through rosbridge (the DEXI `ros2-*` nodes wrap
roslib; every `ros2-websocket-server` in the backup is `ws://192.168.4.1:9090`).
This wraps `roslibpy`, the direct Python equivalent, and degrades to a logging
no-op when the bridge is unreachable so the dashboard still runs.

The URL comes from config.py.
"""
import json
import math
import threading
import time
from collections import deque
from urllib.parse import urlparse

import roslibpy
from roslibpy.core import MessageEncoder
from twisted.internet import reactor
from twisted.python.threadable import isInIOThread

from config import ROSBRIDGE_URL
from logsetup import get_logger

DEFAULT_URL = ROSBRIDGE_URL
log = get_logger("ros")
PX4_QOS = {
    "history": "keep_last", "depth": 1,
    "reliability": "best_effort", "durability": "transient_local",
}
FLIGHT_TOPICS = ("/fmu/in/offboard_control_mode", "/fmu/in/trajectory_setpoint")
ROSBRIDGE_NODE = "/rosbridge_websocket"
# every rosapi call makes rosbridge create + destroy a ROS service client, and each of those is a
# DDS discovery broadcast every node on the Pi has to process. at 6 calls/s (Oct 8 - Nov 2) that
# slowly choked rosbridge: PX4 topics went silent, then the websocket froze. 3 calls / 5 s is plenty
# for clock drift (two crystals drift <1 ms in 12 s) and catches a competing publisher before takeoff.
CHECK_PERIOD_S = 5.0
RETRY_PERIOD_S = 0.5        # while unhealthy: get the gate open fast, then back off to CHECK_PERIOD_S
HEALTH_AGE_S = 12.0         # > 2 check periods, so one slow/missed check doesn't ground the drone
# a rosapi call over DEXI Wi-Fi is usually 120-200 ms (rosbridge builds a client per call). 100 ms
# rejected almost every sample -> no offset -> every PX4 sample untimed -> "telemetry stale" (Nov 2).
# offset error <= RTT/2 and is subtracted from sample ages; PX4 clamps future command stamps to now.
CLOCK_RTT_S = 0.30
CLOCK_JUMP_S = 0.10         # plus both samples' RTT/2 - noise isn't a jump
SAMPLE_AGE_S = 1.0
SEND_TIMEOUT_S = 0.20       # expire reactor backlog instead of replaying old commands
# roslibpy's reconnect backoff grows x2.7 per failed try up to an HOUR. a battery swap or a 2 min
# Wi-Fi drop pushed the next try out minutes; Nov 13 19:58 the Wi-Fi was back and ROS never came
# back in 3 h -> restart the whole stack. a connect attempt to rosbridge is cheap, so retry steadily.
RECONNECT_MAX_S = 2.0


def off_reactor(callback, name):
    """roslibpy runs callbacks on its reactor thread, but handlers take controller
    locks and make blocking sends/service calls that need that same thread: a
    callback waiting there stalls Kill/Land or hangs the reactor for good. Each
    subscription gets its own thread; if a handler falls behind, oldest messages drop."""
    pending = deque(maxlen=8)
    ready = threading.Condition()

    def worker():
        while True:
            with ready:
                while not pending:
                    ready.wait()
                payload = pending.popleft()
            try:
                callback(payload)
            except Exception:
                log.exception(f"{name} handler failed")

    threading.Thread(target=worker, daemon=True, name=f"ros {name}").start()

    def enqueue(payload):
        with ready:
            pending.append(payload)
            ready.notify()
    return enqueue


def subscribe_topic(topic, callback, qos=None):
    """roslibpy has no QoS argument yet; rosbridge does. PX4 output silently
    disappears behind rosbridge's reliable default without this profile."""
    if not qos:
        topic.subscribe(callback)
        return
    if topic._subscribe_id:
        return
    topic._subscribe_id = f"subscribe:{topic.name}:{topic.ros.id_counter}"
    topic.ros.on(topic.name, callback)
    topic._connect_topic(roslibpy.Message({
        "op": "subscribe", "id": topic._subscribe_id,
        "type": topic.message_type, "topic": topic.name,
        "compression": topic.compression, "throttle_rate": topic.throttle_rate,
        "queue_length": topic.queue_length, "qos": qos,
    }))


class RosBridge:
    def __init__(self, url=None):
        url = url or DEFAULT_URL
        parsed = urlparse(url)
        self.host = parsed.hostname or "192.168.4.1"
        self.port = parsed.port or 9090
        self._client = roslibpy.Ros(host=self.host, port=self.port)
        self._client.factory.set_max_delay(RECONNECT_MAX_S)
        self._topics = {}
        self._pubs = {}
        self._type_cache = {}
        self._lock = threading.Lock()
        self._offline_logged = set()   # topics/services already logged while offline
        self._stop_event = threading.Event()
        self._clock_offset = None
        self._clock_uncertainty = 0.0
        self._clock_at = 0.0
        self._epoch = 0
        self._client_count = None
        self._health_at = 0.0
        self._flight_error = "waiting for ROS clock and publisher check"
        self._client.on("close", self._disconnected)

    def _disconnected(self, *args):
        self._epoch += 1
        self._clock_offset = None
        self._clock_at = 0.0
        self._client_count = None
        self._health_at = 0.0
        self._flight_error = "ROS disconnected - prepare again"
        self._pubs.clear()

    def flight_error(self):
        if self._client_count != 1:
            return "exclusive rosbridge connection unconfirmed (close other ROS clients)"
        if time.monotonic() - self._clock_at > HEALTH_AGE_S:
            return "ROS clock check stale"
        if not self.connected or time.monotonic() - self._health_at > HEALTH_AGE_S:
            # the monitor's exception text is the actual reason (competing publisher, rosapi timeout...)
            return f"ROS clock/publisher check stale: {self._flight_error or 'no check yet'}"
        return self._flight_error

    def _service(self, name, kind, request):
        return roslibpy.Service(self._client, name, kind).call(roslibpy.ServiceRequest(request), timeout=0.5)

    def _check_flight_transport(self):
        epoch = self._epoch
        start = time.monotonic()
        result = self._service("/rosapi/get_time", "rosapi_msgs/srv/GetTime", {})["time"]
        end = time.monotonic()
        remote = self._stamp(result)
        if remote is None:
            raise RuntimeError("ROS clock invalid")
        if epoch != self._epoch or not self.connected:
            raise RuntimeError("ROS reconnected during clock check")
        if end - start > CLOCK_RTT_S:
            # a Wi-Fi hiccup is a bad measurement, not a bad clock: keep the last good offset.
            # a slow sample still bounds the clock to +/- rtt/2 - if the held offset sits inside
            # that, the clock hasn't jumped, so it stays fresh (Nov 2 18:15/18:19: video loads
            # the Wi-Fi in flight, every sample was slow for 12 s -> "ROS clock check stale" landing)
            held = self._clock_offset
            if held is not None and end - self._clock_at <= HEALTH_AGE_S and abs((start + end) / 2 - remote - held) <= CLOCK_JUMP_S + self._clock_uncertainty + (end - start) / 2:
                self._clock_at = end
            elif held is None or end - self._clock_at > HEALTH_AGE_S:
                raise RuntimeError(f"ROS clock uncertainty too large ({(end - start) * 1000:.0f} ms round trip, limit {CLOCK_RTT_S * 1000:.0f} ms)")
        else:
            offset = (start + end) / 2 - remote
            if self._clock_offset is not None and abs(offset - self._clock_offset) > CLOCK_JUMP_S + self._clock_uncertainty + (end - start) / 2:
                self._clock_offset = None
                self._clock_at = 0.0
                raise RuntimeError("ROS clock jumped")
            self._clock_offset = offset
            self._clock_uncertainty = (end - start) / 2
            self._clock_at = end
        if self._client_count != 1:
            raise RuntimeError("exclusive rosbridge connection unconfirmed (close other ROS clients)")
        for topic in FLIGHT_TOPICS:
            publishers = self._service("/rosapi/publishers", "rosapi_msgs/srv/Publishers", {"topic": topic})["publishers"]
            if not isinstance(publishers, list) or any(not isinstance(p, str) for p in publishers):
                raise RuntimeError(f"invalid publisher check for {topic}")
            foreign = [p for p in publishers if p != ROSBRIDGE_NODE]
            if foreign or len(publishers) > 1:
                raise RuntimeError(f"competing flight publisher on {topic}: {publishers}")
        if epoch != self._epoch or not self.connected or self._client_count != 1:
            raise RuntimeError("ROS ownership changed during publisher check")
        self._flight_error = None
        self._health_at = time.monotonic()

    def _monitor(self):
        logged = "unset"
        while not self._stop_event.is_set():
            retry = False
            try:
                if not self.connected:
                    raise RuntimeError("ROS disconnected")
                self._check_flight_transport()
            except RuntimeError as exc:   # a real finding (competing publisher, clock jump, ownership) - ground now
                self._flight_error = str(exc)
                self._health_at = 0.0
            except Exception as exc:
                # a dropped/slow rosapi reply isn't a finding: keep the last good check until it ages
                # past HEALTH_AGE_S (Nov 2 17:12:08 - one "No service response received" landed it)
                retry = True
                age = time.monotonic() - self._health_at
                last = f"last good {age:.1f} s ago" if self._health_at else "no good check yet"   # was "448464 s ago"
                log.info(f"flight transport: check missed ({type(exc).__name__}: {exc}), {last}")
                if age > HEALTH_AGE_S:
                    self._flight_error = f"{type(exc).__name__}: {exc}"
            state = self.flight_error()          # what the flight gate actually sees, stale clock included
            if state != logged:   # log.txt is how we debug off DEXI Wi-Fi - keep the timeline
                logged = state
                rtt = f" (clock +/-{self._clock_uncertainty * 1000:.0f} ms)" if state is None else ""
                log.info(f"flight transport: {state or 'OK'}{rtt}")
            self._stop_event.wait(RETRY_PERIOD_S if self._flight_error or retry else CHECK_PERIOD_S)

    @staticmethod
    def _stamp(stamp):
        if not isinstance(stamp, dict):
            return None
        sec, ns = stamp.get("sec"), stamp.get("nanosec")
        if type(sec) is not int or type(ns) is not int or sec < 0 or not 0 <= ns < 1_000_000_000:
            return None
        return sec + ns / 1e9 if sec or ns else None

    def _timed(self, callback):
        last_remote = None
        epoch = self._epoch
        def receive(payload):
            nonlocal last_remote, epoch
            if not isinstance(payload, dict):
                return
            payload = dict(payload)
            now = time.monotonic()
            if epoch != self._epoch:
                epoch, last_remote = self._epoch, None
            # DDS translates PX4 timestamps to ROS time when UXRCE_DDS_SYNCT=1.
            # Never infer a boot-clock offset from arrival: it would freshen replay.
            sample = payload.get("timestamp_sample", payload.get("timestamp"))
            header = payload.get("header")
            remote = self._stamp(header.get("stamp")) if isinstance(header, dict) else (
                sample / 1e6 if type(sample) in (int, float) and math.isfinite(sample) and sample > 0 else None)
            offset = self._clock_offset
            payload["_sample_time"] = None
            payload["_received_time"] = now
            payload["_source_time"] = remote
            if remote is not None and offset is not None and now - self._clock_at <= HEALTH_AGE_S:
                captured = remote + offset - self._clock_uncertainty
                if 0 <= now - captured <= SAMPLE_AGE_S and (last_remote is None or remote > last_remote):
                    payload["_sample_time"] = captured
                    last_remote = remote
            callback(payload)
        return receive

    def _log_offline(self, key, msg):
        # a 10 Hz heartbeat loop with no bridge would flood the console; log once.
        if key not in self._offline_logged:
            self._offline_logged.add(key)
            log.info(f"(offline) {msg} — silencing repeats for {key}")

    # -- lifecycle -----------------------------------------------------------
    def start(self):
        # run() starts roslibpy's reactor thread, then blocks until connected and
        # raises on timeout. The backup retried forever, so swallow it: the reactor
        # keeps reconnecting in the background and calls no-op until then.
        try:
            self._client.run(timeout=5)
        except Exception as exc:
            log.warning(f"bridge not up ({exc}); retrying in background")
        threading.Thread(target=self._monitor, daemon=True).start()
        count_topic = roslibpy.Topic(self._client, "/client_count", "std_msgs/msg/Int32")
        subscribe_topic(count_topic, self._on_client_count,
                        {"history": "keep_last", "depth": 1, "reliability": "reliable", "durability": "transient_local"})
        self._topics["/client_count"] = count_topic

    def _on_client_count(self, payload):
        count = payload.get("data") if isinstance(payload, dict) else None
        self._client_count = count if type(count) is int and count >= 0 else None

    def stop(self):
        self._stop_event.set()
        try:
            self._client.terminate()
        except Exception:
            pass

    @property
    def connected(self):
        return self._client.is_connected

    # -- pub/sub -----------------------------------------------------------
    def _topic_type(self, name):
        """Resolve a topic's message type the way ros2-subscribe did."""
        if name in self._type_cache:
            return self._type_cache[name]
        if not self.connected:
            return None
        svc = roslibpy.Service(self._client, "/rosapi/topic_type", "rosapi_msgs/srv/TopicType")
        result = {}
        done = threading.Event()
        svc.call(roslibpy.ServiceRequest({"topic": name}),
                 lambda r: (result.update(r), done.set()),
                 lambda e: done.set())
        done.wait(timeout=3)
        t = result.get("type") or None
        if t:
            self._type_cache[name] = t
        return t

    def subscribe(self, name, callback, message_type="", throttle_rate=0):
        """callback(dict payload). Retries type lookup until the bridge is up.

        throttle_rate (ms) ports the backup's 1 msg/s `delay` rate limiters.
        """
        def attach():
            if self._stop_event.is_set():
                return
            mtype = message_type or self._type_cache.get(name) or self._topic_type(name)
            if not mtype:
                self._retry(attach)
                return
            topic = roslibpy.Topic(self._client, name, mtype,
                                   throttle_rate=throttle_rate, queue_length=1)
            subscribe_topic(topic, self._timed(off_reactor(callback, name)), PX4_QOS if name.startswith("/fmu/out/") else None)
            with self._lock:
                self._topics[name] = topic
            log.info(f"subscribed {name} ({mtype})")

        if self.connected:
            attach()
        else:
            self._retry(lambda: self.subscribe(
                name, callback, message_type, throttle_rate))

    @staticmethod
    def _retry(fn, delay=1.0):
        t = threading.Timer(delay, fn)
        t.daemon = True  # never keep the process alive just to retry a subscribe
        t.start()

    def publish(self, name, message_type, message):
        """Port of the `ros2-publish` nodes (e.g. /fmu/in/vehicle_command)."""
        if not self.connected:
            raise ConnectionError("flight command not sent: rosbridge disconnected")
        message = dict(message)
        if name.startswith("/fmu/in/"):
            offset = self._clock_offset
            fresh = offset is not None and time.monotonic() - self._clock_at <= HEALTH_AGE_S
            emergency = message.get("command") == 21 or (message.get("command") == 400 and message.get("param1") == 0)
            if not fresh and not emergency:
                raise ConnectionError("flight command not sent: ROS clock unconfirmed")
            # PX4's DDS deserializer replaces zero with its current hrt time.
            # Emergency acceptance still needs fresh telemetry confirmation.
            message["timestamp"] = int((time.monotonic() - offset) * 1e6) if fresh else 0
        # Topic.publish queues on reconnect; send_ros_message swallows errors.
        # Bind the write to this protocol and expire it before any later action.
        proto = self._client.factory._proto
        if proto is None:
            raise ConnectionError("rosbridge disconnected before send")
        epoch = self._epoch
        deadline = time.monotonic() + SEND_TIMEOUT_S
        done = threading.Event()
        errors = []
        def send():
            try:
                if time.monotonic() >= deadline or epoch != self._epoch or not self.connected or proto is not self._client.factory._proto:
                    raise ConnectionError("flight send expired or connection changed")
                if name not in self._pubs:
                    proto.sendMessage(json.dumps({"op": "advertise", "topic": name, "type": message_type,
                                                  "latch": False, "queue_size": 1}).encode())
                    self._pubs[name] = message_type
                proto.sendMessage(json.dumps({"op": "publish", "topic": name, "msg": message, "latch": False}, cls=MessageEncoder).encode())
            except Exception as exc:
                errors.append(exc)
            finally:
                done.set()
        if isInIOThread():
            send()
        else:
            reactor.callFromThread(send)
        if not done.wait(SEND_TIMEOUT_S):
            raise TimeoutError("flight send expired in ROS event loop")
        if errors:
            raise ConnectionError(f"flight command not sent: {errors[0]}") from errors[0]
