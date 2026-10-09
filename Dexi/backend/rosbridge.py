"""rosbridge websocket client.

The Node-RED backup reached ROS 2 through rosbridge (the DEXI `ros2-*` nodes wrap
roslib; every `ros2-websocket-server` in the backup is `ws://192.168.4.1:9090`).
This wraps `roslibpy`, the direct Python equivalent, and degrades to a logging
no-op when the bridge is unreachable so the dashboard still runs.

The URL comes from config.py.
"""
import threading
import time
from urllib.parse import urlparse

import roslibpy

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
HEALTH_AGE_S = 2.0
CLOCK_RTT_S = 0.10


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
        self._topics = {}
        self._pubs = {}
        self._type_cache = {}
        self._lock = threading.Lock()
        self._offline_logged = set()   # topics/services already logged while offline
        self._stop_event = threading.Event()
        self._clock_offset = None
        self._clock_uncertainty = 0.0
        self._client_count = None
        self._health_at = 0.0
        self._flight_error = "waiting for ROS clock and publisher check"
        self._client.on("close", self._disconnected)

    def _disconnected(self, *args):
        self._clock_offset = None
        self._client_count = None
        self._health_at = 0.0
        self._flight_error = "ROS disconnected - prepare again"

    def flight_error(self):
        if not self.connected or time.monotonic() - self._health_at > HEALTH_AGE_S:
            return "ROS clock/publisher check stale"
        return self._flight_error

    def _service(self, name, kind, request):
        return roslibpy.Service(self._client, name, kind).call(roslibpy.ServiceRequest(request), timeout=0.5)

    def _check_flight_transport(self):
        start = time.monotonic()
        result = self._service("/rosapi/get_time", "rosapi_msgs/srv/GetTime", {})["time"]
        end = time.monotonic()
        remote = result["sec"] + result["nanosec"] / 1e9
        if end - start > CLOCK_RTT_S:
            raise RuntimeError("ROS clock uncertainty too large")
        offset = (start + end) / 2 - remote
        if self._clock_offset is not None and abs(offset - self._clock_offset) > 0.1:
            self._clock_offset = None
            raise RuntimeError("ROS clock jumped")
        self._clock_offset = offset
        self._clock_uncertainty = (end - start) / 2
        if self._client_count != 1:
            raise RuntimeError("exclusive rosbridge connection unconfirmed (close other ROS clients)")
        for topic in FLIGHT_TOPICS:
            publishers = self._service("/rosapi/publishers", "rosapi_msgs/srv/Publishers", {"topic": topic})["publishers"]
            foreign = [p for p in publishers if p != ROSBRIDGE_NODE]
            if foreign:
                raise RuntimeError(f"competing flight publisher on {topic}: {foreign}")
        self._flight_error = None
        self._health_at = time.monotonic()

    def _monitor(self):
        while not self._stop_event.is_set():
            try:
                if not self.connected:
                    raise RuntimeError("ROS disconnected")
                self._check_flight_transport()
            except Exception as exc:
                self._flight_error = str(exc)
                self._health_at = 0.0
            self._stop_event.wait(0.5)

    def _timed(self, callback):
        def receive(payload):
            payload = dict(payload)
            sample = payload.get("timestamp_sample") or payload.get("timestamp")
            header = payload.get("header", {}).get("stamp", {})
            remote = (header.get("sec", 0) + header.get("nanosec", 0) / 1e9) if header else (sample / 1e6 if isinstance(sample, (int, float)) else None)
            offset = self._clock_offset
            payload["_sample_time"] = remote + offset - self._clock_uncertainty if remote is not None and offset is not None and time.monotonic() - self._health_at <= HEALTH_AGE_S else None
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
        subscribe_topic(count_topic, lambda payload: setattr(self, "_client_count", payload.get("data")),
                        {"history": "keep_last", "depth": 1, "reliability": "reliable", "durability": "transient_local"})
        self._topics["/client_count"] = count_topic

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
        svc = roslibpy.Service(self._client, "/rosapi/topic_type", "rosapi/TopicType")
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
            mtype = message_type or self._type_cache.get(name) or self._topic_type(name)
            if not mtype:
                self._retry(attach)
                return
            topic = roslibpy.Topic(self._client, name, mtype,
                                   throttle_rate=throttle_rate, queue_length=1)
            subscribe_topic(topic, self._timed(callback), PX4_QOS if name.startswith("/fmu/out/") else None)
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
        with self._lock:
            pub = self._pubs.get(name)
            if pub is None:
                pub = roslibpy.Topic(self._client, name, message_type)
                pub.advertise()
                self._pubs[name] = pub
        if not self.connected:
            self._log_offline(name, f"publish {name} <- {message}")
            return
        # Never enqueue a flight command for a future reconnect (Topic.publish does).
        proto = self._client.factory._proto
        if proto is None:
            raise ConnectionError("rosbridge disconnected before send")
        proto.send_ros_message(roslibpy.Message({"op": "publish", "topic": name, "msg": message, "latch": False}))
