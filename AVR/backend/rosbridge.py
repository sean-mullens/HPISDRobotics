"""rosbridge websocket client.

The Node-RED backup reached ROS 2 through rosbridge. The AVR drone runs the same
DroneBlocks stack as the DEXI (a Compute Kit retrofit onto a pre-2025 airframe),
so the `ros2-*` nodes are the same ones; every `ros2-websocket-server` in
AVRNodeBackup.json is `ws://192.168.4.1:9090`. This wraps `roslibpy`, the direct
Python equivalent, and degrades to a logging no-op when the bridge is
unreachable so the dashboard still runs.

URL comes from ROS2_WEBSOCKET_URL (default ws://192.168.4.1:9090), same as the backup.
"""
import os
from collections.abc import Mapping
import threading
from collections import deque
from urllib.parse import urlparse

import roslibpy

from logsetup import get_logger

DEFAULT_URL = "ws://192.168.4.1:9090"
log = get_logger("ros")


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


class RosBridge:
    def __init__(self, url=None):
        url = url or os.environ.get("ROS2_WEBSOCKET_URL", DEFAULT_URL)
        parsed = urlparse(url)
        self.host = parsed.hostname or "192.168.4.1"
        self.port = parsed.port or 9090
        self._client = roslibpy.Ros(host=self.host, port=self.port)
        self._topics = {}
        self._pubs = {}
        self._type_cache = {}
        self._lock = threading.Lock()
        self._offline_logged = set()   # topics/services already logged while offline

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

    def stop(self):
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
            topic.subscribe(off_reactor(callback, name))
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
            raise RuntimeError("rosbridge disconnected; command not sent")
        with self._lock:
            pub = self._pubs.get(name)
            if pub is None:
                pub = roslibpy.Topic(self._client, name, message_type)
                pub.advertise()
                self._pubs[name] = pub
        if not self.connected:
            raise RuntimeError("rosbridge disconnected; command not sent")
        # Never queue a flight command to replay after reconnect.
        protocol = self._client.factory._proto
        if protocol is None:
            raise RuntimeError("rosbridge disconnected; command not sent")
        protocol.send_ros_message(roslibpy.Message({"op": "publish", "topic": name, "msg": message}))

    def call_service(self, service_name, service_type, request, callback=None):
        """Require a bounded service acknowledgement; never report a no-op as delivered."""
        if not self.connected:
            raise RuntimeError("rosbridge disconnected; actuator command not sent")
        svc = roslibpy.Service(self._client, service_name, service_type)
        result = svc.call(roslibpy.ServiceRequest(request or {}), timeout=2)
        if not isinstance(result, Mapping) or result.get("success") is not True:
            raise RuntimeError(f"actuator service did not confirm success: {result}")
        if callback:
            callback(result)
        return result

    def call_dexi(self, payload, callback=None):
        """Accept the {serviceName, serviceType, serviceRequest} dict the DEXI
        `led` / `write-gpio` nodes produced."""
        log.debug(f"call_dexi {payload['serviceName']} <- {payload.get('serviceRequest', {})}  "
             f"(bridge connected: {self.connected})")
        return self.call_service(payload["serviceName"], payload["serviceType"],
                          payload.get("serviceRequest", {}), callback)
