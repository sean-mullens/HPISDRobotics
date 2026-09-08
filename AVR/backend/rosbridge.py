"""rosbridge websocket client.

The Node-RED flow reached ROS 2 through rosbridge (the DEXI `ros2-*` nodes wrap
roslib). This wraps `roslibpy`, the direct Python equivalent, and degrades to a
logging no-op when the bridge is unreachable so the dashboard still runs.

URL comes from ROS2_WEBSOCKET_URL (default ws://127.0.0.1:9090), same as the flow.
"""
import os
import threading
from urllib.parse import urlparse

import roslibpy

DEFAULT_URL = "ws://127.0.0.1:9090"


class RosBridge:
    def __init__(self, url=None):
        url = url or os.environ.get("ROS2_WEBSOCKET_URL", DEFAULT_URL)
        parsed = urlparse(url)
        self.host = parsed.hostname or "127.0.0.1"
        self.port = parsed.port or 9090
        self._client = roslibpy.Ros(host=self.host, port=self.port)
        self._topics = {}
        self._type_cache = {}
        self._lock = threading.Lock()

    # -- lifecycle -----------------------------------------------------------
    def start(self):
        # run() starts roslibpy's reactor thread, then blocks until connected and
        # raises on timeout. The flow retried forever, so swallow it: the reactor
        # keeps reconnecting in the background and service calls no-op until then.
        try:
            self._client.run(timeout=5)
        except Exception as exc:
            print(f"[ros] bridge not up ({exc}); retrying in background")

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

    def subscribe(self, name, callback, message_type=""):
        """callback(dict payload). Retries type lookup until the bridge is up."""
        def attach():
            mtype = message_type or self._type_cache.get(name) or self._topic_type(name)
            if not mtype:
                threading.Timer(1.0, attach).start()
                return
            topic = roslibpy.Topic(self._client, name, mtype)
            topic.subscribe(callback)
            with self._lock:
                self._topics[name] = topic
            print(f"[ros] subscribed {name} ({mtype})")

        if self.connected:
            attach()
        else:
            threading.Timer(1.0, lambda: self.subscribe(name, callback, message_type)).start()

    def call_service(self, service_name, service_type, request, callback=None):
        """Fire a rosbridge service call. No-op + log when disconnected."""
        if not self.connected:
            print(f"[ros] (offline) {service_name} <- {request}")
            return
        svc = roslibpy.Service(self._client, service_name, service_type)
        svc.call(
            roslibpy.ServiceRequest(request or {}),
            callback or (lambda r: None),
            lambda e: print(f"[ros] service {service_name} error: {e}"),
        )

    def call_dexi(self, payload, callback=None):
        """Accept the {serviceName, serviceType, serviceRequest} dict the DEXI
        `led`/`servo`/`write-gpio` nodes produced."""
        self.call_service(payload["serviceName"], payload["serviceType"],
                          payload.get("serviceRequest", {}), callback)
