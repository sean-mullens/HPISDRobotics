"""Shared runtime plumbing for the ported flows.

Node-RED gave every tab a "flow context" (get/set/keys) and a comms channel to
the dashboard. This reproduces both with a dict and a pub/sub bus.
"""
import threading
from collections import defaultdict

from logsetup import get_logger

log = get_logger("bus")


class FlowContext:
    """One per ported tab. Mirrors Node-RED's `flow.get/set/keys`."""

    def __init__(self, bus):
        self._vars = {}
        self._lock = threading.Lock()
        self.bus = bus

    def get(self, key, default=None):
        with self._lock:
            return self._vars.get(key, default)

    def set(self, key, value):
        with self._lock:
            self._vars[key] = value

    def keys(self):
        with self._lock:
            return list(self._vars)

    def snapshot(self):
        with self._lock:
            return dict(self._vars)


class Bus:
    """Minimal pub/sub. The dashboard subscribes; flows publish widget state."""

    def __init__(self):
        self._subs = defaultdict(list)
        self._lock = threading.Lock()
        self.last = {}

    def on(self, topic, callback):
        with self._lock:
            self._subs[topic].append(callback)

    def emit(self, topic, value):
        with self._lock:
            self.last[topic] = value
            subs = list(self._subs[topic]) + list(self._subs["*"])
        for cb in subs:
            try:
                cb(topic, value)
            except Exception as exc:  # a dead SSE client must not kill a flow
                log.warning(f"subscriber error on {topic}: {exc}")
