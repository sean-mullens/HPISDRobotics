"""Minimal web dashboard replacing the Node-RED `ui_*` nodes.

Flask + server-sent events. Buttons/switches POST to /action; text, gauge, LED
and camera widgets update live from the Bus over /events.

Sections marked disabled port tabs that were disabled in the backup. Enable
their flows with ENABLE_PX4 in config.py.
"""
import json
import queue
import threading
import time
import traceback
from pathlib import Path

from flask import Flask, Response, request

from logsetup import get_logger

log = get_logger("dash")

FRONTEND = Path(__file__).resolve().parent.parent / "frontend"


def _page(name):
    """Re-read per request. Caching it at import means every frontend edit
    edit needs a backend restart to show up - a whole afternoon of "why isn't
    my change appearing". One small disk read per page load is cheaper."""
    return (FRONTEND / name).read_text()



class Dashboard:
    def __init__(self, bus, handlers, host="127.0.0.1", port=1880):
        self.bus = bus
        self.handlers = handlers
        self.host = host
        self.port = port
        self._clients = []
        self._clients_lock = threading.Lock()
        self._last = {}
        self.app = Flask(__name__)
        self.app.add_url_rule("/", "index", lambda: _page("dashboard.html"))
        self.app.add_url_rule("/debug", "debug", lambda: _page("debug.html"))
        self.app.add_url_rule("/action", "action", self._action, methods=["POST"])
        self.app.add_url_rule("/events", "events", self._events)
        bus.on("*", self._fanout)
        log.info(f"handlers registered: {sorted(self.handlers)}")

    def _action(self):
        if request.remote_addr not in {"127.0.0.1", "::1"}:
            log.warning(f"refused non-local dashboard action from {request.remote_addr}")
            return ("dashboard actions require localhost", 403)
        body = request.get_json(silent=True)
        if not isinstance(body, dict) or not isinstance(body.get("action"), str):
            return ("expected an action object", 400)
        action, value = body.get("action"), body.get("value")
        handler = self.handlers.get(action)
        if not handler:
            log.warning(f"/action {action!r} -> NO HANDLER (known: {sorted(self.handlers)})")
            return ("unknown action", 404)
        log.debug(f"/action {action!r} value={value!r} -> {handler}")
        try:
            if handler(value) is False:
                return ("action refused; check flight status", 409)
        except PermissionError as exc:
            return (str(exc), 403)
        except (ValueError, TypeError) as exc:
            return (f"invalid action value: {exc}", 400)
        except Exception as exc:
            log.error(f"/action {action!r} raised {type(exc).__name__}: {exc}\n"
                 + traceback.format_exc())
            return (f"handler error: {exc}", 500)
        return ("ok", 200)

    def _fanout(self, topic, value):
        event = {"topic": topic, "value": value, "stamp": time.monotonic()}
        with self._clients_lock:
            self._last[topic] = event
            for q in list(self._clients):
                try:
                    q.put_nowait(event)
                except queue.Full:
                    self._clients.remove(q)
                    # Drop obsolete state and close the stream so EventSource reconnects.
                    while True:
                        try:
                            q.get_nowait()
                        except queue.Empty:
                            break
                    q.put_nowait(None)

    def _events(self):
        q = queue.Queue(maxsize=100)
        with self._clients_lock:
            # Replay separately: widget count must never overflow the live queue.
            replay = [self._last.get(topic, {"topic": topic, "value": value, "stamp": 0})
                      for topic, value in list(self.bus.last.items())]
            self._clients.append(q)

        def encode(event):
            payload = {"topic": event["topic"], "value": event["value"],
                       "age_s": max(0, time.monotonic() - event["stamp"])}
            return f"data: {json.dumps(payload)}\n\n"

        def stream():
            try:
                for event in replay:
                    with self._clients_lock:
                        if q not in self._clients:
                            return
                    yield encode(event)
                while True:
                    try:
                        event = q.get(timeout=1)
                    except queue.Empty:
                        yield ": keepalive\n\n"
                        continue
                    if event is None:
                        return
                    yield encode(event)
            finally:
                with self._clients_lock:
                    if q in self._clients:
                        self._clients.remove(q)

        return Response(stream(), mimetype="text/event-stream",
                        headers={"Cache-Control": "no-cache", "X-Accel-Buffering": "no"})

    def run(self):
        self.app.run(host=self.host, port=self.port, threaded=True)
