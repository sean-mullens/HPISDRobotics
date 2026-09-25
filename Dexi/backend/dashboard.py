"""Minimal web dashboard replacing the Node-RED `ui_*` nodes.

Flask + server-sent events. Buttons/switches POST to /action; text, gauge, LED
and camera widgets update live from the Bus over /events.

Sections marked disabled port tabs that were disabled in the backup. Enable
their flows with ENABLE_PX4 in config.py.
"""
import json
import queue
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
        self.app = Flask(__name__)
        self.app.add_url_rule("/", "index", lambda: _page("dashboard.html"))
        self.app.add_url_rule("/debug", "debug", lambda: _page("debug.html"))
        self.app.add_url_rule("/action", "action", self._action, methods=["POST"])
        self.app.add_url_rule("/events", "events", self._events)
        bus.on("*", self._fanout)
        log.info(f"handlers registered: {sorted(self.handlers)}")

    def _action(self):
        body = request.get_json(force=True, silent=True) or {}
        action, value = body.get("action"), body.get("value")
        handler = self.handlers.get(action)
        if not handler:
            log.warning(f"/action {action!r} -> NO HANDLER (known: {sorted(self.handlers)})")
            return ("unknown action", 404)
        log.debug(f"/action {action!r} value={value!r} -> {handler}")
        try:
            handler(value)
        except Exception as exc:
            log.error(f"/action {action!r} raised {type(exc).__name__}: {exc}\n"
                 + traceback.format_exc())
            return (f"handler error: {exc}", 500)
        return ("ok", 200)

    def _fanout(self, topic, value):
        dead = []
        for q in self._clients:
            try:
                q.put_nowait({"topic": topic, "value": value})
            except queue.Full:
                dead.append(q)
        for q in dead:
            self._clients.remove(q)

    def _events(self):
        q = queue.Queue(maxsize=100)
        self._clients.append(q)
        # replay last known value of every widget so a fresh page isn't blank
        for topic, value in list(self.bus.last.items()):
            q.put_nowait({"topic": topic, "value": value})

        def stream():
            try:
                while True:
                    yield f"data: {json.dumps(q.get())}\n\n"
            finally:
                if q in self._clients:
                    self._clients.remove(q)

        return Response(stream(), mimetype="text/event-stream")

    def run(self):
        self.app.run(host=self.host, port=self.port, threaded=True)
