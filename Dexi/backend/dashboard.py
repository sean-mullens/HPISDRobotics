"""Minimal web dashboard replacing the Node-RED `ui_*` nodes.

Flask + server-sent events. Buttons/switches POST to /action; text, gauge, LED
and camera widgets update live from the Bus over /events.

Sections marked (disabled) port tabs that were disabled in the backup - their
flows only `.start()` when DEXI_ALL=1.
"""
import json
import queue
from pathlib import Path

from flask import Flask, Response, request

PAGE = (Path(__file__).resolve().parent.parent / "frontend" / "dashboard.html").read_text()



class Dashboard:
    def __init__(self, bus, handlers, host="127.0.0.1", port=1880):
        self.bus = bus
        self.handlers = handlers
        self.host = host
        self.port = port
        self._clients = []
        self.app = Flask(__name__)
        self.app.add_url_rule("/", "index", lambda: PAGE)
        self.app.add_url_rule("/action", "action", self._action, methods=["POST"])
        self.app.add_url_rule("/events", "events", self._events)
        bus.on("*", self._fanout)

    def _action(self):
        body = request.get_json(force=True, silent=True) or {}
        handler = self.handlers.get(body.get("action"))
        if not handler:
            return ("unknown action", 404)
        handler(body.get("value"))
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
