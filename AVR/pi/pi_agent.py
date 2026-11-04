"""Runs on the AVR's Compute Kit Pi. Receives hardware commands from the laptop's
main.py over HTTP and drives GPIO, the Compute Kit servo ports and the LED ring
via hardware.py.

    avr-agent.service runs this on every boot using the port in config.py.

Requests (POST /hw, JSON):
    {"cmd": "led",   "color": "red"}
    {"cmd": "gpio",  "pin": 21, "state": true}
    {"cmd": "servo", "pin": 0,  "angle": 130}
"""
import json
import sys
import traceback
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from config import DEBUG_LOGGING, PI_AGENT_PORT
from hardware import LocalHardware
from logsetup import LOG_PATH, get_logger

log = get_logger("agent")

log.debug("initialising hardware...")
hw = LocalHardware()
hardware_lock = threading.Lock()
log.debug("hardware ready")


class Handler(BaseHTTPRequestHandler):
    def do_POST(self):
        peer = self.client_address[0]
        if self.path != "/hw":
            log.debug(f"{peer} POST {self.path} -> 404 (only /hw)")
            self.send_response(404); self.end_headers(); return
        try:
            n = int(self.headers.get("Content-Length", 0))
            if not 0 < n <= 4096:
                raise ValueError("invalid body length")
            self.connection.settimeout(2)
            raw = self.rfile.read(n)
            body = json.loads(raw)
            if not isinstance(body, dict) or not isinstance(body.get("cmd"), str):
                raise ValueError("object with command string required")
            if body.get("cmd") == "gpio" and (type(body.get("pin")) is not int or type(body.get("state")) is not bool):
                raise ValueError("GPIO pin/state type invalid")
            if body.get("cmd") == "servo" and (type(body.get("pin")) is not int or type(body.get("angle")) is not int):
                raise ValueError("servo pin/angle type invalid")
        except (ValueError, TimeoutError):
            log.debug(f"{peer} POST /hw bad request body -> 400")
            self.send_response(400); self.end_headers(); return

        cmd = body.get("cmd")
        log.debug(f"{peer} POST /hw {body}")
        try:
            with hardware_lock:
                if cmd == "led":
                    hw.led_color(body.get("color", "black"))
                elif cmd == "gpio":
                    hw.gpio(body["pin"], body["state"])
                elif cmd == "servo":
                    hw.servo(body["pin"], body["angle"])
                else:
                    log.debug(f"{peer} unknown cmd {cmd!r} -> 400")
                    self.send_response(400); self.end_headers(); return
        except Exception as exc:            # one bad call must not kill the agent
            log.error(f"{peer} {body} -> ERROR {type(exc).__name__}: {exc}\n"
                 + traceback.format_exc())
            self.send_response(500); self.end_headers(); return
        log.debug(f"{peer} {body} -> 200 ok")
        self.send_response(200); self.end_headers()

    def do_GET(self):  # health check
        self.send_response(200); self.end_headers(); self.wfile.write(b"ok")

    def log_message(self, *_):
        pass


if __name__ == "__main__":
    log.info(f"listening on 0.0.0.0:{PI_AGENT_PORT}  debug={DEBUG_LOGGING}  log file: {LOG_PATH}")
    ThreadingHTTPServer(("0.0.0.0", PI_AGENT_PORT), Handler).serve_forever()
