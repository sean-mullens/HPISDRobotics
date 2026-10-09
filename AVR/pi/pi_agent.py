"""Runs on the AVR's DroneBlocks Compute Kit Pi. Receives hardware commands from
the laptop's main.py over HTTP and drives GPIO, servos and the LED ring via
hardware.py. This is what replaces Node-RED on the drone.

    (avr-agent.service runs this on every boot; port from AVR_AGENT_PORT)
    python3 pi_agent.py           # bare: listen on 0.0.0.0:8088
    AVR_AGENT_PORT=9000 python3 pi_agent.py

On the laptop, point main.py at this:  AVR_PI_URL=http://<pi-ip>:8088 python3 backend/main.py

Requests (POST /hw, JSON):
    {"cmd": "led",   "color": "red"}
    {"cmd": "gpio",  "pin": 15, "state": true}
    {"cmd": "servo", "pin": 0,  "angle": 130}
"""
import json
import os
import traceback
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

from hardware import LocalHardware
from logsetup import LOG_PATH, get_logger

log = get_logger("agent")

log.debug("initialising hardware...")
hw = LocalHardware()
hardware_lock = threading.Lock()
log.debug("hardware ready")

# cmd -> how to apply it. A table beats three elif branches and keeps the
# error handling in one place.
COMMANDS = {
    "led": lambda b: hw.led_color(b.get("color", "black")),
    "gpio": lambda b: hw.gpio(int(b["pin"]), bool(b["state"])),
    "servo": lambda b: hw.servo(int(b["pin"]), int(b["angle"])),
}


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

        cmd = COMMANDS.get(body.get("cmd"))
        log.debug(f"{peer} POST /hw {body}")
        if cmd is None:
            log.debug(f"{peer} unknown cmd {body.get('cmd')!r} "
                      f"(known: {sorted(COMMANDS)}) -> 400")
            self.send_response(400); self.end_headers(); return
        try:
            with hardware_lock:
                cmd(body)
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
    port = int(os.environ.get("AVR_AGENT_PORT", "8088"))  # 8080 is code-server on the DEXI image
    log.info(f"listening on 0.0.0.0:{port}  (AVR_DEBUG={os.environ.get('AVR_DEBUG', '1')})  "
             f"log file: {LOG_PATH}")
    ThreadingHTTPServer(("0.0.0.0", port), Handler).serve_forever()
