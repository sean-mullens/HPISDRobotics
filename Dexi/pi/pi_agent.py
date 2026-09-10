"""Runs on the DEXI Raspberry Pi. Receives hardware commands from the laptop's
main.py over HTTP and drives GPIO + the LED ring via hardware.py.

    (dexi-agent.service runs this on every boot; port from DEXI_AGENT_PORT)
    python3 pi_agent.py           # bare: listen on 0.0.0.0:8088
    DEXI_AGENT_PORT=9000 python3 pi_agent.py

On the laptop, point main.py at this:  DEXI_PI_URL=http://<pi-ip>:8088 python main.py

Requests (POST /hw, JSON):
    {"cmd": "led",  "color": "red"}
    {"cmd": "gpio", "pin": 21, "state": true}
"""
import functools
import json
import os
import sys
import time
import traceback
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

print = functools.partial(print, flush=True)  # journald pipes are block-buffered

from hardware import LocalHardware

DEBUG = os.environ.get("DEXI_DEBUG", "1") != "0"


def _dbg(*a):
    if DEBUG:
        print(f"[{time.strftime('%H:%M:%S')}] [agent]", *a, file=sys.stderr, flush=True)


_dbg("initialising hardware...")
hw = LocalHardware()
_dbg("hardware ready")


class Handler(BaseHTTPRequestHandler):
    def do_POST(self):
        peer = self.client_address[0]
        if self.path != "/hw":
            _dbg(f"{peer} POST {self.path} -> 404 (only /hw)")
            self.send_response(404); self.end_headers(); return
        n = int(self.headers.get("Content-Length", 0))
        raw = self.rfile.read(n) or b"{}"
        try:
            body = json.loads(raw)
        except ValueError:
            _dbg(f"{peer} POST /hw bad JSON: {raw!r} -> 400")
            self.send_response(400); self.end_headers(); return

        cmd = body.get("cmd")
        _dbg(f"{peer} POST /hw {body}")
        try:
            if cmd == "led":
                hw.led_color(body.get("color", "black"))
            elif cmd == "gpio":
                hw.gpio(int(body["pin"]), bool(body["state"]))
            else:
                _dbg(f"{peer} unknown cmd {cmd!r} -> 400")
                self.send_response(400); self.end_headers(); return
        except Exception as exc:            # one bad call must not kill the agent
            _dbg(f"{peer} {body} -> ERROR {type(exc).__name__}: {exc}\n"
                 + traceback.format_exc())
            print(f"[pi_agent] {body} -> {exc}")
            self.send_response(500); self.end_headers(); return
        _dbg(f"{peer} {body} -> 200 ok")
        self.send_response(200); self.end_headers()

    def do_GET(self):  # health check
        self.send_response(200); self.end_headers(); self.wfile.write(b"ok")

    def log_message(self, *_):
        pass


if __name__ == "__main__":
    port = int(os.environ.get("DEXI_AGENT_PORT", "8088"))  # 8080 is code-server on the DEXI image
    print(f"[pi_agent] listening on 0.0.0.0:{port}  (DEXI_DEBUG={os.environ.get('DEXI_DEBUG', '1')})", flush=True)
    ThreadingHTTPServer(("0.0.0.0", port), Handler).serve_forever()
