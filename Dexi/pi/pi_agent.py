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
import json
import os
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

from hardware import LocalHardware

hw = LocalHardware()


class Handler(BaseHTTPRequestHandler):
    def do_POST(self):
        if self.path != "/hw":
            self.send_response(404); self.end_headers(); return
        n = int(self.headers.get("Content-Length", 0))
        try:
            body = json.loads(self.rfile.read(n) or b"{}")
        except ValueError:
            self.send_response(400); self.end_headers(); return

        cmd = body.get("cmd")
        try:
            if cmd == "led":
                hw.led_color(body.get("color", "black"))
            elif cmd == "gpio":
                hw.gpio(int(body["pin"]), bool(body["state"]))
            else:
                self.send_response(400); self.end_headers(); return
        except Exception as exc:            # one bad call must not kill the agent
            print(f"[pi_agent] {body} -> {exc}")
            self.send_response(500); self.end_headers(); return
        self.send_response(200); self.end_headers()

    def do_GET(self):  # health check
        self.send_response(200); self.end_headers(); self.wfile.write(b"ok")

    def log_message(self, *_):
        pass


if __name__ == "__main__":
    port = int(os.environ.get("DEXI_AGENT_PORT", "8088"))  # 8080 is code-server on the DEXI image
    print(f"[pi_agent] listening on 0.0.0.0:{port}")
    ThreadingHTTPServer(("0.0.0.0", port), Handler).serve_forever()
