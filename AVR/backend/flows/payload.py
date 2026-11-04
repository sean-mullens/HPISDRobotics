"""DEXI-10 payload servos (was the backup's "Container Pusher Motors" tab).

2026 "From Runway to Roots" makes the AVR the logistics aircraft (manual 4.1):

  release  carries a Barrel or Hay Bale and lets it go - Barn Top Opening is
           5 pts vs 2 for the entrance (5.2.6), inside a Freight Car 5 vs 2
           alongside (5.2.7). Barn Blitz transport must be airborne (5.3.15).
  seed     the Seed gate. "Drop 1" opens for PULSE_MS then closes, so Seeds can
           go one per row section - a Seed alone in its section earns the
           +1 section bonus (5.2.5); 7 sections, 7 Seeds per colour.

Each button press always sends (a lost command can be retried); the dashboard
shows the last DELIVERED command, never a confirmed position - there is no
position feedback on hobby servos.

CALIBRATION: ports and angles depend on how the mechanism is built. The
Compute Kit Servo Control tab says "attach two servos to compute kit ports 0
and 1"; pi/log.txt logs the port and driver every call actually reached.
"""
import threading
import time

from logsetup import get_logger

log = get_logger("payload")

# ------==== [PAYLOAD SETTINGS] ====------  tune on the bench, props off
PAYLOADS = {             # name -> Compute Kit servo port, angle when closed/holding, angle when open
    "release": {"port": 0, "closed": 45, "open": 130},
    "seed": {"port": 1, "closed": 45, "open": 130},
}
PULSE_MS = 250           # seed gate open time for "Drop 1": long enough for one Seed, too short for two
# --------------------------------------


class Payload:
    name = "Payload"
    ENABLED = True

    def __init__(self, ctx, dexi):
        self.ctx = ctx
        self.dexi = dexi
        self._lock = threading.Lock()
        self.dropped = 0

    def start(self):
        for name in PAYLOADS:
            self.ctx.bus.emit(f"payload_{name}", "unknown")
        self.ctx.bus.emit("payload_seeds", self.dropped)

    def set(self, name, is_open):
        """Open or close one payload servo. Raises if the Pi didn't take it."""
        with self._lock:
            self._move(name, bool(is_open))

    def drop_seed(self):
        """Open the seed gate for PULSE_MS, then close it again."""
        with self._lock:
            self._move("seed", True)
            time.sleep(PULSE_MS / 1000.0)
            self._move("seed", False)     # a failed close raises: the gate may still be open
            self.dropped += 1
        self.ctx.bus.emit("payload_seeds", self.dropped)

    def reset_count(self):
        self.dropped = 0
        self.ctx.bus.emit("payload_seeds", 0)

    def _move(self, name, is_open):
        cfg = PAYLOADS[name]                   # KeyError -> dashboard 500: no such payload
        angle = cfg["open" if is_open else "closed"]
        self.ctx.bus.emit(f"payload_{name}", "sending")
        try:
            self.dexi.servo(cfg["port"], angle)
        except Exception as exc:
            self.ctx.bus.emit(f"payload_{name}", "unknown")
            self.ctx.bus.emit("payload_status", f"{name}: delivery failed, position unknown: {exc}")
            raise
        log.info(f"{name} {'open' if is_open else 'closed'} -> port {cfg['port']} @ {angle} deg")
        self.ctx.bus.emit(f"payload_{name}", "open" if is_open else "closed")
        self.ctx.bus.emit("payload_status", "command delivered; physical position unverified")

    def stop(self):
        pass
