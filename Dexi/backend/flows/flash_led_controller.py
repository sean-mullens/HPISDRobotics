"""Tab: "Flash LED Controller" (backup id 4b287ca4272a90f1, enabled).

Arbitrates the LED ring between the manual dashboard switches plus the AprilTag
and mission-image scanners. The backup builds a flashing loop out of
switch + delayv + service-call nodes; that is a plain background loop,
reproduced here as _FlashLoop.

Flow variables preserved: led_caller_statuses, last_led_caller,
active_led_caller_count, led_loop_state, led_flash_period_ms.
"""
import threading
import time

MANUAL_PRIORITY = ["manual_red_state", "manual_green_state", "manual_blue_state",
                   "manual_yellow_state", "manual_orange_state", "manual_purple_state"]
# routeState sits ahead of the scanners: mid-route the LED must HOLD the last
# checkpoint's colour, not follow whatever tag happens to be in frame
SOURCES = MANUAL_PRIORITY + ["routeState", "manual_aura_state", "aprilTagState", "missionImageState"]
DEFAULT_PERIOD_MS = 200


class _FlashLoop(threading.Thread):
    """Replaces the delayv self-loop: flash the winning colour on/off."""

    def __init__(self, owner):
        super().__init__(daemon=True)
        self.owner = owner
        self._wake = threading.Event()
        self._stopped = threading.Event()
        self._phase_on = False

    def kick(self):
        self._wake.set()

    def run(self):
        o = self.owner
        while not self._stopped.is_set():
            if not o.ctx.get("led_loop_state"):
                self._wake.wait(0.5)
                self._wake.clear()
                continue
            with o._lock:
                if not o.ctx.get("led_loop_state"):
                    continue
                color = o.pick_color()
                self._phase_on = not self._phase_on
            try:   # the POST happens outside _lock - see _set_ring
                o._set_ring(color if self._phase_on else "black")
            except Exception:
                o.ctx.set("led_loop_state", False)
                continue
            if color == "black":
                o.ctx.set("led_loop_state", False)
            self._wake.wait(max(1, o.period_ms()) / 1000.0)
            self._wake.clear()

    def stop(self):
        self._stopped.set()
        self._wake.set()


class FlashLedController:
    name = "Flash LED Controller"
    ENABLED = True

    def __init__(self, ctx, dexi):
        self.ctx = ctx
        self.dexi = dexi
        self._lock = threading.RLock()      # state only - never held across a network call
        self._send_lock = threading.Lock()  # keeps POSTs to the Pi in order
        self._error = ""
        self._route_interrupted = False
        self._delivered_at = 0.0
        self._loop_on_at = 0.0      # staleness counts from here too - an idle ring isn't "stale"
        ctx.set("led_caller_statuses", {s: "black" for s in SOURCES})
        ctx.set("last_led_caller", "none")
        ctx.set("active_led_caller_count", 0)
        ctx.set("led_loop_state", False)
        ctx.set("led_flash_period_ms", DEFAULT_PERIOD_MS)
        self._loop = _FlashLoop(self)

    def start(self):
        self._loop.start()
        self.ctx.bus.emit("flash_period", self.period_ms())
        self._emit_switches()

    # -- caller update ("loop activator" function node) ------------------
    def update(self, source, color):
        with self._lock:
            if source == "routeState":
                self._route_interrupted = False
            previous_color = self.pick_color()
            statuses = self.ctx.get("led_caller_statuses")
            count = self.ctx.get("active_led_caller_count")
            prev = statuses.get(source, "black")

            if color == "black" and prev != "black":
                if count == 1:
                    self.ctx.set("led_loop_state", False)
                self.ctx.set("active_led_caller_count", max(0, count - 1))
            elif color != "black" and prev == "black":
                if count == 0:
                    self._loop_on()
                self.ctx.set("active_led_caller_count", count + 1)

            statuses[source] = color
            if color != "black":
                self.ctx.set("last_led_caller", source)
            elif source == self.ctx.get("last_led_caller"):
                self.ctx.set("last_led_caller", "none")
            self.ctx.set("led_caller_statuses", statuses)
            send = self.pick_color() != previous_color or self._error or not self._delivered_at
            target = self.pick_color()
            if target != "black" and not self.ctx.get("led_loop_state"):
                self._loop_on()
        if send:
            self._set_ring(target)
        # The blink loop emits flash_current_color once per phase, so it reads
        # "blue, off, blue, off" - useless as a headline. This is the colour
        # being signalled, independent of which half of the blink we're in.
        self.ctx.bus.emit("flash_signal", self.pick_color())
        self._loop.kick()

    def set_external(self, source, color):
        """AprilTag / mission-image scanner link-ins."""
        self.update(source, color)

    # -- colour choice ("loop controller" function node) -------------
    def pick_color(self):
        with self._lock:
            statuses = self.ctx.get("led_caller_statuses")
            last = self.ctx.get("last_led_caller")
            if statuses["routeState"] != "black":
                return statuses["routeState"]
            if last in MANUAL_PRIORITY:
                return statuses[last]
            for caller in SOURCES:
                if statuses[caller] != "black":
                    return statuses[caller]
            return "black"

    # -- dashboard entry points --------------------------------------
    def set_color_toggle(self, source, color, on):
        """ui_switch "Toggle Flash <colour>" -> "format message" function node."""
        self.update(source, color if on else "black")
        self._emit_switches()

    def _emit_switches(self):
        """Publish which manual colours are on, so a reloaded dashboard shows the
        real switch positions instead of seven unchecked boxes."""
        statuses = self.ctx.get("led_caller_statuses")
        self.ctx.bus.emit("flash_state", {
            src.replace("manual_", "").replace("_state", ""): statuses[src] != "black"
            for src in MANUAL_PRIORITY + ["manual_aura_state"]})

    def set_period(self, ms):
        """ui_slider "LED Flash Period (ms)"."""
        if not 10 <= int(ms) <= 1000:
            raise ValueError("LED flash period must be 10..1000 ms")
        self.ctx.set("led_flash_period_ms", int(ms))
        self.ctx.bus.emit("flash_period", int(ms))

    def master_off(self):
        """ui_button "LED Loop Kill Switch"."""
        with self._lock:
            if self.ctx.get("led_caller_statuses")["routeState"] != "black":
                self._route_interrupted = True
            statuses = {s: "black" for s in SOURCES}
            self.ctx.set("led_caller_statuses", statuses)
            self.ctx.set("active_led_caller_count", 0)
            self.ctx.set("last_led_caller", "none")
            self.ctx.set("led_loop_state", False)
        self._set_ring("black")
        self.ctx.bus.emit("flash_signal", "black")
        self._emit_switches()

    def restart(self):
        """ui_button "Restart LED Loop"."""
        self._loop_on()
        self._loop.kick()

    # -- helpers -------------------------------------------------------
    def period_ms(self):
        return self.ctx.get("led_flash_period_ms", DEFAULT_PERIOD_MS)

    def _loop_on(self):
        if not self.ctx.get("led_loop_state"):
            self._loop_on_at = time.monotonic()
        self.ctx.set("led_loop_state", True)

    def delivery_error(self):
        if self._route_interrupted:
            return "route LED signal interrupted by manual off"
        if self._error:
            return self._error
        if self.pick_color() != "black" and not self.ctx.get("led_loop_state"):
            return "LED flash loop stopped"
        # Nov 2 17:20:54: loop switched on, first POST still in flight, old _delivered_at -> false "stale"
        if self.ctx.get("led_loop_state") and time.monotonic() - max(self._delivered_at, self._loop_on_at) > 3:
            return "LED delivery stale"
        return ""

    def _set_ring(self, color):
        # never under _lock: pick_color()/delivery_error() run inside the flight controller's
        # lock, so one 1 s Wi-Fi hiccup on this POST froze poses, vision and the hover loop
        # together (Nov 2 17:11:35, "navigation worker stalled" -> landed)
        with self._send_lock:
            try:
                self.dexi.led_color(color)
            except Exception as exc:
                self._error = f"LED delivery failed: {exc}"
                self.ctx.bus.emit("flash_status", self._error)
                self.ctx.bus.emit("flash_current_color", "unknown")
                raise
            self._error = ""
            self._delivered_at = time.monotonic()
            self.ctx.bus.emit("flash_status", "command delivered; physical light unverified")
            self.ctx.bus.emit("flash_current_color", color if color != "black" else "-")

    def stop(self):
        self._loop.stop()
