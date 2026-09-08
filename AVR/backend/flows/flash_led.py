"""Tab: "Flash LED New" (flows.json id bdb65aa1d7cdbdbe).

The flow builds a flashing loop out of switch + delayv + service-call nodes:
LED on <colour> -> wait period -> LED off -> wait period -> re-check flow.toggle_led.
That is a plain background loop, reproduced here as FlashController.

Flow variables preserved: toggle_led (bool), color (str), led_flash_period_ms.
"""
import threading

COLORS = ("red", "green", "blue", "magenta")
DEFAULT_PERIOD_MS = 100  # Node-RED delayv default when msg.delay is unset


class FlashController(threading.Thread):
    def __init__(self, ctx, dexi):
        super().__init__(daemon=True)
        self.ctx = ctx
        self.dexi = dexi
        self._wake = threading.Event()
        self._stop = threading.Event()

    def kick(self):
        self._wake.set()

    def run(self):
        while not self._stop.is_set():
            if not self.ctx.get("toggle_led"):
                self._wake.wait(0.5)
                self._wake.clear()
                continue
            color = self.ctx.get("color", "red")
            period = self._period_s()
            self.dexi.led_color(color)
            if self._sleep(period):
                continue
            if not self.ctx.get("toggle_led"):
                self.dexi.led_color("black")
                continue
            self.dexi.led_color("black")
            self._sleep(period)

    def _period_s(self):
        try:
            return max(1, float(self.ctx.get("led_flash_period_ms", DEFAULT_PERIOD_MS))) / 1000.0
        except (TypeError, ValueError):
            return DEFAULT_PERIOD_MS / 1000.0

    def _sleep(self, seconds):
        """Return True if interrupted by a colour/toggle change."""
        interrupted = self._wake.wait(seconds)
        self._wake.clear()
        return interrupted

    def stop(self):
        self._stop.set()
        self._wake.set()


class FlashLed:
    name = "Flash LED New"

    def __init__(self, ctx, dexi):
        self.ctx = ctx
        self.dexi = dexi
        self.ctx.set("toggle_led", False)
        self.ctx.set("color", "red")
        self.ctx.set("led_flash_period_ms", DEFAULT_PERIOD_MS)
        self._ctrl = FlashController(ctx, dexi)

    def start(self):
        self._ctrl.start()
        self._emit()

    # -- entry points (ports of the change / button / slider nodes) --------
    def set_color_toggle(self, color, on):
        """ui_switch "Toggle Flash <colour>" -> change "Color: <colour>"."""
        self.ctx.set("toggle_led", bool(on))
        self.ctx.set("color", color)
        self._after_change()

    def flash(self, color):
        """April Tag Scanner link-ins ("Flash Red/Green/Blue/Off")."""
        if color in ("black", "off", None):
            self.ctx.set("toggle_led", False)
        else:
            self.ctx.set("toggle_led", True)
            self.ctx.set("color", color)
        self._after_change()

    def master_off(self):
        """ui_button "LED Master Off"."""
        self.dexi.led_color("black")
        self.ctx.set("toggle_led", False)
        self._ctrl.kick()
        self._emit()

    def manual_off(self):
        """inject wired straight to an "LED Off" node."""
        self.dexi.led_color("black")

    def set_period(self, ms):
        """ui_slider "LED Flash Period" -> function "set flow.delay"."""
        self.ctx.set("led_flash_period_ms", ms)
        self.ctx.bus.emit("flash_period", ms)

    # -- helpers ---------------------------------------------------------
    def _after_change(self):
        self._ctrl.kick()
        self._emit()

    def _emit(self):
        self.ctx.bus.emit("flash_current_color", self.ctx.get("color"))
        self.ctx.bus.emit("flash_toggle", bool(self.ctx.get("toggle_led")))
        self.ctx.bus.emit("flash_period", self.ctx.get("led_flash_period_ms"))

    def stop(self):
        self._ctrl.stop()
