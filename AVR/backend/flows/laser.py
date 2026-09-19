"""Tab: "Laser" (AVRNodeBackup.json, disabled).

GPIO 21 fires the laser; the backup's "laser off" inject drove GPIO 24 low
(kept as-is). "fire laser repeatedly" is the switch + delay(200ms) + "alternate"
function self-loop, reproduced as a background toggle thread.

Flow variable preserved: status (bool, the "alternate" toggle).
"""
import threading

ON_PIN = 21
OFF_PIN = 24
PULSE_MS = 200


class Laser:
    name = "Laser"
    ENABLED = False

    def __init__(self, ctx, dexi):
        self.ctx = ctx
        self.dexi = dexi
        self.ctx.set("status", True)
        self._timer = None
        self._on = False

    def start(self):
        pass

    # -- entry points ----------------------------------------------------
    def laser_on(self):
        """inject "laser on" -> write-gpio 21 true."""
        self.dexi.gpio(ON_PIN, True, board="computekit")

    def laser_off(self):
        """inject "laser off" -> write-gpio 24 false."""
        self.dexi.gpio(OFF_PIN, False, board="computekit")

    def set_toggle(self, on):
        """ui_switch "Laser Toggle" -> switch true/false."""
        self.laser_on() if on else self.laser_off()

    def fire_repeatedly(self):
        """ui_button "fire laser repeatedly" - press again to stop."""
        if self._timer is not None:
            self._timer.cancel()
            self._timer = None
            self.dexi.gpio(ON_PIN, False, board="computekit")
            return
        self._tick()

    # -- helpers -------------------------------------------------------
    def _tick(self):
        self._on = not self._on
        self.ctx.set("status", self._on)
        self.dexi.gpio(ON_PIN, self._on, board="computekit")
        self._timer = threading.Timer(PULSE_MS / 1000.0, self._tick)
        self._timer.daemon = True
        self._timer.start()

    def stop(self):
        if self._timer is not None:
            self._timer.cancel()
