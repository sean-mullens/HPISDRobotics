"""Tabs: "Compute Kit Servo Control", "Compute Kit GPIO" and "Compute Kit Open
Collector (Laser Pulse)" (AVRNodeBackup.json, all disabled).

The three bring-up tabs that come with the DroneBlocks Compute Kit retrofit.
They exist to prove the carrier board is wired correctly before any mission
code runs, which is exactly what you want the first time the AVR comes up
without Node-RED. Gated off by ENABLED to match their disabled state.

The backup's own comments record the wiring these assume:
  - "Attach two servos to compute kit ports 0 and 1"
  - "Attach LED circuit to GPIO port 0"
  - "This assumes a KY-008 laser wired to the compute kit pin 15"
    "KY-008 signal pin to 5V on compute kit, KY-008 negative pin to OC"
"""
import threading

# --- calibration knobs (match the backup's node config) ---------------------
SERVO_PORTS = (0, 1)        # servoId on the `servo` nodes
SERVO_OPEN_ANGLE = 0
SERVO_CLOSE_ANGLE = 180
GPIO_PORT = 0               # write-gpio pinnumber, boardtype "computekit"
LASER_PORT = 15             # open-collector port for the KY-008
LASER_PULSE_MS = 250        # the two delay nodes in the pulse loop


class ComputeKit:
    name = "Compute Kit"
    ENABLED = False

    def __init__(self, ctx, dexi):
        self.ctx = ctx
        self.dexi = dexi
        ctx.set("laser_pulsing", False)
        self._timer = None
        self._on = False

    def start(self):
        pass

    # -- Compute Kit Servo Control ---------------------------------------
    def servo_open(self):
        self.dexi.servo(SERVO_PORTS[0], SERVO_OPEN_ANGLE)

    def servo_close(self):
        self.dexi.servo(SERVO_PORTS[0], SERVO_CLOSE_ANGLE)

    def servo_slider(self, angle):
        """ui_slider "Servo 1 Slider" -> servo node on port 1."""
        self.dexi.servo(SERVO_PORTS[1], int(angle))

    # -- Compute Kit GPIO -------------------------------------------------
    def gpio_high(self):
        self.dexi.gpio(GPIO_PORT, True)

    def gpio_low(self):
        self.dexi.gpio(GPIO_PORT, False)

    # -- Compute Kit Open Collector (Laser Pulse) ------------------------
    def pulse_laser(self):
        """inject "Start Laser Loop" -> on / delay 250 / off / delay 250 / repeat.
        Press again to stop."""
        if self._timer is not None:
            self._timer.cancel()
            self._timer = None
            self.ctx.set("laser_pulsing", False)
            self.dexi.gpio(LASER_PORT, False)
            self.ctx.bus.emit("ck_laser_pulsing", False)
            return
        self.ctx.set("laser_pulsing", True)
        self.ctx.bus.emit("ck_laser_pulsing", True)
        self._tick()

    def _tick(self):
        self._on = not self._on
        self.dexi.gpio(LASER_PORT, self._on)
        self._timer = threading.Timer(LASER_PULSE_MS / 1000.0, self._tick)
        self._timer.daemon = True
        self._timer.start()

    def stop(self):
        if self._timer is not None:
            self._timer.cancel()
