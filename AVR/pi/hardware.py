"""Raspberry Pi hardware backend. Imported by pi_agent.py on the AVR's
DroneBlocks Compute Kit.

Drives servos (Compute Kit servo ports), GPIO, and the LED ring. Every driver
degrades to a log line when the library or the hardware is absent, so this
still imports on a laptop for tests.

CALIBRATION: the physical world needs tuning a code port can't see. Adjust
SERVO_*, GPIO_PINS, LED_* and COLORS for your rig, then confirm against
pi/log.txt - every call logs which pin/backend it actually reached.
"""
import os
import traceback

from logsetup import get_logger

log = get_logger("hw")

# --- calibration knobs --------------------------------------------------------
# Compute Kit GPIO ports, as the backup's write-gpio nodes numbered them
# (boardtype "computekit"): port 0 = LED circuit, port 15 = open collector.
# Map port -> BCM here if your Compute Kit carrier breaks them out differently.
GPIO_PINS = {0: 0, 15: 15, 21: 21, 24: 24, 1: 1}

# Servo ports 0 and 1 on the Compute Kit ("Attach two servos to compute kit
# ports 0 and 1" - Compute Kit Servo Control tab). With a PCA9685 these are
# channel numbers; on bare GPIO they map to BCM pins through SERVO_PINS.
SERVO_PINS = {0: 12, 1: 13, 2: 18}   # servo port -> BCM pin (gpiozero fallback only)
SERVO_MIN_PULSE_S = 0.0005           # pulse width at 0 deg
SERVO_MAX_PULSE_S = 0.0025           # pulse width at 180 deg

LED_SPI = "/dev/spidev1.0"           # Pi 5 image drives the ring over SPI1 MOSI (stock led_service_pi5 does too)
LED_SPI_KHZ = 800
LED_PIN = 18                         # BCM data pin, only for the neopixel/rpi_ws281x fallbacks
                                     # (on the Pi 5 image GPIO18 is SPI1 CS0, so those fail there)
LED_COUNT = 78                       # stock led_service_pi5 default for this ring
LED_BRIGHTNESS = 0.3
COLORS = {                           # DEXI colour names -> RGB
    "red": (255, 0, 0), "green": (0, 255, 0), "blue": (0, 0, 255),
    "yellow": (255, 255, 0), "magenta": (255, 0, 255), "white": (255, 255, 255),
    "orange": (255, 100, 0), "purple": (128, 0, 255), "pink": (255, 105, 180),
    "teal": (0, 128, 128), "cyan": (0, 255, 255),
    "black": (0, 0, 0),
}


class LocalHardware:
    def __init__(self):
        log.debug(f"user={os.geteuid()} (0 = root, needed for NeoPixel)  "
                  f"GPIO_PINS={GPIO_PINS}  SERVO_PINS={SERVO_PINS}  "
                  f"LED_PIN={LED_PIN}  LED_COUNT={LED_COUNT}")
        self._gpio = {}
        self._servos = {}
        self._ring = self._make_ring()
        self._servo_kit = self._make_servo_kit()
        log.debug(f"LED ring backend: {type(self._ring).__name__ if self._ring else 'NONE (LED commands fail)'}")

    # -- gpio --------------------------------------------------------------
    def gpio(self, pin, state):
        if type(pin) is not int or pin not in GPIO_PINS or type(state) is not bool:
            raise ValueError("configured GPIO pin and boolean state required")
        bcm = GPIO_PINS[pin]
        dev = self._gpio.get(bcm)
        if dev is None:
            try:
                from gpiozero import DigitalOutputDevice
                dev = DigitalOutputDevice(bcm)
                self._gpio[bcm] = dev
                log.debug(f"opened gpiozero DigitalOutputDevice on BCM {bcm}")
            except Exception as exc:
                log.warning(f"gpio {pin} (BCM {bcm}) <- {state} FAILED to open: "
                            f"{type(exc).__name__}: {exc}\n" + traceback.format_exc())
                raise RuntimeError(f"GPIO {pin} unavailable") from exc
        dev.value = 1 if state else 0
        log.info(f"gpio {pin} (BCM {bcm}) <- {state}  (dev.value now {dev.value})")

    # -- servo -------------------------------------------------------------
    def servo(self, pin, angle):
        """`pin` is a Compute Kit servo port number (the backup's servoId)."""
        if type(pin) is not int or pin not in SERVO_PINS:
            raise ValueError("unconfigured servo port")
        if type(angle) is not int or not 0 <= angle <= 180:
            raise ValueError("servo angle must be 0..180")
        if self._servo_kit is not None:                     # PCA9685 / ServoKit
            try:
                self._servo_kit.servo[int(pin)].angle = angle
                log.info(f"servo port {pin} -> {angle} deg  via ServoKit")
                return
            except Exception as exc:
                log.warning(f"servo port {pin} -> {angle} deg FAILED on ServoKit: "
                            f"{type(exc).__name__}: {exc}")
                raise  # don't switch physical outputs after a failed PCA9685 write
        dev = self._servos.get(pin)
        if dev is None:
            dev = self._servos[pin] = self._make_servo(pin)
        if dev is None:
            log.warning(f"servo port {pin} -> {angle} deg (NO DRIVER - nothing moved)")
            raise RuntimeError(f"servo port {pin} unavailable")
        dev.angle = angle - 90      # gpiozero AngularServo is centred at 0
        log.info(f"servo port {pin} (BCM {SERVO_PINS.get(pin, pin)}) -> {angle} deg "
                 f"via gpiozero")

    def _make_servo_kit(self):
        """Compute Kit servo ports usually hang off a PCA9685; try that first so
        port numbers are channel numbers, exactly as the backup's servoId was."""
        try:
            from adafruit_servokit import ServoKit
            kit = ServoKit(channels=16)
            log.debug("servo backend: Adafruit ServoKit (PCA9685)")
            return kit
        except Exception as exc:
            log.debug(f"ServoKit unavailable ({type(exc).__name__}: {exc}); "
                      "falling back to gpiozero PWM on SERVO_PINS")
            return None

    def _make_servo(self, pin):
        bcm = SERVO_PINS.get(pin, pin)
        try:
            from gpiozero import AngularServo
            return AngularServo(bcm, min_angle=-90, max_angle=90,
                                min_pulse_width=SERVO_MIN_PULSE_S,
                                max_pulse_width=SERVO_MAX_PULSE_S)
        except Exception as exc:
            log.warning(f"servo port {pin} (BCM {bcm}) unavailable: "
                        f"{type(exc).__name__}: {exc}")
            return None

    # -- led ring --------------------------------------------------------
    def led_color(self, color):
        if color not in COLORS:
            raise ValueError(f"unknown LED color: {color}")
        rgb = COLORS[color]
        if self._ring is None:
            log.warning(f"led ring -> {color} {rgb} (NO DRIVER - nothing lit)")
            raise RuntimeError("LED ring unavailable")
        try:
            self._ring.fill(rgb)
            self._ring.show()
            log.info(f"led ring -> {color} {rgb}  via {type(self._ring).__name__}")
        except Exception as exc:
            log.warning(f"led ring -> {color} {rgb} FAILED: {type(exc).__name__}: {exc}\n"
                        + traceback.format_exc())
            raise

    def _make_ring(self):
        try:                                      # Pi 5 image: SPI, same as the stock LED service
            from pi5neo import Pi5Neo
            ring = _Pi5NeoRing(Pi5Neo(LED_SPI, LED_COUNT, LED_SPI_KHZ))
            log.debug(f"LED ring: using pi5neo on {LED_SPI}")
            return ring
        except Exception as exc:
            log.debug(f"pi5neo unavailable ({type(exc).__name__}: {exc}); trying neopixel")
        try:                                      # Adafruit Blinka stack
            import board  # noqa
            import neopixel
            pin = getattr(board, f"D{LED_PIN}")
            ring = neopixel.NeoPixel(pin, LED_COUNT, brightness=LED_BRIGHTNESS,
                                     auto_write=False)
            log.debug("LED ring: using Adafruit neopixel/Blinka")
            return ring
        except Exception as exc:
            log.debug(f"neopixel unavailable ({type(exc).__name__}: {exc}); trying rpi_ws281x")
        try:                                      # lighter: one C ext, no Blinka
            from rpi_ws281x import PixelStrip, Color
            strip = PixelStrip(LED_COUNT, LED_PIN,
                               brightness=int(LED_BRIGHTNESS * 255))
            strip.begin()
            log.debug("LED ring: using rpi_ws281x PixelStrip")
            return _WS281xRing(strip, Color)
        except Exception as exc:
            log.warning(f"led ring unavailable: {type(exc).__name__}: {exc}\n"
                        + traceback.format_exc())
            return None


class _Pi5NeoRing:
    """Adapt pi5neo.Pi5Neo to the .fill(rgb)/.show() calls above."""

    def __init__(self, neo):
        self._n = neo

    def fill(self, rgb):
        self._n.fill_strip(*(int(c * LED_BRIGHTNESS) for c in rgb))

    def show(self):
        self._n.update_strip()


class _WS281xRing:
    """Adapt rpi_ws281x.PixelStrip to the .fill(rgb)/.show() calls above."""

    def __init__(self, strip, color):
        self._s, self._color = strip, color

    def fill(self, rgb):
        px = self._color(*rgb)
        for i in range(self._s.numPixels()):
            self._s.setPixelColor(i, px)

    def show(self):
        self._s.show()
