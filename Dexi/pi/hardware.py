"""Raspberry Pi hardware backend. Imported by pi_agent.py on the Pi.

Drives GPIO with gpiozero and the LED ring with neopixel (or rpi_ws281x). Every
driver degrades to a log line when the library or the hardware is absent, so
this still imports on a laptop for tests.

CALIBRATION: the physical world needs tuning a code port can't see. Adjust
GPIO_PINS, LED_PIN, LED_COUNT, LED_BRIGHTNESS, and COLORS for your rig.
"""
import os
import traceback

from logsetup import get_logger

log = get_logger("hw")

# --- calibration knobs --------------------------------------------------------
# The backup's write-gpio nodes used BCM pin numbers directly (21, 24, and pin 1
# on the "computekit" board). Map them here if your wiring differs.
GPIO_PINS = {21: 21, 24: 24, 1: 1}
LED_PIN = 12                         # ARK carrier "LED Strip" port (DroneBlocks' led_service_cm4 uses 12). 21 = its GPIO port if that one's damaged - drop 21 from GPIO_PINS then
LED_COUNT = 45                       # DEXI-5 ring, same as the stock driver
LED_BRIGHTNESS = 0.3
COLORS = {                           # DEXI colour names -> RGB
    "red": (255, 0, 0), "green": (0, 255, 0), "blue": (0, 0, 255),
    "yellow": (255, 255, 0), "magenta": (255, 0, 255), "white": (255, 255, 255),
    "orange": (255, 100, 0), "purple": (128, 0, 255),
    "black": (0, 0, 0),
}

class LocalHardware:
    def __init__(self):
        log.debug(f"user={os.geteuid()} (0 = root, needed for NeoPixel)  "
             f"GPIO_PINS={GPIO_PINS}  LED_PIN={LED_PIN}  LED_COUNT={LED_COUNT}")
        self._gpio = {}
        self._ring = self._make_ring()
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
