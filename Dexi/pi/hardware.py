"""Raspberry Pi hardware backend. Imported by pi_agent.py on the Pi.

Drives GPIO with gpiozero and the LED ring with neopixel (or rpi_ws281x). Every
driver degrades to a log line when the library or the hardware is absent, so
this still imports on a laptop for tests.

CALIBRATION: the physical world needs tuning a code port can't see. Adjust
GPIO_PINS, LED_PIN, LED_COUNT, LED_BRIGHTNESS, and COLORS for your rig.
"""
import functools
import os
import sys
import time
import traceback

print = functools.partial(print, flush=True)  # journald pipes are block-buffered

# --- calibration knobs --------------------------------------------------------
# The backup's write-gpio nodes used BCM pin numbers directly (21, 24, and pin 1
# on the "computekit" board). Map them here if your wiring differs.
GPIO_PINS = {21: 21, 24: 24, 1: 1}
LED_PIN = 18                         # BCM pin for the WS281x ring data line
LED_COUNT = 24
LED_BRIGHTNESS = 0.3
COLORS = {                           # DEXI colour names -> RGB
    "red": (255, 0, 0), "green": (0, 255, 0), "blue": (0, 0, 255),
    "yellow": (255, 255, 0), "magenta": (255, 0, 255), "white": (255, 255, 255),
    "black": (0, 0, 0),
}

DEBUG = os.environ.get("DEXI_DEBUG", "1") != "0"


def _dbg(*a):
    if DEBUG:
        print(f"[{time.strftime('%H:%M:%S')}] [hw]", *a, file=sys.stderr, flush=True)


class LocalHardware:
    def __init__(self):
        _dbg(f"user={os.geteuid()} (0 = root, needed for NeoPixel)  "
             f"GPIO_PINS={GPIO_PINS}  LED_PIN={LED_PIN}  LED_COUNT={LED_COUNT}")
        self._gpio = {}
        self._ring = self._make_ring()
        _dbg(f"LED ring backend: {type(self._ring).__name__ if self._ring else 'NONE (LED commands are no-ops)'}")

    # -- gpio --------------------------------------------------------------
    def gpio(self, pin, state):
        bcm = GPIO_PINS.get(pin, pin)
        dev = self._gpio.get(bcm)
        if dev is None:
            try:
                from gpiozero import DigitalOutputDevice
                dev = DigitalOutputDevice(bcm)
                self._gpio[bcm] = dev
                _dbg(f"opened gpiozero DigitalOutputDevice on BCM {bcm}")
            except Exception as exc:
                _dbg(f"gpio {pin} (BCM {bcm}) <- {state} FAILED to open: "
                     f"{type(exc).__name__}: {exc}\n" + traceback.format_exc())
                print(f"[hw] gpio {pin} (BCM {bcm}) <- {state} FAILED: {exc}")
                return
        dev.value = 1 if state else 0
        print(f"[hw] gpio {pin} (BCM {bcm}) <- {state}  (dev.value now {dev.value})")

    # -- led ring --------------------------------------------------------
    def led_color(self, color):
        rgb = COLORS.get(color, (0, 0, 0))
        if self._ring is None:
            print(f"[hw] led ring -> {color} {rgb} (NO DRIVER - nothing lit)")
            return
        try:
            self._ring.fill(rgb)
            self._ring.show()
            print(f"[hw] led ring -> {color} {rgb}  via {type(self._ring).__name__}")
        except Exception as exc:
            _dbg(f"led ring -> {color} {rgb} FAILED: {type(exc).__name__}: {exc}\n"
                 + traceback.format_exc())
            print(f"[hw] led ring -> {color} FAILED: {exc}")

    def _make_ring(self):
        if os.environ.get("DEXI_NO_LED"):
            _dbg("DEXI_NO_LED set -> LED ring disabled")
            return None
        try:                                      # Adafruit Blinka stack
            import board  # noqa
            import neopixel
            pin = getattr(board, f"D{LED_PIN}")
            ring = neopixel.NeoPixel(pin, LED_COUNT, brightness=LED_BRIGHTNESS,
                                     auto_write=False)
            _dbg("LED ring: using Adafruit neopixel/Blinka")
            return ring
        except Exception as exc:
            _dbg(f"neopixel unavailable ({type(exc).__name__}: {exc}); trying rpi_ws281x")
            print(f"[hw] neopixel unavailable ({exc}); trying rpi_ws281x")
        try:                                      # lighter: one C ext, no Blinka
            from rpi_ws281x import PixelStrip, Color
            strip = PixelStrip(LED_COUNT, LED_PIN,
                               brightness=int(LED_BRIGHTNESS * 255))
            strip.begin()
            _dbg("LED ring: using rpi_ws281x PixelStrip")
            return _WS281xRing(strip, Color)
        except Exception as exc:
            _dbg(f"rpi_ws281x unavailable: {type(exc).__name__}: {exc}\n"
                 + traceback.format_exc())
            print(f"[hw] led ring unavailable ({exc})")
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
