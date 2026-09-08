"""Raspberry Pi hardware backend. Imported by pi_agent.py on the Pi.

Drives GPIO with gpiozero and the LED ring with neopixel (or rpi_ws281x). Every
driver degrades to a log line when the library or the hardware is absent, so
this still imports on a laptop for tests.

CALIBRATION: the physical world needs tuning a code port can't see. Adjust
GPIO_PINS, LED_PIN, LED_COUNT, LED_BRIGHTNESS, and COLORS for your rig.
"""
import os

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


class LocalHardware:
    def __init__(self):
        self._gpio = {}
        self._ring = self._make_ring()

    # -- gpio --------------------------------------------------------------
    def gpio(self, pin, state):
        bcm = GPIO_PINS.get(pin, pin)
        dev = self._gpio.get(bcm)
        if dev is None:
            try:
                from gpiozero import DigitalOutputDevice
                dev = DigitalOutputDevice(bcm)
                self._gpio[bcm] = dev
            except Exception as exc:
                print(f"[hw] gpio {pin} (BCM {bcm}) <- {state} FAILED: {exc}")
                return
        dev.value = 1 if state else 0
        print(f"[hw] gpio {pin} (BCM {bcm}) <- {state}")

    # -- led ring --------------------------------------------------------
    def led_color(self, color):
        rgb = COLORS.get(color, (0, 0, 0))
        if self._ring is None:
            print(f"[hw] led ring -> {color} {rgb} (no neopixel)")
            return
        self._ring.fill(rgb)
        self._ring.show()

    def _make_ring(self):
        if os.environ.get("DEXI_NO_LED"):
            return None
        try:                                      # Adafruit Blinka stack
            import board  # noqa
            import neopixel
            pin = getattr(board, f"D{LED_PIN}")
            return neopixel.NeoPixel(pin, LED_COUNT, brightness=LED_BRIGHTNESS,
                                     auto_write=False)
        except Exception as exc:
            print(f"[hw] neopixel unavailable ({exc}); trying rpi_ws281x")
        try:                                      # lighter: one C ext, no Blinka
            from rpi_ws281x import PixelStrip, Color
            strip = PixelStrip(LED_COUNT, LED_PIN,
                               brightness=int(LED_BRIGHTNESS * 255))
            strip.begin()
            return _WS281xRing(strip, Color)
        except Exception as exc:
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
