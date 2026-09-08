"""Raspberry Pi hardware backend (used only when AVR_LOCAL_HW=1).

Drives servos and GPIO with gpiozero and the LED ring with rpi_ws281x/neopixel.
Every driver degrades to a log line when the library or the hardware is absent,
so this imports and runs on a laptop.

CALIBRATION: the physical world needs tuning a code port can't see. Adjust
SERVO_PINS, the pulse-width bounds, LED_PIN, LED_COUNT, and COLORS for your rig.
"""
import os

# --- calibration knobs --------------------------------------------------------
SERVO_PINS = {1: 12, 2: 13}          # DEXI servo pin number -> Pi BCM pin
SERVO_MIN_PULSE_S = 0.0005           # pulse width at 0 deg
SERVO_MAX_PULSE_S = 0.0025           # pulse width at 180 deg
LED_PIN = 18                         # BCM pin for the WS281x ring data line
LED_COUNT = 24
LED_BRIGHTNESS = 0.3
COLORS = {                           # DEXI colour names -> RGB
    "red": (255, 0, 0), "green": (0, 255, 0), "blue": (0, 0, 255),
    "purple": (128, 0, 128), "teal": (0, 128, 128), "magenta": (255, 0, 255),
    "black": (0, 0, 0), "white": (255, 255, 255),
}


class LocalHardware:
    def __init__(self):
        self._servos = {}
        self._gpio = {}
        self._ring = self._make_ring()

    # -- servo ---------------------------------------------------------------
    def servo(self, pin, angle):
        angle = max(0, min(180, int(angle)))
        dev = self._servos.get(pin)
        if dev is None:
            dev = self._make_servo(pin)
            self._servos[pin] = dev
        if dev is None:
            print(f"[hw] servo pin {pin} -> {angle} deg (no gpiozero)")
            return
        dev.angle = angle - 90  # gpiozero AngularServo is centred at 0

    def _make_servo(self, pin):
        bcm = SERVO_PINS.get(pin, pin)
        try:
            from gpiozero import AngularServo
            return AngularServo(bcm, min_angle=-90, max_angle=90,
                                min_pulse_width=SERVO_MIN_PULSE_S,
                                max_pulse_width=SERVO_MAX_PULSE_S)
        except Exception as exc:
            print(f"[hw] servo unavailable ({exc})")
            return None

    # -- gpio --------------------------------------------------------------
    def gpio(self, pin, state):
        dev = self._gpio.get(pin)
        if dev is None:
            try:
                from gpiozero import DigitalOutputDevice
                dev = DigitalOutputDevice(pin)
                self._gpio[pin] = dev
            except Exception as exc:
                print(f"[hw] gpio {pin} <- {state} (no gpiozero: {exc})")
                return
        dev.value = 1 if state else 0

    # -- led ring --------------------------------------------------------
    def led_color(self, color):
        rgb = COLORS.get(color, (0, 0, 0))
        if self._ring is None:
            print(f"[hw] led ring -> {color} {rgb} (no neopixel)")
            return
        self._ring.fill(rgb)
        self._ring.show()

    def _make_ring(self):
        if os.environ.get("AVR_NO_LED"):
            return None
        try:
            import board  # noqa
            import neopixel
            pin = getattr(board, f"D{LED_PIN}")
            return neopixel.NeoPixel(pin, LED_COUNT, brightness=LED_BRIGHTNESS,
                                     auto_write=False)
        except Exception as exc:
            print(f"[hw] led ring unavailable ({exc})")
            return None
