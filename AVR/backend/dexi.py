"""DEXI actuator layer.

Left column: the exact service-request dicts the DEXI `led` / `led-effect` /
`servo` / `write-gpio` Node-RED nodes built (see node_modules/@droneblocks/
node-red-dexi/src/*.js).

Right column: a `Dexi` facade the flows call. By default it forwards those dicts
to rosbridge (faithful to the flow). Set AVR_LOCAL_HW=1 to instead drive the
Raspberry Pi directly through hardware.py.
"""
import os


# -- request builders (1:1 with the DEXI node .js files) -------------------
def led_ring_color(color):
    return {
        "serviceName": "/dexi/led_service/set_led_ring_color",
        "serviceType": "dexi_interfaces/srv/LEDRingColor",
        "serviceRequest": {"color": color},
    }


def led_effect(effect_name):
    return {
        "serviceName": "/dexi/led_service/set_led_effect",
        "serviceType": "dexi_interfaces/srv/LEDEffect",
        "serviceRequest": {"effect_name": effect_name},
    }


def servo_control(pin, angle):
    return {
        "serviceName": "/dexi/servo_control",
        "serviceType": "dexi_interfaces/srv/ServoControl",
        "serviceRequest": {"pin": int(pin), "angle": int(angle)},
    }


def write_gpio(pin, state):
    return {
        "serviceName": "/dexi/gpio_writer_service/write_gpio",
        "serviceType": "dexi_interfaces/srv/GPIOSend",
        "serviceRequest": {"pin": int(pin), "state": bool(state)},
    }


class Dexi:
    def __init__(self, ros, local_hw=None):
        self.ros = ros
        self.local = _LocalHW() if (local_hw if local_hw is not None
                                    else os.environ.get("AVR_LOCAL_HW") == "1") else None

    def led_color(self, color):
        if self.local:
            self.local.led_color(color)
        else:
            self.ros.call_dexi(led_ring_color(color))

    def led_effect(self, name):
        self.ros.call_dexi(led_effect(name))  # no local equivalent

    def servo(self, pin, angle):
        if self.local:
            self.local.servo(pin, angle)
        else:
            self.ros.call_dexi(servo_control(pin, angle))

    def gpio(self, pin, state):
        if self.local:
            self.local.gpio(pin, state)
        else:
            self.ros.call_dexi(write_gpio(pin, state))


def _LocalHW():
    from hardware import LocalHardware
    return LocalHardware()
