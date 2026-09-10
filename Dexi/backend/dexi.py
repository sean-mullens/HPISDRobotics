"""DEXI actuator + PX4 command layer.

Left column: the exact request / message dicts the DEXI `led` / `write-gpio` /
`arm` / `disarm` / `land` Node-RED nodes built.

Right column: a `Dexi` facade the flows call. By default it forwards those to
rosbridge (faithful to the backup). Set DEXI_PI_URL=http://<pi-ip>:8088 to send
LED/GPIO straight to pi_agent.py on the Pi instead (no ROS needed).
"""
import json
import os
import sys
import time
import urllib.request

DEBUG = os.environ.get("DEXI_DEBUG", "1") != "0"


def _dbg(*a):
    if DEBUG:
        print(f"[{time.strftime('%H:%M:%S')}] [dexi]", *a, file=sys.stderr, flush=True)

VEHICLE_COMMAND_TOPIC = "/fmu/in/vehicle_command"
VEHICLE_COMMAND_TYPE = "px4_msgs/msg/VehicleCommand"

# PX4 MAV_CMD ids used by the backup (from the inject payloads on
# "PX4 Raw Offboard Demo" and the arm/land/disarm nodes).
CMD_ARM_DISARM = 400
CMD_NAV_TAKEOFF = 22
CMD_NAV_LAND = 21
CMD_DO_SET_MODE = 176


# -- request builders (1:1 with the DEXI node behaviour) ------------------
def led_ring_color(color):
    return {
        "serviceName": "/dexi/led_service/set_led_ring_color",
        "serviceType": "dexi_interfaces/srv/LEDRingColor",
        "serviceRequest": {"color": color},
    }


def write_gpio(pin, state, board="dexi5"):
    # ponytail: the backup's write-gpio node carried boardtype + pin + state; the
    # gpio service name/type were not in the backup. These match the DEXI image's
    # gpio_writer_service - adjust here if yours differs.
    return {
        "serviceName": "/dexi/gpio_writer_service/write_gpio",
        "serviceType": "dexi_interfaces/srv/GPIOSend",
        "serviceRequest": {"pin": int(pin), "state": bool(state), "board": board},
    }


def vehicle_command(command, **params):
    """Port of the `ros2-publish` -> /fmu/in/vehicle_command path and the
    `arm` / `disarm` / `land` nodes."""
    msg = {"command": int(command)}
    for i in range(1, 8):
        key = f"param{i}"
        if params.get(key) is not None:
            msg[key] = float(params[key])
    return msg


class Dexi:
    def __init__(self, ros):
        self.ros = ros
        # DEXI_PI_URL=http://<pi-ip>:8088 -> send LED/GPIO to pi_agent.py on the Pi.
        self.pi_url = os.environ.get("DEXI_PI_URL", "").rstrip("/") or None
        if self.pi_url:
            _dbg(f"routing LED/GPIO -> Pi agent at {self.pi_url}/hw")
        else:
            _dbg("routing LED/GPIO -> rosbridge (DEXI_PI_URL not set); "
                 "if the bridge is down these are silent no-ops")

    # -- LED ring (`led` node) --------------------------------------------
    def led_color(self, color):
        _dbg(f"led_color({color!r})  route={'pi' if self.pi_url else 'ros'}")
        if self.pi_url:
            _post(self.pi_url, {"cmd": "led", "color": color})
        else:
            self.ros.call_dexi(led_ring_color(color))

    # -- GPIO (`write-gpio` node) --------------------------------------
    def gpio(self, pin, state, board="dexi5"):
        _dbg(f"gpio(pin={pin}, state={state})  route={'pi' if self.pi_url else 'ros'}")
        if self.pi_url:
            _post(self.pi_url, {"cmd": "gpio", "pin": int(pin), "state": bool(state)})
        else:
            self.ros.call_dexi(write_gpio(pin, state, board))

    # -- PX4 (`arm` / `disarm` / `land` nodes, `ros2-publish`) -----------
    def vehicle_command(self, command, **params):
        _dbg(f"vehicle_command(cmd={command}, {params})  -> rosbridge "
             f"publish {VEHICLE_COMMAND_TOPIC}")
        self.ros.publish(VEHICLE_COMMAND_TOPIC, VEHICLE_COMMAND_TYPE,
                         vehicle_command(command, **params))

    def arm(self):
        self.vehicle_command(CMD_ARM_DISARM, param1=1, param2=0)

    def disarm(self):
        self.vehicle_command(CMD_ARM_DISARM, param1=0, param2=0)

    def land(self):
        self.vehicle_command(CMD_NAV_LAND)

    def set_mode(self, base_mode, custom_mode, sub_mode=0):
        self.vehicle_command(CMD_DO_SET_MODE, param1=base_mode, param2=custom_mode,
                             param3=sub_mode)


def _post(base_url, payload):
    """Send one hardware command to pi_agent.py. No-op + log on failure so a
    dropped Pi link never wedges the dashboard."""
    url = base_url + "/hw"
    t0 = time.time()
    try:
        req = urllib.request.Request(
            url, data=json.dumps(payload).encode(),
            headers={"Content-Type": "application/json"})
        resp = urllib.request.urlopen(req, timeout=2)
        body = resp.read().decode(errors="replace")
        _dbg(f"POST {url} {payload} -> HTTP {resp.status} {body!r} "
             f"({(time.time()-t0)*1000:.0f} ms)")
    except Exception as exc:
        _dbg(f"POST {url} {payload} -> FAILED after {(time.time()-t0)*1000:.0f} ms: "
             f"{type(exc).__name__}: {exc}")
        print(f"[pi] {payload} -> {exc}")
