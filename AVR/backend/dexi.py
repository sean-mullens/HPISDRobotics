"""DEXI actuator + PX4 command layer for the AVR drone.

The AVR is a pre-2025 airframe with a DroneBlocks Compute Kit, so it speaks the
same `@droneblocks/node-red-dexi` services the DEXI-5 does.

Left column: the exact request / message dicts the `led` / `led-effect` /
`servo` / `write-gpio` / `arm` / `land` Node-RED nodes built.

Right column: a `Dexi` facade the flows call. By default it forwards those to
rosbridge (faithful to the backup). Set AVR_PI_URL=http://<pi-ip>:8088 to send
LED / GPIO / servo straight to pi_agent.py on the Compute Kit instead (no ROS
needed - this is the path that works with Node-RED gone).
"""
import json
import os
import time
import urllib.request

from logsetup import get_logger

log = get_logger("dexi")

VEHICLE_COMMAND_TOPIC = "/fmu/in/vehicle_command"
VEHICLE_COMMAND_TYPE = "px4_msgs/msg/VehicleCommand"

# PX4 MAV_CMD ids used by the backup (the inject payloads on "PX4 Raw Offboard
# Demo" and the arm / takeoff / land nodes).
CMD_ARM_DISARM = 400
CMD_NAV_TAKEOFF = 22
CMD_NAV_LAND = 21
CMD_DO_SET_MODE = 176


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
    # The backup's "write servo request" function node built exactly this, with
    # `pin` taking the Compute Kit servo port (the servo node calls it servoId).
    return {
        "serviceName": "/dexi/servo_control",
        "serviceType": "dexi_interfaces/srv/ServoControl",
        "serviceRequest": {"pin": int(pin), "angle": int(angle)},
    }


def write_gpio(pin, state, board="computekit"):
    # The AVR's write-gpio nodes carry boardtype "computekit" (the DEXI-5's carry
    # "dexi5"). The gpio service name/type were not in the backup; these match
    # the DroneBlocks image's gpio_writer_service - adjust here if yours differs.
    return {
        "serviceName": "/dexi/gpio_writer_service/write_gpio",
        "serviceType": "dexi_interfaces/srv/GPIOSend",
        "serviceRequest": {"pin": int(pin), "state": bool(state), "board": board},
    }


def vehicle_command(command, **params):
    """Port of the `ros2-publish` -> /fmu/in/vehicle_command path and the
    `arm` / `takeoff` / `land` nodes."""
    msg = {"timestamp": time.time_ns() // 1000, "command": int(command),
           "target_system": 1, "target_component": 1,
           "source_system": 1, "source_component": 1,
           "confirmation": 0, "from_external": True}
    for i in range(1, 8):
        key = f"param{i}"
        if params.get(key) is not None:
            msg[key] = float(params[key])
    return msg


class Dexi:
    def __init__(self, ros):
        self.ros = ros
        # AVR_PI_URL=http://<pi-ip>:8088 -> send LED/GPIO/servo to pi_agent.py.
        self.pi_url = os.environ.get("AVR_PI_URL", "").rstrip("/") or None
        if self.pi_url:
            log.debug(f"routing LED/GPIO/servo -> Pi agent at {self.pi_url}/hw")
        else:
            log.debug("routing LED/GPIO/servo -> rosbridge (AVR_PI_URL not set); "
                      "service acknowledgement is required")

    # -- LED ring (`led` node) --------------------------------------------
    def led_color(self, color):
        log.debug(f"led_color({color!r})  route={'pi' if self.pi_url else 'ros'}")
        if self.pi_url:
            _post(self.pi_url, {"cmd": "led", "color": color})
        else:
            self.ros.call_dexi(led_ring_color(color))

    # -- LED effect (`led-effect` node) — rosbridge only ------------------
    def led_effect(self, name):
        """No Pi-agent equivalent: rainbow/galaxy are animations owned by the
        DEXI led_service, not a single colour the agent can set."""
        log.debug(f"led_effect({name!r}) -> rosbridge"
                  + ("  (AVR_PI_URL set, but effects have no agent path)"
                     if self.pi_url else ""))
        self.ros.call_dexi(led_effect(name))

    # -- servo (`servo` node / "write servo request") ---------------------
    def servo(self, pin, angle):
        log.debug(f"servo(port={pin}, angle={angle})  route={'pi' if self.pi_url else 'ros'}")
        if self.pi_url:
            _post(self.pi_url, {"cmd": "servo", "pin": int(pin), "angle": int(angle)})
        else:
            self.ros.call_dexi(servo_control(pin, angle))

    # -- GPIO (`write-gpio` node) --------------------------------------
    def gpio(self, pin, state, board="computekit"):
        log.debug(f"gpio(pin={pin}, state={state})  route={'pi' if self.pi_url else 'ros'}")
        if self.pi_url:
            _post(self.pi_url, {"cmd": "gpio", "pin": int(pin), "state": bool(state)})
        else:
            self.ros.call_dexi(write_gpio(pin, state, board))

    # -- PX4 (`arm` / `land` nodes, `ros2-publish`) ---------------------
    def vehicle_command(self, command, **params):
        if command != CMD_NAV_LAND:
            raise PermissionError("AVR flight initiation disabled: legacy telemetry/ownership supervision is unavailable")
        log.debug(f"vehicle_command(cmd={command}, {params})  -> rosbridge "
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
    """Bounded hardware delivery; a failed request must reach the caller."""
    url = base_url + "/hw"
    t0 = time.time()
    try:
        req = urllib.request.Request(
            url, data=json.dumps(payload).encode(),
            headers={"Content-Type": "application/json"})
        resp = urllib.request.urlopen(req, timeout=2)
        try:
            body = resp.read().decode(errors="replace")
            if resp.status != 200:
                raise RuntimeError(f"hardware rejected command: HTTP {resp.status}")
        finally:
            resp.close()
        log.debug(f"POST {url} {payload} -> HTTP {resp.status} {body!r} "
                  f"({(time.time()-t0)*1000:.0f} ms)")
    except Exception as exc:
        log.warning(f"POST {url} {payload} -> FAILED after {(time.time()-t0)*1000:.0f} ms: "
                    f"{type(exc).__name__}: {exc}")
        raise RuntimeError(f"hardware command failed: {exc}") from exc
