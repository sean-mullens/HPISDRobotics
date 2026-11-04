"""DEXI actuator + PX4 command layer for the AVR (DEXI-10).

The AVR is a pre-2025 airframe with a DroneBlocks Compute Kit, so it speaks the
same stack as the DEXI-5. LED/GPIO/servo go to the Pi agent (pi/pi_agent.py) at
the address in config.py; PX4 commands go out over rosbridge.
"""
import json
import time
import urllib.request

from config import PI_URL
from logsetup import get_logger

log = get_logger("dexi")
DEFAULT_PI_URL = PI_URL

VEHICLE_COMMAND_TOPIC = "/fmu/in/vehicle_command"
VEHICLE_COMMAND_TYPE = "px4_msgs/msg/VehicleCommand"

# PX4 MAV_CMD ids used by the backup (from the inject payloads on
# "PX4 Raw Offboard Demo" and the arm/land/disarm nodes).
CMD_ARM_DISARM = 400
CMD_NAV_TAKEOFF = 22
CMD_NAV_LAND = 21
CMD_DO_SET_MODE = 176
CMD_PREFLIGHT_CALIBRATION = 241   # param5 = 2: level horizon (Commander.cpp "board offset calibration")
FORCE_DISARM = 21196    # PX4 magic param2: disarm even in the air. motors stop dead, drone drops


# -- request builders (1:1 with the DEXI node behaviour) ------------------
def vehicle_command(command, **params):
    """Port of the `ros2-publish` -> /fmu/in/vehicle_command path and the
    `arm` / `disarm` / `land` nodes."""
    msg = {
        "timestamp": time.time_ns() // 1000,
        "command": int(command),
        "target_system": 1,
        "target_component": 1,
        "source_system": 1,
        "source_component": 1,
        "confirmation": 0,
        "from_external": True,
    }
    for i in range(1, 8):
        key = f"param{i}"
        if params.get(key) is not None:
            msg[key] = float(params[key])
    return msg


class Dexi:
    def __init__(self, ros):
        self.ros = ros
        self.pi_url = DEFAULT_PI_URL.rstrip("/")
        log.debug(f"routing LED/GPIO -> Pi agent at {self.pi_url}/hw")

    # -- LED ring (`led` node) --------------------------------------------
    def led_color(self, color):
        log.debug(f"led_color({color!r})")
        _post(self.pi_url, {"cmd": "led", "color": color})

    # -- servo (`servo` node): Compute Kit servo port, 0..180 deg -----------
    def servo(self, pin, angle):
        log.debug(f"servo(port={pin}, angle={angle})")
        _post(self.pi_url, {"cmd": "servo", "pin": int(pin), "angle": int(angle)})

    # -- GPIO (`write-gpio` node) --------------------------------------
    def gpio(self, pin, state):
        log.debug(f"gpio(pin={pin}, state={state})")
        _post(self.pi_url, {"cmd": "gpio", "pin": int(pin), "state": bool(state)})

    # -- PX4 (`arm` / `disarm` / `land` nodes, `ros2-publish`) -----------
    def vehicle_command(self, command, copies=3, **params):
        log.debug(f"vehicle_command(cmd={command}, {params})  -> rosbridge "
             f"publish {VEHICLE_COMMAND_TOPIC}")
        # rosbridge sits one discovery hop above PX4; repeat action commands so
        # the first packet cannot disappear while that publisher comes up.
        for confirmation in range(copies):
            msg = vehicle_command(command, **params)
            msg["confirmation"] = confirmation
            self.ros.publish(VEHICLE_COMMAND_TOPIC, VEHICLE_COMMAND_TYPE, msg)
            if confirmation < copies - 1:
                time.sleep(0.05)

    def arm(self):
        self.vehicle_command(CMD_ARM_DISARM, param1=1, param2=0)

    def disarm(self):
        self.vehicle_command(CMD_ARM_DISARM, param1=0, param2=0)

    def land(self):
        self.vehicle_command(CMD_NAV_LAND)

    def kill(self):
        self.vehicle_command(CMD_ARM_DISARM, param1=0, param2=FORCE_DISARM)

    def calibrate_level(self):
        # once: a repeat lands mid-calibration and PX4 answers "temporarily rejected"
        self.vehicle_command(CMD_PREFLIGHT_CALIBRATION, copies=1, param5=2)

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
