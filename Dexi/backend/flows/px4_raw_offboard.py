"""Tab: "PX4 Raw Offboard Demo" (backup id e768c19cc0da9678, disabled).

Raw PX4 offboard control: a 10 Hz OffboardControlMode heartbeat plus a 10 Hz
TrajectorySetpoint loop (only while nav_state == 14 / offboard). Movement
buttons nudge the setpoint 1 m relative to the current pose/heading - ports of
the forward/backward/left/right/up/down/takeoff function nodes. Gated off by ENABLED.

Flow variables preserved: current_x/y/z, current_heading, current_flight_mode,
setpoint_x/y/z, setpoint_heading.
"""
import math
import threading

OFFBOARD_NAV_STATE = 14
STEP_M = 1.0
LOOP_HZ = 10.0

OFFBOARD_CONTROL_MODE = ("/fmu/in/offboard_control_mode",
                         "px4_msgs/msg/OffboardControlMode")
TRAJECTORY_SETPOINT = ("/fmu/in/trajectory_setpoint",
                       "px4_msgs/msg/TrajectorySetpoint")


class PX4RawOffboard:
    name = "PX4 Raw Offboard Demo"
    ENABLED = False

    def __init__(self, ctx, dexi, ros):
        self.ctx = ctx
        self.dexi = dexi
        self.ros = ros
        for key in ("current_x", "current_y", "current_z", "current_heading",
                    "setpoint_x", "setpoint_y", "setpoint_z", "setpoint_heading"):
            ctx.set(key, 0.0)
        ctx.set("current_flight_mode", None)
        self._running = {"heartbeat": False, "setpoints": False}
        self._threads = {}

    def start(self):
        self.ros.subscribe("/fmu/out/vehicle_local_position", self._on_local_pos,
                           message_type="px4_msgs/msg/VehicleLocalPosition",
                           throttle_rate=1000)
        self.ros.subscribe("/fmu/out/vehicle_status", self._on_status,
                           throttle_rate=1000)

    # -- subscriptions ---------------------------------------------------
    def _on_local_pos(self, payload):
        payload = payload or {}
        for axis in ("x", "y", "z", "heading"):
            if payload.get(axis) is not None:
                self.ctx.set(f"current_{axis}", payload[axis])
            self.ctx.bus.emit(f"ro_{axis}",
                              round(self.ctx.get(f"current_{axis}") * 100) / 100)

    def _on_status(self, payload):
        mode = (payload or {}).get("nav_state")
        self.ctx.set("current_flight_mode", mode)
        self.ctx.bus.emit("ro_mode", mode)

    # -- loops ("offboard heartbeat" + "setpoint manager") -------------
    def _heartbeat_loop(self):
        while self._running["heartbeat"]:
            self.ros.publish(*OFFBOARD_CONTROL_MODE, {"position": True})
            threading.Event().wait(1.0 / LOOP_HZ)

    def _setpoint_loop(self):
        while self._running["setpoints"]:
            if self.ctx.get("current_flight_mode") == OFFBOARD_NAV_STATE:
                self.ros.publish(*TRAJECTORY_SETPOINT, {
                    "position": [self.ctx.get("setpoint_x"),
                                 self.ctx.get("setpoint_y"),
                                 self.ctx.get("setpoint_z")],
                    "yaw": self.ctx.get("setpoint_heading"),
                })
            for axis in ("x", "y", "z"):
                self.ctx.bus.emit(f"ro_sp{axis}",
                                  round(self.ctx.get(f"setpoint_{axis}") * 100) / 100)
            threading.Event().wait(1.0 / LOOP_HZ)

    def _spawn(self, name, target):
        if self._running[name]:
            return
        self._running[name] = True
        t = threading.Thread(target=target, daemon=True)
        t.start()
        self._threads[name] = t

    # -- dashboard entry points ---------------------------------------
    def start_heartbeat(self):
        self._spawn("heartbeat", self._heartbeat_loop)

    def start_control_loop(self):
        self._spawn("setpoints", self._setpoint_loop)

    def arm(self):
        self.dexi.arm()
        self._init_setpoints()

    def offboard_mode(self):
        self.dexi.set_mode(1, 6)
        self._init_setpoints()

    def land(self):
        self.dexi.land()

    def takeoff(self):
        self.ctx.set("setpoint_x", self.ctx.get("current_x"))
        self.ctx.set("setpoint_y", self.ctx.get("current_y"))
        self.ctx.set("setpoint_z", self.ctx.get("current_z") - 2)
        self.ctx.set("setpoint_heading", self.ctx.get("current_heading"))

    def move(self, direction):
        angles = {"forward": 0.0, "backward": math.pi,
                  "left": -math.pi / 2, "right": math.pi / 2}
        if direction in ("up", "down"):
            dz = -STEP_M if direction == "up" else STEP_M
            self.ctx.set("setpoint_z", self.ctx.get("current_z") + dz)
            return
        heading = self.ctx.get("current_heading") + angles[direction]
        self.ctx.set("setpoint_x",
                     STEP_M * math.cos(heading) + self.ctx.get("current_x"))
        self.ctx.set("setpoint_y",
                     STEP_M * math.sin(heading) + self.ctx.get("current_y"))

    # -- helpers -------------------------------------------------------
    def _init_setpoints(self):
        for axis in ("x", "y", "z", "heading"):
            self.ctx.set(f"setpoint_{axis}", self.ctx.get(f"current_{axis}"))

    def stop(self):
        self._running["heartbeat"] = False
        self._running["setpoints"] = False
