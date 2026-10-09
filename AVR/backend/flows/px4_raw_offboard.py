"""Tab: "PX4 Raw Offboard Demo" (AVRNodeBackup.json, disabled).

Raw PX4 offboard control: a 10 Hz OffboardControlMode heartbeat plus a 10 Hz
TrajectorySetpoint loop (only while nav_state == 14 / offboard). Movement
buttons nudge the setpoint 1 m relative to the current pose/heading - ports of
the forward/backward/left/right/up/down/takeoff function nodes. Gated off by ENABLED.

2026 addition: `run_route()` chains those same 1-step `move("forward")` nudges
into the Phase 1 April Tag route, advancing to the next nudge only once the
April Tag scanner's RouteProgress confirms the current checkpoint's tag was
seen. This is deliberately simple - open-loop position nudges gated by vision
checkpoints, not a tag-relative visual-servo controller - because a real
GPS-denied position-hold controller needs PID gains tuned against the actual
Pi6X Flow optical-flow/rangefinder hardware, which can't be done from a
laptop. Retune STEP_M / CHECKPOINT_TIMEOUT_S on the field; swap in real
visual servoing later if open-loop drift is too large between tags.

Flow variables preserved: current_x/y/z, current_heading, current_flight_mode,
setpoint_x/y/z, setpoint_heading.
"""
import math
import threading
import os

CHECKPOINT_TIMEOUT_S = 6.0     # ponytail: fixed dwell between nudges, tune on the field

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

    def __init__(self, ctx, dexi, ros, route=None):
        self.ctx = ctx
        self.dexi = dexi
        self.ros = ros
        self.route = route          # game_config.RouteProgress, shared with the scanner
        for key in ("current_x", "current_y", "current_z", "current_heading",
                    "setpoint_x", "setpoint_y", "setpoint_z", "setpoint_heading"):
            ctx.set(key, 0.0)
        ctx.set("current_flight_mode", None)
        ctx.set("route_running", False)
        self._running = {"heartbeat": False, "setpoints": False}
        self._threads = {}
        self._route_thread = None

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
    def _require_flight(self):
        if os.environ.get("AVR_ALL") != "1":
            raise PermissionError("AVR flight disabled (AVR_ALL is not 1)")
        raise PermissionError("AVR flight disabled: fresh pose, mode and exclusive publisher supervision are unavailable")

    def start_heartbeat(self):
        self._require_flight()
        self._spawn("heartbeat", self._heartbeat_loop)

    def start_control_loop(self):
        self._require_flight()
        self._spawn("setpoints", self._setpoint_loop)

    def arm(self):
        self._require_flight()
        self.dexi.arm()
        self._init_setpoints()

    def offboard_mode(self):
        self._require_flight()
        self.dexi.set_mode(1, 6)
        self._init_setpoints()

    def land(self):
        self.stop()
        self.dexi.land()
        self.ctx.bus.emit("ro_status", "Land requested; acceptance and touchdown unconfirmed")

    def takeoff(self):
        self._require_flight()
        self.ctx.set("setpoint_x", self.ctx.get("current_x"))
        self.ctx.set("setpoint_y", self.ctx.get("current_y"))
        self.ctx.set("setpoint_z", self.ctx.get("current_z") - 2)
        self.ctx.set("setpoint_heading", self.ctx.get("current_heading"))

    def move(self, direction):
        self._require_flight()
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

    # -- 2026 Phase 1 route (hands-off, checkpoint-gated) -----------------
    def run_route(self):
        """Fly forward one nudge per checkpoint; each nudge only advances once
        the scanner reports that checkpoint's tag was seen, or the timeout
        elapses (a missed tag - per 5.3.7 this stalls forward progress rather
        than skip, matching the no-skip rule)."""
        self._require_flight()
        if self.route is None or self.ctx.get("route_running"):
            return
        self.route.reset(autonomous=True)
        self.ctx.set("route_running", True)
        self.start_heartbeat()
        self.start_control_loop()

        def loop():
            while self.ctx.get("route_running") and not self.route.done:
                target = self.route.next_id
                self.move("forward")
                waited = 0.0
                while self.ctx.get("route_running") and self.route.next_id == target \
                        and waited < CHECKPOINT_TIMEOUT_S:
                    threading.Event().wait(0.1)
                    waited += 0.1
                if self.ctx.get("route_running") and self.route.next_id == target:
                    self.ctx.bus.emit("ro_status", f"checkpoint {target} timed out; landing")
                    self.land()
                    return
            if self.route.done and self.ctx.get("route_running"):
                self.land()
            self.ctx.set("route_running", False)

        self._route_thread = threading.Thread(target=loop, daemon=True)
        self._route_thread.start()

    def stop_route(self):
        was_running = self.ctx.get("route_running") or any(self._running.values())
        self.stop()
        if was_running:
            self.dexi.land()
        if self.route is not None:
            self.route.mark_manual()

    # -- helpers -------------------------------------------------------
    def _init_setpoints(self):
        for axis in ("x", "y", "z", "heading"):
            self.ctx.set(f"setpoint_{axis}", self.ctx.get(f"current_{axis}"))

    def stop(self):
        self._running["heartbeat"] = False
        self._running["setpoints"] = False
        self.ctx.set("route_running", False)
