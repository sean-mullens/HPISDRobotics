"""Tab: "PX4 Raw Offboard Demo" (backup id e768c19cc0da9678, disabled).

Raw PX4 offboard control: one 20 Hz loop streams OffboardControlMode and its
TrajectorySetpoint together. Movement buttons nudge the setpoint 1 m relative
to the current pose/heading. Gated off by ENABLED.

2026 addition: `run_route()` flies the Phase 1 April Tag route hands-off.

The trick: the 7 tags never move (manual 4.1) and sit in a straight line 59"
apart (Fig. 56), so they're a MAP, not just waypoints. Every tag the downward
camera sees says exactly where the drone is, so optical-flow drift gets wiped
at each tag instead of piling up over 9 m. Per tag:

  SEEK    a carrot walks toward the tag's map position at SPEED_MS
  CENTER  tag seen -> LED on, then settle over it; slow frames re-anchor the map
  SEARCH  parked on the prediction and nothing in view -> small box around it
  blind   still nothing -> pass it on prediction (MAX_BLIND_TAGS), else land

After ID 6 (magenta already lit) it lands. Anything weird - off the line,
past the end, stale position, a crash in this code - lands too. Rule 5.3.7
means flying past a missed tag scores nothing, so it never pushes on blindly.

Flow variables preserved: current_x/y/z, current_heading, current_flight_mode,
setpoint_x/y/z, setpoint_heading.
"""
import math
import threading
import time

from flows.game_config import ROUTE_COLOR_BY_ID, ROUTE_ORDER, TAG_SPACING_M
from logsetup import get_logger

log = get_logger("route")

# ------==== [ROUTE SETTINGS] ====------  tune on the practice line, not here
CLIMB_M = 1.0                 # starting hover height above the helipad top (the floor is TOWER_H_M further down). dashboard slider overrides it
CLIMB_RANGE_M = (0.2, 1.5)    # slider limits - the top one is the ceiling guard, raise it only with room to spare
TOWER_H_M = 0.0               # helipad top above the floor, off the OnShape CAD. only used if the rangefinder is invalid
HELIPAD_TO_TAG0_M = 1.5       # takeoff -> ID 0 along the route (CAD). a first guess only, ID 0 itself corrects it
TAG0_SIDE_M = 0.0             # ID 0 sideways from takeoff, + = drone's right. keep under MAX_LATERAL_M
SPEED_MS = 0.4                # carrot speed. raise once 10/10 runs land clean
MEASURE_SPEED_MS = 0.25       # only trust a tag fix below this - faster means a tilted camera + frame lag
CENTER_TOL_M = 0.15           # close enough over a tag to move on
CENTER_TIMEOUT_S = 4.0        # tag already seen + LED on, don't hover forever chasing the last cm
SEARCH_WAIT_S = 1.5           # parked on a prediction with nothing in view this long -> search
SEARCH_STEP_M = 0.3           # search box half-size
SEARCH_HOLD_S = 1.2           # dwell at each search corner
MAX_BLIND_TAGS = 1            # tags we may pass on prediction alone (glare etc) before landing instead
MAX_LATERAL_M = 0.8           # further than this off the route line -> land
POS_STALE_S = 1.0             # no position message this long -> land
CAM_HFOV_DEG = 62.2           # Pi Cam V2 spec. check: hfov = 2*atan(frame_w * 0.152 / (2 * tag_px * height))
CAM_ROT_DEG = 0               # which way image-up points, clockwise from the nose (0/90/180/270). walk test shows it
CAM_MIRROR = False            # flip if the walk test has left/right backwards
# --------------------------------------

CHECKPOINT_TIMEOUT_S = CENTER_TIMEOUT_S   # old name, kept for anything still importing it
OFFBOARD_NAV_STATE = 14
ARMED_STATE = 2
NAV_NAMES = {
    0: "manual", 1: "altitude", 2: "position", 3: "mission", 4: "hold",
    5: "return", 10: "acro", 12: "descend", 13: "terminated", 14: "offboard",
    15: "stabilized", 17: "takeoff", 18: "land", 20: "precision land", 21: "orbit",
}
STEP_M = 1.0
LOOP_HZ = 20.0
TICK_S = 1.0 / LOOP_HZ        # route loop period (the self-check shrinks it)
MODE_WAIT_S = 3.0             # PX4 has this long to accept offboard / arming
PRESTREAM_S = 1.0             # PX4 requires a healthy stream before accepting offboard
CLIMB_WAIT_S = 8.0
LAND_LED_S = 0.5              # magenta has to be lit BEFORE touchdown - give the ring a beat

OFFBOARD_CONTROL_MODE = ("/fmu/in/offboard_control_mode",
                         "px4_msgs/msg/OffboardControlMode")
TRAJECTORY_SETPOINT = ("/fmu/in/trajectory_setpoint",
                       "px4_msgs/msg/TrajectorySetpoint")
PAUSE_MANAGER = ("/dexi/pause_setpoints", "std_msgs/msg/Bool")


# -- camera -> world ---------------------------------------------------------
def tag_offset_body(u, v, width, height_px, altitude):
    """Tag pixel centre -> (forward, right) metres from the drone. Straight-down
    camera, so it's just similar triangles: offset = pixels / focal * height."""
    focal = (width / 2.0) / math.tan(math.radians(CAM_HFOV_DEG) / 2.0)
    img_right = (u - width / 2.0) / focal * altitude
    img_up = -(v - height_px / 2.0) / focal * altitude
    if CAM_MIRROR:
        img_right = -img_right
    rot = math.radians(CAM_ROT_DEG)
    return (img_up * math.cos(rot) - img_right * math.sin(rot),
            img_up * math.sin(rot) + img_right * math.cos(rot))


def body_to_ned(forward, right, yaw):
    """PX4 local frame: x north, y east, yaw clockwise from north."""
    return (forward * math.cos(yaw) - right * math.sin(yaw),
            forward * math.sin(yaw) + right * math.cos(yaw))


class RouteMap:
    """Where every tag is, in PX4's local frame: tag i = anchor + (i - anchor_id) * spacing * axis.

    Starts as a guess from the takeoff pose. Each tag fix moves the anchor to
    where that tag really is, and two different tags fix the axis too - so the
    route line comes from the floor, not from how straight the drone was placed."""

    MAX_TURN = math.radians(20)   # an axis fix bigger than this is a bad detection, not reality

    def __init__(self, start_n, start_e, yaw):
        self._lock = threading.Lock()
        self.axis = (math.cos(yaw), math.sin(yaw))
        side = body_to_ned(0.0, TAG0_SIDE_M, yaw)
        self.anchor = (start_n + HELIPAD_TO_TAG0_M * self.axis[0] + side[0],
                       start_e + HELIPAD_TO_TAG0_M * self.axis[1] + side[1])
        self.anchor_id = 0
        self.confirmed = False        # anchor is still the takeoff guess
        self.fixed = set()            # tag ids measured at least once

    def target(self, tag_id):
        with self._lock:
            k = (tag_id - self.anchor_id) * TAG_SPACING_M
            return (self.anchor[0] + k * self.axis[0], self.anchor[1] + k * self.axis[1])

    def has_fix(self, tag_id):
        with self._lock:
            return tag_id in self.fixed

    def along_side(self, n, e):
        """(metres past ID 0 along the route, metres off the line) for a point."""
        with self._lock:
            k = self.anchor_id * TAG_SPACING_M
            dn = n - (self.anchor[0] - k * self.axis[0])
            de = e - (self.anchor[1] - k * self.axis[1])
            return (dn * self.axis[0] + de * self.axis[1],
                    -dn * self.axis[1] + de * self.axis[0])

    def fix(self, tag_id, n, e):
        """A tag was measured at (n, e). Returns how far the map moved (m)."""
        predicted = self.target(tag_id)
        with self._lock:
            if self.confirmed and tag_id == self.anchor_id:
                # same tag again - average out pixel noise
                n, e = (self.anchor[0] + n) / 2.0, (self.anchor[1] + e) / 2.0
            elif self.confirmed:
                gap = (tag_id - self.anchor_id) * TAG_SPACING_M
                an, ae = (n - self.anchor[0]) / gap, (e - self.anchor[1]) / gap
                norm = math.hypot(an, ae)
                turn = math.atan2(self.axis[0] * ae - self.axis[1] * an,
                                  self.axis[0] * an + self.axis[1] * ae)
                if norm > 0 and abs(turn) < self.MAX_TURN:
                    self.axis = (an / norm, ae / norm)
                else:
                    log.warning(f"ignored axis fix from tag {tag_id}: turn {math.degrees(turn):.0f} deg")
            self.anchor, self.anchor_id, self.confirmed = (n, e), tag_id, True
            self.fixed.add(tag_id)
        return math.hypot(n - predicted[0], e - predicted[1])


class PX4RawOffboard:
    name = "PX4 Raw Offboard Demo"
    ENABLED = False

    def __init__(self, ctx, dexi, ros, route=None, flash=None):
        self.ctx = ctx
        self.dexi = dexi
        self.ros = ros
        self.route = route          # game_config.RouteProgress, shared with the scanner
        self.flash = flash          # FlashLedController - the route owns "routeState"
        for key in ("current_x", "current_y", "current_z", "current_heading",
                    "setpoint_x", "setpoint_y", "setpoint_z", "setpoint_heading",
                    "current_vx", "current_vy"):
            ctx.set(key, 0.0)
        ctx.set("current_flight_mode", None)
        ctx.set("current_armed", False)
        ctx.set("current_dist_bottom", None)
        ctx.set("pos_stamp", 0.0)
        ctx.set("position_valid", False)
        ctx.set("route_running", False)
        self._control_running = False
        self._control_thread = None
        self._control_started = 0.0
        self._route_thread = None
        self.map = None
        self._seen = set()
        self._carrot = (0.0, 0.0)
        self._blind = 0
        self._ground_z = None       # takeoff z, set only when the route took off itself
        self.climb_m = CLIMB_M
        ctx.bus.emit("climb_m", self.climb_m)
        ctx.bus.emit("ro_armed", False)
        ctx.bus.emit("ro_control", "stopped")
        ctx.bus.emit("ro_position", "waiting")
        ctx.bus.emit("ro_command", "ready")
        self._emit_tuning()

    def start(self):
        # 50 ms, not the backup's 1 s - the route closes a loop on this
        self.ros.subscribe("/fmu/out/vehicle_local_position", self._on_local_pos,
                           message_type="px4_msgs/msg/VehicleLocalPosition",
                           throttle_rate=50)
        self.ros.subscribe("/fmu/out/vehicle_odometry", self._on_odometry,
                           message_type="px4_msgs/msg/VehicleOdometry",
                           throttle_rate=50)
        self.ros.subscribe("/fmu/out/vehicle_status", self._on_status,
                           throttle_rate=200)
        self.ros.subscribe("/fmu/out/vehicle_status_v1", self._on_status,
                           throttle_rate=200)
        self.ros.subscribe("/fmu/out/failsafe_flags", self._on_failsafe_flags,
                           message_type="px4_msgs/msg/FailsafeFlags",
                           throttle_rate=200)
        self.ros.subscribe("/fmu/out/vehicle_control_mode", self._on_control_mode,
                           message_type="px4_msgs/msg/VehicleControlMode",
                           throttle_rate=200)
        self.ros.subscribe("/fmu/out/vehicle_command_ack", self._on_command_ack,
                           message_type="px4_msgs/msg/VehicleCommandAck",
                           throttle_rate=0)

    # -- subscriptions ---------------------------------------------------
    def _on_local_pos(self, payload):
        payload = payload or {}
        for axis in ("x", "y", "z", "heading", "vx", "vy"):
            value = payload.get(axis)
            if isinstance(value, (int, float)) and math.isfinite(value):
                self.ctx.set(f"current_{axis}", value)
        valid = payload.get("dist_bottom_valid")
        self.ctx.set("current_dist_bottom", payload.get("dist_bottom") if valid else None)
        position = [payload.get(axis) for axis in ("x", "y", "z")]
        if all(isinstance(value, (int, float)) and math.isfinite(value) for value in position):
            self.ctx.set("pos_stamp", time.time())
        position_valid = bool(payload.get("xy_valid", True) and payload.get("z_valid", True))
        self.ctx.set("position_valid", position_valid)
        self.ctx.bus.emit("ro_position", "valid" if position_valid else "warming up")
        for axis in ("x", "y", "z", "heading"):
            self.ctx.bus.emit(f"ro_{axis}",
                              round(self.ctx.get(f"current_{axis}") * 100) / 100)

    def _on_odometry(self, payload):
        payload = payload or {}
        position = payload.get("position") or []
        velocity = payload.get("velocity") or []
        q = payload.get("q") or []
        if len(position) < 3:
            return
        update = {"x": position[0], "y": position[1], "z": position[2]}
        if len(velocity) >= 2:
            update.update({"vx": velocity[0], "vy": velocity[1]})
        if len(q) >= 4 and all(isinstance(v, (int, float)) and math.isfinite(v) for v in q[:4]):
            w, x, y, z = q[:4]
            update["heading"] = math.atan2(2 * (w * z + x * y),
                                            1 - 2 * (y * y + z * z))
        valid = self.ctx.get("position_valid")
        update.update({"xy_valid": valid, "z_valid": valid})
        self._on_local_pos(update)

    def _on_failsafe_flags(self, payload):
        payload = payload or {}
        valid = not (payload.get("local_position_invalid", True)
                     or payload.get("local_altitude_invalid", True))
        self.ctx.set("position_valid", valid)
        self.ctx.bus.emit("ro_position", "valid" if valid else "warming up")

    def _on_status(self, payload):
        payload = payload or {}
        mode = payload.get("nav_state")
        self.ctx.set("current_flight_mode", mode)
        if payload.get("arming_state") is not None:
            self.ctx.set("current_armed", payload["arming_state"] == ARMED_STATE)
        mode_name = NAV_NAMES.get(mode, mode)
        self.ctx.bus.emit("ro_mode", mode_name)
        self.ctx.bus.emit("ro_armed", self.ctx.get("current_armed"))

    def _on_control_mode(self, payload):
        payload = payload or {}
        if payload.get("flag_armed") is not None:
            self.ctx.set("current_armed", bool(payload["flag_armed"]))
            self.ctx.bus.emit("ro_armed", self.ctx.get("current_armed"))
        if payload.get("flag_control_offboard_enabled") is not None:
            mode = OFFBOARD_NAV_STATE if payload["flag_control_offboard_enabled"] else 0
            self.ctx.set("current_flight_mode", mode)
            self.ctx.bus.emit("ro_mode", NAV_NAMES.get(mode, mode))

    def _on_command_ack(self, payload):
        payload = payload or {}
        command = payload.get("command")
        result = payload.get("result")
        names = {0: "accepted", 1: "temporarily rejected", 2: "denied",
                 3: "unsupported", 4: "failed", 5: "in progress", 6: "cancelled"}
        self._status(f"command {command}: {names.get(result, result)}")

    # -- PX4 offboard stream --------------------------------------------
    def _control_loop(self):
        while self._control_running:
            stamp = time.time_ns() // 1000
            try:
                self.ros.publish(*OFFBOARD_CONTROL_MODE, {
                    "timestamp": stamp, "position": True, "velocity": False,
                    "acceleration": False, "attitude": False, "body_rate": False,
                    "thrust_and_torque": False, "direct_actuator": False,
                })
                self.ros.publish(*TRAJECTORY_SETPOINT, {
                    "timestamp": stamp,
                    "position": [self.ctx.get("setpoint_x"),
                                 self.ctx.get("setpoint_y"),
                                 self.ctx.get("setpoint_z")],
                    "yaw": self.ctx.get("setpoint_heading"),
                })
            except Exception as exc:
                self._control_running = False
                self.ctx.bus.emit("ro_control", "error")
                self._status(f"control stream failed: {exc}")
                return
            for axis in ("x", "y", "z"):
                self.ctx.bus.emit(f"ro_sp{axis}",
                                  round(self.ctx.get(f"setpoint_{axis}") * 100) / 100)
            threading.Event().wait(1.0 / LOOP_HZ)

    def _start_control(self):
        if self._control_running:
            return
        self._pause_manager(True)
        self._init_setpoints()
        self._control_running = True
        self._control_started = time.monotonic()
        self._control_thread = threading.Thread(target=self._control_loop, daemon=True)
        self._control_thread.start()
        self.ctx.bus.emit("ro_control", "streaming")
        self._status("offboard stream started")

    def _prestream(self):
        self._start_control()
        remaining = PRESTREAM_S - (time.monotonic() - self._control_started)
        if remaining > 0:
            time.sleep(remaining)

    # -- dashboard entry points ---------------------------------------
    def start_heartbeat(self):
        self._start_control()

    def start_control_loop(self):
        self._start_control()

    def arm(self):
        self._prestream()
        self.dexi.arm()
        self._status("arm sent")
        return self._wait_for(lambda: self.ctx.get("current_armed"), MODE_WAIT_S, "arm not accepted")

    def offboard_mode(self):
        self._prestream()
        self.dexi.set_mode(1, 6)
        self._status("offboard sent")
        return self._wait_for(lambda: self.ctx.get("current_flight_mode") == OFFBOARD_NAV_STATE,
                              MODE_WAIT_S, "offboard not accepted")

    def land(self):
        self.ctx.set("route_running", False)
        self._control_running = False
        self.ctx.bus.emit("ro_control", "stopped")
        self.dexi.land()
        self._pause_manager(False)
        self._status("land sent")

    def disarm(self):
        self.ctx.set("route_running", False)
        self._control_running = False
        self.ctx.bus.emit("ro_control", "stopped")
        self.dexi.disarm()
        self._pause_manager(False)
        self._status("disarm sent")

    def takeoff(self):
        if not self.ctx.get("current_armed"):
            self._status("arm first")
            return False
        if not self.offboard_mode():
            return False
        self.ctx.set("setpoint_x", self.ctx.get("current_x"))
        self.ctx.set("setpoint_y", self.ctx.get("current_y"))
        self.ctx.set("setpoint_z", self.ctx.get("current_z") - 2)
        self.ctx.set("setpoint_heading", self.ctx.get("current_heading"))
        self._status("takeoff setpoint sent")
        return True

    def move(self, direction):
        if direction not in {"forward", "backward", "left", "right", "up", "down"}:
            return False
        if not self.ctx.get("current_armed"):
            self._status("arm first")
            return False
        if not self.offboard_mode():
            return False
        angles = {"forward": 0.0, "backward": math.pi,
                  "left": -math.pi / 2, "right": math.pi / 2}
        if direction in ("up", "down"):
            dz = -STEP_M if direction == "up" else STEP_M
            self.ctx.set("setpoint_z", self.ctx.get("current_z") + dz)
            self._status(f"nudge {direction}")
            return True
        heading = self.ctx.get("current_heading") + angles[direction]
        self.ctx.set("setpoint_x",
                     STEP_M * math.cos(heading) + self.ctx.get("current_x"))
        self.ctx.set("setpoint_y",
                     STEP_M * math.sin(heading) + self.ctx.get("current_y"))
        self._status(f"nudge {direction}")
        return True

    # -- 2026 Phase 1 route (hands-off, tag-anchored) ---------------------
    def run_route(self):
        """One press, hands-off from here: offboard, arm, climb, fly ID 0-6, land.
        Put the drone on the helipad nose-down-the-route first (toward ID 0)."""
        if self.route is None or self.ctx.get("route_running"):
            return
        self.route.reset(autonomous=True)
        self.ctx.bus.emit("route_next_id", self.route.next_id)
        self.ctx.set("route_running", True)
        self._route_thread = threading.Thread(target=self._route_loop, daemon=True)
        self._route_thread.start()

    def set_climb(self, metres):
        """Hover-height slider. Live: mid-flight it moves the height setpoint too."""
        self.climb_m = max(CLIMB_RANGE_M[0], min(CLIMB_RANGE_M[1], float(metres)))
        self.ctx.bus.emit("climb_m", self.climb_m)
        if self._ground_z is not None:
            self.ctx.set("setpoint_z", self._ground_z - self.climb_m)
        log.info(f"hover height -> {self.climb_m:.2f} m")

    def set_tuning(self, payload):
        """Live route-calibration knobs. Values reset on restart; proven settings
        still belong in the constants at the top of this file."""
        global CAM_HFOV_DEG, CAM_ROT_DEG, CAM_MIRROR, HELIPAD_TO_TAG0_M, TAG0_SIDE_M, SPEED_MS
        if not isinstance(payload, dict):
            return
        key, value = payload.get("key"), payload.get("value")
        limits = {
            "cam_hfov": (40.0, 100.0), "cam_rotation": (0, 270),
            "tag0_distance": (0.0, 5.0), "tag0_side": (-1.0, 1.0),
            "route_speed": (0.1, 1.0),
        }
        if key == "cam_mirror":
            CAM_MIRROR = bool(value)
        elif key in limits:
            low, high = limits[key]
            try:
                value = max(low, min(high, float(value)))
            except (TypeError, ValueError):
                return
            if key == "cam_rotation": value = min((0, 90, 180, 270), key=lambda angle: abs(angle - value))
            if key == "cam_hfov": CAM_HFOV_DEG = value
            if key == "cam_rotation": CAM_ROT_DEG = value
            if key == "tag0_distance": HELIPAD_TO_TAG0_M = value
            if key == "tag0_side": TAG0_SIDE_M = value
            if key == "route_speed": SPEED_MS = value
        else:
            return
        self._emit_tuning()

    def _emit_tuning(self):
        values = {
            "cam_hfov": CAM_HFOV_DEG, "cam_rotation": CAM_ROT_DEG,
            "cam_mirror": CAM_MIRROR, "tag0_distance": HELIPAD_TO_TAG0_M,
            "tag0_side": TAG0_SIDE_M, "route_speed": SPEED_MS,
        }
        for key, value in values.items():
            self.ctx.bus.emit(f"tune_{key}", value)

    def stop_route(self):
        """Stops steering; the last setpoint stays, so it just hovers in offboard."""
        if self.ctx.get("route_running"):
            log.info("route stopped from dashboard - hovering on the last setpoint")
        self.ctx.set("route_running", False)
        if self.route is not None:
            self.route.mark_manual()

    def on_tags(self, payload):
        """Vision frames (via the AprilTag scanner). Any route tag in view counts as
        'seen'; only slow frames are trusted to move the map."""
        route_map = self.map
        if route_map is None or not self.ctx.get("route_running"):
            return
        payload = payload or {}
        width, height_px = payload.get("w"), payload.get("h")
        if not width or not height_px:
            return      # the Pi's own detection topic carries no frame size
        c = self.ctx
        is_slow = math.hypot(c.get("current_vx"), c.get("current_vy")) < MEASURE_SPEED_MS
        for det in payload.get("detections") or []:
            tag_id = det.get("id")
            if tag_id not in ROUTE_COLOR_BY_ID or not det.get("bbox"):
                continue
            self._seen.add(tag_id)
            if not is_slow:
                continue
            x, y, w, h = det["bbox"]
            fwd, right = tag_offset_body(x + w / 2.0, y + h / 2.0, width, height_px, self._altitude())
            dn, de = body_to_ned(fwd, right, c.get("current_heading"))
            moved = route_map.fix(tag_id, c.get("current_x") + dn, c.get("current_y") + de)
            if moved > 0.05:        # only log real corrections, not pixel jitter
                log.info(f"fix tag {tag_id}: map moved {moved * 100:.0f} cm")

    # -- route internals --------------------------------------------------
    def _route_loop(self):
        try:
            self._fly_route()
        except Exception as exc:        # a bug mid-air has to end in a landing, not a frozen setpoint
            log.warning(f"route crashed ({type(exc).__name__}: {exc}) - landing")
            self.land()
        self.ctx.set("route_running", False)
        self._state("idle")

    def _fly_route(self):
        c = self.ctx
        self._seen, self._blind = set(), 0
        self._led("black")
        self._state("offboard")

        # 1. stream setpoints, arm, then offboard once optical flow is awake
        was_armed = c.get("current_armed")
        if not was_armed:
            if not self.arm():
                log.warning("PX4 never armed - route not started")
                self.stop()
                return
        if not self.offboard_mode():
            log.warning("PX4 never went offboard - route not started")
            if not was_armed:
                self.dexi.disarm()
            self.stop()
            return

        # 2. climb straight up, nose held where it was placed
        yaw = c.get("current_heading")
        self.map = RouteMap(c.get("current_x"), c.get("current_y"), yaw)
        self._carrot = (c.get("current_x"), c.get("current_y"))
        self._ground_z = None if was_armed else c.get("current_z")
        climb_z = c.get("current_z") - (0.0 if was_armed else self.climb_m)
        c.set("setpoint_z", climb_z)
        c.set("setpoint_heading", yaw)
        self._state("climb")
        if not self._wait(lambda: abs(c.get("current_z") - climb_z) < 0.15, CLIMB_WAIT_S):
            return self._abort("never reached hover height")
        log.info(f"hovering at z {climb_z:.2f}, heading {math.degrees(yaw):.0f} deg - route start")

        # 3. the tags, in order (5.3.6)
        for tag_id in ROUTE_ORDER:
            if not self._fly_to_tag(tag_id):
                if c.get("route_running"):
                    self._abort(f"lost at tag {tag_id}")
                return

        # 4. magenta is lit - land hands-off (PX4 land holds xy on optical flow)
        self._state("land")
        time.sleep(LAND_LED_S)
        log.info("route complete - landing on ID 6")
        self.land()

    def _fly_to_tag(self, tag_id):
        """SEEK -> (SEARCH) -> CENTER one tag. False = give up (caller lands)."""
        route_map = self.map
        self._state(f"seek {tag_id}")
        parked_at = None
        while tag_id not in self._seen:
            if not self._tick():
                return False
            target = route_map.target(tag_id)
            self._carrot_to(target)
            if self._carrot == target and self._dist(target) < CENTER_TOL_M:
                parked_at = parked_at or time.time()
                if time.time() - parked_at > SEARCH_WAIT_S:
                    break
            else:
                parked_at = None

        if tag_id not in self._seen and not self._search(tag_id):
            if not self.ctx.get("route_running"):
                return False
            if self._blind >= MAX_BLIND_TAGS or not route_map.confirmed:
                return False
            self._blind += 1
            log.warning(f"tag {tag_id} never seen - passing it on the map's prediction")
            self._checkpoint(tag_id)
            return True

        self._checkpoint(tag_id)
        self._state(f"center {tag_id}")
        started = time.time()
        while self._tick():
            target = route_map.target(tag_id)
            self._carrot_to(target)
            if route_map.has_fix(tag_id) and self._dist(target) < CENTER_TOL_M:
                return True
            if time.time() - started > CENTER_TIMEOUT_S:
                log.info(f"tag {tag_id}: centre timed out, LED is on - moving on")
                return True
        return False

    def _search(self, tag_id):
        """Box around where the tag should be: right, left, back, forward."""
        route_map = self.map
        self._state(f"search {tag_id}")
        log.info(f"tag {tag_id} not under the prediction - searching")
        for along, side in ((0, 1), (0, -1), (-1, 0), (1, 0)):
            held_since = None
            while tag_id not in self._seen:
                if not self._tick():
                    return False
                base = route_map.target(tag_id)
                ax, ay = route_map.axis
                corner = (base[0] + SEARCH_STEP_M * (along * ax - side * ay),
                          base[1] + SEARCH_STEP_M * (along * ay + side * ax))
                self._carrot_to(corner)
                if self._carrot != corner:
                    continue
                held_since = held_since or time.time()
                if time.time() - held_since > SEARCH_HOLD_S:
                    break
            if tag_id in self._seen:
                return True
        return False

    def _tick(self):
        """One route step. False = stop steering (stopped, or aborted into a landing)."""
        time.sleep(TICK_S)
        c = self.ctx
        if not c.get("route_running"):
            return False
        if time.time() - c.get("pos_stamp") > POS_STALE_S:
            return self._abort("position went stale")
        along, side = self.map.along_side(c.get("current_x"), c.get("current_y"))
        if abs(side) > MAX_LATERAL_M:
            return self._abort(f"{side:.2f} m off the route line")
        if along > ROUTE_ORDER[-1] * TAG_SPACING_M + 1.0 or along < -(HELIPAD_TO_TAG0_M + 1.0):
            return self._abort(f"{along:.2f} m along the route - outside the field")
        return True

    def _abort(self, why):
        log.warning(f"route abort: {why} - landing")
        self.land()
        return False

    def _carrot_to(self, target):
        """Walk the setpoint toward target at SPEED_MS. PX4 alone would sprint at
        MPC_XY_VEL_MAX the moment a far setpoint showed up."""
        step = SPEED_MS * TICK_S
        dn, de = target[0] - self._carrot[0], target[1] - self._carrot[1]
        dist = math.hypot(dn, de)
        self._carrot = target if dist <= step else (self._carrot[0] + dn / dist * step,
                                                    self._carrot[1] + de / dist * step)
        self.ctx.set("setpoint_x", self._carrot[0])
        self.ctx.set("setpoint_y", self._carrot[1])

    def _dist(self, point):
        return math.hypot(point[0] - self.ctx.get("current_x"), point[1] - self.ctx.get("current_y"))

    def _altitude(self):
        """Camera height above the floor tags. Rangefinder first; local z is
        relative to the helipad top, so fall back to that plus the tower."""
        dist_bottom = self.ctx.get("current_dist_bottom")
        if dist_bottom and dist_bottom > 0.1:
            return dist_bottom
        return -self.ctx.get("current_z") + TOWER_H_M

    def _checkpoint(self, tag_id):
        color = ROUTE_COLOR_BY_ID[tag_id]
        self._led(color)
        if self.route is not None:
            self.route.advance(tag_id)
            self.ctx.bus.emit("route_next_id", self.route.next_id)
        log.info(f"checkpoint ID {tag_id} -> {color}")

    def _led(self, color):
        if self.flash is not None:
            self.flash.set_external("routeState", color)

    def _state(self, text):
        self.ctx.bus.emit("route_state", text)

    def _status(self, text):
        log.info(text)
        self.ctx.bus.emit("ro_command", text)

    def _wait_for(self, is_ready, timeout, failure):
        deadline = time.time() + timeout
        while not is_ready():
            if time.time() > deadline:
                self._status(failure)
                return False
            time.sleep(0.05)
        return True

    def _wait(self, is_ready, timeout):
        deadline = time.time() + timeout
        while not is_ready():
            if time.time() > deadline or not self.ctx.get("route_running"):
                return False
            time.sleep(TICK_S)
        return True

    # -- helpers -------------------------------------------------------
    def _init_setpoints(self):
        for axis in ("x", "y", "z", "heading"):
            self.ctx.set(f"setpoint_{axis}", self.ctx.get(f"current_{axis}"))

    def _pause_manager(self, paused):
        # The stock DEXI manager owns these same setpoint topics. Pause it while
        # this route owns them, or two valid controllers can fight each other.
        for _ in range(3):
            self.ros.publish(*PAUSE_MANAGER, {"data": bool(paused)})
            time.sleep(0.05)

    def stop(self):
        self._control_running = False
        self._pause_manager(False)
        self.ctx.bus.emit("ro_control", "stopped")
        self.ctx.set("route_running", False)
