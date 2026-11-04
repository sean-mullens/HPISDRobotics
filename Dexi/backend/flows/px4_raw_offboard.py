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
  CENTER  tag seen -> settle over it (Settle gate), then LED on; slow frames re-anchor the map
  SEARCH  parked on the prediction and nothing in view -> small box around it
  blind   still nothing -> land (MAX_BLIND_TAGS = 0: unseen tags never count)

After ID 6 (magenta already lit) it lands. Anything weird - off the line,
past the end, stale position, a crash in this code - lands too. Rule 5.3.7
means flying past a missed tag scores nothing, so it never pushes on blindly.

Flow variables preserved: current_x/y/z, current_heading, current_flight_mode,
setpoint_x/y/z, setpoint_heading.
"""
import math
import threading
import time
from collections import deque
from functools import wraps

from flows.game_config import ROUTE_COLOR_BY_ID, ROUTE_ORDER, TAG_SPACING_M
from logsetup import get_logger

log = get_logger("route")

# ------==== [ROUTE SETTINGS] ====------  tune on the practice line, not here
CLIMB_M = 1.5                 # starting hover height above the helipad top (the floor is TOWER_H_M further down). dashboard slider overrides it
CLIMB_RANGE_M = (0.2, 3.0)    # slider limits - the top one is the ceiling guard. 3.0 = _project_tag's altitude limit (tags ~20 px)
TOWER_H_M = 0.0               # helipad top above the floor, off the OnShape CAD. only used if the rangefinder is invalid
HELIPAD_TO_TAG0_M = 1.5       # takeoff -> first route tag along the route (CAD). a first guess only, the tag itself corrects it
ROUTE_TAGS = list(ROUTE_ORDER) # tags flown, in order. debug page "route" box: practice with what's on the floor (e.g. 0,5)
TAG_GAP_M = TAG_SPACING_M      # between neighbouring ROUTE_TAGS, centre to centre. game: 59" (manual Fig. 56)
TAG_GAP_RANGE_M = (0.3, 2.0)   # under MAX_SEGMENT_M with room for a search
TAG0_SIDE_M = 0.0             # ID 0 sideways from takeoff, + = drone's right. keep under MAX_LATERAL_M
SPEED_MS = 0.4                # carrot speed. raise once 10/10 runs land clean
MEASURE_SPEED_MS = 0.25       # only trust a tag fix below this - faster means a tilted camera + frame lag
CENTER_TOL_M = 0.15           # close enough over a tag to move on
SEARCH_WAIT_S = 1.5           # parked on a prediction with nothing in view this long -> search
SEARCH_STEP_M = 0.3           # search box half-size
SEARCH_HOLD_S = 1.2           # dwell at each search corner
MAX_BLIND_TAGS = 0            # tags we may pass on prediction alone. 0 = every checkpoint has to be seen and settled
MAX_LATERAL_M = 0.8           # further than this off the route line -> land
ENVELOPE_GROWTH = 0.10        # takeoff-line envelope widens this much per metre flown: optical-flow drift + a
                              # few degrees of placement error. place the drone square to the line (within ~3 deg)
POS_STALE_S = 1.0             # no position message this long -> land
STATUS_STALE_S = 1.5          # PX4 sends status/control mode/failsafe flags at 2 Hz and land_detected at 1 Hz (plus on
                              # change): survive one lost best-effort packet. pose (20 Hz) keeps POS_STALE_S
CAM_HFOV_DEG = 62.2           # Pi Cam V2 spec. check: hfov = 2*atan(frame_w * 0.152 / (2 * tag_px * height))
CAM_ROT_DEG = 0               # which way image-up points, clockwise from the nose (0/90/180/270). 2026-10-05 17:08 hover at 180:
                              # 87% of pushes toward the tag moved it further away, both axes. carry tests can't judge
                              # this - PX4 holds its estimate while disarmed (the 10-03 "180" came from one)
CAM_MIRROR = False            # flip if the walk test has left/right backwards
TAG_SIZE_M = 0.127            # printed tag's black square edge. tags are their own ruler: metres = pixels * this / side px.
                              # measured 0.127 (5 in) on the printed tags, 2026-10-05
# --------------------------------------

OFFBOARD_NAV_STATE = 14
ARMED_STATE = 2
NAV_NAMES = {
    0: "manual", 1: "altitude", 2: "position", 3: "mission", 4: "hold",
    5: "return", 10: "acro", 12: "descend", 13: "terminated", 14: "offboard",
    15: "stabilized", 17: "takeoff", 18: "land", 20: "precision land", 21: "orbit",
}
NUDGE_XY_M = 0.10
NUDGE_Z_M = 0.05
HOVER_TAG_ID = 0              # hover test holds over this AprilTag
HOVER_TAG_TIMEOUT_S = 2.0
HOVER_TIME_S = 60.0           # hover test holds this long once settled over the tag, then lands. 0 = hold until Land. debug slider overrides it
HOVER_TIME_RANGE_S = (0, 300) # slider limits - 5 min, about a battery
HOVER_MAX_CORRECTION_M = 0.50
HOVER_LEASH_M = 0.30          # hover setpoint never further than this from the drone - a bad reading can't fling it
HOVER_WRONG_WAY_M = 0.10      # tag error grew this much over HOVER_WRONG_WAY_S while pushing toward it -> land
HOVER_WRONG_WAY_S = 1.5
YAW_STEP_DEG = 3.0            # yaw sent to PX4 is never more than this off the current heading: slow, small turns only
HOVER_SPEED_MS = 0.20         # cap on how fast the hover setpoint may move - also what keeps it stable when PX4
                              # under-reads motion (10-05: ~10 cm seen while the floor slid 30+)
# ------==== [STABILITY CHECKS] ====------  provisional, from STABILITY_PLAN.md
TILT_LIMIT_DEG = 20.0         # roll/pitch past this in flight -> land
LEVEL_WARN_DEG = 1.5          # sitting on the ground tilted more than this = level calibration off -> warn at arm.
                              # 10-05: +2.5 deg roll at both headings, ~0.4 m/s^2 sideways push off the floor
RATE_TOL_DEG = 8.0            # body rates under this to count as settled
YAW_TOL_DEG = 5.0             # heading within this of the held yaw to count as settled
SETTLE_SPEED_MS = 0.10        # PX4 and camera speed both under this to count as settled
CENTER_IN_M = 0.10            # tag error to start settling
CENTER_OUT_M = 0.15           # tag error that drops back to centering (hysteresis)
SETTLE_S = 1.0                # every settle check true this long, continuously
CENTER_S = 15.0               # never settled over a tag this long -> land, never skip it
ACQUIRE_HITS = 3              # fresh detections in a row before trusting a tag
VISION_AGE_S = 0.75           # tag fix older than this is stale (laptop vision over wifi)
TAKEOFF_VZ_MS = 0.10          # climb only counts as done once vertical speed settles too
LAND_CONFIRM_S = 3.0          # PX4 has this long to leave offboard after a land command
GROUND_VZ_MAX_MS = 0.08       # PX4 vertical speed on the ground above this = drifting height estimate, won't arm
LANDED_HEIGHT_M = 0.15        # disarm only within this of the arming height
NUDGE_LIMIT_M = 0.25          # hover nudges can't offset the hold further than this from the tag
# --------------------------------------
LOOP_HZ = 20.0
# Height is PX4's: with EKF2_BARO_CTRL=0 + EKF2_HGT_REF=range it tracked the rangefinder within a few cm
# (Nov 2 18:15/18:18). Baro on, prop wash ran it 2 m off in 4 s (18:35, 18:43) and nothing laptop-side
# could hold height on top of that. The laptop only logs measured height next to PX4's.
PX4_HEIGHT_WARN_M = 0.5       # PX4's height and the rangefinder disagree this much...
PX4_HEIGHT_BAD_S = 1.0        # ...for this long in a hover -> land: its estimate is drifting (baro on did 1-3 m, Nov 2)
# Nov 2 18:24: PX4's height estimate died at liftoff (range dropped, baro off -> fake_hgt), it thought
# it was falling 3 m/s, Descend failsafe added thrust and it shot up. Land is blind with no estimate.
# Still within this of the pad when the estimate goes invalid or PX4 falls back to a fake height
# -> cut the motors: a short drop beats a flyaway
LIFTOFF_KILL_M = 0.5
LOCK_WAIT_LOG_S = 0.15        # log any wait for the controller lock longer than this
POSE_STALL_LOG_S = 0.30       # log odometry arriving this late / handled this late
RESET_GRACE_S = 0.5           # odometry and local_position arrive separately - local_position's reset deltas get this long
RESET_KEYS = ("heading_reset_counter", "vxy_reset_counter", "vz_reset_counter", "xy_reset_counter", "z_reset_counter")
TICK_S = 1.0 / LOOP_HZ        # route loop period (the self-check shrinks it)
MODE_WAIT_S = 3.0             # PX4 has this long to accept offboard / arming
PRESTREAM_S = 1.0             # PX4 requires a healthy stream before accepting offboard
CLIMB_WAIT_S = 12.0           # Nov 2 18:01: liftoff ~3 s + 1.5 m climb; 8 s timed out mid-climb
RANGE_AGE_S = 0.5             # rangefinder reading older than this -> fall back to height above the start
TOPIC_REPORT_S = 2.0          # how often the live-topic rates go to the debug page
LAND_LED_S = 0.5              # magenta has to be lit BEFORE touchdown - give the ring a beat
NAV_STALE_S = 0.75            # navigation worker stalled while the publisher is alive
TRANSIT_TIMEOUT_S = 15.0      # includes approach; reaching the predicted point is not required
SEARCH_TIMEOUT_S = 10.0
MAX_SEGMENT_M = 2.5
MAP_FIX_MAX_M = 0.60          # reject the whole fix, not just its rotation
# Nov 3 16:33: tag 0 sat 0.7 m BEHIND the takeoff spot, 2.2 m from the 1.5 m-ahead guess. The 0.6 m gate threw the
# real tag away and the drone flew off along its nose. The first route tag replaces the guess within this:
MAP_FIRST_FIX_MAX_M = 3.0
ENVELOPE_BEHIND_M = 1.5       # fixed envelope reaches this far behind takeoff - room for a tag 0 placed behind the pad
# Nov 3 16:47: gap set 1.4 m, real gaps 1.6-1.9 m (video + PX4). 25% threw tag 4 away 60+ times while it sat in
# view -> "lost at tag 4". A tag ID seen 3x in a row in one place is solid - the spacing only has to be plausible,
# and the measured gap replaces the typed one for the next prediction
MAP_SPACING_ERROR = 0.50
GROUND_TILT_DEG = 5.0
CAPTURE_POSE_MAX_S = 0.15     # reject fixes without nearby, same-frame telemetry

INDOOR_NORMAL_FLAGS = {         # always up indoors and harmless for offboard: no GPS, no home, no QGC, no mission
    "global_position_invalid", "home_position_invalid", "gcs_connection_lost", "auto_mission_missing"}

OFFBOARD_CONTROL_MODE = ("/fmu/in/offboard_control_mode",
                         "px4_msgs/msg/OffboardControlMode")
TRAJECTORY_SETPOINT = ("/fmu/in/trajectory_setpoint",
                       "px4_msgs/msg/TrajectorySetpoint")

def locked(action):
    """Short state changes cannot straddle a flight publication or cancellation."""
    @wraps(action)
    def call(self, *args, **kwargs):
        t0 = time.monotonic()
        with self._command_lock:
            waited = time.monotonic() - t0
            if waited > LOCK_WAIT_LOG_S:   # whoever holds it is blocking poses, vision and the hover loop
                log.warning(f"slow controller lock: {action.__name__} waited {waited * 1000:.0f} ms (last holder {self._lock_holder})")
            outer, self._lock_holder = self._lock_holder, action.__name__
            try:
                return action(self, *args, **kwargs)
            finally:
                self._lock_holder = outer
    return call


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


def ned_to_image(north, east, yaw):
    """Inverse of body_to_ned + tag_offset_body: a NED direction -> (right, down)
    in camera pixels, same CAM_ROT/CAM_MIRROR. Overlay arrows use it, so a PX4
    velocity arrow pointing away from where the drone really moves on screen
    means the camera settings (or a sign) are wrong."""
    fwd = north * math.cos(yaw) + east * math.sin(yaw)
    right = -north * math.sin(yaw) + east * math.cos(yaw)
    rot = math.radians(CAM_ROT_DEG)
    img_up = fwd * math.cos(rot) + right * math.sin(rot)
    img_right = -fwd * math.sin(rot) + right * math.cos(rot)
    if CAM_MIRROR:
        img_right = -img_right
    return img_right, -img_up


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


class Settle:
    """Tag-relative settle gate for one tag. observe() takes fixes (tag minus
    drone, NED metres); check() is True only once every settle condition has
    held for SETTLE_S without a break. Pure - no ROS, no threads."""

    def __init__(self, yaw_hold):
        self.yaw_hold = yaw_hold
        self.last = None            # (error, stamp) of the newest accepted fix
        self.speed = None           # filtered drone speed relative to the tag
        self.hits = 0
        self.centered = False
        self.since = None
        self.why = "no tag yet"

    def observe(self, error, stamp):
        if not all(isinstance(v, (int, float)) and math.isfinite(v) for v in (*error, stamp)):
            return False
        last = self.last
        if last and stamp <= last[1]:
            return False            # duplicate or out-of-order frame
        if last and stamp - last[1] <= VISION_AGE_S:
            dt = stamp - last[1]
            measured = tuple(-(error[i] - last[0][i]) / dt for i in range(2))
            alpha = dt / (0.15 + dt)
            self.speed = measured if self.speed is None else tuple(
                (1 - alpha) * self.speed[i] + alpha * measured[i] for i in range(2))
            self.hits += 1
        else:
            self.speed, self.hits = None, 1
            self.since = None
        self.last = (tuple(error), stamp)
        return True

    def fresh(self, now):
        return self.last is not None and 0 <= now - self.last[1] <= VISION_AGE_S and self.hits >= ACQUIRE_HITS

    def check(self, now, velocity, rates, roll, pitch, yaw, offset=(0.0, 0.0)):
        failed = self._failed(now, velocity, rates, roll, pitch, yaw, offset)
        self.why = failed or "settled"
        if failed:
            self.since = None
            return False
        if self.since is None:
            self.since = now
        return now - self.since >= SETTLE_S

    def _failed(self, now, velocity, rates, roll, pitch, yaw, offset):
        if not self.fresh(now):
            return "tag not fresh"
        radius = math.hypot(self.last[0][0] + offset[0], self.last[0][1] + offset[1])
        if radius > CENTER_OUT_M:
            self.centered = False
        elif radius <= CENTER_IN_M:
            self.centered = True
        if not self.centered or radius > CENTER_IN_M:
            return f"centering {radius * 100:.0f} cm"
        if self.speed is None or math.hypot(*self.speed) >= SETTLE_SPEED_MS:
            return "camera sees drift"
        if math.hypot(*velocity) >= SETTLE_SPEED_MS:
            return "PX4 reports drift"
        if abs(wrap(yaw - self.yaw_hold)) >= math.radians(YAW_TOL_DEG):
            return "heading off"
        if max(abs(v) for v in rates) >= math.radians(RATE_TOL_DEG):
            return "rotating"
        if max(abs(roll), abs(pitch)) >= math.radians(TILT_LIMIT_DEG):
            return "tilted"
        return None


class RouteMap:
    """Where every route tag is, in PX4's local frame: k-th tag = anchor + (k - anchor's k) * gap * axis.

    Starts as a guess from the takeoff pose. Each tag fix moves the anchor to
    where that tag really is, and two different tags fix the axis too - so the
    route line comes from the floor, not from how straight the drone was placed."""

    MAX_TURN = math.radians(20)   # an axis fix bigger than this is a bad detection, not reality

    def __init__(self, start_n, start_e, yaw, order=None, gap=None):
        self._lock = threading.Lock()
        self.order, self.gap = list(order or ROUTE_TAGS), gap or TAG_GAP_M     # frozen for the flight
        self.axis = (math.cos(yaw), math.sin(yaw))
        side = body_to_ned(0.0, TAG0_SIDE_M, yaw)
        self.anchor = (start_n + HELIPAD_TO_TAG0_M * self.axis[0] + side[0],
                       start_e + HELIPAD_TO_TAG0_M * self.axis[1] + side[1])
        self.anchor_id = self.order[0]
        self.confirmed = False        # anchor is still the takeoff guess
        self.fixed = set()            # tag ids measured at least once
        self.rejected = ""            # why the last fix was refused - for the log

    @property
    def length(self):
        return (len(self.order) - 1) * self.gap

    def _along(self, tag_id):
        return self.order.index(tag_id) * self.gap

    def target(self, tag_id):
        with self._lock:
            k = self._along(tag_id) - self._along(self.anchor_id)
            return (self.anchor[0] + k * self.axis[0], self.anchor[1] + k * self.axis[1])

    def has_fix(self, tag_id):
        with self._lock:
            return tag_id in self.fixed

    def along_side(self, n, e):
        """(metres past the first route tag, metres off the line) for a point."""
        with self._lock:
            k = self._along(self.anchor_id)
            dn = n - (self.anchor[0] - k * self.axis[0])
            de = e - (self.anchor[1] - k * self.axis[1])
            return (dn * self.axis[0] + de * self.axis[1],
                    -dn * self.axis[1] + de * self.axis[0])

    def shift(self, dn, de):
        """PX4 estimate reset moved the frame by (dn, de)."""
        with self._lock:
            self.anchor = (self.anchor[0] + dn, self.anchor[1] + de)

    def fix(self, tag_id, n, e):
        """A tag was measured at (n, e). Returns how far the map moved (m), None if rejected."""
        if tag_id not in self.order:
            return None
        predicted = self.target(tag_id)
        with self._lock:
            off = math.hypot(n - predicted[0], e - predicted[1]) if all(math.isfinite(v) for v in (n, e)) else math.inf
            first = not self.confirmed and tag_id == self.order[0]     # the takeoff guess vs the real thing: the tag wins
            if off > (MAP_FIRST_FIX_MAX_M if first else MAP_FIX_MAX_M):
                self.rejected = f"{off:.1f} m from where the map expects it"
                return None
            if self.confirmed and tag_id == self.anchor_id:
                # same tag again - average out pixel noise
                n, e = (self.anchor[0] + n) / 2.0, (self.anchor[1] + e) / 2.0
            elif self.confirmed:
                gap = self._along(tag_id) - self._along(self.anchor_id)
                an, ae = (n - self.anchor[0]) / gap, (e - self.anchor[1]) / gap
                norm = math.hypot(an, ae)
                turn = math.atan2(self.axis[0] * ae - self.axis[1] * an,
                                  self.axis[0] * an + self.axis[1] * ae)
                if abs(norm - 1.0) <= MAP_SPACING_ERROR and abs(turn) < self.MAX_TURN:
                    self.axis = (an / norm, ae / norm)
                    self.gap *= norm          # what the floor says, not what was typed - next tag predicts better
                else:
                    log.warning(f"ignored axis fix from tag {tag_id}: turn {math.degrees(turn):.0f} deg")
                    self.rejected = f"spacing {norm * gap:.2f} m vs {gap:.2f} m set, or turn {math.degrees(turn):.0f} deg"
                    return None
            self.anchor, self.anchor_id, self.confirmed = (n, e), tag_id, True
            self.fixed.add(tag_id)
        return math.hypot(n - predicted[0], e - predicted[1])


class PX4RawOffboard:
    name = "PX4 Raw Offboard Demo"
    ENABLED = False

    def __init__(self, ctx, dexi, ros, route=None, flash=None, enabled=True):
        self.ctx = ctx
        self.enabled = enabled
        self.dexi = dexi
        self.ros = ros
        self.route = route          # game_config.RouteProgress, shared with the scanner
        self.flash = flash          # FlashLedController - the route owns "routeState"
        for key in ("current_x", "current_y", "current_z", "current_heading",
                    "setpoint_x", "setpoint_y", "setpoint_z", "setpoint_heading",
                    "current_vx", "current_vy", "current_vz", "current_roll", "current_pitch"):
            ctx.set(key, 0.0)
        ctx.set("current_rates", (0.0, 0.0, 0.0))
        ctx.set("reset_count", 0)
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
        self._hover_thread = None
        self._hover_running = False
        self._hover_offset = (0.0, 0.0)
        self._fixes = {}            # tag id -> ((north, east) tag minus drone, monotonic stamp)
        self._settle = None         # Settle gate for the tag being held
        self._offboard_seen = False # offboard confirmed this flight - leaving it = pilot took over
        self._reset_hold = None     # odometry reset_counter we've accounted for (start value + re-anchored resets)
        self._lpos_resets = None    # newest local_position reset counters (RESET_KEYS order)
        self._climbing = False      # hover/route climb from the pad in progress
        self._valid_agl = None      # height above the pad last time PX4's estimate was valid
        self._agl_meas = None       # (metres, source, monotonic) last measured height above the pad
        self._height_off = None     # (metres PX4 minus rangefinder, monotonic since) while they disagree
        self._reset_error = None    # a reset this flight that can't be re-anchored (heading, several at once)
        self._reset_mismatch = None # when odometry first showed a reset local_position hasn't explained yet
        self._arm_z = None          # z when armed on the ground - disarm only near it
        self._action_lock = threading.RLock()
        self._command_lock = threading.RLock()
        self._lock_holder = "-"     # outermost @locked function holding _command_lock, for stall logs
        self._pose_arrived = None   # when the previous odometry message reached the laptop
        self._generation = 0
        self._worker = threading.local()
        self._sample_stamps = {}
        self._health = {}
        self._nav_stamp = 0.0
        self._navigation_started = False
        self._flight_origin = None
        self._camera_info = None
        self._map_hits = {}
        self._capture_poses = deque(maxlen=200)  # stamp, reset, x/y/z, velocity, roll/pitch/yaw
        self._floor_z = None        # z on the ground when the stream started - height reference without a rangefinder
        self._range = None          # (metres, monotonic) from /fmu/out/distance_sensor
        self._tag_alt = None        # (metres, monotonic) camera height measured off the tag's pixel size
        self._last_fix = None       # newest tag sighting, for the debug readout + recorder
        self._msg_counts = {}       # /fmu/out topic -> messages since the last rate report
        self._noted = {}            # last logged value per watched key, so the log shows changes only
        self._aiding = ""           # estimator aiding sources (cs_* flags), e.g. "opt_flow rng_hgt"
        self.map = None
        self._seen = set()
        self._carrot = (0.0, 0.0)
        self._blind = 0
        self._ground_z = None       # takeoff z, set only when the route took off itself
        self.climb_m = CLIMB_M
        ctx.bus.emit("climb_m", self.climb_m)
        self.hover_s = HOVER_TIME_S
        ctx.bus.emit("hover_s", self.hover_s)
        ctx.bus.emit("ro_armed", False)
        ctx.bus.emit("ro_control", "stopped")
        ctx.bus.emit("ro_position", "waiting")
        ctx.bus.emit("ro_command", "ready")
        self._emit_tuning()

    def start(self):
        # 50 ms, not the backup's 1 s - the route closes a loop on this.
        # distance_sensor / estimator_status_flags may not be bridged on every
        # image; the topic report below says which ones actually arrive.
        for topic, callback, mtype, throttle in (
                ("vehicle_local_position", self._on_local_pos, "VehicleLocalPosition", 50),
                ("vehicle_odometry", self._on_odometry, "VehicleOdometry", 50),
                ("vehicle_status", self._on_status, "", 200),
                ("vehicle_status_v1", self._on_status, "", 200),
                ("failsafe_flags", self._on_failsafe_flags, "FailsafeFlags", 200),
                ("vehicle_control_mode", self._on_control_mode, "VehicleControlMode", 200),
                ("vehicle_land_detected", self._on_landed, "VehicleLandDetected", 100),
                ("vehicle_command_ack", self._on_command_ack, "VehicleCommandAck", 0),
                ("distance_sensor", self._on_distance, "DistanceSensor", 50),
                ("estimator_status_flags", self._on_estimator_flags, "EstimatorStatusFlags", 200)):
            self.ros.subscribe(f"/fmu/out/{topic}", self._counted(topic, callback),
                               message_type=f"px4_msgs/msg/{mtype}" if mtype else "",
                               throttle_rate=throttle)
        threading.Thread(target=self._topic_report, daemon=True).start()
        self.ros.subscribe("/cam0/camera_info", self._on_camera_info, message_type="sensor_msgs/msg/CameraInfo")

    def _counted(self, topic, callback):
        def counted(payload):
            self._msg_counts[topic] = self._msg_counts.get(topic, 0) + 1
            callback(payload)
        return counted

    def _topic_report(self):
        """Which PX4 topics really arrive, and how fast. A silent one explains a
        lot: no distance_sensor = no real height, no odometry = no position."""
        while True:
            time.sleep(TOPIC_REPORT_S)
            counts, self._msg_counts = self._msg_counts, {}
            rates = {name: n / TOPIC_REPORT_S for name, n in counts.items()}
            self.ctx.bus.emit("ro_topics", " · ".join(
                f"{name.replace('vehicle_', '')} {rate:.0f}" for name, rate in sorted(rates.items())) or "none")
            self._note("live PX4 topics", ", ".join(sorted(rates)) or "none")
            live = "vehicle_odometry" in rates or "vehicle_local_position" in rates
            self._note("PX4 position telemetry", "live" if live else "SILENT - rosbridge/Wi-Fi stalled or PX4 bridge down")

    def _note(self, key, value):
        """Log a watched value only when it changes - keeps log.txt a timeline, not a flood."""
        if self._noted.get(key) != value:
            self._noted[key] = value
            log.info(f"{key}: {value}")

    # -- subscriptions ---------------------------------------------------
    def _sample(self, key, payload):
        if not isinstance(payload, dict):
            return False
        stamp = payload.get("_sample_time")
        now = time.monotonic()
        if not isinstance(stamp, (int, float)) or not math.isfinite(stamp):
            return False
        if not 0 <= now - stamp <= POS_STALE_S or stamp <= self._sample_stamps.get(key, -math.inf):
            return False
        self._sample_stamps[key] = stamp
        return True

    @locked
    def _on_local_pos(self, payload):
        # odometry owns pose; local position contributes range only.
        payload = payload or {}
        if not self._sample("local_range", payload):
            return
        self._track_resets(payload)
        distance = payload.get("dist_bottom")
        if payload.get("dist_bottom_valid") and isinstance(distance, (int, float)) and math.isfinite(distance) and distance > 0:
            self._range = (distance, payload["_sample_time"])
            self._measure_agl(distance, payload["_sample_time"], "range")

    def _track_resets(self, payload):
        """PX4 resets its estimate on purpose - e.g. the moment optical flow starts fusing just
        after liftoff (Nov 2: every hover test landed 0.1 s after opt_flow came in, resets 58 -> 59).
        It publishes how far the estimate jumped; move everything we hold in its frame by the same
        amount and the drone keeps holding the same physical spot."""
        counts = tuple(payload.get(k) for k in RESET_KEYS)
        if not all(type(v) is int and 0 <= v <= 255 for v in counts):
            return
        last, self._lpos_resets = self._lpos_resets, counts
        if last is None or last == counts or not self._control_running:
            return
        step = [(new - old) % 256 for new, old in zip(counts, last)]
        dxy, dz = payload.get("delta_xy"), payload.get("delta_z")
        finite = lambda v: type(v) in (int, float) and math.isfinite(v)
        if step[0]:
            self._reset_error = "estimator heading reset - hold frame rotated"
        elif step[3] > 1 or step[4] > 1:
            self._reset_error = "several estimator resets at once - can't re-anchor"
        elif (step[3] and not (isinstance(dxy, (list, tuple)) and len(dxy) == 2 and all(map(finite, dxy)))) or (step[4] and not finite(dz)):
            self._reset_error = "estimator reset without a usable delta"
        else:
            dn, de = (dxy[0], dxy[1]) if step[3] else (0.0, 0.0)
            self._shift_frame(dn, de, dz if step[4] else 0.0)
            if self._reset_hold is not None:   # odometry's counter is the sum of these five (EKF2.cpp, v1.14-main)
                self._reset_hold = (self._reset_hold + sum(step)) % 256
            log.info(f"estimator reset re-anchored: moved hold {dn:+.2f} N {de:+.2f} E {dz if step[4] else 0.0:+.2f} D m")

    def _takeoff_height_error(self):
        """Don't take off blind to PX4's estimator state - the liftoff kill needs its aiding flags.
        (Baro is allowed: it's the only height in the liftoff rangefinder gap; in-air drift lands via _height_off.)"""
        if not self._aiding:
            return "estimator status not received yet"
        return None

    def _height(self):
        """PX4's height above the pad."""
        return self._ground_z - self.ctx.get("current_z")

    def _measure_agl(self, agl, stamp, source):
        """Measured height above the pad (rangefinder / tag 0) - logged next to PX4's so a bad estimate shows."""
        if self._ground_z is None or not self._control_running or not all(type(v) in (int, float) and math.isfinite(v) for v in (agl, stamp)):
            return
        self._agl_meas = (agl, source, time.monotonic())
        if source == "range" and self.ctx.get("current_armed"):
            off = self._height() - agl
            self._note("PX4 height vs rangefinder", f"off by {round(off * 2) / 2:+.1f} m" if abs(off) >= PX4_HEIGHT_WARN_M else "agree")
            bad = abs(off) >= PX4_HEIGHT_WARN_M
            self._height_off = (off, self._height_off[1] if bad and self._height_off else time.monotonic()) if bad else None

    def _shift_frame(self, dn, de, dz):
        """Everything stored in PX4's local frame, moved by a reset delta."""
        c = self.ctx
        for key, d in (("setpoint_x", dn), ("setpoint_y", de), ("setpoint_z", dz)):
            c.set(key, c.get(key) + d)
        self._carrot = (self._carrot[0] + dn, self._carrot[1] + de)
        if self._flight_origin is not None:
            n0, e0, yaw = self._flight_origin
            self._flight_origin = (n0 + dn, e0 + de, yaw)
        for attr in ("_ground_z", "_floor_z", "_arm_z"):
            if getattr(self, attr) is not None:
                setattr(self, attr, getattr(self, attr) + dz)
        self._fixes = {k: ((p[0] + dn, p[1] + de), rel, t) for k, (p, rel, t) in self._fixes.items()}
        self._map_hits = {k: ((p[0] + dn, p[1] + de), t, n) for k, (p, t, n) in self._map_hits.items()}
        if self.map is not None:
            self.map.shift(dn, de)

    def _emit_pose(self):
        for axis in ("x", "y", "z", "heading"):
            self.ctx.bus.emit(f"ro_{axis}", round(self.ctx.get(f"current_{axis}"), 2))
        self._emit_arrows()
        self.ctx.bus.emit("flight_tick", self._snapshot())

    def _snapshot(self):
        """Everything the controller knows and wants, one flat row per pose update.
        Debug page shows it live; the recorder writes it to ticks.csv and the video."""
        c = self.ctx
        now = time.monotonic()
        alt, alt_src = self._altitude_src()
        fix = self._last_fix or {}
        settle = self._settle
        r = lambda v, k=3: round(v, k) if isinstance(v, (int, float)) else ""
        return {
            "t": round(now, 3), "wall": round(time.time(), 3),
            "state": c.bus.last.get("route_state", ""),
            "armed": int(bool(c.get("current_armed"))),
            "mode": NAV_NAMES.get(c.get("current_flight_mode"), c.get("current_flight_mode")),
            "stream": int(self._control_running),
            "pos_valid": int(bool(c.get("position_valid"))), "resets": c.get("reset_count"),
            "pos_age": r(time.time() - c.get("pos_stamp"), 2),
            **{k: r(c.get(f"current_{k}")) for k in ("x", "y", "z", "vx", "vy", "vz")},
            "roll": r(math.degrees(c.get("current_roll")), 1), "pitch": r(math.degrees(c.get("current_pitch")), 1),
            "yaw": r(math.degrees(c.get("current_heading")), 1),
            "rate_max": r(math.degrees(max(abs(v) for v in c.get("current_rates"))), 1),
            "alt": r(alt), "alt_src": alt_src,
            **{f"sp_{k}": r(c.get(f"setpoint_{k}")) for k in ("x", "y", "z")},
            "sp_yaw": r(math.degrees(c.get("setpoint_heading")), 1),
            "push_n": r(c.get("setpoint_x") - c.get("current_x")), "push_e": r(c.get("setpoint_y") - c.get("current_y")),
            "tag": fix.get("tag", ""), "tag_fwd": r(fix.get("fwd")), "tag_right": r(fix.get("right")),
            "tag_n": r(fix.get("dn")), "tag_e": r(fix.get("de")),
            "tag_err": r(math.hypot(fix["fwd"], fix["right"])) if fix else "",
            "tag_age": r(now - fix["captured"], 2) if fix else "",
            "settle": settle.why if settle else "",
            "nudge_n": r(self._hover_offset[0]), "nudge_e": r(self._hover_offset[1]),
            "aiding": self._aiding,
            "agl_meas": r(self._agl_meas[0]) if self._agl_meas and time.monotonic() - self._agl_meas[2] < RANGE_AGE_S else "",
            "agl_src": self._agl_meas[1] if self._agl_meas and time.monotonic() - self._agl_meas[2] < RANGE_AGE_S else "",
            "px4_agl": r(self._ground_z - self.ctx.get("current_z")) if self._ground_z is not None else "",
        }

    def _emit_arrows(self):
        """Camera-overlay arrows, (right, down) image direction scaled 0..1:
        cmd = where the setpoint is pulling the drone, vel = where PX4 says it's moving."""
        c = self.ctx
        yaw = c.get("current_heading")

        def arrow(n, e, full, floor):
            size = math.hypot(n, e)
            if size < floor:
                return None
            dx, dy = ned_to_image(n / size, e / size, yaw)
            return [round(dx * min(1.0, size / full), 3), round(dy * min(1.0, size / full), 3)]

        cmd = arrow(c.get("setpoint_x") - c.get("current_x"), c.get("setpoint_y") - c.get("current_y"),
                    0.5, 0.02) if self._control_running else None
        self.ctx.bus.emit("flight_arrows", {"cmd": cmd,
                                            "vel": arrow(c.get("current_vx"), c.get("current_vy"), 0.5, 0.03)})

    @locked
    def _on_odometry(self, payload):
        payload = payload or {}
        arrived = payload.get("_received_time")
        if isinstance(arrived, float):
            gap = arrived - self._pose_arrived if self._pose_arrived else 0.0
            late = time.monotonic() - arrived
            self._pose_arrived = arrived
            if gap > POSE_STALL_LOG_S or late > POSE_STALL_LOG_S:
                log.warning(f"pose stall: {gap * 1000:.0f} ms between odometry arrivals (Wi-Fi/rosbridge side), "
                            f"handled {late * 1000:.0f} ms after arrival (laptop side)")
        if not self._sample("pose", payload):
            return
        position, velocity, q, rates = (payload.get(k) for k in ("position", "velocity", "q", "angular_velocity"))
        valid = (all(isinstance(v, (list, tuple)) for v in (position, velocity, q, rates))
                 and payload.get("pose_frame") == 1 and payload.get("velocity_frame") == 1
                 and len(position) == len(velocity) == len(rates) == 3 and len(q) == 4
                 and all(type(v) in (int, float) and math.isfinite(v) for values in (position, velocity, q, rates) for v in values)
                 and type(payload.get("reset_counter")) is int and 0 <= payload["reset_counter"] <= 255)
        if valid:
            norm = math.sqrt(sum(v * v for v in q))
            valid = 0.95 <= norm <= 1.05
        self.ctx.set("pose_valid", valid)
        if not valid:
            return
        position, velocity = list(position), list(velocity)
        w, x, y, z = (v / norm for v in q)
        roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
        pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
        yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
        for key, value in zip(("x", "y", "z", "vx", "vy", "vz", "roll", "pitch", "heading"), position + velocity + [roll, pitch, yaw]):
            self.ctx.set("current_" + key, value)
        self.ctx.set("current_rates", tuple(rates))
        self.ctx.set("reset_count", payload["reset_counter"])
        self.ctx.set("pos_stamp", time.time() - (time.monotonic() - payload["_sample_time"]))
        self._capture_poses.append((payload["_sample_time"], payload["reset_counter"], *position, *velocity, roll, pitch, yaw))
        self.ctx.bus.emit("stability_attitude", ", ".join(f"{math.degrees(v):.1f}°" for v in (roll, pitch, yaw)))
        self._emit_pose()

    @locked
    def _on_failsafe_flags(self, payload):
        payload = payload or {}
        if not self._sample("health", payload):
            return
        self._health = payload
        valid = all(payload.get(k) is False for k in ("local_position_invalid", "local_altitude_invalid",
                                                       "local_velocity_invalid", "attitude_invalid", "angular_velocity_invalid"))
        self.ctx.set("position_valid", valid)
        self.ctx.bus.emit("ro_position", "valid" if valid else "invalid")
        normal = INDOOR_NORMAL_FLAGS | (set() if self._control_running else {"offboard_control_signal_lost"})
        self._note("PX4 failsafe flags", ", ".join(sorted(k for k, v in payload.items() if v is True and k not in normal)) or "none")

    def _on_estimator_flags(self, payload):
        """What EKF2 is fusing. Optical flow (opt_flow) dropping out mid-hover =
        dead reckoning = the drone drifts and PX4 doesn't know it."""
        payload = payload or {}
        self._aiding = " ".join(k[3:] for k, v in sorted(payload.items()) if v is True and k.startswith("cs_"))
        self._note("estimator aiding", self._aiding or "none")
        self._note("estimator faults", " ".join(k for k, v in sorted(payload.items())
                                                 if v is True and k.startswith(("fs_", "reject_"))) or "none")

    @locked
    def _on_distance(self, payload):
        payload = payload or {}
        if not self._sample("range", payload) or payload.get("orientation") != 25:
            return
        d = payload.get("current_distance")
        lo, hi = payload.get("min_distance", 0.0), payload.get("max_distance", 100.0)
        if isinstance(d, (int, float)) and math.isfinite(d) and lo <= d <= hi:
            self._range = (d, payload["_sample_time"])

    @locked
    def _on_status(self, payload):
        payload = payload or {}
        if (payload.get("arming_state") not in (1, 2) or type(payload.get("nav_state")) is not int
                or not 0 <= payload["nav_state"] <= 31 or not self._sample("status", payload)):
            return
        self.ctx.set("nav_state", payload.get("nav_state"))
        if isinstance(payload.get("pre_flight_checks_pass"), bool):   # the reason itself only goes to QGC (MAVLink events)
            self._note("PX4 pre-arm checks", "pass" if payload["pre_flight_checks_pass"] else "FAILING - QGC's toolbar/messages say which check")
        if self._fresh("control"):
            return
        if payload.get("arming_state") in (1, 2) and isinstance(payload.get("nav_state"), int):
            self.ctx.set("current_armed", payload["arming_state"] == ARMED_STATE)
            self.ctx.set("current_flight_mode", payload["nav_state"])
            self._sample_stamps["mode"] = payload["_sample_time"]
            self._emit_mode()

    @locked
    def _on_control_mode(self, payload):
        payload = payload or {}
        if (not all(isinstance(payload.get(k), bool) for k in ("flag_armed", "flag_control_offboard_enabled"))
                or not self._sample("control", payload)):
            return
        self.ctx.set("current_armed", payload["flag_armed"])
        mode = OFFBOARD_NAV_STATE if payload["flag_control_offboard_enabled"] else None
        if mode is None and self._fresh("status") and self.ctx.get("nav_state") != OFFBOARD_NAV_STATE:
            mode = self.ctx.get("nav_state")
        self.ctx.set("current_flight_mode", mode)
        self._sample_stamps["mode"] = payload["_sample_time"]
        self._emit_mode()

    def _emit_mode(self):
        self.ctx.bus.emit("ro_mode", NAV_NAMES.get(self.ctx.get("current_flight_mode"), "not offboard / unknown"))
        self.ctx.bus.emit("ro_armed", self.ctx.get("current_armed"))
        self._note("armed", self.ctx.get("current_armed"))

    @locked
    def _on_landed(self, payload):
        if isinstance(payload, dict) and isinstance(payload.get("landed"), bool) and self._sample("landed", payload):
            self.ctx.set("landed", payload["landed"])

    @locked
    def _on_camera_info(self, payload):
        self._camera_info = None
        if not isinstance(payload, dict):
            return
        k = payload.get("k") or []
        if isinstance(k, (list, tuple)) and len(k) == 9 and all(type(v) in (int, float) and math.isfinite(v) for v in k) and k[0] > 0 and k[4] > 0 and k[8] == 1:
            if not all(type(payload.get(key)) is int and payload[key] > 0 for key in ("width", "height")):
                return
            self._camera_info = payload

    def _fresh(self, key):
        limit = POS_STALE_S if key == "pose" else STATUS_STALE_S
        return 0 <= time.monotonic() - self._sample_stamps.get(key, -math.inf) <= limit

    @locked
    def _telemetry_error(self):
        if not self._fresh("pose") or not self.ctx.get("pose_valid"):
            return "fresh NED pose, velocity and attitude required"
        if not self._fresh("mode"):
            return "armed/mode telemetry stale"
        if not self._fresh("health"):
            return "estimator health stale"
        if not self.ctx.get("position_valid"):
            return "PX4 estimate invalid"
        return None

    def _on_command_ack(self, payload):
        payload = payload or {}
        command = payload.get("command")
        result = payload.get("result")
        names = {0: "accepted", 1: "temporarily rejected", 2: "denied",
                 3: "unsupported", 4: "failed", 5: "in progress", 6: "cancelled"}
        self._status(f"command {command}: {names.get(result, result)}")

    # -- PX4 offboard stream --------------------------------------------
    def _token(self):
        return getattr(self._worker, "generation", self._generation)

    def _active(self, generation=None):
        return (self._token() if generation is None else generation) == self._generation

    def _send(self, action, *args, generation=None):
        generation = self._token() if generation is None else generation
        with self._command_lock:
            if not self._active(generation):
                return False
            action(*args)
            return True

    def _cancel(self):
        with self._command_lock:
            self._generation += 1
            self._hover_running = self._control_running = False
            self._navigation_started = self._offboard_seen = False
            self._ground_z = self._flight_origin = None
            self._agl_meas = self._height_off = None
            self._fixes.clear()
            self._map_hits.clear()
            self.ctx.set("route_running", False)
            self.ctx.bus.emit("ro_control", "stopped")
            return self._generation

    def _run_worker(self, action, generation):
        self._worker.generation = generation
        if self._active():
            action()

    def _workers_busy(self):
        return any(t and t.is_alive() for t in (self._hover_thread, self._route_thread))

    def _control_loop(self, generation=None):
        generation = self._generation if generation is None else generation
        while self._control_running and self._active(generation):
            stamp = time.time_ns() // 1000
            try:
                with self._command_lock:
                    if not self._watchdog(generation) or not self._control_running:
                        return
                    self.ros.publish(*OFFBOARD_CONTROL_MODE, {
                        "timestamp": stamp, "position": True, "velocity": False,
                        "acceleration": False, "attitude": False, "body_rate": False,
                        "thrust_and_torque": False, "direct_actuator": False,
                    })
                    self.ros.publish(*TRAJECTORY_SETPOINT, {
                        "timestamp": stamp,
                        "position": [self.ctx.get("setpoint_x"), self.ctx.get("setpoint_y"), self.ctx.get("setpoint_z")],
                        "yaw": self._yaw_command(),
                    })
            except Exception as exc:
                if self._active(generation):
                    try:
                        self._abort(f"control stream failed: {exc}")
                    except Exception:   # Land unsendable too: PX4's offboard-loss failsafe takes over
                        self.stop()
                        self._status(f"control stream failed: {exc}; Land NOT sent - take over on RC")
                return
            for axis in ("x", "y", "z"):
                self.ctx.bus.emit(f"ro_sp{axis}",
                                  round(self.ctx.get(f"setpoint_{axis}") * 100) / 100)
            threading.Event().wait(1.0 / LOOP_HZ)

    def _yaw_command(self):
        """Held heading, but never more than YAW_STEP_DEG from where the nose points now -
        PX4 only ever sees a small yaw error, so it can't whip round (estimator yaw reset,
        a bad hold value)."""
        now = self.ctx.get("current_heading")
        step = math.radians(YAW_STEP_DEG)
        return wrap(now + max(-step, min(step, wrap(self.ctx.get("setpoint_heading") - now))))

    def _start_control(self, generation=None):
        generation = self._token() if generation is None else generation
        if not self.enabled:
            self._status("flight disabled")
            return False
        if not self._active(generation):
            return False
        why = self._telemetry_error() or self.ros.flight_error()
        if why:
            self._status(why)
            return False
        with self._command_lock:
            if not self._active(generation):
                return False
            if self._telemetry_error() or self.ros.flight_error():
                return False
            if self._control_running:
                return True
            if self._control_thread and self._control_thread.is_alive():
                self._status("previous flight stream is stopping")
                return False
            if not self.ctx.get("current_armed"):
                self._floor_z = self.ctx.get("current_z")
            self._init_setpoints()
            self._reset_hold = self.ctx.get("reset_count")
            self._reset_error = self._reset_mismatch = None
            self._climbing, self._valid_agl = False, None
            self._control_running = True
            self._control_started = time.monotonic()
            self._control_thread = threading.Thread(target=self._control_loop, args=(generation,), daemon=True)
            self._control_thread.start()
            self.ctx.bus.emit("ro_control", "streaming")
            self._status("offboard stream started")
        return True

    def _prestream(self, generation=None):
        generation = self._token() if generation is None else generation
        if not self._start_control(generation):
            return False
        return self._wait_for(lambda: time.monotonic() - self._control_started >= PRESTREAM_S,
                              PRESTREAM_S + 0.5, "prestream failed", generation)

    def _failed_start(self, generation):
        """A refused start must not leave a future Offboard stream running."""
        with self._command_lock:
            if self._active(generation) and not self._offboard_seen:
                self._cancel()

    def _fixed_envelope_error(self):
        if self._flight_origin is None:
            return None
        n0, e0, yaw = self._flight_origin
        dn, de = self.ctx.get("current_x") - n0, self.ctx.get("current_y") - e0
        along, side = dn * math.cos(yaw) + de * math.sin(yaw), -dn * math.sin(yaw) + de * math.cos(yaw)
        if abs(side) > MAX_LATERAL_M + ENVELOPE_GROWTH * max(0.0, along) or not -ENVELOPE_BEHIND_M <= along <= HELIPAD_TO_TAG0_M + self.map.length + 0.5:
            return "outside fixed flight envelope"
        return None

    @locked
    def _watchdog(self, generation):
        if not self._active(generation):
            return False
        why = self._telemetry_error() or self.ros.flight_error()
        if self._reset_error:
            why = self._reset_error
        elif self._reset_hold is not None:
            # every odometry reset must be one local_position explained (and _track_resets re-anchored).
            # the two topics arrive separately, so give local_position a moment; PX4 holds the last
            # setpoint meanwhile either way
            if self.ctx.get("reset_count") == self._reset_hold:
                self._reset_mismatch = None
            elif time.monotonic() - (self._reset_mismatch or time.monotonic()) > RESET_GRACE_S:
                why = "estimator reset - hold frame changed"
            else:
                self._reset_mismatch = self._reset_mismatch or time.monotonic()
        if self._navigation_started and self.flash is not None and self.ctx.get("route_running"):
            why = self.flash.delivery_error() or why   # checkpoint colours are scored on the route; a hover test doesn't need them
        if self._navigation_started and time.monotonic() - self._nav_stamp > NAV_STALE_S:
            why = "navigation worker stalled"
        if self._navigation_started:
            why = self._fixed_envelope_error() or why
        if self.ctx.get("current_armed") and self._tilted():
            why = "tilt outside tested envelope"
        meas = self._agl_meas
        if (self._hover_running and self._height_off and meas and meas[1] == "range" and time.monotonic() - meas[2] < RANGE_AGE_S
                and time.monotonic() - self._height_off[1] > PX4_HEIGHT_BAD_S):
            why = f"PX4 height {self._height_off[0]:+.1f} m off the rangefinder - estimate drifting (check EKF2_BARO_NOISE)"
        if self._offboard_seen and self._fresh("mode") and (not self.ctx.get("current_armed") or self.ctx.get("current_flight_mode") != OFFBOARD_NAV_STATE):
            self.stop()
            self._status("pilot/PX4 left offboard - autonomy stopped")
            return False
        fake = "fake_hgt" in self._aiding.split()
        if self._offboard_seen and (not self.ctx.get("position_valid") or (fake and self._climbing)):
            why = "PX4 estimate invalid" if not fake else "PX4 lost all height sources (fake_hgt)"
            if self._climbing and self.ctx.get("current_armed") and self._valid_agl is not None and self._valid_agl < LIFTOFF_KILL_M:
                log.warning(f"SAFETY KILL: {why} during liftoff, {self._valid_agl:.2f} m up - Land would be blind")
                self.kill()
                # Nov 2: the rangefinder reads under its minimum sitting on the pad; PX4 drops it the moment it
                # calls itself in_air, and with the baro off there's no height until ~0.2 m up (6 of 9 died here)
                self._status("PX4 lost height at liftoff - motors cut. It needs a backup height for the rangefinder gap: EKF2_BARO_CTRL = 1, EKF2_BARO_NOISE = 15")
                return False
        elif self._ground_z is not None and self.ctx.get("position_valid"):
            self._valid_agl = self._height()
        if why:
            with self._command_lock:
                if not self._active(generation):
                    return False
                armed = self.ctx.get("current_armed")
                log.warning(f"SAFETY {'LAND' if armed else 'STOP'}: {why}")   # the reason first, then the command
                if armed:
                    self.land()
                else:
                    self.stop()
            self._status(why)
            return False
        return True

    # -- dashboard entry points ---------------------------------------
    def start_heartbeat(self):
        return self._start_control()

    def start_control_loop(self):
        return self._start_control()

    def prepare(self):
        if not self._prestream():
            return False
        self._status("setpoint stream ready")
        return True

    def arm(self):
        generation = self._token()
        with self._action_lock:
            if not self._active(generation):
                return False
            why = self._preflight()
            if why:
                self._status(f"not arming: {why}")
                return False
            if self.ctx.get("current_armed"):
                self._status("already armed")
                return True
            roll, pitch = (math.degrees(self.ctx.get(k)) for k in ("current_roll", "current_pitch"))
            if max(abs(roll), abs(pitch)) > LEVEL_WARN_DEG:
                log.warning(f"drone sits tilted on the ground (roll {roll:+.1f}, pitch {pitch:+.1f} deg) - if the floor is "
                            "level, run QGC Sensors > Level Horizon: that tilt pushes it sideways right off the pad")
            if not self._prestream(generation) or not self._active(generation):
                self._failed_start(generation)
                return False
            with self._command_lock:
                if not self._active(generation) or self._preflight() or self.ros.flight_error():
                    return False
                self._init_setpoints()
                if not self._send(self.dexi.arm, generation=generation):
                    return False
            self._status("arm sent")
            if not self._wait_for(lambda: self._fresh("mode") and self.ctx.get("current_armed"), MODE_WAIT_S, "arm not accepted", generation):
                self._failed_start(generation)
                return False
            self._arm_z = self.ctx.get("current_z")
            return True

    def offboard_mode(self, generation=None):
        generation = self._token() if generation is None else generation
        with self._action_lock:
            if not self.enabled or not self._active(generation) or self._telemetry_error():
                return False
            if self.ctx.get("current_flight_mode") == OFFBOARD_NAV_STATE:
                if not self._start_control(generation):
                    return False
                with self._command_lock:
                    if not self._active(generation):
                        return False
                    self._offboard_seen = True
                self._status("offboard active")
                return True
            if not self._prestream(generation):
                self._failed_start(generation)
                return False
            with self._command_lock:
                if not self._active(generation) or self._telemetry_error() or self.ros.flight_error():
                    self._failed_start(generation)
                    return False
                self._init_setpoints()  # Prepare may have happened at a different position.
                if not self._send(self.dexi.set_mode, 1, 6, generation=generation):
                    self._failed_start(generation)
                    return False
            self._status("offboard sent")
            ready = self._wait_for(lambda: self._fresh("mode") and self.ctx.get("current_flight_mode") == OFFBOARD_NAV_STATE,
                                   MODE_WAIT_S, "offboard not accepted", generation)
            with self._command_lock:
                ready = ready and self._active(generation)
                if ready:
                    self._offboard_seen = True
                else:
                    self._failed_start(generation)
            return ready

    def land(self):
        with self._command_lock:
            if not self._active():
                return False
            generation = self._cancel()
            self.dexi.land()
        self._status("land requested - awaiting flight telemetry")
        threading.Thread(target=self._run_worker, args=(self._confirm_land, generation), daemon=True).start()
        return True

    def _confirm_land(self):
        accepted = lambda: self._fresh("status") and self.ctx.get("nav_state") in (18, 20)
        if not self._wait_for(accepted, LAND_CONFIRM_S, "land NOT confirmed - take over on RC"):
            return
        self._status("landing mode confirmed")
        if self._wait_for(lambda: self._fresh("mode") and not self.ctx.get("current_armed")
                          and self._fresh("landed") and self.ctx.get("landed"),
                          60.0, "touchdown not confirmed - check the drone"):
            self._status("landed + disarmed")

    @locked
    def disarm(self):
        if not self.enabled or self._telemetry_error() or (self.ctx.get("current_armed") and not self._on_ground()):
            self._status("not disarming: ground state unconfirmed - Land first")
            return False
        with self._command_lock:
            self._cancel()
            self.dexi.disarm()
        self._status("disarm requested")
        return True

    def takeoff(self):
        with self._command_lock:
            if self._workers_busy():
                self._status("previous flight worker is still running")
                return False
            why = self._preflight()
            if why or self._camera_info is None:
                self._status(why or "camera calibration unavailable")
                return False
            self._hover_running = True
            self._hover_offset = (0.0, 0.0)
            self._hover_thread = threading.Thread(target=self._run_worker, args=(self._hover_test, self._generation), daemon=True)
            self._hover_thread.start()
        self._status("hover test starting")
        return True

    def move(self, direction):
        if self._telemetry_error() or self.ctx.get("route_running"):
            self._status("nudge refused: route active or telemetry stale")
            return False
        if direction not in {"forward", "backward", "left", "right", "up", "down"}:
            return False
        if not self.ctx.get("current_armed"):
            self._status("arm first")
            return False
        if not self._airborne():          # before Offboard: never switch modes on the pad just to refuse
            self._status("nudge refused: airborne state unconfirmed")
            return False
        generation = self._token()
        if not self.offboard_mode(generation) or not self._active(generation):
            return False
        with self._command_lock:
            if not self._active(generation) or self._telemetry_error() or not self._airborne():
                self._status("nudge refused: airborne state unconfirmed")
                return False
            self._offboard_seen = True
            angles = {"forward": 0.0, "backward": math.pi,
                      "left": -math.pi / 2, "right": math.pi / 2}
            if self._hover_running:
                if direction in ("up", "down"):
                    self.set_climb(self.climb_m + (NUDGE_Z_M if direction == "up" else -NUDGE_Z_M))
                else:
                    heading = self.ctx.get("setpoint_heading") + angles[direction]
                    n = self._hover_offset[0] + NUDGE_XY_M * math.cos(heading)
                    e = self._hover_offset[1] + NUDGE_XY_M * math.sin(heading)
                    scale = min(1.0, NUDGE_LIMIT_M / max(math.hypot(n, e), 1e-9))
                    self._hover_offset = (n * scale, e * scale)
                self._status(f"hover nudge {direction}")
                return True
            if direction in ("up", "down"):
                dz = -NUDGE_Z_M if direction == "up" else NUDGE_Z_M
                self.ctx.set("setpoint_z", self.ctx.get("current_z") + dz)
                self._status(f"nudge {direction}")
                return True
            heading = self.ctx.get("current_heading") + angles[direction]
            self.ctx.set("setpoint_x",
                         NUDGE_XY_M * math.cos(heading) + self.ctx.get("current_x"))
            self.ctx.set("setpoint_y",
                         NUDGE_XY_M * math.sin(heading) + self.ctx.get("current_y"))
            self._status(f"nudge {direction}")
            return True

    # -- 2026 Phase 1 route (hands-off, tag-anchored) ---------------------
    def run_route(self):
        with self._command_lock:
            if self.route is None or self._workers_busy():
                self._status("previous flight worker is still running")
                return False
            why = self._preflight()
            if why or self._camera_info is None:
                self._status(why or "camera calibration unavailable")
                return False
            self.route.reset(autonomous=True, order=ROUTE_TAGS)
            self._fixes.clear()
            self._map_hits.clear()
            self.ctx.bus.emit("route_next_id", self.route.next_id)
            self.ctx.set("route_running", True)
            self._route_thread = threading.Thread(target=self._run_worker, args=(self._route_loop, self._generation), daemon=True)
            self._route_thread.start()
            return True

    @locked
    def set_climb(self, metres):
        """Hover-height slider. Live: mid-flight it moves the height setpoint too."""
        try:
            metres = float(metres)
        except (TypeError, ValueError):
            return False
        if not math.isfinite(metres):
            return False
        self.climb_m = max(CLIMB_RANGE_M[0], min(CLIMB_RANGE_M[1], metres))
        self.ctx.bus.emit("climb_m", self.climb_m)
        self.ctx.bus.emit("route_view", self._view_report())
        if self._active() and self._control_running and self._ground_z is not None:
            self.ctx.set("setpoint_z", self._ground_z - self.climb_m)
        log.info(f"hover height -> {self.climb_m:.2f} m")

    @locked
    def set_hover_time(self, seconds):
        """Hover-time slider. Live: changing it mid-hover moves the landing time too."""
        try:
            seconds = float(seconds)
        except (TypeError, ValueError):
            return False
        if not math.isfinite(seconds):
            return False
        self.hover_s = max(HOVER_TIME_RANGE_S[0], min(HOVER_TIME_RANGE_S[1], seconds))
        self.ctx.bus.emit("hover_s", self.hover_s)
        log.info(f"hover time -> {self.hover_s:.0f} s")

    @locked
    def set_tuning(self, payload):
        """Live route-calibration knobs. Values reset on restart; proven settings
        still belong in the constants at the top of this file."""
        global CAM_HFOV_DEG, CAM_ROT_DEG, CAM_MIRROR, HELIPAD_TO_TAG0_M, TAG0_SIDE_M, SPEED_MS, ROUTE_TAGS, TAG_GAP_M
        if not isinstance(payload, dict):
            return
        if self._control_running or not self._fresh("mode") or self.ctx.get("current_armed"):
            # Nov 3 16:42:56: said "land and disarm" while disarmed - the real reason was stale PX4 status over Wi-Fi
            self._status("tuning refused - " + ("no fresh PX4 status (link?) - try again in a moment" if not self._fresh("mode")
                                               else "land and disarm first"))
            return self._emit_tuning()          # snap the sliders back
        key, value = payload.get("key"), payload.get("value")
        limits = {
            "cam_hfov": (40.0, 100.0), "cam_rotation": (0, 270),
            "tag0_distance": (0.0, 5.0), "tag0_side": (-1.0, 1.0),
            "route_speed": (0.1, 1.0), "tag_gap": TAG_GAP_RANGE_M,
        }
        if key == "route_tags":
            try:
                tags = [int(t) for t in str(value).replace(" ", ",").split(",") if t.strip()]
            except ValueError:
                return self._emit_tuning()
            if len(tags) < 2 or len(set(tags)) != len(tags) or not set(tags) <= set(ROUTE_COLOR_BY_ID):
                self._status(f"route needs 2+ different tags from {sorted(ROUTE_COLOR_BY_ID)}, e.g. 0,5")
                return self._emit_tuning()
            ROUTE_TAGS = value = tags
        elif key == "cam_mirror":
            if not isinstance(value, bool):
                return
            CAM_MIRROR = value
        elif key in limits:
            low, high = limits[key]
            try:
                value = float(value)
                if not math.isfinite(value):
                    return
                value = max(low, min(high, value))
            except (TypeError, ValueError):
                return
            if key == "cam_rotation": value = min((0, 90, 180, 270), key=lambda angle: abs(angle - value))
            if key == "cam_hfov": CAM_HFOV_DEG = value
            if key == "cam_rotation": CAM_ROT_DEG = value
            if key == "tag0_distance": HELIPAD_TO_TAG0_M = value
            if key == "tag0_side": TAG0_SIDE_M = value
            if key == "route_speed": SPEED_MS = value
            if key == "tag_gap": TAG_GAP_M = value
        else:
            return
        log.info(f"tuning {key} -> {value}")
        self._emit_tuning()

    def _emit_tuning(self):
        values = {
            "cam_hfov": CAM_HFOV_DEG, "cam_rotation": CAM_ROT_DEG,
            "cam_mirror": CAM_MIRROR, "tag0_distance": HELIPAD_TO_TAG0_M,
            "tag0_side": TAG0_SIDE_M, "route_speed": SPEED_MS,
            "route_tags": ROUTE_TAGS, "tag_gap": TAG_GAP_M,
        }
        for key, value in values.items():
            self.ctx.bus.emit(f"tune_{key}", value)
        self.ctx.bus.emit("route_view", self._view_report())

    def _view_report(self):
        """Can the camera see two neighbouring route tags at once at the hover height? Pinhole geometry only."""
        info = self._camera_info or {"width": 640, "height": 480}
        w, h = info["width"], info["height"]
        f = info["k"][0] if "k" in info else w / 2 / math.tan(math.radians(CAM_HFOV_DEG) / 2)
        along_px = h if CAM_ROT_DEG in (0, 180) else w      # image-up is the nose at 0/180 -> the route runs along the short side
        reach = lambda height: height * along_px / 2 / f    # ground metres from the image centre to the edge, along the route
        need = lambda past: (past + TAG_SIZE_M) * 2 * f / along_px   # height that puts a tag `past` metres off centre fully in frame
        both, ahead = need(TAG_GAP_M / 2), need(TAG_GAP_M)
        px = TAG_SIZE_M * f / max(self.climb_m, 0.1)
        if self.climb_m >= ahead:
            seen = "sees the next tag from over the last one"
        elif self.climb_m >= both:
            seen = f"sees both tags only near halfway (from over a tag: {ahead:.1f} m)"
        else:
            seen = f"never sees both - needs {both:.1f} m (halfway) or {ahead:.1f} m (from over a tag)"
        return f"{seen}; view reaches {reach(self.climb_m):.2f} m ahead, tags ~{px:.0f} px" + (" - small, may not detect" if px < 20 else "")

    def stop_route(self):
        # stop is a landing, so a canceled route cannot leave an unattended hold.
        if self.route is not None:
            self.route.mark_manual()
        return self.land() if self.ctx.get("current_armed") else self.stop()

    @locked
    def on_tags(self, payload):
        payload = payload or {}
        if not self._sample("vision", payload):
            return
        captured = payload["_sample_time"]
        if time.monotonic() - captured > VISION_AGE_S or self._camera_info is None:
            return
        pose = self._capture_at(captured)
        if pose is None:
            return
        px, py, pz, vx, vy, vz, roll, pitch, yaw = pose
        detections = payload.get("detections")
        if not isinstance(detections, list):
            return
        for det in detections:
            if not isinstance(det, dict):
                continue
            tag_id = det.get("id")
            if type(tag_id) is not int or tag_id not in ROUTE_COLOR_BY_ID:
                continue
            measurement = self._project_tag(det, payload, (roll, pitch, yaw))
            if measurement is None:
                continue
            dn, de, altitude = measurement
            point = (px + dn, py + de)
            previous = self._map_hits.get(tag_id)
            hits = previous[2] + 1 if previous and captured - previous[1] < VISION_AGE_S and math.dist(point, previous[0]) < 0.15 else 1
            self._map_hits[tag_id] = (point, captured, hits)
            if self.map is not None and self.ctx.get("route_running"):
                if hits < ACQUIRE_HITS or math.hypot(vx, vy) >= MEASURE_SPEED_MS:
                    continue
                moved = self.map.fix(tag_id, *point)
                self._note(f"route tag {tag_id}", "used" if moved is not None else f"IGNORED - {self.map.rejected}")
                if moved is None:
                    continue
                self._seen.add(tag_id)
                if moved > 0.05:
                    log.info(f"fix tag {tag_id}: map moved {moved * 100:.0f} cm, tag gap now {self.map.gap:.2f} m")
            self._tag_alt = (altitude, captured)
            if tag_id == HOVER_TAG_ID:      # route tags may sit on towers - only the pad's tag is the pad
                self._measure_agl(altitude, captured, "tag")
            self._fixes[tag_id] = (point, (dn, de), captured)
            fwd = dn * math.cos(yaw) + de * math.sin(yaw)
            right = -dn * math.sin(yaw) + de * math.cos(yaw)
            self._last_fix = {"tag": tag_id, "fwd": fwd, "right": right, "dn": dn, "de": de, "captured": captured,
                              "pose": pose, "altitude": altitude}
            self._emit_fix(tag_id, fwd, right)

    def _project_tag(self, det, frame, attitude):
        # Intersect calibrated corner rays with a horizontal plane. Known tag size
        # gives plane height; full attitude removes apparent motion from tilt.
        import cv2
        import numpy as np
        info = self._camera_info
        if (frame.get("w"), frame.get("h")) != (info.get("width"), info.get("height")):
            return None
        try:
            corners = np.asarray(det.get("corners", []), dtype=float)
            distortion = np.asarray(info.get("d", []), dtype=float)
        except (TypeError, ValueError):
            return None
        if corners.shape != (4, 2) or not np.isfinite(corners).all():
            return None
        if info.get("distortion_model", "plumb_bob") not in ("plumb_bob", "rational_polynomial"):
            return None
        k = np.asarray(info["k"], dtype=float).reshape(3, 3)
        if distortion.ndim != 1 or distortion.size not in (0, 4, 5, 8, 12, 14) or not np.isfinite(distortion).all():
            return None
        try:
            rays = cv2.undistortPoints(corners.reshape(-1, 1, 2), k, distortion if distortion.size else None).reshape(4, 2)
        except cv2.error:
            return None
        x, y = rays[:, 0] * (-1 if CAM_MIRROR else 1), rays[:, 1]
        rot = math.radians(CAM_ROT_DEG)
        body = np.column_stack((-y * math.cos(rot) - x * math.sin(rot),
                                -y * math.sin(rot) + x * math.cos(rot), np.ones(4)))
        roll, pitch, yaw = attitude
        cr, sr, cp, sp, cy, sy = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch), math.cos(yaw), math.sin(yaw)
        rotation = np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                             [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                             [-sp, cp * sr, cp * cr]])
        world = body @ rotation.T
        if np.min(world[:, 2]) < 0.5:
            return None
        plane = world[:, :2] / world[:, 2:]
        sides = np.linalg.norm(plane - np.roll(plane, 1, axis=0), axis=1)
        if min(sides) <= 0 or max(sides) / min(sides) > 1.25:
            return None
        altitude = TAG_SIZE_M / float(np.mean(sides))
        if not 0.15 <= altitude <= 3.0:
            return None
        north, east = plane.mean(axis=0) * altitude
        return float(north), float(east), altitude

    def _capture_at(self, stamp):
        poses = list(self._capture_poses)
        if not poses or stamp < poses[0][0] or stamp - poses[-1][0] > CAPTURE_POSE_MAX_S:
            return None
        a = b = poses[-1]
        for before, after in zip(poses, poses[1:]):
            if before[0] <= stamp <= after[0]:
                a, b = before, after
                break
        if (a[1] != b[1] or b[1] != self.ctx.get("reset_count")
                or max(abs(stamp - a[0]), abs(stamp - b[0])) > CAPTURE_POSE_MAX_S):
            return None
        k = (stamp - a[0]) / (b[0] - a[0]) if b[0] > a[0] else 0.0
        linear = tuple(a[i] + k * (b[i] - a[i]) for i in range(2, 8))
        angles = tuple(wrap(a[i] + k * wrap(b[i] - a[i])) for i in range(8, 11))
        return linear + angles

    def _emit_fix(self, tag_id, fwd, right):
        c = self.ctx
        pose = dict(zip(("x", "y", "z", "vx", "vy", "vz", "roll", "pitch", "yaw"), self._last_fix["pose"]))
        c.bus.emit("tag_fix", {
            "t": f"{self._last_fix['captured']:.3f}", "tag": tag_id, "fwd": f"{fwd:.4f}", "right": f"{right:.4f}",
            **{k: f"{pose[k]:.4f}" for k in ("x", "y", "z", "vx", "vy")},
            "yaw": f"{pose['yaw']:.4f}", "alt": f"{self._last_fix['altitude']:.3f}",
            "sp_x": f"{c.get('setpoint_x'):.4f}", "sp_y": f"{c.get('setpoint_y'):.4f}",
            "cam_rot": CAM_ROT_DEG, "cam_mirror": int(CAM_MIRROR),
            "state": c.bus.last.get("route_state", ""), "pos_age": f"{time.time() - c.get('pos_stamp'):.3f}"})

    def _hover_test(self):
        try:
            c = self.ctx
            was_armed = c.get("current_armed")
            ground = self._on_ground()
            if was_armed and not ground and not self._airborne():
                self._status("hover refused: airborne state unknown")
                return self.stop()
            if not was_armed and (why := self._takeoff_height_error()):
                self._status(f"hover refused: {why}")
                return self.stop()
            if not self.arm() or not self.offboard_mode() or not self._active():
                return self._abort("hover startup failed") if self._active() else None
            with self._command_lock:
                if not self._begin_flight():
                    return
                airborne = was_armed and not ground
                self._ground_z = c.get("current_z") + self.climb_m if airborne else c.get("current_z")
                self._floor_z = self._ground_z
                self._carrot = (c.get("current_x"), c.get("current_y"))
                c.set("setpoint_x", self._carrot[0])
                c.set("setpoint_y", self._carrot[1])
                self._agl_meas = self._height_off = None
                c.set("setpoint_z", self._ground_z - self.climb_m)   # one step, as in the good 18:15/18:18 flights
                c.set("setpoint_heading", c.get("current_heading"))
            self._state("hover climb")
            self._climbing = True
            climbed = self._wait_hover(lambda: abs(self._ground_z - self.climb_m - c.get("current_z")) < 0.15
                                    and abs(c.get("current_vz")) < TAKEOFF_VZ_MS, CLIMB_WAIT_S)
            self._climbing = False
            if not climbed:
                return self._hover_running and self._abort("never reached hover height")
            self._settle = settle = Settle(c.get("setpoint_heading"))
            self._state(f"acquiring tag {HOVER_TAG_ID}")
            lost_since = centering_since = time.monotonic()
            errors = deque()
            held = False
            held_since = None
            while self._hover_running and self._active():
                self._nav_stamp = time.monotonic()
                if not self._flight_ok():
                    return
                now = time.monotonic()
                fix = self._fixes.get(HOVER_TAG_ID)
                if fix and math.hypot(*fix[1]) <= HOVER_MAX_CORRECTION_M:
                    settle.observe(fix[1], fix[2])
                settled = self._settled(settle)  # must reset its timer on stale ticks too
                if not settle.fresh(now):
                    if now - (settle.last[1] if settle.last else lost_since) > HOVER_TAG_TIMEOUT_S:
                        return self._abort(f"tag {HOVER_TAG_ID} lost or not in view")
                    time.sleep(TICK_S)
                    continue
                self._steer_to_tag()
                errors.append((now, math.hypot(*settle.last[0])))
                while len(errors) > 1 and now - errors[0][0] > HOVER_WRONG_WAY_S:
                    first = errors.popleft()
                    if errors[-1][1] - first[1] > HOVER_WRONG_WAY_M:
                        return self._abort("tag error grew while steering - check camera geometry")
                if settled:
                    if not held:
                        held = True
                        held_since = held_since or now
                        self._status(f"hover settled over tag {HOVER_TAG_ID}")
                elif held and not settle.centered:
                    held, centering_since = False, now
                elif not held and now - centering_since > CENTER_S:
                    return self._abort(f"never settled over tag {HOVER_TAG_ID} ({settle.why})")
                self._state("hover settled" if held else f"hover: {settle.why}")
                if self.hover_s and held_since and now - held_since >= self.hover_s:
                    return self.land()
                self.ctx.bus.emit("stability_error", f"{math.hypot(*settle.last[0]) * 100:.0f} cm")
                time.sleep(TICK_S)
        except Exception as exc:
            self._abort(f"hover test crashed: {exc}")

    def _wait_hover(self, ready, timeout):
        deadline = time.monotonic() + timeout
        while self._hover_running and self._active():
            self._nav_stamp = time.monotonic()
            if not self._flight_ok(climbing=True) or time.monotonic() > deadline:
                return False
            if ready():
                return True
            self._steer_to_tag()
            time.sleep(TICK_S)
        return False

    @locked
    def _steer_to_tag(self):
        fix = self._fixes.get(HOVER_TAG_ID)
        if not self._active() or not fix or not 0 <= time.monotonic() - fix[2] <= VISION_AGE_S or math.hypot(*fix[1]) > HOVER_MAX_CORRECTION_M:
            return False
        self._carrot_to_speed((fix[0][0] + self._hover_offset[0], fix[0][1] + self._hover_offset[1]), HOVER_SPEED_MS)
        c = self.ctx
        dn, de = self._carrot[0] - c.get("current_x"), self._carrot[1] - c.get("current_y")
        k = min(1.0, HOVER_LEASH_M / max(math.hypot(dn, de), 1e-9))
        if k < 1.0:
            self._carrot = (c.get("current_x") + dn * k, c.get("current_y") + de * k)
            c.set("setpoint_x", self._carrot[0])
            c.set("setpoint_y", self._carrot[1])
        return True

    @locked
    def _preflight(self):
        if not self.enabled:
            return "flight disabled"
        why = self._telemetry_error()
        if why:
            return why
        if not self._fresh("landed"):
            return "landed state stale"
        if self._on_ground():
            if max(abs(self.ctx.get("current_roll")), abs(self.ctx.get("current_pitch"))) > math.radians(GROUND_TILT_DEG):
                return "ground attitude outside tested envelope"
            if abs(self.ctx.get("current_vz")) > GROUND_VZ_MAX_MS:
                return "height estimate is drifting while on the ground"
            return None
        return None if self.ctx.get("current_armed") else "ground state unconfirmed"

    @locked
    def _begin_flight(self):
        if not self._active():
            return False
        self._offboard_seen = True
        self._navigation_started = True
        self._nav_stamp = time.monotonic()
        return True  # retain the reset counter captured before arming/prestream

    def _flight_ok(self, climbing=False):
        return self._active() and self._watchdog(self._token())

    def _tilted(self):
        return max(abs(self.ctx.get("current_roll")), abs(self.ctx.get("current_pitch"))) > math.radians(TILT_LIMIT_DEG)

    def _settled(self, settle):
        c = self.ctx
        if self._telemetry_error() or not c.get("position_valid"):
            settle.since = None
            return False
        return settle.check(time.monotonic(), (c.get("current_vx"), c.get("current_vy")), c.get("current_rates"),
                            c.get("current_roll"), c.get("current_pitch"), c.get("current_heading"),
                            self._hover_offset if self._hover_running else (0.0, 0.0))

    def _on_ground(self):
        return self._fresh("landed") and self.ctx.get("landed") is True

    def _airborne(self):
        return self._fresh("landed") and self.ctx.get("landed") is False and self.ctx.get("current_armed")

    @locked
    def _carrot_to_speed(self, target, speed):
        if not self._active():
            return
        step = speed * TICK_S
        dn, de = target[0] - self._carrot[0], target[1] - self._carrot[1]
        distance = math.hypot(dn, de)
        self._carrot = tuple(target) if distance <= step else (self._carrot[0] + dn / distance * step, self._carrot[1] + de / distance * step)
        self.ctx.set("setpoint_x", self._carrot[0])
        self.ctx.set("setpoint_y", self._carrot[1])

    def _route_loop(self):
        try:
            self._fly_route()
        except Exception as exc:
            self._abort(f"route crashed: {exc}")
        if self._active():
            self.ctx.set("route_running", False)
            self._state("idle")

    def _fly_route(self):
        c = self.ctx
        self._seen, self._blind = set(), 0
        self._led("black")
        self._state("offboard")
        was_armed, ground = c.get("current_armed"), self._on_ground()
        if was_armed and not ground and not self._airborne():
            self._status("route refused: airborne state unknown")
            return self.stop()
        if not was_armed and (why := self._takeoff_height_error()):
            self._status(f"route refused: {why}")
            return self.stop()
        if not self.arm() or not self.offboard_mode() or not self._active():
            return self._abort("route startup failed") if self._active() else None
        with self._command_lock:
            if not self._begin_flight():
                return
            yaw = c.get("current_heading")
            self.map = RouteMap(c.get("current_x"), c.get("current_y"), yaw)
            self._flight_origin = (c.get("current_x"), c.get("current_y"), yaw)
            self._carrot = (c.get("current_x"), c.get("current_y"))
            airborne = was_armed and not ground
            self._ground_z = None if airborne else c.get("current_z")
            climb_z = c.get("current_z") - (0 if airborne else self.climb_m)
            c.set("setpoint_z", climb_z)
            c.set("setpoint_heading", yaw)
        self._state("climb")
        self._climbing = not airborne
        target_z = lambda: climb_z if self._ground_z is None else self._ground_z - self.climb_m
        climbed = self._wait(lambda: abs(c.get("current_z") - target_z()) < 0.15 and abs(c.get("current_vz")) < TAKEOFF_VZ_MS, CLIMB_WAIT_S)
        self._climbing = False
        if not climbed:
            return c.get("route_running") and self._abort("never reached hover height")
        log.info(f"route {self.map.order}, {self.map.gap:.2f} m apart, {self.climb_m:.2f} m up: {self._view_report()}")
        for tag_id in self.map.order:
            if not self._fly_to_tag(tag_id):
                return c.get("route_running") and self._abort(f"lost at tag {tag_id}")
        self._state("land")
        if self._wait(lambda: False, LAND_LED_S):
            return
        if self._active() and c.get("route_running"):
            self.land()

    def _fly_to_tag(self, tag_id):
        self._state(f"seek {tag_id}")
        started = time.monotonic()
        departure = (self.ctx.get("current_x"), self.ctx.get("current_y"))
        parked_at = None
        while tag_id not in self._seen:
            if not self._tick() or time.monotonic() - started > TRANSIT_TIMEOUT_S or self._dist(departure) > MAX_SEGMENT_M:
                return False
            target = self.map.target(tag_id)
            self._carrot_to(target)
            if self._carrot == target and self._dist(target) < CENTER_TOL_M:
                parked_at = parked_at or time.monotonic()
                if time.monotonic() - parked_at > SEARCH_WAIT_S:
                    break
            else:
                parked_at = None
        if tag_id not in self._seen and not self._search(tag_id):
            return False
        self._settle = settle = Settle(self.ctx.get("setpoint_heading"))
        started = time.monotonic()
        while self._tick():
            fix = self._fixes.get(tag_id)
            if fix:
                settle.observe(fix[1], fix[2])
            self._carrot_to(self.map.target(tag_id))
            if self._settled(settle):
                self._checkpoint(tag_id)
                return True
            self._state(f"center {tag_id}: {settle.why}")
            if time.monotonic() - started > CENTER_S or self._dist(departure) > MAX_SEGMENT_M:
                return False
        return False

    def _search(self, tag_id):
        self._state(f"search {tag_id}")
        departure = (self.ctx.get("current_x"), self.ctx.get("current_y"))
        deadline = time.monotonic() + SEARCH_TIMEOUT_S
        base, (ax, ay) = self.map.target(tag_id), self.map.axis
        for along, side in ((0, 1), (0, -1), (-1, 0), (1, 0)):
            held_since = None
            corner = (base[0] + SEARCH_STEP_M * (along * ax - side * ay), base[1] + SEARCH_STEP_M * (along * ay + side * ax))
            while tag_id not in self._seen:
                if not self._tick() or time.monotonic() > deadline or self._dist(departure) > MAX_SEGMENT_M:
                    return False
                self._carrot_to(corner)
                if self._carrot == corner:
                    held_since = held_since or time.monotonic()
                    if time.monotonic() - held_since > SEARCH_HOLD_S:
                        break
            if tag_id in self._seen:
                return True
        return False

    def _tick(self):
        time.sleep(TICK_S)
        self._nav_stamp = time.monotonic()
        if not self._active() or not self.ctx.get("route_running") or not self._flight_ok():
            return False
        n, e = self.ctx.get("current_x"), self.ctx.get("current_y")
        along, side = self.map.along_side(n, e)          # tag-corrected line: tight
        if abs(side) > MAX_LATERAL_M:
            return self._abort(f"{side:.2f} m off the route line")
        if along > self.map.length + 1.0 or along < -(HELIPAD_TO_TAG0_M + 1.0):
            return self._abort(f"{along:.2f} m along the route - outside the field")
        fixed_error = self._fixed_envelope_error()
        if fixed_error:
            return self._abort(fixed_error)
        return True

    def _abort(self, why):
        if not self._active():
            return False
        log.warning(f"SAFETY {'LAND' if self.ctx.get('current_armed') else 'STOP'}: {why}")
        self.land() if self.ctx.get("current_armed") else self.stop()
        self._status(why)
        return False

    def _carrot_to(self, target):
        self._carrot_to_speed(target, SPEED_MS)

    def _dist(self, point):
        return math.hypot(point[0] - self.ctx.get("current_x"), point[1] - self.ctx.get("current_y"))

    def _altitude_src(self):
        for sample, name in ((self._range, "range"), (self._tag_alt, "tag")):
            if sample and 0 <= time.monotonic() - sample[1] < RANGE_AGE_S:
                return sample[0], name
        if self._ground_z is not None:
            return self._ground_z - self.ctx.get("current_z") + TOWER_H_M, "z-pad"
        if self._floor_z is not None:
            return self._floor_z - self.ctx.get("current_z") + TOWER_H_M, "z-start"
        return 0.0, "unknown"

    def _checkpoint(self, tag_id):
        if not self._active() or not self.ctx.get("route_running"):
            return
        self._led(ROUTE_COLOR_BY_ID[tag_id])  # Pi HTTP (2 s timeout): never under the lock Kill and the stream need
        with self._command_lock:
            if not self._active() or not self.ctx.get("route_running"):
                return
            if self.route is not None:
                self.route.advance(tag_id)
                self.ctx.bus.emit("route_next_id", self.route.next_id)
        log.info(f"checkpoint ID {tag_id}")

    def reset_route(self):
        if self.ctx.get("route_running") or self.ctx.get("current_armed") or self._control_running or self._workers_busy():
            self._status("route reset refused while flight control is active")
            return False
        if self.route is not None:
            self.route.reset()
            self.ctx.bus.emit("route_next_id", self.route.next_id)
            self.ctx.bus.emit("route_bonus_eligible", self.route.autonomous)
        return True

    def _led(self, color):
        if self.flash is not None:
            self.flash.set_external("routeState", color)

    def _state(self, text):
        if text.split(":")[0] != self.ctx.bus.last.get("route_state", "").split(":")[0]:
            log.info(f"state: {text}")
        self.ctx.bus.emit("route_state", text)

    def _status(self, text):
        log.info(text)
        self.ctx.bus.emit("ro_command", text)

    def _wait_for(self, is_ready, timeout, failure, generation=None):
        generation = self._token() if generation is None else generation
        deadline = time.monotonic() + timeout
        while self._active(generation):
            if is_ready():
                return True
            if time.monotonic() > deadline:
                self._status(failure)
                return False
            time.sleep(0.02)
        return False

    def _wait(self, is_ready, timeout):
        deadline = time.monotonic() + timeout
        while self._active() and self.ctx.get("route_running"):
            self._nav_stamp = time.monotonic()
            if not self._flight_ok(climbing=True):
                return False
            if is_ready():
                return True
            if time.monotonic() > deadline:
                return False
            time.sleep(TICK_S)
        return False

    @locked
    def _init_setpoints(self):
        for axis in ("x", "y", "z", "heading"):
            self.ctx.set(f"setpoint_{axis}", self.ctx.get(f"current_{axis}"))

    @locked
    def stop(self):
        if self._active():
            self._cancel()

    def calibrate_level(self):
        with self._command_lock:
            if not self.enabled or self._telemetry_error() or self.ctx.get("current_armed") or self._control_running:
                self._status("level calibration refused - fresh disarmed telemetry required")
                return False
            self.dexi.calibrate_level()
        self._status("level calibration sent - don't touch the drone for 10 s")
        return True

    def kill(self):
        with self._command_lock:
            self._cancel()
            self.dexi.kill()
        self._status("force disarm sent")
