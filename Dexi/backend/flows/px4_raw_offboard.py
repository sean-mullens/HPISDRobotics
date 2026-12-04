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
import json
import math
import statistics
import threading
import time
from collections import deque
from functools import wraps
from pathlib import Path

from flows.game_config import ROUTE_COLOR_BY_ID, ROUTE_ORDER, TAG_SPACING_M
from logsetup import get_logger
import px4_mavlink_tap as mavtap
import wifi_log
from config import ONBOARD

log = get_logger("route")

# ------==== [ROUTE SETTINGS] ====------  tune on the practice line, not here
HEIGHT_TRIM_TAU_S = 2.0       # route height trim: (CLIMB_M - rangefinder) integrated this slowly on top of PX4's height hold.
HEIGHT_TRIM_MAX_M = 0.4       # Nov 9 18:29 ulog: rng_hgt fused fine, but PX4's vz read ~0.1 m/s "up" while sinking -> sat 0.15-0.25 m low,
                              # snapped back on each 5 s height reset (firmware bug) = the up/down sawtooth; 0.3 m/s off past the
                              # edge -> parked at 1.65 m for 5 s. slow + capped: 17:56 showed a fast big lead goes violent
HEIGHT_TRIM_P = 0.5           # ...plus this x the rangefinder error, at once. 11-11 15:53: z + rng flat while z wandered +-0.1 m off sp -
                              # PX4 holds loose (MPC_Z_P 1.0 vs its vz bias). this = MPC_Z_P ~1.5, done from here
CLIMB_M = 1.5                 # route hover height above the FLOOR (the tags). dashboard slider overrides it. was 2.0: Nov 12 19:14/19:36
                              # tags ~25-33 px + blur = only tag 0 ever decoded; 1.5 m = ~44 px and the flow sensor sees more floor texture
                              # was 1.5: Nov 13 PX4 velocity vs position disagree (per 1.5 s, median) under 1.3 m 0.02-0.08, 1.3-1.6 m 0.15-0.25,
                              # 1.6-2.6 m 0.34-0.54 (19:41 at 1.95 m: PX4 "late", overshot the tag). flow goes blind with height in that room
                              # 1.2 tried after: under the real 1.45 m tower top = the edge logic (TOWER_PAST_EDGE_M) assumes this clears it.
                              # Nov 14 16:28 full route (game mat) handed over at 1.54, flew 1.85. hover test over the floor: slider 1.2 is fine
SAVED_TUNING = Path.home() / "dexi_tuning.json" if ONBOARD else None    # Pi only: debug-page knobs (tower, tag 0, route...) survive
                              # brain restarts -> no re-entering them over Wi-Fi. outside ~/Dexi so update.sh's rsync can't eat it. rm it = constants again
CLIMB_RANGE_M = (0.2, 3.0)    # slider limits - the top one is the ceiling guard. 3.0 = _project_tag's altitude limit (tags ~20 px)
TOWER_H_M = 1.20              # helipad top above the floor - stand-in tower (Nov 9); the real one measured 1.45 m (Nov 6). debug page "tower" slider
TOWER_CLEAR_M = 1.00          # tower start: climb this far over the helipad top (rangefinder) and creep off the edge, then down to TOWER_CROSS_M.
                              # crossing the edge costs height PX4 never sees (it eases onto the 1.2 m rangefinder step and thinks it's
                              # climbing): Nov 9 16:21 sank 0.78 m, 16:40 sank 0.40 m - from 0.36/0.49 m over the helipad = level with
                              # its top. 16:40 then wandered back over the board (flow scrambled by the drop) at 6 cm and clipped it
TOWER_FWD_AT_M = 0.70         # ...rangefinder past this over the helipad = start creeping forward while still climbing. 16:40 found the
                              # board's SIDE edge 0.15 m away at 0.35 m up - most of the climb has to happen before it can wander off
TOWER_SNAP_SAFE_M = 0.50      # liftoff aims at least this far above PX4's zero. PX4 re-zeroes its height onto the rangefinder
                              # ~0.2 m up (pad -> ~0); a setpoint sent before that snap lands after it - above 0 it's still above the
                              # drone either way. Nov 9: aimed -0.18 with the pad at +1.32 - after the snap that's only 0.18 m up
TOWER_SNAP_TOL_M = 0.30       # PX4 z + rangefinder within this of 0 = PX4's height is on the rangefinder (snap done) -> steer on it
TOWER_STEP_UP_M = 0.50        # rangefinder steering: setpoint this far above PX4's z while under the goal (~climb speed, MPC_Z_P = 1)...
TOWER_STEP_MAX_M = 1.00       # ...plus however far under the goal it is, up to this. 16:40 after the edge: 0.45 m lead, PX4 "climbed"
                              # 0.1-0.2 m/s on its sliding estimate while really sinking 0.24 m/s - push harder when far below
                              # Nov 9 16:21: a 0.25 m lead (= goal - height) barely moved it - stalled 0.35 m over the helipad for 3 s
# Nov 9 ulogs: PX4 fuses the edge step as MOTION (its kinematic check low-passes one 1.2 m jump below its gate): 17:34 vz said
# "up 0.9" for 3 s, sank 1.2 m; 17:56 "up 2.3", motors cut to 2% for 0.3 s. don't chase it from here - 17:56 added PX4's vz
# error to the lead (up to 2.5 m): 10 Hz rangefinder + 0.15 s lag can't follow a 0.3 s spike, full throttle as PX4 recovered,
# 40 deg pitch, tilt land. a bigger lead only makes the recovery violent: lead stays <= TOWER_STEP_MAX_M
TOWER_CEILING_M = 2.8         # never lead upward with more than this over the floor (stand-in + 1 m crossing peaks ~2.5)
TOWER_STEP_DN_M = 0.25        # ...or below it. PX4's z only as a relative handle - re-read every tick, a snap can't stick
TOWER_EASE_M = 0.30           # over the helipad the climb push fades to 0 over the last this-much under the goal. 11-11 15:53: full
                              # 0.5 m push or nothing - sp jumped 0.5 m every tick around the goal = the rough up/down on the climb.
                              # NOT past the edge: 16:16 eased there too, first push 0.17 m not 0.5 -> sank 2.11 -> 1.33 m, climbed
                              # back (15:53, full push: 2.19 -> 1.91)
TOWER_EASE_EDGE_M = 0.05      # ...so past the edge it only fades this close under the goal
# helipad vs floor = a JUMP of about the tower height between two readings (half of it counts), not a fixed threshold:
# over the board at TOWER_CLEAR_M it reads ~1.0-1.3, the open stand-in frame shows the floor at 1.22-1.33 low down (16:08),
# and 16:21 sank to 0.75 over the floor - all three overlap. a climb only moves it a few cm per reading
TOWER_RNG_LOST_S = 1.5        # no rangefinder reading this long during the tower start -> land (holds height meanwhile)
TOWER_LEVEL_STEP_M = 0.15     # readings this close together = a steady surface (climb is ~0.05 m a reading); the jump is measured from it
TOWER_EDGE_HITS = 3           # this many floor readings in a row = off the helipad
TOWER_EXIT_MS = 0.20          # creep speed toward the edge
TOWER_EXIT_M = 1.0            # no floor under the rangefinder after creeping this far -> land (tower slider wrong?). under HELIPAD_TO_TAG0_M
TOWER_PAST_EDGE_M = 0.5       # creep this far past the LAST helipad/frame reading at helipad height BEFORE dropping to CLIMB_M - CLIMB_M over the floor
                              # is 5 cm over the helipad top, so dropping at the edge = into the tower on any drift back (sim, Nov 6)
TOWER_PAST_LEAD_M = 0.35      # ...carrot this much further on: Nov 12 19:46/19:58 PX4 parked 0.25-0.33 m short of a carrot ON that point,
                              # never got within 0.15 m -> hovered at 2-2.9 m over the floor till Land. done = drone along the line that far
TOWER_COLS = ("tw_board", "tw_level", "tw_hits", "tw_lead", "tw_to_past", "tw_cleared")   # ticks.csv: helipad under it?, steady range, floor hits, z push, m past "past" (<0 = short), cleared
TOWER_SETTLE_S = 10.0         # past the edge, keep creeping on until PX4 swallows the 1.45 m rangefinder step - this long at most, then land
TOWER_STILL_M = 0.10          # PX4's floor (z + range) must wander less than this...
TOWER_STILL_S = 1.5           # ...for this long to count as settled
TOWER_CROSS_M = 0.40          # past the edge, till clear: hold the height the floor showed up at (climb back only if it sinks), at least this
                              # over the helipad top. was: climb on to TOWER_CLEAR_M over it. Nov 13 19:12 ulog: floor at 2.08, goal 2.2 = 0.6 m
                              # push at once, vz -0.88, up to ~2.3 m - flow velocity read ~0 up there while the drone crept on (shadow, one
                              # hard light); at 1.25-1.5 m it read the real 0.9 m/s. the edge sink is real (2.08 -> 1.57) - still fought
TOWER_LEASH_M = 0.45          # tower creep carrot at most this far ahead of the drone. 19:12: it marched 0.72 m ahead of a PX4 position
                              # that didn't move -> PX4 asked 0.69 m/s it never saw, Land then braked it into the beams
TOWER_HANDOVER_M = 0.35       # ...and the height this close to CLIMB_M: the route's own height hold pulls in the rest.
                              # 11-11 16:33: needed 0.15 with the height trim running under the rangefinder steering (two
                              # integrators): the edge push overshot to 2.37 m, trim wound up, bobbed 1.77-2.37 for 7 s, never
                              # handed over - user landed. trim is off until the route now
LIFTOFF_AIM_M = 1.5           # liftoff aims this far up until the rangefinder reads again, THEN the real (tower) hover height.
LIFTOFF_OFF_M = 0.12          # ...rangefinder past this = off the pad, PX4 has height again. aiming low (tower 0.4-0.6 m) PX4
                              # ramps thrust gently, hops, calls itself in_air still on the pad with no height -> liftoff kill
                              # (Nov 6 19:14 lifted after 3.4 s, 19:53 killed. floor takeoffs aimed 1.5: off in ~1 s, every time)
MIN_TAKEOFF_V = 21.0          # 6S pack under this sitting on the ground -> no takeoff (3.5 V/cell). Nov 13 19:07 took off at 20.4 V
                              # (15%): PX4 "Low battery" 5 s up, "Critical" by the land, 17.2 V sag - slow, drifting, then flew off in Land
GROUND_Z_NOTE_M = 0.30        # PX4's z on the ground further than this from 0 -> logged, NOT refused (Dec 4: was a refusal - "power-cycle").
                              # PX4 re-zeroes on the first rangefinder reading after liftoff (jump ~= -(z at arm)) and reports it as a
                              # height reset, which we follow on the rangefinder: Nov 2-6 floor takeoffs snapped 0.8-1.9 m, all followed,
                              # no safety line. the 19:14 +9.57 dive was a TOWER start (reset landed 1.1 s after the edge), not a liftoff
HELIPAD_TO_TAG0_M = 1.5       # takeoff -> first route tag along the route (CAD). a first guess only, the tag itself corrects it
ROUTE_TAGS = list(ROUTE_ORDER) # tags flown, in order. debug page "route" box: practice with what's on the floor (e.g. 0,5)
ROUTE_FROM_TOWER = True       # route box starts with "tower": take off from the Tower Helipad (TOWER_H_M up). leave it off = floor takeoff
TAG_GAP_M = TAG_SPACING_M      # between neighbouring ROUTE_TAGS, centre to centre. game: 59" (manual Fig. 56)
TAG_GAP_RANGE_M = (0.3, 2.0)   # under MAX_SEGMENT_M with room for a search
TAG0_SIDE_M = 0.0             # ID 0 sideways from takeoff, + = drone's right. keep under MAX_LATERAL_M
SPEED_MS = 0.25               # carrot speed. was 0.4: Nov 12 tags blurred + PX4 position lagged. raise once 10/10 runs land clean
MEASURE_SPEED_MS = 0.6        # only trust a tag fix below this. was 0.25: Nov 4 16:38 PX4 slid at 0.3 m/s, tag 5 passed right
                              # under the camera and was ignored -> net. capture-time pose + attitude already cancel lag and tilt
TAG_LOST_S = 2.5              # setpoint on the tag, no sight of it this long -> land. good flights: 1.7 s max; Nov 4: 2.9-3.4 s
                              # and still going, steering on a PX4 position that was drifting away unseen
CENTER_TOL_M = 0.15           # close enough over a tag to move on
PASS_LOOKAHEAD_M = 0.35       # fly-through: carrot rides at most this far ahead of the DRONE on the tag line (SPEED_MS caps how fast it gets there)
PASS_EARLY_M = 0.10           # ...tag fixed and this close before it = checkpoint, keep going
PASS_MISS_M = 0.40            # ...this far past it with no fix = stop, go back, centre on it the old way
SEARCH_WAIT_S = 1.5           # parked on a prediction with nothing in view this long -> search
SEARCH_STEP_M = 0.3           # search box half-size
SEARCH_HOLD_S = 1.2           # dwell at each search corner
MAX_BLIND_TAGS = 0            # tags we may pass on prediction alone. 0 = every checkpoint has to be seen and settled
MAX_LATERAL_M = 0.8           # further than this off the route line -> land
ENVELOPE_GROWTH = 0.10        # takeoff-line envelope widens this much per metre flown: optical-flow drift + a
                              # few degrees of placement error. place the drone square to the line (within ~3 deg)
POS_STALE_S = 1.0             # no position message this long -> land
AIR_START_M = (0.4, 2.8)      # mid-air Fly route (pilot flying): rangefinder must read in here (sim flew 0.5-2.6), else refused before offboard
CAMERA_LIVE_S = 1.0           # Run route refuses if the last camera frame is older. Nov 9 18:06 + 18:10 took off with a dead feed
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
HOVER_TAG_ID = 0              # hover test holds over this AprilTag by default - debug page "hover tag" box changes it (Nov 23)
HOVER_TAG_TIMEOUT_S = 2.0
HOVER_TIME_S = 60.0           # hover test holds this long once settled over the tag, then lands. 0 = hold until Land. debug slider overrides it
HOVER_TIME_RANGE_S = (0, 300) # slider limits - 5 min, about a battery
HOVER_MAX_CORRECTION_M = 0.50
HOVER_LEASH_M = 0.30          # hover setpoint never further than this from the drone - a bad reading can't fling it
HOVER_WRONG_WAY_M = 0.10      # tag error grew this much over HOVER_WRONG_WAY_S while pushing toward it -> land
HOVER_WRONG_WAY_S = 1.5
HOVER_SLIDE_M = 0.50          # hover test, climb included: tag's floor spot (PX4 pose + camera) moved this far = PX4 can't see the drone
                              # move -> land. Nov 23 12:26 over bare cardboard slid 0.56 m (flow saw 0.01), Nov 13 19:07 0.80 -> user hit Land.
                              # Nov 24 replay: was 0.35 on single fixes = would have landed the GOOD Nov 3 16:05 + Nov 13 19:41 hovers (0.39-0.43)
HOVER_SLIDE_N = 5             # ...compared as the median of this many fixes, first vs latest - one fix wobbles 0.3-0.4 m
HOVER_SEE_TAG_M = 0.8         # climbing past this with no hover tag for HOVER_TAG_TIMEOUT_S -> land. good flights saw it by 0.25-0.65 m.
                              # Nov 23 20:01 slid off the tag in the first 0.5 m, never saw it, climbed blind until the user hit Land
YAW_STEP_DEG = 3.0            # yaw sent to PX4 is never more than this off the current heading: slow, small turns only
HOVER_SPEED_MS = 0.30         # cap on how fast the hover setpoint may move - also what keeps it stable when PX4
                              # under-reads motion (10-05: ~10 cm seen while the floor slid 30+). was 0.20: Nov 13 19:07 PX4
                              # drifted 0.25 m/s past the tag unseen, the setpoint sat on the cap and lost -> "tag error grew" land
CLIMB_STEER_MS = 0.30         # route climb's setpoint speed toward the pad tag. Nov 6 climbs slid 0.13-0.15 m/s unseen and PX4
                              # takes ~1.5 s to answer, so the hover's 0.20 fell behind. too high overshoots when PX4 under-reads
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
DESCEND_LEAD_M = 0.25         # planned landings: setpoint this far under PX4's height. MPC_Z_P 1.0 -> ~0.25 m/s down
DESCEND_TO_M = 0.15           # ...then PX4 Land for the last bit. rangefinder reads ~0.01 on the pad
TOUCHDOWN_RNG_M = 0.05        # any landing: rangefinder under this (0 = under its ~4 cm minimum, NOT -1 = unknown)...
TOUCHDOWN_S = 0.4             # ...this long after handing over to PX4 Land = on the ground -> motors off (force disarm).
TOUCHDOWN_WAIT_S = 8.0        # 11-11: every landing ended on the Kill button. PX4 drops rng_hgt under the sensor minimum, never
                              # calls it landed; 16:52 sat 1 s on the floor, hopped back to 0.2 m (fake_hgt), slammed down 0.9 m/s
DESCEND_TIMEOUT_S = 15.0      # 2 m at ~0.22 m/s is ~9 s + pauses off the tag. stuck longer -> PX4 Land from wherever it is.
                              # 11-11 16:25: 10 s ran out at 0.68 m
LAND_LEAN_TAU_S = 4.0         # route landing: the last tag's camera offset integrated this slowly into the aim, so a steady slide
LAND_LEAN_MAX_M = 0.20        # ...gets cancelled, not trailed (PX4 lags a sliding estimate ~v / MPC_XY_P). capped.
                              # 11-11 16:25: tau 1.0 was faster than PX4 follows (~1.5 s behind its setpoint + 0.4 s camera) - the
                              # tag swung 4 -> 20 -> 23 -> 27 cm side to side, 5 s period, touched down with it out of frame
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
# ...but killed still ON the pad (rangefinder never read past LIFTOFF_OFF_M) = nothing happened yet: once PX4's height is
# back, take off again by itself. Nov 9 16:33: fake_hgt 0.33 s after rng_hgt dropped, killed with the drone still sitting
# there (z unchanged, range 0.005). Nov 7 09:49 + 10:59 (manual) had the same 0.5-0.65 s fake_hgt at liftoff and flew on.
# why: the rangefinder reads 0.0 sitting on the pad (too close), PX4 assumes EKF2_MIN_RNG while landed and drops that at
# in_air. every takeoff with a PX4 height reset on the pad after arming (6/6) rode the gap out, every fake_hgt (6) had none.
# no laptop lever forces that reset - rangefinder reading on the pad (taller feet) is the real fix
# Nov 9 16:59: WHY fake_hgt, finally - PX4 snaps its height onto the rangefinder every 5.0 s like clockwork, z + vz reset
# (ulogs: "RNG height fusion reset required"). PX4 BUG in our firmware (54f0455, Apr 2026): fuseHaglRng() never stamps
# _time_last_hgt_fuse, so range-only height always looks 5 s stale. fixed upstream 14da9d13b (v1.18.0-rc1, not 1.17).
# that same stale stamp is fake_hgt's timer: the moment rng_hgt drops, fake_hgt starts at the next 5 s mark.
# the rangefinder reads 0 on the pad, so from in_air until it reads again (arm +1.6 .. +2.9-3.6 s) there's nothing to snap
# to: a 5 s mark in that window = fake_hgt. 16:49 hit it 0.27 s in, 16:59 1.25 s in (0.25 m up); every clean liftoff had a
# mark just before in_air (arm +1.0-1.5 s, 6/6). so time the ARM to the clock: next mark ~0.5 s after arming, the one after
# at ~+5.5 - clear of the whole window. wait DISARMED: armed, PX4 stops calling it at rest 0.8 s in and horizontal has ~4.7 s
# more until optical flow must fuse - 17:10 waited 3.6 s armed on the pad, position went invalid 0.18 m up (PX4 failsafe)
PAD_SYNC_WAIT_S = 6.0         # longest wait for a height reset, disarmed in offboard (one cycle + telemetry lag)
PAD_ARM_AFTER_S = 4.2         # arm this long after SEEING one: next mark ~arm +0.5 (5 - ~0.2 telemetry lag - 4.2 - ~0.1 arm),
                              # the one after +5.5. gap is in_air +1.65-1.8 .. rangefinder back ~+3-3.6 - ~1.1 s margin each side
PAD_RETRIES = 2               # this many automatic retries per minute, then it's a real problem - stop and say so
PAD_RETRY_WAIT_S = 30.0       # PX4 must be disarmed, rng_hgt back, no fake_hgt, position valid within this (16:49: valid again 5 s after)...
PAD_SETTLE_S = 5.0            # ...and stay that way this long (props stopped) before re-arming. hands off the drone after a kill!
# Nov 4 16:38: PX4's x/y froze while its own velocity (right - the camera agreed) said 0.3 m/s. Its position
# controller kept pushing at a setpoint it "never reached" and flew ~1.5 m into the net; every envelope
# check reads that same frozen position. Position not following PX4's velocity this much -> land
STUCK_WINDOW_S = 1.5
STUCK_M = 0.45                # that flight: 0.45 at 9.7 s, hit at 10.9 s. normal flights Oct-Nov peaked at 0.42
# Nov 6 17:41: sitting on the ground PX4 kept dropping "at rest" every ~3 s -> no fake position -> position invalid
# half the time, every Fly refused. This many drops in REST_WINDOW_S = something's shaking it, say so instead of "invalid"
REST_DROPS_BAD = 3
REST_WINDOW_S = 30.0
LOCK_WAIT_LOG_S = 0.15        # log any wait for the controller lock longer than this
POSE_STALL_LOG_S = 0.30       # log odometry arriving this late / handled this late
RESET_RANGE_AGE_S = 0.15      # height reset: re-anchor the pad on a rangefinder reading this fresh (climbing 0.4 m/s = 6 cm)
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
        self.planned = (len(self.order) - 1) * self.gap    # envelope floor: fixes taken on the move shrink gap ~1% (sim)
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
        return self.at(self._along(tag_id))

    def at(self, along):
        """Point on the route line this far past the first route tag."""
        with self._lock:
            k = along - self._along(self.anchor_id)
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
        self._tag_home = None       # hover: the tag's floor spots, first + latest HOVER_SLIDE_N - HOVER_SLIDE_M
        self._fixes = {}            # tag id -> ((north, east) tag minus drone, monotonic stamp)
        self._settle = None         # Settle gate for the tag being held
        self._offboard_seen = False # offboard confirmed this flight - leaving it = pilot took over
        self._reset_hold = None     # odometry reset_counter we've accounted for (start value + re-anchored resets)
        self._lpos_resets = None    # newest local_position reset counters (RESET_KEYS order)
        self._z_reset_at = None     # monotonic time of PX4's last height reset (PAD_SYNC_WAIT_S)
        self._climbing = False      # hover/route climb from the pad in progress
        self._climb_tag = None      # route climb: the tag under the pad it holds over (None = none seen yet)
        self._lpos = {}             # newest local_position accuracy + raw rangefinder, for ticks.csv
        self._rest_drops = deque(maxlen=20)  # monotonic times PX4 stopped calling the disarmed drone "at rest"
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
        self._tag_said = {}         # tag id -> last "tag seen" log time (ground check, no route running)
        self._last_fix = None       # newest tag sighting, for the debug readout + recorder
        self._msg_counts = {}       # /fmu/out topic -> messages since the last rate report
        self._noted = {}            # last logged value per watched key, so the log shows changes only
        self._pad_kills = []        # monotonic times of liftoff kills still on the pad (auto-retry budget)
        self._aiding = ""           # estimator aiding sources (cs_* flags), e.g. "opt_flow rng_hgt"
        self.map = None
        self._seen = set()
        self._carrot = (0.0, 0.0)
        self._off_pad = True        # False = armed on the pad, xy setpoint following PX4 until liftoff (_pad_follow)
        self._blind = 0
        self._ground_z = None       # takeoff z, set only when the route took off itself
        self._floor_ref_z = None    # PX4 z of the floor (tags). = _ground_z + tower height until the rangefinder measures it
        self._over_tower = False    # still above the helipad: heights are over its top, not the floor
        self._floor_tracking = False   # just off the tower edge: follow PX4's floor (z + range) while PX4 swallows the step
        self._rng_steer = False     # tower start steering height on the rangefinder - PX4-vs-rangefinder guard off
        self._trim_on, self._height_trim, self._trim_at = False, 0.0, None    # HEIGHT_TRIM_*: on over the floor, frozen for the descent
        self._floor_seen = deque(maxlen=60)   # (monotonic, z + range) since the edge - settled = still for TOWER_STILL_S
        self._tower_row = dict.fromkeys(TOWER_COLS, "")   # tower loop's own view, every ticks.csv row (Nov 12 19:46: had to guess it)
        self.climb_m = CLIMB_M
        ctx.bus.emit("climb_m", self.climb_m)
        # every tab has its own ctx - the camera tab's "camera_at" never reached us (Nov 9 18:25 "inf s"). the bus is shared
        ctx.bus.on("camera_frame", lambda *_: ctx.set("camera_at", time.monotonic()))
        self.hover_s = HOVER_TIME_S
        ctx.bus.emit("hover_s", self.hover_s)
        self.hover_tag = HOVER_TAG_ID
        ctx.bus.emit("hover_tag", self.hover_tag)
        ctx.bus.emit("ro_armed", False)
        ctx.bus.emit("ro_control", "stopped")
        ctx.bus.emit("ro_position", "waiting")
        ctx.bus.emit("ro_command", "ready")
        self._replay_tuning()
        self._emit_tuning()

    def _replay_tuning(self):
        try:
            self._saved_tuning = json.loads(SAVED_TUNING.read_text()) if SAVED_TUNING and SAVED_TUNING.exists() else {}
        except (OSError, ValueError) as exc:
            log.warning(f"ignoring {SAVED_TUNING}: {exc}")
            self._saved_tuning = {}
        for key, value in dict(self._saved_tuning).items():
            self.set_tuning({"key": key, "value": value}, saved=True)
        if self._saved_tuning:
            log.info(f"tuning from {SAVED_TUNING}: {self._saved_tuning}")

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
        self._lpos = {k: payload.get(k) for k in ("eph", "evh", "dist_bottom", "dist_bottom_valid")}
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
        if step[4]:
            self._z_reset_at = time.monotonic()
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
            dz = dz if step[4] else 0.0
            pad_dz = self._pad_shift(dz, payload.get("z"))
            self._shift_frame(dn, de, pad_dz)
            if self._reset_hold is not None:   # odometry's counter is the sum of these five (EKF2.cpp, v1.14-main)
                self._reset_hold = (self._reset_hold + sum(step)) % 256
            log.info(f"estimator reset re-anchored: moved hold {dn:+.2f} N {de:+.2f} E {pad_dz:+.2f} D m" + (f" (PX4 height reset {dz:+.2f}, pad re-measured on the rangefinder)" if pad_dz != dz else ""))

    def _takeoff_height_error(self):
        """Don't take off blind to PX4's estimator state - the liftoff kill needs its aiding flags.
        (Baro is allowed: it's the only height in the liftoff rangefinder gap; in-air drift lands via _height_off.)
        PX4's z offset on the ground is no reason: the liftoff snap is a height reset we follow (GROUND_Z_NOTE_M)"""
        if not self._aiding:
            return "estimator status not received yet"
        volts = self.ctx.bus.last.get("battery_voltage")
        if type(volts) in (int, float) and 0 < volts < MIN_TAKEOFF_V:
            return f"battery {volts:.1f} V - under {MIN_TAKEOFF_V:.1f} V, swap in a charged pack"
        z = self.ctx.get("current_z")
        if type(z) in (int, float) and abs(z) > GROUND_Z_NOTE_M:
            log.info(f"PX4's height is {z:+.2f} m sitting on the ground - expect a ~{abs(z):.1f} m PX4 height reset just after liftoff, "
                     "followed on the rangefinder (look for 're-anchored')")
        return None

    def _height(self):
        """PX4's height above what's under the drone: the helipad top until it's off the tower, then the floor."""
        return self._surface_ref() - self.ctx.get("current_z")

    def _surface_ref(self):
        return self._ground_z if self._over_tower or self._floor_ref_z is None else self._floor_ref_z

    def _hold_z(self):
        """Setpoint z for the hover height. Over the tower: TOWER_CLEAR_M over its top (CLIMB_M over the floor
        would put us 5 cm over a 1.45 m helipad). Over the floor: CLIMB_M."""
        if self._over_tower:
            return self._ground_z - max(TOWER_CLEAR_M, self.climb_m - TOWER_H_M)
        return self._surface_ref() - self.climb_m

    def _watch_floor(self, rng):
        """Every fresh rangefinder reading past the tower edge: follow PX4's floor (z + range) while it settles.
        PX4 holds height on the rangefinder as if the ground were flat - flying off a 1.45 m helipad is a 1.45 m
        step it rejects, dead-reckons through, then resets onto (or slides onto). The laptop knows it's a tower."""
        if self._ground_z is None or not self.ctx.get("current_armed") or not self._floor_tracking:
            return
        floor = self.ctx.get("current_z") + rng                     # PX4 z of whatever the rangefinder is hitting
        self._floor_seen.append((time.monotonic(), floor))
        drift = floor - self._floor_ref_z
        if abs(drift) > 0.05:                                       # PX4's frame sliding onto the floor: slide the target with it
            self._floor_ref_z = floor
            self.ctx.set("setpoint_z", self.ctx.get("setpoint_z") + drift)

    def _floor_settled(self):
        seen = list(self._floor_seen)
        recent = [f for t, f in seen if seen and t >= seen[-1][0] - TOWER_STILL_S]
        if not seen or seen[-1][0] - seen[0][0] < TOWER_STILL_S or max(recent) - min(recent) > TOWER_STILL_M:
            return False
        return not self._aiding or "rng_hgt" in self._aiding.split()   # PX4 back on the rangefinder, not dead-reckoning

    def _range_now(self):
        reading = mavtap.range_reading()
        return reading[0] if reading else 0.0

    @locked
    def _pad_follow(self):
        """Dec 1: still on the pad after arming -> xy setpoint rides PX4's own estimate. True = still on it.
        armed on the pad PX4 dead-reckons (flow can't see 4 cm down): the estimate wanders 5-14 cm off a fixed setpoint
        in the ~3.2 s to liftoff (every log since Sep 30), then PX4 flies that error off for real the instant it's light.
        once off (rangefinder past LIFTOFF_OFF_M, or PX4 z clearly up = no rangefinder) the setpoint stays where it lifted"""
        if self._off_pad:
            return False
        c = self.ctx
        if self._range_now() > LIFTOFF_OFF_M or self._ground_z is None or self._ground_z - c.get("current_z") > LIFTOFF_KILL_M:
            self._off_pad = True
            log.info(f"liftoff: setpoint held at PX4's {c.get('current_x'):+.2f}, {c.get('current_y'):+.2f}")
            return False
        self._carrot = (c.get("current_x"), c.get("current_y"))
        c.set("setpoint_x", self._carrot[0])
        c.set("setpoint_y", self._carrot[1])
        return True

    def _tower_takeoff(self):
        """Tower start (manual: DEXI starts on the Tower Helipad, nothing under it). Heights come from the rangefinder,
        PX4's z is only a relative handle: on the pad it sits 0-10 m off (Nov 6 +9.57, Nov 9 +1.32 = the tower height,
        left over from landing on the floor last flight) and snaps onto the rangefinder ~0.2 m up, again at the edge.
        liftoff aims >= TOWER_SNAP_SAFE_M above PX4's zero (above the drone before AND after the snap) -> snap done:
        climb on the rangefinder, creep forward once a bit up -> floor under it -> clear of the tower -> down to route
        height -> PX4's floor steady -> route. Over the tower it only ever climbs or holds: a short reading = still over it."""
        c = self.ctx
        c.set("setpoint_z", min(self._ground_z - LIFTOFF_AIM_M, -TOWER_SNAP_SAFE_M))
        snapped = lambda: abs(c.get("current_z") + self._range_now()) < TOWER_SNAP_TOL_M
        if not self._wait(lambda: self._range_now() > LIFTOFF_OFF_M and (snapped() or self._range_now() > TOWER_CLEAR_M), CLIMB_WAIT_S,
                          steer=self._pad_follow):
            return c.get("route_running") and self._abort("tower liftoff: rangefinder never read past the pad - never got off it?")
        log.info(f"off the pad ({self._range_now():.2f} m, PX4 z {c.get('current_z'):+.2f}) - climbing on the rangefinder")
        ax, n0, e0 = self.map.axis, c.get("current_x"), c.get("current_y")
        ahead = lambda d: (c.get("current_x") + d * ax[0], c.get("current_y") + d * ax[1])
        exit_point = (n0 + TOWER_EXIT_M * ax[0], e0 + TOWER_EXIT_M * ax[1])
        first_tag = self.map.target(self.map.order[0]) if self.map.order else exit_point
        stamp = blind = creep_at = past = edge = edge_at = edge_rng = cleared_at = None
        last = level = self._range_now()
        board = last < TOWER_H_M / 2                           # what's under the rangefinder: helipad/rail, or the floor
        hits, short_rng, started = 0, 0.0, time.monotonic()
        self._rng_steer = True
        self._state("tower: climb")
        while self._active() and c.get("route_running"):
            self._nav_stamp = now = time.monotonic()
            if not self._flight_ok(climbing=True):
                return False
            reading = mavtap.range_reading()
            rng, fresh = (reading[0], reading[1] != stamp) if reading else (None, False)
            stamp = reading[1] if reading else stamp
            if fresh:
                # jump from the last STEADY reading, not the last one: Nov 12 18:41 the edge came as 0.87 -> 1.40 -> 2.08
                # (beam half on the board), neither step past half the tower -> floor taken for the helipad, sank to 0.9 m over it
                if abs(rng - level) > TOWER_H_M / 2:
                    board, level = rng < level, rng             # stepped down onto the helipad/a rail, or off it onto the floor
                elif abs(rng - last) < TOWER_LEVEL_STEP_M:
                    level = rng
                last = rng
            beyond = edge is not None and (c.get("current_x") - edge[0]) * ax[0] + (c.get("current_y") - edge[1]) * ax[1] > TOWER_PAST_EDGE_M
            short = board and not beyond                        # 0.5 m past the edge it's all floor (16:21 sank to 0.75 m over it)
            if fresh and not short:
                hits += 1
                if hits == TOWER_EDGE_HITS and past is None:
                    past, edge, edge_at, edge_rng = ahead(TOWER_PAST_EDGE_M), ahead(0.0), now, rng
                    self._over_tower, self._floor_tracking, self._floor_ref_z = False, True, c.get("current_z") + rng
                    self._floor_seen.clear()
                    self._state("tower: clearing the edge")
                    log.info(f"off the tower: floor {rng:.2f} m under, {rng - short_rng:.2f} m deeper than the helipad top (slider says {TOWER_H_M:.2f})")
            elif fresh and short:
                hits, short_rng = 0, rng
                if past is not None and cleared_at is None:
                    past = ahead(TOWER_PAST_EDGE_M)             # helipad/rail still under us: clear of it only 0.5 m after the last hit
            # height target over whatever the rangefinder sees. until clear of the tower: climb or hold, never down
            if rng is None:
                err, blind = 0.0, blind or now
                if now - blind > TOWER_RNG_LOST_S:
                    return self._abort(f"rangefinder lost for {TOWER_RNG_LOST_S:.1f} s on the tower start")
            else:
                blind = None
                goal = (TOWER_CLEAR_M if short else self.climb_m if cleared_at
                        else max(TOWER_H_M + TOWER_CROSS_M, min(edge_rng, TOWER_H_M + TOWER_CLEAR_M)) if past is not None else TOWER_H_M + TOWER_CLEAR_M)
                err = (goal - rng if cleared_at and not short       # clear of the tower: both ways
                       else min(TOWER_STEP_MAX_M, TOWER_STEP_UP_M + goal - rng) * min(1.0, (goal - rng) / (TOWER_EASE_M if short else TOWER_EASE_EDGE_M))
                       if rng < goal else 0.0)                       # near it: climb hard, ease in, hold
            lead = err
            if rng is not None and rng + (TOWER_H_M if short else 0.0) > TOWER_CEILING_M:
                lead = min(lead, 0.0)
            with self._command_lock:
                c.set("setpoint_z", c.get("current_z") - max(-TOWER_STEP_DN_M, min(TOWER_STEP_MAX_M, lead)))
            if past is None:
                if creep_at is None and rng and rng > TOWER_FWD_AT_M:
                    creep_at, self._climbing = now, False
                    self._state("tower: climb + creep")
                if creep_at is not None:
                    self._carrot_to_speed(exit_point, TOWER_EXIT_MS, TOWER_LEASH_M)
                    if now - creep_at > TOWER_EXIT_M / TOWER_EXIT_MS + 3.0:
                        return self._abort(f"no floor under the rangefinder after {TOWER_EXIT_M:.1f} m - not on a tower? take tower out of the route (tower slider: {TOWER_H_M:.2f} m)")
                elif now - started > CLIMB_WAIT_S:
                    return self._abort(f"tower climb stuck under {TOWER_FWD_AT_M:.2f} m for {CLIMB_WAIT_S:.0f} s")
            elif cleared_at is None:
                self._carrot_to_speed((past[0] + TOWER_PAST_LEAD_M * ax[0], past[1] + TOWER_PAST_LEAD_M * ax[1]), TOWER_EXIT_MS, TOWER_LEASH_M)
                if now - edge_at > TOWER_SETTLE_S:
                    return self._abort(f"never got {TOWER_PAST_EDGE_M:.1f} m past the tower edge in {TOWER_SETTLE_S:.0f} s")
                if (c.get("current_x") - past[0]) * ax[0] + (c.get("current_y") - past[1]) * ax[1] > -0.15:
                    cleared_at = now
                    self._state("tower: down to route height, PX4 settling")
            else:                                              # forward only, toward the first tag, while PX4 swallows the step
                self._carrot_to_speed(first_tag, TOWER_EXIT_MS, TOWER_LEASH_M)
                if rng is not None and not short and abs(rng - self.climb_m) < TOWER_HANDOVER_M and self._floor_settled():
                    floor = c.get("current_z") + rng
                    with self._command_lock:
                        self._floor_ref_z, self._floor_tracking, self._rng_steer = floor, False, False
                        c.set("setpoint_z", floor - self.climb_m)
                    log.info(f"tower left: {rng:.2f} m over the floor, PX4 settled - route takes over")
                    return True
                if now - cleared_at > TOWER_SETTLE_S:
                    return self._abort(f"PX4 height never settled after the tower edge ({TOWER_SETTLE_S:.0f} s)")
            to_past = (c.get("current_x") - past[0]) * ax[0] + (c.get("current_y") - past[1]) * ax[1] if past else None
            self._tower_row = dict(zip(TOWER_COLS, (int(board), round(level, 3), hits, round(lead, 3),
                                                   "" if to_past is None else round(to_past, 3), int(cleared_at is not None))))
            time.sleep(TICK_S)
        return False

    def _pilot_handover(self):
        """Fly route pressed mid-air: the pilot took off on RC (Dec 3 - takeoff is the flaky part), autonomy from here.
        PX4's z could mean anything (helipad top, floor, half way through swallowing the edge step), so: hold still,
        steer height on the rangefinder, take PX4's floor (z + range) once it holds still - same as after the tower edge.
        Pilot hands over PAST the tower: over the helipad the rangefinder can't tell its top from the floor."""
        c = self.ctx
        started, blind = time.monotonic(), None
        with self._command_lock:
            self._floor_tracking = self._rng_steer = True
        self._floor_seen.clear()
        self._state("handover: PX4 settling")
        while self._active() and c.get("route_running"):
            self._nav_stamp = now = time.monotonic()
            if not self._flight_ok():
                return False
            rng = self._range_now()
            if not rng:
                blind = blind or now
                if now - blind > TOWER_RNG_LOST_S:
                    return self._abort(f"handover: no rangefinder for {TOWER_RNG_LOST_S:.1f} s - can't find the floor")
            else:
                blind, err = None, self.climb_m - rng
                with self._command_lock:
                    if self._ground_z is None:                  # _watch_floor needs a floor to follow
                        self._ground_z = self._floor_ref_z = c.get("current_z") + rng
                    c.set("setpoint_z", c.get("current_z") - max(-TOWER_STEP_DN_M, min(TOWER_STEP_MAX_M, err)))
                if abs(err) < TOWER_HANDOVER_M and self._floor_settled():
                    floor = c.get("current_z") + rng
                    with self._command_lock:
                        self._ground_z = self._floor_ref_z = floor
                        self._floor_tracking = self._rng_steer = False
                        c.set("setpoint_z", floor - self.climb_m)
                    log.info(f"handover: {rng:.2f} m over the floor, PX4 settled after {now - started:.1f} s - route takes over")
                    return True
            if now - started > TOWER_SETTLE_S:
                return self._abort(f"handover: PX4 height never settled on the floor ({TOWER_SETTLE_S:.0f} s)")
            self._hold_pad_tag()                                # a tag under it (tag 0?): stay over it meanwhile
            time.sleep(TICK_S)
        return False

    def _measure_agl(self, agl, stamp, source):
        """Measured height above the pad (rangefinder / tag 0) - logged next to PX4's so a bad estimate shows."""
        if self._ground_z is None or not self._control_running or not all(type(v) in (int, float) and math.isfinite(v) for v in (agl, stamp)):
            return
        self._agl_meas = (agl, source, time.monotonic())
        if source == "range" and self.ctx.get("current_armed") and (self._floor_tracking or self._rng_steer):
            self._height_off = None     # tower start: PX4's z is only a relative handle. 17:48: a reading taken in the pad snap's
            return                      # instant (-1.0) went stale here, never cleared -> "PX4 height off" safety land 1 s up
        if source == "range" and self.ctx.get("current_armed"):
            off = self._height() - agl
            self._note("PX4 height vs rangefinder", f"off by {round(off * 2) / 2:+.1f} m" if abs(off) >= PX4_HEIGHT_WARN_M else "agree")
            bad = abs(off) >= PX4_HEIGHT_WARN_M
            self._height_off = (off, self._height_off[1] if bad and self._height_off else time.monotonic()) if bad else None

    def _pad_shift(self, dz, new_z):
        """How far the pad moved in PX4's frame on a height reset. Both kinds happen with baro off (Nov 6):
        18:28 +1.03 = PX4 moved its origin, pad moved with it (not following it climbed at 1.2 m/s -> safety land);
        18:17 -0.15 = PX4 fixing a liftoff-gap error, pad didn't move (following it hovered ~10 cm high).
        Only the rangefinder tells them apart: re-anchor the pad on it when it's fresh, else trust the delta."""
        reading = mavtap.range_reading()
        if not dz or self._ground_z is None or type(new_z) not in (int, float) or not math.isfinite(new_z):
            return dz
        if not reading or time.monotonic() - reading[1] > RESET_RANGE_AGE_S:
            return dz
        if self._over_tower and self._floor_ref_z is not None:
            # over the helipad the rangefinder may be hitting its top OR the floor past its edge (19:14: PX4 reset -10.76
            # onto a floor reading 3 cm into the climb). the two answers sit TOWER_H_M apart - take the one nearer PX4's own
            hits = (new_z + reading[0] - self._ground_z, new_z + reading[0] - self._floor_ref_z)
            return min(hits, key=lambda shift: abs(shift - dz))
        return new_z + reading[0] - self._surface_ref()

    def _shift_frame(self, dn, de, dz):
        """Everything stored in PX4's local frame, moved by a reset delta (dz = how far the pad moved)."""
        c = self.ctx
        for key, d in (("setpoint_x", dn), ("setpoint_y", de), ("setpoint_z", dz)):
            c.set(key, c.get(key) + d)
        self._carrot = (self._carrot[0] + dn, self._carrot[1] + de)
        if self._flight_origin is not None:
            n0, e0, yaw = self._flight_origin
            self._flight_origin = (n0 + dn, e0 + de, yaw)
        self._floor_seen.clear()                                   # PX4 z just jumped: the stillness window starts over
        for attr in ("_ground_z", "_floor_ref_z", "_floor_z", "_arm_z"):
            if getattr(self, attr) is not None:
                setattr(self, attr, getattr(self, attr) + dz)
        self._tag_home = self._tag_home and [(n + dn, e + de, t) for n, e, t in self._tag_home]
        self._fixes = {k: ((p[0] + dn, p[1] + de), rel, t) for k, (p, rel, t) in self._fixes.items()}
        self._map_hits = {k: ((p[0] + dn, p[1] + de), t, n) for k, (p, t, n) in self._map_hits.items()}
        if self.map is not None:
            self.map.shift(dn, de)

    def _emit_pose(self):
        for axis in ("x", "y", "z", "heading"):
            self.ctx.bus.emit(f"ro_{axis}", round(self.ctx.get(f"current_{axis}"), 2))
        self._emit_arrows()
        self.ctx.bus.emit("flight_tick", self._snapshot())
        start = self._start_status()
        if self.ctx.bus.last.get("ro_start") != start:     # dashboard line under Fly route - only on change
            self.ctx.bus.emit("ro_start", start)

    def _start_status(self):
        """What Fly route would do right now. Mid-air (pilot flying) it says ready or what's in the way."""
        if self.ctx.get("route_running"):
            return "flying the route"
        if not self._airborne():
            return "on the ground: Fly route takes off by itself"
        why = self._air_start_error() or self._telemetry_error()
        camera_age = time.monotonic() - (self.ctx.get("camera_at") or -math.inf)
        if not why and camera_age > CAMERA_LIVE_S:
            why = f"camera feed stalled ({camera_age:.0f} s)"
        if why:
            return f"mid-air start NOT ready: {why}"
        mode = NAV_NAMES.get(self.ctx.get("current_flight_mode"), "?")
        return f"mid-air start READY ({mode}, {mavtap.range_reading()[0]:.2f} m up) - past the helipad edge? press Fly route"

    def _air_start_error(self):
        """Mid-air start needs the rangefinder: the floor is all it goes on (PX4's z could mean anything)."""
        reading = mavtap.range_reading()
        if not reading:
            return "no rangefinder reading - can't find the floor"
        if not AIR_START_M[0] <= reading[0] <= AIR_START_M[1]:
            return f"{reading[0]:.2f} m up - hold it {AIR_START_M[0]:.1f}-{AIR_START_M[1]:.1f} m over the floor"
        return None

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
            "tag_conf": fix.get("conf", ""),        # detector's read quality - lets us check if low-conf fixes are the bad ones
            "settle": settle.why if settle else "",
            "nudge_n": r(self._hover_offset[0]), "nudge_e": r(self._hover_offset[1]),
            "aiding": self._aiding,
            "agl_meas": r(self._agl_meas[0]) if self._agl_meas and time.monotonic() - self._agl_meas[2] < RANGE_AGE_S else "",
            "agl_src": self._agl_meas[1] if self._agl_meas and time.monotonic() - self._agl_meas[2] < RANGE_AGE_S else "",
            "px4_agl": r(self._height()) if self._ground_z is not None else "",
            "tower": int(self._over_tower),
            **self._tower_row,
            # PX4's own accuracy guess + the raw rangefinder, so a bad estimate shows up before it bites
            "eph": r(self._lpos.get("eph"), 2), "evh": r(self._lpos.get("evh"), 2),
            "rng": r(self._lpos.get("dist_bottom")), "rng_ok": int(bool(self._lpos.get("dist_bottom_valid"))) if self._lpos else "",
            "stuck": r(stuck[0], 2) if (stuck := self._stuck_metric()) else "",
            "trim": r(self._height_trim),      # how close to the STUCK_M landing, every tick
            "batt_v": self.ctx.bus.last.get("battery_voltage", ""),   # Dec 1: 23:59 "Emergency battery level" arm denial, no volts anywhere
            **mavtap.row(),
            **wifi_log.row(),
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
                            f"handled {late * 1000:.0f} ms after arrival (laptop side), {self._link_note()}")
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
        was_resting = "vehicle_at_rest" in self._aiding.split()
        self._aiding = " ".join(k[3:] for k, v in sorted(payload.items()) if v is True and k.startswith("cs_"))
        if was_resting and "vehicle_at_rest" not in self._aiding.split() and not self.ctx.get("current_armed"):
            self._rest_drops.append(time.monotonic())
            tap = mavtap.row()
            log.info(f"PX4 stopped calling the drone at rest (on the ground, disarmed): vibration {tap['vib'] or '?'} m/s/s, "
                     f"accel clipping {tap['clip'] if tap['clip'] != '' else '?'}, {self._restless()} drops in {REST_WINDOW_S:.0f} s")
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
        self._note("flight mode", NAV_NAMES.get(self.ctx.get("current_flight_mode"), self.ctx.get("current_flight_mode")))   # pilot handover: altitude -> offboard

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
            if self._restless() >= REST_DROPS_BAD and not self.ctx.get("current_armed"):
                return (f"PX4 estimate invalid - it keeps deciding the drone isn't sitting still ({self._restless()}x in "
                        f"{REST_WINDOW_S:.0f} s) and drops its position. Floor, hands off, nothing touching it; still flapping -> power-cycle and check the FC mount")
            return "PX4 estimate invalid"
        return None

    def _restless(self):
        return sum(1 for t in self._rest_drops if time.monotonic() - t <= REST_WINDOW_S)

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
            self._ground_z = self._flight_origin = self._floor_ref_z = None
            self._over_tower = self._floor_tracking = self._rng_steer = self._trim_on = False
            self._height_trim, self._trim_at = 0.0, None
            self._agl_meas = self._height_off = None
            self._tower_row = dict.fromkeys(TOWER_COLS, "")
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
                    # position only. Nov 9 tried z=NaN + velocity: PX4 stopped following anything (climb told to rise, sank)
                    out_z = self._out_z()
                    self.ros.publish(*TRAJECTORY_SETPOINT, {
                        "timestamp": stamp,
                        "position": [self.ctx.get("setpoint_x"), self.ctx.get("setpoint_y"), out_z],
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
            for axis, v in (("x", self.ctx.get("setpoint_x")), ("y", self.ctx.get("setpoint_y")), ("z", out_z)):
                self.ctx.bus.emit(f"ro_sp{axis}", round(v * 100) / 100)
            threading.Event().wait(1.0 / LOOP_HZ)

    def _out_z(self):
        """setpoint_z as sent to PX4: minus the height trim, which creeps toward whatever keeps the rangefinder on climb_m."""
        now = time.monotonic()
        dt, self._trim_at = min(0.2, now - (self._trim_at or now)), now
        reading = mavtap.range_reading()
        if self._trim_on and reading and now - reading[1] < 0.3:
            err = max(-0.5, min(0.5, self.climb_m - reading[0]))            # + = too low
            self._height_trim = max(-HEIGHT_TRIM_MAX_M, min(HEIGHT_TRIM_MAX_M, self._height_trim + err * dt / HEIGHT_TRIM_TAU_S))
            if not self._rng_steer:
                return self.ctx.get("setpoint_z") - self._height_trim - HEIGHT_TRIM_P * err
        return self.ctx.get("setpoint_z") - self._height_trim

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
        if abs(side) > MAX_LATERAL_M + ENVELOPE_GROWTH * max(0.0, along) or not -ENVELOPE_BEHIND_M <= along <= HELIPAD_TO_TAG0_M + max(self.map.length, self.map.planned) + 0.5:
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
        if self.ctx.get("current_armed") and not self._climbing:
            why = self._position_stuck() or why
        reading = mavtap.range_reading()
        if reading and (not self._range or reading[1] > self._range[1]):
            self._range = reading
            self._watch_floor(reading[0])
            self._measure_agl(*reading, "range")
        meas = self._agl_meas
        # Nov 6 18:06: PX4 said 1.4 m, tag and rangefinder said 0.7 - and this never ran: no range reading, and route flights were exempt
        if ((self._hover_running or self._navigation_started) and self._height_off and meas and meas[1] == "range" and time.monotonic() - meas[2] < RANGE_AGE_S
                and time.monotonic() - self._height_off[1] > PX4_HEIGHT_BAD_S):
            why = f"PX4 height {self._height_off[0]:+.1f} m off the rangefinder - estimate drifting (baro on? EKF2_BARO_CTRL should be 0)"
        if self._offboard_seen and self._fresh("mode") and (not self.ctx.get("current_armed") or self.ctx.get("current_flight_mode") != OFFBOARD_NAV_STATE):
            self.stop()
            self._status("pilot/PX4 left offboard - autonomy stopped")
            return False
        fake = "fake_hgt" in self._aiding.split()
        if self._offboard_seen and (not self.ctx.get("position_valid") or (fake and self._climbing)):
            why = "PX4 estimate invalid" if not fake else "PX4 lost all height sources (fake_hgt)"
            if self._climbing and self.ctx.get("current_armed") and self._valid_agl is not None and self._valid_agl < LIFTOFF_KILL_M:
                log.warning(f"SAFETY KILL: {why} during liftoff, {self._valid_agl:.2f} m up - Land would be blind")
                reading = mavtap.range_reading()
                on_pad = self.ctx.get("route_running") and self._valid_agl < LIFTOFF_OFF_M and not (reading and reading[0] > LIFTOFF_OFF_M)
                self.kill()
                # Nov 2: the rangefinder reads under its minimum sitting on the pad; PX4 drops it the moment it
                # calls itself in_air, and with the baro off there's no height until ~0.2 m up (6 of 9 died here)
                # Nov 3 tried baro on at noise 15 to cover this gap - it dragged PX4's height 1.3-2x high in every flight after. don't
                self._status("PX4 lost height at liftoff (rangefinder gap) - motors cut. Retry; if it keeps happening, tell Claude - not the baro")
                if on_pad:
                    self._retry_from_pad()
                return False
        elif self._ground_z is not None and self.ctx.get("position_valid"):
            self._valid_agl = self._height()
        if why:
            with self._command_lock:
                if not self._active(generation):
                    return False
                armed = self.ctx.get("current_armed")
                log.warning(f"SAFETY {'LAND' if armed else 'STOP'}: {why}")   # the reason first, then the command
                log.warning(f"  at abort: {self._safety_context()}")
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
                    self._offboard_seen = bool(self.ctx.get("current_armed"))   # on the pad it isn't flying yet - _begin_flight sets it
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
                    self._offboard_seen = bool(self.ctx.get("current_armed"))
                else:
                    self._failed_start(generation)
            return ready

    def land(self, touchdown=True):
        # Dec 2: touchdown cut on EVERY Land - Oct 1 x3: Land button, slid in at 0.5-0.9 m/s, Kill by hand 2-3 s later.
        # in the air the rangefinder reads -1 (unknown) never 0, so the cut can't fire high up
        with self._command_lock:
            if not self._active():
                return False
            generation = self._cancel()
            self.dexi.land()
        self._status("land requested - awaiting flight telemetry")
        threading.Thread(target=self._run_worker, args=(lambda: self._confirm_land(touchdown), generation), daemon=True).start()
        return True

    def _soft_land(self, last=None):
        """Planned landings: we fly down slowly in offboard, then PX4 Land for the last 15 cm.
        Nov 6 18:17: PX4's Land came down at 0.65 m/s all the way - its 0.3 m/s crawl needs dist_bottom_valid,
        never True with range as the height reference. Safety landings skip this: PX4 Land at once."""
        c = self.ctx
        deadline = time.monotonic() + DESCEND_TIMEOUT_S
        log.info(f"height trim was {self._height_trim:+.2f} m over the route")
        # trim off AND zeroed: the descent setpoint is PX4's own z + DESCEND_LEAD_M every tick, and a held trim comes straight
        # off that lead - +0.25 left over = no descent at all until the timeout drops it on PX4 Land from wherever it is.
        # 11-11 16:16/16:25 came down at 0.19 m/s only because the trim happened to be ~0 by then
        self._trim_on, self._height_trim = False, 0.0
        self._state("descend")
        lean = (0.0, 0.0)
        while self._active() and time.monotonic() < deadline:
            self._nav_stamp = time.monotonic()
            if not self._flight_ok():
                return False                                # the watchdog already landed or stopped it
            heights = [h for h in (self._height() if self._ground_z is not None else None,
                                   (mavtap.range_reading() or (None,))[0]) if h is not None]
            if not heights or min(heights) <= DESCEND_TO_M:
                break                                       # lower of the two: a PX4 height glitch hands over early, never climbs back
            fix = self._fixes.get(last)
            fresh = fix and time.monotonic() - fix[2] < VISION_AGE_S
            if fresh:
                lean = tuple(max(-LAND_LEAN_MAX_M, min(LAND_LEAN_MAX_M, l + d * TICK_S / LAND_LEAN_TAU_S)) for l, d in zip(lean, fix[1]))
            if last in self._seen:                          # route: steer onto the last tag all the way down. 11-11 15:53:
                aim = self.map.target(last)                  # came down unsteered, drifted off tag 6 under 0.6 m
                self._carrot_to((aim[0] + lean[0], aim[1] + lean[1]))
            off = fresh and math.hypot(*fix[1]) > CENTER_OUT_M
            c.set("setpoint_z", c.get("current_z") + (0.0 if off else DESCEND_LEAD_M))     # off the tag: stop, slide back, go on
            time.sleep(TICK_S)
        log.info(f"descend: handing over to PX4 Land at {min(heights):.2f} m" if heights else "descend: no height - PX4 Land")
        return self.land(touchdown=True) if self._active() else False

    def _touched_down(self):
        """Planned landing, PX4 Land flying the last bit: cut the motors once the rangefinder says it's on the floor."""
        deadline, since = time.monotonic() + TOUCHDOWN_WAIT_S, None
        while self._active() and self.ctx.get("current_armed") and time.monotonic() < deadline:
            reading = mavtap.range_raw()
            since = (since or time.monotonic()) if reading and 0 <= reading[0] < TOUCHDOWN_RNG_M else None
            if since and time.monotonic() - since >= TOUCHDOWN_S:
                log.info(f"touchdown: rangefinder {reading[0]:.3f} m for {TOUCHDOWN_S:.1f} s - motors off")
                return self.kill()
            time.sleep(0.02)

    def _confirm_land(self, touchdown=False):
        accepted = lambda: self._fresh("status") and self.ctx.get("nav_state") in (18, 20)
        if not self._wait_for(accepted, LAND_CONFIRM_S, "land NOT confirmed - take over on RC"):
            return
        self._status("landing mode confirmed")
        if touchdown:
            self._touched_down()
            if not self._active():
                return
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
                self._status("previous flight worker is still running" if self.route is not None else "no route configured")
                return False
            why = self._preflight()
            camera_age = time.monotonic() - (self.ctx.get("camera_at") or -math.inf)
            if not why and camera_age > CAMERA_LIVE_S:
                why = f"camera feed stalled ({camera_age:.0f} s since the last frame) - not starting the route. Wi-Fi? log.txt 'camera stall'"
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
            self.ctx.set("setpoint_z", self._hold_z())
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

    def set_hover_tag(self, tag_id):
        """Hover-tag box. Not mid-hover: _hover_slid's floor spot belongs to the old tag -> false slide land"""
        try:
            tag_id = int(tag_id)
        except (TypeError, ValueError):
            return False
        if tag_id not in ROUTE_COLOR_BY_ID or self._hover_running:   # on_tags drops every other id -> never seen
            self.ctx.bus.emit("hover_tag", self.hover_tag)    # snap the box back
            return False
        self.hover_tag, self._tag_home = tag_id, None
        self.ctx.bus.emit("hover_tag", self.hover_tag)
        log.info(f"hover tag -> {self.hover_tag}")
        return True

    @locked
    def set_tuning(self, payload, saved=False):
        """Live route-calibration knobs. On the Pi they're kept in SAVED_TUNING (saved=True = replaying it);
        proven settings still belong in the constants at the top of this file."""
        global CAM_HFOV_DEG, CAM_ROT_DEG, CAM_MIRROR, HELIPAD_TO_TAG0_M, TAG0_SIDE_M, SPEED_MS, ROUTE_TAGS, TAG_GAP_M, TOWER_H_M, ROUTE_FROM_TOWER
        if not isinstance(payload, dict):
            return
        if not saved and (self._control_running or not self._fresh("mode") or self.ctx.get("current_armed")):
            # Nov 3 16:42:56: said "land and disarm" while disarmed - the real reason was stale PX4 status over Wi-Fi
            self._status("tuning refused - " + ("no fresh PX4 status (link?) - try again in a moment" if not self._fresh("mode")
                                               else "land and disarm first"))
            return self._emit_tuning()          # snap the sliders back
        key, value = payload.get("key"), payload.get("value")
        limits = {
            "cam_hfov": (40.0, 100.0), "cam_rotation": (0, 270),
            "tag0_distance": (0.0, 5.0), "tag0_side": (-1.0, 1.0),
            "route_speed": (0.1, 1.0), "tag_gap": TAG_GAP_RANGE_M, "tower_height": (0.0, 2.0),
        }
        if key == "route_tags":
            words = [t.strip().lower() for t in str(value).replace(" ", ",").split(",") if t.strip()]
            tower = bool(words) and words[0] in ("tower", "t")      # only as the start: that's where the helipad is
            try:
                tags = [int(t) for t in words[tower:]]
            except ValueError:
                self._status("route: tag numbers, optionally starting with tower - e.g. tower,0,1")
                return self._emit_tuning()
            if not tags or len(set(tags)) != len(tags) or not set(tags) <= set(ROUTE_COLOR_BY_ID):    # one tag = tower -> tag 0 -> land test
                self._status(f"route needs different tags from {sorted(ROUTE_COLOR_BY_ID)}, e.g. tower,0 or 0,1")
                return self._emit_tuning()
            ROUTE_TAGS, ROUTE_FROM_TOWER = tags, tower
            value = ["tower"] * tower + tags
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
            if key == "tower_height": TOWER_H_M = value
        else:
            return
        log.info(f"tuning {key} -> {value}")
        if SAVED_TUNING and not saved:
            self._saved_tuning[key] = payload.get("value")      # as typed: route_tags replays through the parser above
            try:
                SAVED_TUNING.write_text(json.dumps(self._saved_tuning))
            except OSError as exc:
                log.warning(f"couldn't save tuning to {SAVED_TUNING}: {exc}")
        self._emit_tuning()

    def _emit_tuning(self):
        values = {
            "cam_hfov": CAM_HFOV_DEG, "cam_rotation": CAM_ROT_DEG,
            "cam_mirror": CAM_MIRROR, "tag0_distance": HELIPAD_TO_TAG0_M,
            "tag0_side": TAG0_SIDE_M, "route_speed": SPEED_MS,
            "route_tags": ["tower"] * ROUTE_FROM_TOWER + ROUTE_TAGS, "tag_gap": TAG_GAP_M, "tower_height": TOWER_H_M,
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
        if "w" not in payload:      # native C node: full /cam0 frame = camera_info size (_project_tag rejects corners off it)
            payload = {**payload, "w": self._camera_info.get("width"), "h": self._camera_info.get("height")}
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
            if not self.ctx.get("route_running") and captured - self._tag_said.get(tag_id, -9.0) > 2.0:
                self._tag_said[tag_id] = captured   # Nov 23: check the onboard tags by hand, props off, no Run route
                log.info(f"tag {tag_id} seen ({payload.get('_navigation_source', '?')}): {dn * 100:+.0f} cm N {de * 100:+.0f} cm E, camera {altitude:.2f} m above it")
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
                              "pose": pose, "altitude": altitude, "conf": det.get("confidence", "")}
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
        if corners.min() < 0 or corners[:, 0].max() > info["width"] or corners[:, 1].max() > info["height"]:
            return None             # corners off the calibrated frame = detector ran on another resolution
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
            "cam_rot": CAM_ROT_DEG, "cam_mirror": int(CAM_MIRROR), "conf": self._last_fix["conf"],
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
            if not self.offboard_mode() or (not was_armed and not self._pad_sync()) or not self.arm() or not self._active():   # offboard first - see run_route
                return self._abort("hover startup failed") if self._active() else None
            with self._command_lock:
                if not self._begin_flight():
                    return
                airborne = was_armed and not ground
                self._ground_z = c.get("current_z") + self.climb_m if airborne else c.get("current_z")
                self._floor_z = self._floor_ref_z = self._ground_z      # hover test is a floor thing - no tower
                self._over_tower = False
                self._carrot = (c.get("current_x"), c.get("current_y"))
                c.set("setpoint_x", self._carrot[0])
                c.set("setpoint_y", self._carrot[1])
                self._agl_meas = self._height_off = self._tag_home = None
                self._off_pad = airborne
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
            self._state(f"acquiring tag {self.hover_tag}")
            lost_since = centering_since = time.monotonic()
            errors = deque()
            held = False
            held_since = None
            while self._hover_running and self._active():
                self._nav_stamp = time.monotonic()
                if not self._flight_ok():
                    return
                now = time.monotonic()
                fix = self._fixes.get(self.hover_tag)
                if fix and math.hypot(*fix[1]) <= HOVER_MAX_CORRECTION_M:
                    settle.observe(fix[1], fix[2])
                settled = self._settled(settle)  # must reset its timer on stale ticks too
                if not settle.fresh(now):
                    if now - (settle.last[1] if settle.last else lost_since) > HOVER_TAG_TIMEOUT_S:
                        return self._abort(f"tag {self.hover_tag} lost or not in view")
                    time.sleep(TICK_S)
                    continue
                self._steer_to_tag(self.hover_tag)
                if why := self._hover_slid():
                    return self._abort(why)
                errors.append((now, math.hypot(*settle.last[0])))
                while len(errors) > 1 and now - errors[0][0] > HOVER_WRONG_WAY_S:
                    first = errors.popleft()
                    if errors[-1][1] - first[1] > HOVER_WRONG_WAY_M:
                        return self._abort("tag error grew while steering - PX4 drifting unseen (flow: light/shadow, battery) or camera geometry")
                if settled:
                    if not held:
                        held = True
                        held_since = held_since or now
                        self._status(f"hover settled over tag {self.hover_tag}")
                elif held and not settle.centered:
                    held, centering_since = False, now
                elif not held and now - centering_since > CENTER_S:
                    return self._abort(f"never settled over tag {self.hover_tag} ({settle.why})")
                self._state("hover settled" if held else f"hover: {settle.why}")
                if self.hover_s and held_since and now - held_since >= self.hover_s:
                    return self._soft_land()
                self.ctx.bus.emit("stability_error", f"{math.hypot(*settle.last[0]) * 100:.0f} cm")
                time.sleep(TICK_S)
        except Exception as exc:
            self._abort(f"hover test crashed: {exc}")

    def _wait_hover(self, ready, timeout):
        deadline = time.monotonic() + timeout
        high_since = None
        while self._hover_running and self._active():
            now = self._nav_stamp = time.monotonic()
            if not self._flight_ok(climbing=True) or now > deadline:
                return False
            if ready():
                return True
            if self._pad_follow():
                time.sleep(TICK_S)
                continue
            self._steer_to_tag(self.hover_tag)
            high_since = high_since or (self._ground_z - self.ctx.get("current_z") >= HOVER_SEE_TAG_M and now) or None
            fix = self._fixes.get(self.hover_tag)
            if high_since and now - max(high_since, fix[2] if fix else 0) > HOVER_TAG_TIMEOUT_S:
                self._abort(f"tag {self.hover_tag} not in view {HOVER_SEE_TAG_M} m up - the drone slid off it at liftoff "
                            f"(flow sensor blind over plain cardboard/floor) or it's not under the drone")
                return False
            if why := self._hover_slid():
                self._abort(why)
                return False
            time.sleep(TICK_S)
        return False

    def _hover_slid(self):
        """tag sits still on the floor, so its spot in PX4's frame wandering = PX4's position is wrong. "" = fine"""
        fix = self._fixes.get(self.hover_tag)
        if not fix or not 0 <= time.monotonic() - fix[2] <= VISION_AGE_S:
            return ""
        spots = self._tag_home = self._tag_home or []
        if not spots or spots[-1][2] != fix[2]:                     # one spot per camera fix, not per tick
            spots.append((*fix[0], fix[2]))
        del spots[HOVER_SLIDE_N:-HOVER_SLIDE_N]                     # keep the first + latest few
        if len(spots) < HOVER_SLIDE_N:
            return ""
        mid = lambda part: (statistics.median(p[0] for p in part), statistics.median(p[1] for p in part))
        slid = math.dist(mid(spots[-HOVER_SLIDE_N:]), mid(spots[:HOVER_SLIDE_N]))
        return "" if slid < HOVER_SLIDE_M else (
            f"PX4 can't see the drone move: tag {self.hover_tag} slid {slid:.2f} m in PX4's frame - flow sensor blind "
            f"(bare floor like plain cardboard/mats, or the drone's own shadow) - fly over the textured game mat")

    @locked
    def _steer_to_tag(self, tag_id, offset=None, speed=HOVER_SPEED_MS):
        fix = self._fixes.get(tag_id)
        if not self._active() or not fix or not 0 <= time.monotonic() - fix[2] <= VISION_AGE_S or math.hypot(*fix[1]) > HOVER_MAX_CORRECTION_M:
            return False
        offset = self._hover_offset if offset is None else offset
        self._carrot_to_speed((fix[0][0] + offset[0], fix[0][1] + offset[1]), speed, HOVER_LEASH_M)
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

    def _stuck_metric(self):
        """(mismatch, flown, moved) over the last STUCK_WINDOW_S: PX4's velocity integrated vs its position change. None = too little history"""
        poses = list(self._capture_poses)       # stamp, reset, x, y, z, vx, vy, ...
        if not poses:
            return None
        last = poses[-1]
        window = [p for p in poses if last[0] - p[0] <= STUCK_WINDOW_S and p[1] == last[1]]   # resets jump x/y on purpose
        if last[0] - window[0][0] < STUCK_WINDOW_S * 0.9:
            return None
        flown = [sum(a[i] * (b[0] - a[0]) for a, b in zip(window, window[1:])) for i in (5, 6)]
        moved = (last[2] - window[0][2], last[3] - window[0][3])
        return math.dist(flown, moved), math.hypot(*flown), math.hypot(*moved)

    def _position_stuck(self):
        stuck = self._stuck_metric()
        if not stuck or stuck[0] < STUCK_M:
            return ""
        return (f"PX4 position broken: its velocity says {stuck[1]:.2f} m in {STUCK_WINDOW_S:.1f} s, "
                f"its position moved {stuck[2]:.2f} m - it can't tell where it is "
                f"(Nov 12: the flow sensor was locked on the drone's own shadow - light the floor evenly)")

    def _safety_context(self):
        """One line of what the controller saw when it gave up, so events.txt alone explains an abort.
        Never raises - it runs on the landing path."""
        try:
            c, fix, now = self.ctx, self._last_fix or {}, time.monotonic()
            stuck, tap = self._stuck_metric(), mavtap.row()
            f2 = lambda v: f"{v:+.2f}" if isinstance(v, (int, float)) else "?"
            tag = (f"tag {fix['tag']} {math.hypot(fix['dn'], fix['de']):.2f} m off, {now - fix['captured']:.1f} s old"
                   if fix else "no tag yet")
            return (f"{c.bus.last.get('route_state', '')} | alt {self._altitude_src()[0]:.2f} m | "
                    f"PX4 {f2(c.get('current_x'))},{f2(c.get('current_y'))} v {f2(c.get('current_vx'))},{f2(c.get('current_vy'))} | "
                    f"setpoint {f2(c.get('setpoint_x'))},{f2(c.get('setpoint_y'))} | {tag} | "
                    f"stuck {f'{stuck[0]:.2f}' if stuck else '?'} | eph {self._lpos.get('eph', '?')} | "
                    f"flow q {tap['of_q'] if tap['of_q'] != '' else '?'} | aiding {self._aiding or '?'} | "
                    f"pose {now - self._sample_stamps.get('pose', -math.inf):.1f} s old, {self._link_note()}")
        except Exception as exc:
            return f"context unavailable ({exc})"

    def _link_note(self):
        """Which side a telemetry stall is on: PX4's MAVLink arrives over the same Wi-Fi but not through rosbridge."""
        age = mavtap.link_age()
        if age is None:
            return "MAVLink tap off - can't tell Wi-Fi from rosbridge"
        return f"MAVLink {age:.1f} s old - " + ("Wi-Fi itself is stalling" if age > 1.0 else "Wi-Fi is fine, rosbridge/the Pi is behind")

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
    def _carrot_to_speed(self, target, speed, leash=None):
        """carrot toward target at speed; leash = never further than this from the drone (a stalled PX4 can't be pulled harder)"""
        if not self._active():
            return
        step = speed * TICK_S
        dn, de = target[0] - self._carrot[0], target[1] - self._carrot[1]
        distance = math.hypot(dn, de)
        self._carrot = tuple(target) if distance <= step else (self._carrot[0] + dn / distance * step, self._carrot[1] + de / distance * step)
        if leash is not None:
            x, y = self.ctx.get("current_x"), self.ctx.get("current_y")
            k = min(1.0, leash / max(math.hypot(self._carrot[0] - x, self._carrot[1] - y), 1e-9))
            self._carrot = (x + (self._carrot[0] - x) * k, y + (self._carrot[1] - y) * k)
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
        if was_armed and not ground and (why := self._air_start_error()):
            self._status(f"route refused: {why} - pilot keeps flying")      # before any mode switch
            return self.stop()
        if not was_armed and (why := self._takeoff_height_error()):
            self._status(f"route refused: {why}")
            return self.stop()
        # offboard FIRST, then arm. Nov 6 19:53 + 20:00: armed in Stabilized (RC stick = thrust, it had just refused
        # "high throttle"), offboard 0.1 s later - airborne in 0.9 s, PX4 fell to fake_hgt, liftoff kill. every flight
        # that armed already in offboard got PX4's own spool-up + takeoff ramp and lifted clean (in_air ~1.8 s)
        if not self.offboard_mode() or (not was_armed and not self._pad_sync()) or not self.arm() or not self._active():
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
            self._floor_ref_z = None if airborne else self._ground_z + (TOWER_H_M if ROUTE_FROM_TOWER else 0.0)
            self._over_tower, self._floor_tracking = not airborne and ROUTE_FROM_TOWER and TOWER_H_M > 0, False
            self._off_pad = airborne
            climb_z = c.get("current_z") if airborne else self._hold_z()
            c.set("setpoint_z", climb_z)
            c.set("setpoint_heading", yaw)
        self._state("climb")
        self._climbing = not airborne
        self._climb_tag = None
        self._noted.pop("climb steering", None)    # log it fresh every flight
        target_z = lambda: climb_z if self._ground_z is None else self._hold_z()
        aiming = not airborne and self._ground_z - LIFTOFF_AIM_M < climb_z
        if aiming:
            c.set("setpoint_z", self._ground_z - LIFTOFF_AIM_M)

        def climb_steer():
            nonlocal aiming
            reading = mavtap.range_reading()
            if aiming and ((reading and reading[0] > LIFTOFF_OFF_M) or self._height() > self._ground_z - self._hold_z()):
                aiming = False
                c.set("setpoint_z", self._hold_z())
                log.info(f"off the pad ({reading[0] if reading else self._height():.2f} m) - aiming at hover height now")
            if not self._pad_follow():
                self._hold_pad_tag()
        if airborne:                               # pilot flew the takeoff: find the floor, then the route
            if not self._pilot_handover():
                return
        elif self._over_tower:                     # tower start: rangefinder + vertical speed, its own liftoff -> route handoff
            left = self._tower_takeoff()
            self._climbing = False
            if not left:
                return
        else:
            climbed = self._wait(lambda: abs(c.get("current_z") - target_z()) < 0.15 and abs(c.get("current_vz")) < TAKEOFF_VZ_MS,
                                 CLIMB_WAIT_S, steer=climb_steer)
            self._climbing = False
            log.info(f"climb {'done' if climbed else 'FAILED'}: {self._climb_report()}")
            if not climbed:
                return c.get("route_running") and self._abort("never reached hover height")
        self._trim_on = True
        log.info(f"route {self.map.order}, {self.map.gap:.2f} m apart, {self.climb_m:.2f} m up: {self._view_report()}")
        for tag_id, next_id in zip(self.map.order, self.map.order[1:]):    # fly through: the tags steer, the lights check off
            if not self._pass_tag(tag_id, next_id):
                return c.get("route_running") and self._abort(f"lost at tag {tag_id}")
            if airborne and len(self.map.fixed) >= 2 and self._flight_origin[2] == yaw:
                # pilot start: the nose was lined up by eye (sim: 10 deg off = envelope land by tag 3). two checked tag
                # fixes know the real line - re-aim the fixed envelope on it, from where the helipad would be
                with self._command_lock:
                    self._flight_origin = (*self.map.at(-HELIPAD_TO_TAG0_M), math.atan2(self.map.axis[1], self.map.axis[0]))
                log.info(f"envelope re-aimed on the tag line: nose was {math.degrees(wrap(yaw - self._flight_origin[2])):+.1f} deg off it")
        if not self._fly_to_tag(self.map.order[-1]):                         # stop + centre only where it lands
            return c.get("route_running") and self._abort(f"lost at tag {self.map.order[-1]}")
        self._state("land")
        if self._wait(lambda: False, LAND_LED_S):
            return
        if self._active() and c.get("route_running"):
            self._soft_land(self.map.order[-1])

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
        started = seen_at = time.monotonic()
        while self._tick():
            fix = self._fixes.get(tag_id)
            if fix:
                settle.observe(fix[1], fix[2])
            target = self.map.target(tag_id)
            self._carrot_to(target)
            if settle.fresh(time.monotonic()) or self._carrot != target:    # still flying over from afar: may not be in view yet
                seen_at = time.monotonic()
            elif time.monotonic() - seen_at > TAG_LOST_S:
                log.warning(f"lost sight of tag {tag_id} for {TAG_LOST_S:.1f} s while centering - not steering blind on PX4's position")
                return False
            if self._settled(settle):
                self._checkpoint(tag_id)
                return True
            self._state(f"center {tag_id}: {settle.why}")
            if time.monotonic() - started > CENTER_S or self._dist(departure) > MAX_SEGMENT_M:
                return False
        return False

    def _pass_tag(self, tag_id, next_id):
        """Fly the line through tag_id toward next_id without stopping: every fix re-aims the line, the LED lights
        once the tag is fixed and under/behind us. Missed it by PASS_MISS_M -> back to the stop-and-centre way."""
        self._state(f"pass {tag_id}")
        started = time.monotonic()
        departure = (self.ctx.get("current_x"), self.ctx.get("current_y"))
        while True:
            mark, end = self.map._along(tag_id), self.map._along(next_id)      # every fix can re-learn the gap: re-read
            if not self._tick() or time.monotonic() - started > TRANSIT_TIMEOUT_S or self._dist(departure) > MAX_SEGMENT_M:
                return False
            along = self.map.along_side(self.ctx.get("current_x"), self.ctx.get("current_y"))[0]
            if tag_id in self._seen and along >= mark - PASS_EARLY_M:
                self._checkpoint(tag_id)
                return True
            if along > mark + PASS_MISS_M:
                log.warning(f"passed tag {tag_id} without a fix - going back to centre on it")
                return self._fly_to_tag(tag_id)
            carrot_along = self.map.along_side(*self._carrot)[0]
            # lead bounded by the drone, not the carrot: was max(carrot, drone) + lookahead = marched off at SPEED_MS whatever the drone did
            self._carrot_to(self.map.at(max(carrot_along, min(along + PASS_LOOKAHEAD_M, end))))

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
        log.warning(f"  at abort: {self._safety_context()}")
        if self.ctx.get("current_armed"):
            self.land()
        else:
            self.stop()
            # Nov 12 19:01: stream died 0.4 s after the arm command, telemetry still said disarmed -> STOP, and the
            # drone sat ARMED on the pad until Kill. plain disarm: PX4 only takes it on the ground
            try:
                self.dexi.disarm()
            except Exception as exc:
                log.warning(f"disarm after the stop not sent: {exc}")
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
        if self._floor_ref_z is not None:
            return self._floor_ref_z - self.ctx.get("current_z"), "z-pad"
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

    def _wait(self, is_ready, timeout, steer=None):
        deadline = time.monotonic() + timeout
        while self._active() and self.ctx.get("route_running"):
            self._nav_stamp = time.monotonic()
            if not self._flight_ok(climbing=True):
                return False
            if is_ready():
                return True
            if time.monotonic() > deadline:
                return False
            if steer:
                steer()
            time.sleep(TICK_S)
        return False

    def _hold_pad_tag(self):
        """Route climb: stay over the tag under the pad, like the hover test does.
        Nov 6 17:15 + 17:21: PX4 felt nothing while the climb slid 0.6 m sideways, the tag left the view
        before centering started, and it landed steering on a position PX4 couldn't track."""
        # ponytail: plain carrot chase - trails a steady slide by ~speed x PX4's lag (sim: 0.2 m at 0.15 m/s, vs 0.6 m
        # unsteered). feed the tag's drift rate forward if centering after the climb keeps struggling
        now = time.monotonic()
        if self._climb_tag is None:
            near = sorted((math.hypot(*f[1]), k) for k, f in list(self._fixes.items())
                          if 0 <= now - f[2] <= VISION_AGE_S and math.hypot(*f[1]) <= HOVER_MAX_CORRECTION_M)
            if not near:
                return
            self._climb_tag = near[0][1]
            log.info(f"climb: holding over tag {self._climb_tag}, {near[0][0] * 100:.0f} cm off at {self._altitude_src()[0]:.2f} m up")
        fix = self._fixes.get(self._climb_tag)
        if self._steer_to_tag(self._climb_tag, (0.0, 0.0), CLIMB_STEER_MS):
            self._note("climb steering", f"on tag {self._climb_tag}")
        elif fix and 0 <= now - fix[2] <= VISION_AGE_S:
            self._note("climb steering", f"PAUSED - tag {self._climb_tag} over {HOVER_MAX_CORRECTION_M:.1f} m off, too far to trust")
        else:
            self._note("climb steering", f"paused - tag {self._climb_tag} out of view, holding the setpoint")

    def _climb_report(self):
        """How far the climb had to steer to stay over the pad tag = how far PX4 slid without noticing."""
        c = self.ctx
        origin = self._flight_origin or (c.get("setpoint_x"), c.get("setpoint_y"))
        steered = math.hypot(c.get("setpoint_x") - origin[0], c.get("setpoint_y") - origin[1])
        fix = self._fixes.get(self._climb_tag) if self._climb_tag is not None else None
        if not fix:
            return f"{self._altitude_src()[0]:.2f} m up, no pad tag seen - nothing held it over the pad"
        return (f"{self._altitude_src()[0]:.2f} m up, tag {self._climb_tag} {math.hypot(*fix[1]) * 100:.0f} cm off "
                f"({time.monotonic() - fix[2]:.1f} s old), setpoint steered {steered:.2f} m from takeoff to stay over it")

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

    def _pad_sync(self):
        """Disarmed on the pad, offboard streaming: catch PX4's 5 s height reset, then arm on cue (PAD_ARM_AFTER_S).
        False only if the flight was stopped meanwhile."""
        seen, deadline = self._z_reset_at, time.monotonic() + PAD_SYNC_WAIT_S
        self._state("on the pad: timing the arm to PX4's height reset")
        while self._active() and self._z_reset_at == seen and time.monotonic() < deadline:
            time.sleep(TICK_S)
        if not self._active():
            return False
        if self._z_reset_at == seen:
            log.warning(f"no PX4 height reset in {PAD_SYNC_WAIT_S:.0f} s on the pad - arming anyway (fake_hgt can hit)")
            return True
        cue = self._z_reset_at + PAD_ARM_AFTER_S
        while self._active() and time.monotonic() < cue:
            time.sleep(TICK_S)
        log.info(f"arming {PAD_ARM_AFTER_S:.1f} s after PX4's height reset - next one lands before in_air, the one after well clear of the liftoff")
        return self._active()

    def _retry_from_pad(self):
        """liftoff kill with the drone still on the pad (see PAD_RETRIES): wait for PX4's height, run the route again.
        Stop/Kill/another flight meanwhile bumps the generation and cancels it."""
        now = time.monotonic()
        self._pad_kills = [t for t in self._pad_kills if now - t < 60.0] + [now]
        if len(self._pad_kills) > PAD_RETRIES:
            return self._status(f"liftoff killed {len(self._pad_kills)} times in a minute - not retrying. tell Claude")
        generation, attempt = self._generation, len(self._pad_kills)
        # NOT pre-arm "pass": with no RC PX4 only reports pass once the offboard stream runs (16:49 waited for it 20 s, gave up).
        # arm() refuses cleanly if PX4 still says no
        ready = lambda: (not self.ctx.get("current_armed") and not self._workers_busy() and self.ctx.get("position_valid")
                         and "rng_hgt" in self._aiding.split() and "fake_hgt" not in self._aiding.split())

        def retry():
            deadline, since = time.monotonic() + PAD_RETRY_WAIT_S, None
            while time.monotonic() < deadline and self._generation == generation:
                since = (since or time.monotonic()) if ready() else None
                if since and time.monotonic() - since >= PAD_SETTLE_S:
                    self._status(f"liftoff retry {attempt}/{PAD_RETRIES}: still on the pad, PX4's height is back - taking off again")
                    return self.run_route()
                time.sleep(0.2)
            if self._generation == generation:
                self._status("liftoff retry: PX4 never got its height back - not retrying")

        threading.Thread(target=retry, daemon=True).start()

    def kill(self):
        with self._command_lock:
            self._cancel()
            self.dexi.kill()
        self._status("force disarm sent")
