# DEXI-5 backend stability plan

Priority: hold a fixed visual target before attempting the autonomous route. Make this a backend behavior using the camera and PX4 telemetry already available. Leave flight-controller parameters alone unless flight logs later show a sensor or airframe fault.

Implementation (updated 2026-10-08 after the autonomous review): `backend/flows/px4_raw_offboard.py`
is the single flight controller used by the dashboard. It streams PX4 position
setpoints at 20 Hz through laptop rosbridge and continuously corrects hover drift
over AprilTag 0 (`HOVER_TAG_ID`). The stock DEXI manager is **not** paused: it must
be stopped, and the bridge refuses flight while any other node publishes on either
Offboard input topic or another rosbridge client is connected.

Every publication rechecks fresh coherent odometry (NED frames, finite fields, one
reset counter), fresh armed/mode/landed/health samples, ROS clock alignment and
ownership, tilt > 20°, estimator resets from the start of the stream (the climb
included), LED delivery and a stalled navigation worker; any failure lands.
Leaving Offboard stops autonomy without a land command (pilot has it). Kill/Land/
Stop invalidate a flight generation so no pending arm or mode request survives.
A tag counts only after the `Settle` gate (error ≤ 0.10 m with 0.15 m hysteresis,
camera and PX4 speed < 0.10 m/s, yaw within 5°, rates < 8°/s) holds for 1 s of
continuous fresh frames; no settle in 15 s lands, never skips; unseen tags never
count; transit and search have time and distance deadlines. Land is confirmed
only by fresh land-mode telemetry, then landed plus disarmed.

Done since the earlier note: capture-time pose interpolation (yaw wrap, reset
rejection), calibrated corner-ray projection with capture-time roll/pitch/yaw,
whole-fix map rejection, source-time freshness with replay rejection.
Still open: the velocity/NaN setpoint contract (rosbridge can't carry NaN; the
controller uses XYZ position), a dedicated launch tag, and every SITL/hardware
gate below. Offline checks: `backend/test_dexi.py` (including the closed-loop
sim) and `pi/test_pi.py`.

The course markers are **AprilTags**, not generic QR codes. The current detector already reads their IDs and boxes. DroneBlocks identifies this DEXI-5's positioning as optical flow plus a downward range sensor; flow has no absolute XY reference. Its [AprilTag project](https://github.com/DroneBlocks/dexi_apriltag) reports PX4 local-position drift on a DEXI and demonstrates tag-relative hold. [Hardware reference](https://droneblocks.io/hardware/dexi-5/).

## Control rule

At rest, aim for **zero measured horizontal motion and a fixed heading**. Small corrective velocity commands remain active while the camera detects position error. Hold the takeoff heading initially; tag-relative heading is a later option requiring a known marker orientation. In NED, yaw `0` points north; it does not mean “stop turning.” Read roll, pitch, and yaw from valid PX4 quaternions. Allow the small steady tilt needed to counter drift. Settling means low motion and angular rates, not exactly level attitude. All numerical thresholds below are provisional test targets, not validated flight settings.

The backend should measure *actual tag-relative motion* as well as PX4 motion. If the camera sees the tag sliding while PX4 reports zero XY velocity, the camera is the fixed reference for the hold. The current `RouteMap.fix()` shifts the route map but does not correct PX4's estimate, and `_fly_to_tag()` can award a checkpoint before centering or advance after `CENTER_TIMEOUT_S`. Those are specific behaviors to change.

## Backend sequence

| State | Backend behavior | Exit condition |
| --- | --- | --- |
| `PREFLIGHT` | Verify calibration, time alignment, telemetry, controller ownership, recovery behavior, and launch-marker setup. | Checks pass and an explicit flight-start command arrives. No automatic arming in this state. |
| `TAKEOFF` | Capture valid initial position/heading; climb vertically with XYZ position hold. | Hover height reached with healthy telemetry; timeout enters landing. |
| `WAIT_FOR_TAG` | Hold at launch height and identify the expected tag; no horizontal route transit. | Several fresh correct-tag detections; timeout enters landing. |
| `CENTER` | Convert tag center error into bounded, slow body-frame XY corrections. Hold the chosen yaw and height. Use range/height and current roll/pitch to account for a tilted camera rather than assuming the image center points straight down. | Tag error within 0.10 m. |
| `SETTLE` | Continue smooth visual corrections; reset the acceptance timer on any failed condition. Allow steady small corrective tilt. | Fresh tag error within 0.10 m, visual and PX4 horizontal speed below 0.10 m/s, yaw error within 5 degrees, and low angular rates continuously for 1 s. |
| `TRANSIT` | Depart only after settling. Permit the expected gap between tags within a configured time, distance, corridor, and stopping budget. | Several fresh next-tag detections enter `CENTER`; budget expiry enters `BRAKE`. |
| `BRAKE` | Cancel route progress, remove forward demand with bounded deceleration, and hold height. | Stop confirmed: permitted search or landing. Unhealthy motion estimates prohibit search. |
| `SEARCH` | Search inside a validated clear region with total time/distance limits; disabled until that region is supplied. | Fresh expected tag enters `CENTER`; expiry enters landing. Never count an unseen tag as reached. |
| `LAND` | Hand off to a confirmed PX4 land command and stop movement commands. | Landed/disarmed state confirmed. |

Tag detection must retain capture timestamp, ID, all four ordered corners, and frame dimensions. Reject old, duplicate, wrong-ID, or implausible detections. A dropout in `CENTER`/`SETTLE` resets settling and invokes bounded recovery; the intentional blind gap in `TRANSIT` has its own limits. A centering timeout never advances a checkpoint. Keep game detection/LED feedback separate from navigation completion. Manual takeover cancels autonomy and pending recovery requests; reconnection must not restart a route.

## Control and transport contract

Use one setpoint builder and publisher for all states. For visual centering/transit, use horizontal velocity and fixed local-NED height: `position = [NaN, NaN, z_hold]`, `velocity = [v_north, v_east, NaN]`, unused acceleration `NaN`, `yaw = yaw_hold`, and yaw-rate feedforward `0`. Set control flags consistently with the active height-position requirement. Validate this per-axis combination on the installed PX4/message version before flight. Takeoff/acquisition use XYZ position hold; transition with zero initial XY velocity, unchanged height/heading, and no retained finite XY position target.

Convert horizontal body-forward/right demand to NED using current valid yaw: `north = forward*cos(yaw) - right*sin(yaw)` and `east = forward*sin(yaw) + right*cos(yaw)`. First project camera measurements into the horizontal plane. Validate pose/velocity frames, quaternion norm, and estimator reset counters. Unknown frames or a reset invalidate the old hold frame and require recovery instead of chasing old coordinates. [PX4 control semantics](https://docs.px4.io/main/en/flight_modes/offboard).

NaN is required for unused PX4 axes but is not standard JSON. Inspect the actual received ROS/PX4 message after serialization in an integration test. Never substitute zero for an unused field. If rosbridge cannot preserve the contract, publish through a native ROS node on the Pi. [TrajectorySetpoint definition](https://docs.px4.io/main/en/msg_docs/TrajectorySetpoint).

## Capture-time vision

Preserve the image header timestamp and frame identity through submission, decoding, detection, and control. Record monotonic receipt and processing times separately. Keep short timestamped attitude/range histories and interpolate normalized attitude quaternions to capture time. Establish camera/PX4 clock alignment and its uncertainty; never substitute arrival time for capture time or subtract unrelated clocks.

Configure maximum capture age and matching-sample skew from measured end-to-end latency and the simulation stability envelope. Reject clock jumps, out-of-order/duplicate frames, and frames without matching attitude/height. Use capture-time pose for geometry and current valid pose for command conversion. Compensate motion since capture or reject corrections when that motion makes them uncertain. Detection FPS does not prove low latency, and fresh heartbeat traffic does not make an old image fresh.

## Expiring commands and backend loss

Superseded: there is no Pi-side owner or lease. `px4_raw_offboard.py` lands on stale telemetry (`POS_STALE_S`) or a lost launch tag. If the laptop link drops, PX4's Offboard-loss failsafe takes over **only if no other node keeps publishing the heartbeat** - which is why sole ownership is enforced, and why the failsafe action/timeout must be verified in SITL.

If the Pi controller or its PX4 link fails, PX4's existing Offboard-loss response is the fallback. Read and verify the current action/timeout and test controller termination and link loss in simulation. No flight-parameter write is part of this plan. If the current fallback cannot meet the tested envelope, report the unmet prerequisite and block autonomous flight. A disconnected laptop cannot send a landing command.

Confirm the land-mode transition rather than only command acceptance. Keep a bounded mode-confirmation interval; if it expires, invoke the verified controller-loss response and report the failure. Prevent automatic re-entry to Offboard. Confirm landed/disarmed telemetry; never infer touchdown from a timer or force-disarm in flight. Manual takeover cancels pending autonomous recovery/landing commands.

## Transit and recovery budgets

Each segment specifies the expected next tag, direction, maximum duration, maximum displacement from departure, lateral corridor, and stopping margin. Size that margin from measured latency and tested deceleration: `speed * latency + speed^2 / (2 * deceleration)`, plus uncertainty. Begin braking before the boundary. Compare measured travel with the budget; integrated commanded travel is only an additional limit. Invalid velocity or estimator reset cancels the segment.

An estimated corridor cannot prove a physical boundary while optical flow drifts. Bound blind duration using measured drift and reserve uncertainty within the clear corridor. If the next tag cannot be seen before the budget expires, that segment is unsupported at the selected height/layout. Search never extends the flight envelope or treats a stale map as proof of a clear area.

## Camera geometry

Use camera intrinsics/distortion matching the actual resolution and crop, measured marker size, and camera-to-body rotation/translation. Derive tag center from marker geometry, not its bounding rectangle. Project the capture-time camera ray onto the known marker plane, or use a validated tag pose with reprojection and ambiguity checks. Ordered corners and known marker orientation are required for tag-derived yaw.

Height must be relative to the marker surface. Range to floor, local NED altitude, and height above the raised pad are distinct. Configure launch/route surface heights and validate the measurement source each time. Reject missing/stale height, implausible scale, grazing projections, or ambiguous pose; do not manufacture a metric correction from an unknown height. Preserve world height across the pad edge. Verify geometry against known translations, tilts, and heights before flight.

## Continuous centering

Start with bounded proportional visual-position feedback and damping from filtered, timestamped tag-relative velocity, without integral action. Apply vector speed/acceleration limits and a small smooth noise deadband (initially 0.02 m, adjusted from measured vision noise). This is separate from the 0.10 m arrival tolerance. Filter by elapsed time and bound added delay.

Enter `SETTLE` below 0.10 m error; return to `CENTER` above 0.15 m to avoid rapid state switching. Regardless of that hysteresis, reset the 1 s acceptance timer whenever error exceeds 0.10 m or visibility, freshness, speed, heading, or angular-rate checks fail. Check visual and PX4 velocity so biased odometry cannot prove stationarity. Select excessive-tilt and angular-rate limits from the tested envelope; steady small corrective tilt is allowed.

The existing route starts about 1.5 m before tag 0 (`HELIPAD_TO_TAG0_M`). A strict “center before moving” sequence therefore needs a **dedicated AprilTag visible from the launch hover**, or a layout where tag 0 is visible at that height. If neither is possible, the backend cannot honestly pass this gate before the first horizontal move; it must report “launch tag unavailable” and wait/land. The launch marker can use an ID outside the seven route checkpoint IDs.

## Controller ownership and telemetry

Current architecture: the laptop's rosbridge node is the only allowed publisher, checked every 0.5 s through rosapi (single bridge client required). Original guidance: only one owner publishes `/fmu/in/offboard_control_mode` and `/fmu/in/trajectory_setpoint`. Reuse the stock manager if it supports the control contract and expiration behavior above; otherwise use one native ROS publisher and stop the competing manager before arming. Pausing setpoints alone is insufficient because its heartbeat can continue. Verify actual message ownership/flags, including after service restart and reconnection. The laptop sends supervisory requests to this owner. [DroneBlocks coexistence note](https://github.com/DroneBlocks/dexi_apriltag), [Offboard manager](https://github.com/DroneBlocks/dexi_offboard).

For each hold, log at a modest rate: state, target tag ID, tag offset in metres, detection age, range/height, PX4 XY velocity, roll, pitch, yaw error, yaw rate, commanded XY velocity, and setpoint owner. The debug panel should show tag offset, “centered/settling/ready,” attitude, and the reason movement is blocked. Do not use a green “ready” merely because local position is finite. PX4 [Offboard mode](https://docs.px4.io/main/en/flight_modes/offboard) still requires a healthy stream and the estimate appropriate to the command type.

## Tests and pass gates

Before the hardware checks below, pass both automated gates. Status 2026-10-08: the first is partly covered offline (fake-clock sim with lag, tilt, drift, delayed/noisy/dropped frames, hidden tag, camera backlog); the second has **not** been run.

- **Deterministic closed-loop simulation:** model inertia, response lag, disturbances, actuator/speed limits, and independently drifting odometry. Feed delayed/noisy tag measurements at the observed camera rate. Sweep latency through and beyond the supported limit. Inject dropped/duplicated/out-of-order frames, missing range, unknown coordinate frames, yaw wraparound, estimator resets, long tag gaps, and independent vision/route-worker stalls. Assert bounded physical error/stopping distance, no false checkpoints, and correct recovery. Moving a printed tag alone cannot test these dynamics.
- **PX4 SITL and transport:** inspect setpoint frames and NaNs after the full transport path; verify position-to-velocity transitions, mode/landing confirmation, and sole ownership. Terminate the laptop and Pi controller independently and break links. Confirm command expiration, configured PX4 fallback, and RC takeover. Reconnection must not resume expired commands or a cancelled route. Save reproducible scenarios and results.

1. **Desk test, props off:** move and rotate a printed tag under the camera. Confirm forward/right signs, height scaling, tilt compensation, correct ID, yaw wraparound, and that no command is issued for stale frames. Test artificial PX4 XY drift while the tag stays fixed: the backend should keep centering on the tag. A lost tag must stop progress and eventually land, never score a checkpoint.
2. **Single-tag hover:** with an RC pilot and fixed floor grid or overhead video, take off over the launch tag and hold for 30 s. Target horizontal error within 0.20 m for 95% of the hold and never beyond 0.35 m; no sustained yaw rotation or unexpected attitude swing. Compare the physical track with tag offset and PX4 odometry, not PX4 odometry alone.
3. **Move only after settling:** command one short transit to the next tag. Verify `PREFLIGHT → TAKEOFF → WAIT_FOR_TAG → CENTER → SETTLE → TRANSIT → CENTER → SETTLE`, with a visible stop at each tag. Check the expected blind gap and a deliberately unavailable next tag within the validated test area. If centering times out, the aircraft must not proceed or count the tag.
4. **Repeatability:** five successful takeoff/hold/land cycles, then ten one-tag runs, ten two-tag runs, and finally the full route. Save video and PX4 `.ulg` for failures. Any wrong-way correction, unexpected mode change, stale vision/telemetry, or competing publisher fails the run.

If the aircraft physically drifts even in manual Position mode with no backend movement commands, inspect the `.ulg` for flow/range quality, estimator resets, attitude tracking, vibration, and actuator saturation. That is the point to consider hardware or PX4 settings; backend code cannot repair a bad sensor measurement. PX4's [flight-log guide](https://docs.px4.io/main/en/log/flight_log_analysis) gives the relevant checks. The earlier `test_dexi.py` readiness output confirms some telemetry is live, but it does not measure a hover or prove the camera hold.
