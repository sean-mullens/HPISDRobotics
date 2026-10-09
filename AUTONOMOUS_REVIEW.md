# Autonomous flight review — 2026-10-08

## Scope and working memory

Implementation authorized by the user after this review: fix all findings. Preserve existing edits; do not run physical flight tests. Implementation checklist:

- [x] Cancellation, serialization, publisher ownership and continuous watchdog (1–5, 10–12).
- [x] Timestamped coherent telemetry and attitude-aware vision/map validation (6–9, 16, 18).
- [x] AVR safety, feature gates, deployment, UI and hardware reporting (13–15, 17, 19).
- [ ] Safe-behavior regressions, delayed dynamics/transport scenarios, documentation (20). Offline parts done; **PX4 SITL through the actual transport has not been run** (no ROS 2/PX4/Gazebo/XRCE agent on the review machine).

### Implementation outcome — 2026-10-08

All findings are implemented in the working tree (integrated from the `fix/autonomous-controller`, `fix/autonomous-transport` and `fix/autonomous-avr-hardware` worktrees, plus dashboard/feature-gate work in the main tree). **Still NOT flight-ready**: everything below is offline mocks and a simulated closed loop. `ENABLE_PX4 = False` by default.

| # | Fix | Where | Regression |
|---|---|---|---|
| 1 | Flight generations: Kill/Land/Stop invalidate pending arm/mode/workers; commands re-check generation under the command lock | `px4_raw_offboard.py` | `test_controller_safety` (cancel tests), review check 1 |
| 2 | Laptop rosbridge must be the sole publisher on both Offboard inputs and the only bridge client; stock manager is never paused/resumed/killed - operator must stop it | `rosbridge.py`, live diagnostic in `test_dexi.py`, README | `test_rosbridge_safety` |
| 3 | Watchdog runs inside every publication: telemetry, ownership, resets, tilt, LED delivery, stalled navigation; Stop route lands | `px4_raw_offboard.py` | watchdog tests, review check 2 |
| 4 | Fresh finite NED pose required; hold refreshed at the actual handoff | controller | missing-pose / prepare-refresh tests, check 3 |
| 5 | Resets monitored from stream start (climb included) -> land | controller | check 9 |
| 6 | Source timestamps mapped via measured ROS clock offset; replay/old/future rejected; capture time carried through vision; fixes use capture-time pose | `rosbridge.py`, `telemetry_ui.py`, `vision_pipeline.py`, controller | transport tests, check 6, closed-loop backlog test |
| 7 | Coherent odometry validation (frames, finite, quaternion norm); per-input freshness; all health flags must be explicitly valid | controller | invalid-pose tests, check 8 |
| 8 | Calibrated corner rays projected with capture-time roll/pitch/yaw; `camera_info` required | controller | projection test |
| 9 | Whole-fix rejection (translation, spacing, turn); fixed takeoff-line envelope independent of fixes (widens 0.10 m/m for flow drift) plus tag-line corridor | controller | check 5, closed-loop route |
| 10 | Landed/airborne from fresh `vehicle_land_detected`; ground-armed route climbs; unknown state refuses | controller | check 4 |
| 11 | Transit/search deadlines and displacement limits | controller | check 12 |
| 12 | Land confirmed only by fresh land-mode nav state, then landed + disarmed | controller | check 11 |
| 13 | AVR flight refused entirely (even with `AVR_ALL=1`); timeout and Land stop workers | `AVR/backend/...` | `test_avr.py`, check 13 |
| 14 | Feature flags enforced at controller and dashboard (403); emergency actions exempt | both `main.py` | `test_dashboard_safety`, controller disabled test |
| 15 | rosbridge service sources the whole overlay chain and checks message packages | `setup.sh` | `pi/test_setup.py` |
| 16 | Odometry is the only pose/reset source | controller | reset-source test, check 7 |
| 17 | Overflowing SSE streams are closed so EventSource reconnects; replay separate; UI shows expiry | both dashboards | `test_dashboard_safety`, `test_dashboard_ui.js`, check 14 |
| 18 | Settle timer resets on any freshness gap | controller | settle tests, check 10 |
| 19 | Pi driver/HTTP failures propagate; AVR servo state unknown until delivered; buttons always resend | `pi/`, `dexi.py`, `container_pusher.py`, LED controllers | `pi/test_hardware_safety.py`, `test_avr.py` |
| 20 | Review reproductions converted to safe-behavior checks; fake-clock closed-loop route (lag, tilt, drift, delayed telemetry/setpoints, late/noisy/dropped frames, hidden tag, camera backlog); legacy `test_dexi.py` fixtures ported | `autonomous_review_checks.py`, `test_controller_safety.py`, `test_dexi.py` | — |

#### Re-verification after integration — 2026-10-08

The three `fix/*` branches each hold one checkpoint commit (`8024c8c`, the pre-fix working tree) plus uncommitted fixes in their worktrees. All of that work is in the main working tree; the only differences are the deliberate follow-ups above. Re-reading the integrated code turned up defects that only appear once the branches are combined, or against the PX4 publication contract:

| Defect | Fix | Regression |
|---|---|---|
| roslibpy runs subscription callbacks on its reactor thread. Controller callbacks take the command lock that Kill/Land/the stream hold while `publish()` waits on that reactor, so a telemetry message arriving during Kill made Kill time out **unsent** (reproduced 20/20 with a real reactor) and stalled the 20 Hz stream | Both `rosbridge.py` files run each subscription's callback on its own thread (`off_reactor`); receive stamps are still taken on the reactor | `test_rosbridge_safety` (real reactor, through `subscribe`) |
| AVR: a scanner or RC callback driving an LED/servo through rosbridge made a blocking service call on the reactor thread. Twisted's `blockingCallFromThread` then waits forever, hanging all ROS I/O including Land | Same `off_reactor` dispatch | `test_avr.py` (real reactor) |
| `_checkpoint` held the command lock across the Pi LED HTTP post (2 s timeout, plus waiting on the blink thread's post), blocking Kill and the stream | LED delivered outside the lock; cancellation rechecked before advancing | closed-loop route |
| `vehicle_land_detected` is published at 1 Hz and status/control mode/failsafe flags at 2 Hz (PX4 source), but all expired after 1.0 s: random "landed state stale" refusals, and a single lost packet landed a healthy flight | `STATUS_STALE_S = 1.5` for those topics; pose stays 1.0 s | `test_status_topics_tolerate_px4_rates` |
| A failed stream publish stopped the stream but sent no Land | Lands; if Land is unsendable too, stops and says so | `test_failed_stream_publish_lands` |
| A nudge while armed on the pad switched PX4 to Offboard before refusing | Airborne check before any mode request | `test_ground_armed_nudge_never_requests_offboard` |
| `setup.sh` aborted on a failed `px4_msgs` check before restarting the new Pi agent and removing the old `dexi-flight` owner | rosbridge is left uninstalled (fails closed); the rest of setup finishes | `pi/test_setup.py` |

**Field blocker (not a code defect):** the 2026-10-03 live diagnostic received no `vehicle_status` or `vehicle_land_detected` messages over rosbridge. The fixed controller requires both, so on that configuration it refuses to arm and can never confirm a landing. That is the intended fail-closed behavior. Fix it on the Pi (check that `px4_msgs` matches the firmware), then rerun the live diagnostic.

Checks run 2026-10-08 after re-verification, all PASS: `Dexi/.venv/bin/python` on `Dexi/backend/test_dexi.py --offline`, `Dexi/backend/test_controller_safety.py` (35), `Dexi/backend/test_rosbridge_safety.py` (11), `Dexi/pi/test_hardware_safety.py` (5), `Dexi/pi/test_setup.py`, `test_dashboard_safety.py` (5), `AVR/backend/test_avr.py`, `autonomous_review_checks.py` (14), `Dexi/backend/flight_check.py --selftest`; `node test_dashboard_ui.js`; `py_compile` on all changed Python; `bash -n` on DEXI/AVR scripts. The closed-loop route passed across 20 noise seeds.

**Test files consolidated, 2026-10-08:** one per system. Test names in the tables above now live in: `Dexi/backend/test_dexi.py` (controller, closed-loop route, transport, dashboard gate/stream; formerly `test_controller_safety.py`, `test_rosbridge_safety.py`, `test_dashboard_safety.py` and the DEXI half of `autonomous_review_checks.py`, whose 14 checks duplicated controller tests), `Dexi/pi/test_pi.py` (formerly `test_hardware_safety.py`, `test_setup.py`, `test_flight_transport.py`; native check via `--native`), `AVR/backend/test_avr.py` and `AVR/pi/test_pi.py`. `test_dashboard_ui.js` (dashboard stale-state display) and `Dexi/tests/SITL_ACCEPTANCE.md` were deleted and not replaced; the dashboard pages are still syntax-checked by `test_dexi.py`.

Not run and still required before any flight (see the test gates in `Dexi/STABILITY_PLAN.md`): PX4 SITL through the real rosbridge/XRCE transport (cancellation, stale data, publisher loss, RC takeover, Offboard-loss failsafe action/timeout), `python3 pi/test_pi.py --native` on the Pi, real ROS/systemd validation of the generated rosbridge launcher, camera calibration/mounting verification, props-off check, restrained flight. No flight commands, deployments or PX4 parameter changes were made. The unexplained armed-after-Kill event at 17:24:43 still needs the `.ulg`, RC inputs and video.

Review the current working tree, including uncommitted changes, without changing flight code or contacting/commanding aircraft. Primary focus: DEXI autonomous route and hover, laptop-to-PX4 transport, perception, dashboard, Pi runtime and deployment. Also inspect AVR flight paths and shared patterns. Assume one aircraft and operator per backend; browser requests and worker threads can overlap.

Existing DEXI changes belong to the user. Removed legacy flight-owner/stability files are not the active architecture. The active controller is `Dexi/backend/flows/px4_raw_offboard.py`, publishing through laptop rosbridge; Pi agent handles LEDs/GPIO.

## Plan

- [x] Map startup, configuration, UI commands, runtime owners, tests and deployment.
- [x] Trace prepare → arm → climb → checkpoint centering/transit → land/disarm.
- [x] Audit telemetry, camera geometry/freshness, mode transitions, link loss and cancellation.
- [x] Review Pi drivers/services and AVR flight paths.
- [x] Run safe offline checks and focused reproductions; verify PX4 contracts against primary documentation.
- [x] Rank confirmed issues with concrete failure cases, source locations and smallest fixes; record limitations.

## Evidence and findings

Confirmed: 14 offline defect reproductions in `autonomous_review_checks.py`, including arm-after-Kill, unchecked stale hold after route Stop, absent-pose arming, Arm→Fly skipping climb, rejected map fix still moving the anchor, repeated old input becoming fresh, incompatible reset counters, invalid attitude/velocity accepted, climb resets retaining unsafe targets, settle timer spanning a dropout, false landing confirmation, unbounded seek, AVR continuing after checkpoint timeout, and a permanently detached dashboard stream.

Existing DEXI and AVR self-check suites both pass. Their success does not cover these cases. DEXI route simulation uses ideal immediate position response without realistic attitude/lag/transport, and tests explicitly allow missing-pose arming.

Primary-source ownership check: upstream DroneBlocks `dexi_offboard/src/px4_offboard_manager.cpp` always publishes OffboardControlMode in its heartbeat loop and gates only trajectory output on `setpoints_paused_`. Actual installed version and whether its heartbeat is running have not been queried. Historical `Dexi/flight-diagnostics.txt` records this manager as a publisher on both flight topics.

Saved logs: `20261008-161127/events.txt:100` reports a -89° heading reset; `20261008-163255/events.txt:36` reports z +7.01 versus target -0.77; `20261008-172433/events.txt:38` records -10° roll before arm, and lines 66–76 record disarmed then armed after Kill, without another arm command in that recording. These are observations, not proof of one shared cause; source has changed since earlier recordings.

## Validation / limits

No flight commands, deployments, PX4 parameter changes or hardware tests authorized by this review. Offline tests can demonstrate software defects, not flight stability.

## Review result

What this repo does: DEXI processes downward-camera images on the laptop and sends PX4 position targets through rosbridge for takeoff, tag hover and a seven-tag route. The Pi serves LEDs/GPIO and ROS transport; AVR has a separate, older flight implementation plus servo/GPIO controls. This review assumes one operator and aircraft per backend, with concurrent browser requests and background workers.

The current implementation is not ready for unattended flight. Fix cancellation, control ownership and watchdog behavior first; then repair telemetry and coordinate handling before tuning gains or running the full route. Ponytail audit guidance was used to prioritize concrete failure cases and small fixes rather than a rewrite. Runtime code and existing user edits were not changed.

`P0` means fix before any further use of the affected control path. `P1` means a flight-blocking defect; `P2` means a correctness/reliability defect or a missing validation gate. A reproduced software path is not a claim that it caused a particular recorded flight.

## Must fix

1. **[P0] Kill/Land/Stop cannot cancel a pending arm or mode change.** Sources: `Dexi/backend/flows/px4_raw_offboard.py:630–660, 662–670, 892–906, 1098–1111, 1280–1287, 1326–1333`.
   - **What this is:** Arm and Offboard preparation run in worker/request threads while emergency controls clear shared flags.
   - **Problem:** If Kill occurs during `_prestream()`, the blocked `arm()` resumes and sends Arm afterward. The audit reproduces the exact command order `kill, arm`; subsequent startup steps also do not check cancellation. Old route/hover/stream threads are not joined before a new run reuses their flags.
   - **Fix:** Give each flight attempt its own cancellation event or generation, invalidate it immediately on Kill/Land/Stop/takeover, and check it before every command and after every wait. Prevent a new run until old workers have exited; emergency cancellation must not wait for the action lock.
   - **If we skip it:** A stopped attempt can arm again or re-enter Offboard after the operator has explicitly stopped it.

2. **[P1, installed-manager dependent] Pausing the stock manager does not establish sole flight ownership.** Sources: `Dexi/backend/flows/px4_raw_offboard.py:598–609, 1302–1314`; `Dexi/setup.sh:110–114`; historical `Dexi/flight-diagnostics.txt:70–74`.
   - **What this is:** The laptop pauses the stock manager's trajectory output and assumes PX4 will detect laptop loss.
   - **Problem:** Upstream `handlePauseSetpoints()` gates trajectory output only; its heartbeat continues when active. Another heartbeat can keep Offboard alive after the laptop disappears, and unpausing during stop/land can restore the manager's old targets. The local historical diagnostic lists that manager on both input topics, but its current installed version and active state are unverified. [DroneBlocks source](https://github.com/DroneBlocks/dexi_offboard/blob/main/src/px4_offboard_manager.cpp), [coexistence warning](https://github.com/DroneBlocks/dexi_apriltag#coexistence-with-dexi_offboard_manager).
   - **Fix:** Establish and verify one owner of both heartbeat and trajectory topics before flight, including after reconnects. Explicitly stop the other owner's heartbeat or route all commands through one owner; do not blindly return control to stale targets.
   - **If we skip it:** Link loss need not trigger the promised fallback. PX4's ROS 2 liveness check depends on heartbeat reception, not on new trajectory decisions. [PX4 Offboard contract](https://docs.px4.io/v1.17/en/flight_modes/offboard#description).

3. **[P1] Safety checks disappear while the setpoint stream keeps running.** Sources: `Dexi/backend/flows/px4_raw_offboard.py:564–588, 712–744, 816–822, 1028–1055`.
   - **What this is:** `_flight_ok()` runs inside the hover/route workers, independently of the publishing loop.
   - **Problem:** Route Stop ends its checks but deliberately leaves the stream alive; manual nudges also enter Offboard without starting a safety worker. Reproduction streams targets with position already 20 seconds old and sends no landing command. A blocked route worker likewise does not expire the publisher.
   - **Fix:** Enforce fresh telemetry and a bounded navigation-update age wherever flight targets are published, with an explicit supervised hold state. Tie that to the verified fallback from finding 2.
   - **If we skip it:** Stale holds, pilot mode changes and estimator faults can be ignored while the heartbeat says the controller is healthy.

4. **[P1] Arm/Offboard can start from missing or obsolete position targets.** Sources: `Dexi/backend/flows/px4_raw_offboard.py:295–305, 598–604, 630–660, 1008–1018, 1298–1300`; tests `Dexi/backend/test_dexi.py:579–606`.
   - **What this is:** Startup initializes setpoints from cached telemetry, initially all zero.
   - **Problem:** `_preflight()` checks only tilt and vertical speed; absent data looks level and motionless. Both the existing tests and audit confirm missing-pose arming is accepted. Prepare also freezes its initial target, and later Arm does not refresh it while the stream is already running.
   - **Fix:** Require a fresh, finite, correctly framed pose before creating a hold or entering position Offboard; refresh the initial hold at the actual handoff. This is separate from allowing PX4 estimator validity to warm up on the ground.
   - **If we skip it:** PX4 can receive a target at local origin or at the earlier Prepare position, causing an unexpected move when Offboard engages.

5. **[P1] Position/height resets during climb retain targets in the old coordinate system.** Sources: `Dexi/backend/flows/px4_raw_offboard.py:488–499, 918–929, 1020–1053, 1113–1125`.
   - **What this is:** The controller allows estimator resets during climb and adjusts held yaw only.
   - **Problem:** XYZ setpoints, ground reference and route map are not shifted. Reproduction changes the reported z to -6 while retaining target -1, and `_flight_ok(climbing=True)` accepts the resulting 5 m downward error. The saved 16:33 recording also shows very large altitude disagreement, though it does not prove this exact reset scenario.
   - **Fix:** Monitor resets from the start; cancel the climb safely on a frame reset unless a verified reset delta rebases every affected target/reference atomically.
   - **If we skip it:** A coordinate correction can become a large physical climb, descent or sideways command for up to the climb timeout.

6. **[P1] Old camera and PX4 samples are relabeled as fresh.** Sources: `Dexi/backend/flows/telemetry_ui.py:46–53`; `vision_pipeline.py:54–61, 122–131, 158`; `px4_raw_offboard.py:399–403, 824–861`.
   - **What this is:** Camera headers disappear before detection, and PX4 sample timestamps are not checked.
   - **Problem:** Tag time is assigned when detection finishes, minus a fixed default-zero delay; position freshness is arrival time. Replaying identical old inputs advances both freshness stamps in the audit. A queued/delayed frame can therefore steer or settle the aircraft as if it were current. Map fixes also use current XY despite `_pose_at()` computing historical XY.
   - **Fix:** Carry capture identity/time, receipt time and processing time through the pipeline; reject duplicates and old samples with explicit clock alignment. Use one matching capture-time pose for both hover and route fixes.
   - **If we skip it:** Link congestion or processing delay creates wrong corrections and false freshness while measured detection FPS still looks healthy.

7. **[P1] Invalid attitude, velocity and frames silently retain apparently safe values.** Sources: `Dexi/backend/flows/px4_raw_offboard.py:388–405, 465–509, 1028–1070`.
   - **What this is:** Finite fields update independently; missing/nonfinite fields leave previous values untouched.
   - **Problem:** Fresh XYZ with NaN attitude/rates/velocity passes `_flight_ok()` using initial zeros or old values. `pose_frame` is ignored, body velocity is skipped without invalidating the previous value, and failsafe flags for invalid attitude/velocity are logged but not enforced. Armed/mode messages also have no independent expiry. The audit reproduces the invalid-data case.
   - **Fix:** Validate coherent samples and track freshness/validity for each required input and source; reject unsupported frames. Do not let old zeros prove stillness, level attitude, touchdown or current armed state. [PX4 odometry field contract](https://github.com/PX4/px4_msgs/blob/main/msg/VehicleOdometry.msg).
   - **If we skip it:** Settling, disarm guards and flight checks can succeed using measurements the vehicle has declared unusable.

8. **[P1] Camera centering ignores roll and pitch.** Sources: `Dexi/backend/flows/px4_raw_offboard.py:120–130, 824–849`; `Dexi/backend/vision/detector.py:146–153`.
   - **What this is:** Pixels become horizontal metres using tag size or an altitude estimate, then yaw alone rotates the result.
   - **Problem:** A centered image point is treated as directly below the aircraft even when the camera is tilted. At 1 m height and 10° tilt, the camera center looks roughly 18 cm away from vertical—outside the 10 cm settle tolerance—yet the computed error is zero. Measured side length does not remove this geometric error.
   - **Fix:** Project calibrated camera rays/tag corners onto the marker plane using capture-time attitude and mounting geometry; retain a tested small-tilt operating limit until that is validated.
   - **If we skip it:** The controller can accept a physically off-center hover or interpret tilt as translation, producing unstable feedback or wrong map anchors.

9. **[P1] A rejected map correction still moves the waypoint and its safety boundary.** Sources: `Dexi/backend/flows/px4_raw_offboard.py:263–282, 854–861, 1216–1220`.
   - **What this is:** Each accepted tag updates the map used for both navigation and the route corridor check.
   - **Problem:** An excessive turn only logs “ignored axis fix”; the unconditional assignment still replaces the anchor. Reproduction rejects a 90° axis change but moves the target and corridor 5 m sideways. There is no translation/spacing bound or multi-frame agreement before this map update.
   - **Fix:** Reject the whole inconsistent fix before changing any map state; bound translation and spacing against uncertainty and require consistent observations. Keep the hard flight envelope independent of a single new fix.
   - **If we skip it:** One bad observation can both redirect the aircraft and redefine that new position as inside the permitted corridor.

10. **[P1] Arm followed by Fly route skips takeoff.** Source: `Dexi/backend/flows/px4_raw_offboard.py:1098–1125`.
    - **What this is:** Route startup chooses whether to climb using `current_armed`.
    - **Problem:** Armed is treated as airborne. Pressing the separately exposed Arm button on the pad, then Fly route, produces z=0 and immediately reaches horizontal navigation; the audit reproduces it.
    - **Fix:** Distinguish landed from airborne with trustworthy telemetry/reference checks. When ground-armed, perform the climb; if the state cannot be established, refuse the route.
    - **If we skip it:** The drone can command horizontal movement on the pad or fail to take off while the route remains active.

11. **[P1] Seeking an unseen tag has no overall deadline.** Sources: `Dexi/backend/flows/px4_raw_offboard.py:1141–1156, 1186–1205`.
    - **What this is:** Search starts only after both the moving target and reported aircraft position reach the prediction.
    - **Problem:** If fresh position never reaches that prediction, `parked_at` never starts. The audit exercises 100 seconds of control ticks without reaching search or a timeout. Slow/nonresponsive motion or a shifting map can keep this loop alive indefinitely; a moving search target can similarly prevent a dwell deadline.
    - **Fix:** Bound each transit/search by total elapsed time and displacement from departure, regardless of whether a target was reached.
    - **If we skip it:** The mission can remain in a blind, actively commanded transit until pilot intervention or another failsafe.

12. **[P1] Landing confirmation means only “not Offboard.”** Sources: `Dexi/backend/flows/px4_raw_offboard.py:543–553, 662–681`.
    - **What this is:** Land stops the stream, sends a command, then announces acceptance when the mode differs from 14.
    - **Problem:** The control-mode fallback maps every non-Offboard mode to manual/0; an RC takeover, hold mode or an already stale non-Offboard value all satisfy the test. The audit reports “land accepted - descending” while still armed in manual mode.
    - **Fix:** Require fresh explicit landing-mode/landed evidence; if that topic is unavailable, report landing as unconfirmed. Do not unpause another controller before a safe handoff is established.
    - **If we skip it:** The operator can be told the drone is descending when it is still flying under another mode or a rejected landing request.

13. **[P1] AVR continues forward after every missed-checkpoint timeout.** Source: `AVR/backend/flows/px4_raw_offboard.py:118–119, 141–164`.
    - **What this is:** The older AVR route nudges forward one metre, waits for the scanner, and repeats.
    - **Problem:** Timeout exits only the inner loop; the outer loop immediately commands another metre toward the same missing checkpoint. The audit reproduces three moves while the expected ID stays 0. The Land button also leaves the route worker and heartbeat running.
    - **Fix:** Abort/cancel navigation on timeout and Land, using a bounded fallback. Keep this route unavailable until it also has fresh-pose, mode and ownership checks; it currently has no DEXI-equivalent flight supervision.
    - **If we skip it:** AVR can continue moving away from a missed marker and can keep generating targets during a requested landing.

14. **[P1] “Disabled” flight features remain executable from the dashboard.** Sources: `Dexi/backend/main.py:88–101, 139–143`; `AVR/backend/main.py` handlers and `AVR_ALL` startup loop.
    - **What this is:** Feature flags control subscription startup, while action handlers are registered unconditionally.
    - **Problem:** Setting `ENABLE_PX4=False` or leaving `AVR_ALL` unset still leaves Arm and other flight actions callable. Those actions start publishers/send commands without the telemetry subscriptions that would supervise them. DEXI currently ships this working tree with `ENABLE_PX4=True` despite README text saying off by default.
    - **Fix:** Enforce the flag at the action/controller boundary, with explicit treatment of emergency controls, and make UI/docs reflect it.
    - **If we skip it:** A supposed camera-only session can send real flight commands using uninitialized state.

15. **[P2, installation dependent] The generated rosbridge service loses the workspace overlays.** Source: `Dexi/setup.sh:37–43, 80–96`.
    - **What this is:** Setup sources several ROS installations/workspaces, then generates a system service.
    - **Problem:** It saves only the first setup path for the service. On an ordinary `/opt/ros/...` plus `~/dexi_ws` installation, setup can see `px4_msgs`/custom packages while the root-run service cannot; the later overlays are never sourced in its explicit command.
    - **Fix:** Generate the service with the same validated underlay/overlay chain used during setup, and check that required message packages resolve inside that service environment.
    - **If we skip it:** A fresh setup/reboot can leave camera transport running but PX4 topic serialization/subscription broken. Existing root shell configuration might hide the defect on one Pi.

16. **[P2] Local-position and odometry reset counters are mixed.** Sources: `Dexi/backend/flows/px4_raw_offboard.py:394–396, 488–499, 1024–1052`.
    - **What this is:** Both position topics are subscribed, although the README describes odometry as a fallback.
    - **Problem:** The sum of three local-position counters and the odometry counter overwrite the same `reset_count`. With stable local counters (1,1,1) and stable odometry counter 1, alternating messages produce 3→1 and a false reset; reproduced offline.
    - **Fix:** Choose an authoritative pose source with explicit fallback and keep its reset counters separate. Only a change within a source should indicate a reset.
    - **If we skip it:** When both topics become available, healthy flights can land unexpectedly and yaw/reset diagnostics become misleading.

17. **[P2] A slow dashboard silently stops receiving flight state.** Source: `Dexi/backend/dashboard.py:62–85`; the same pattern exists in AVR.
    - **What this is:** Each browser gets a bounded queue of server-sent events, including high-rate telemetry and images.
    - **Problem:** A full queue is removed from `_clients`, but the open response drains its old events and then waits forever. The browser receives no end-of-stream to trigger reconnect; reproduced with a deliberately small queue. Initial replay can also overflow the fixed queue if too many widget topics accumulate.
    - **Fix:** Explicitly close overflowing streams so EventSource reconnects, or keep bounded latest-state updates; make replay bounded too. Show telemetry expiry independently in the UI.
    - **If we skip it:** The dashboard can continue displaying obsolete armed/mode/position values during flight while buttons remain clickable.

18. **[P2] Hover settling can span a period of stale vision.** Sources: `Dexi/backend/flows/px4_raw_offboard.py:172–200, 941–952, 960–970`.
    - **What this is:** A tag must satisfy all settle checks continuously for one second.
    - **Problem:** Hover skips `settle.check()` when vision is stale, so `since` is not cleared. `observe()` resets hits/speed on a long gap but also leaves `since` intact. The audit reacquires three frames and immediately accepts the old timer.
    - **Fix:** Reset the acceptance timer when a gap is detected or call the gate on every hover tick, including stale ticks.
    - **If we skip it:** Hover can announce settled/start its landing timer without a continuous second of valid observations. The route path already calls the gate on stale ticks.

19. **[P2] Hardware failures are reported as success, and AVR can suppress a needed servo retry.** Sources: `Dexi/pi/hardware.py:44–76`, `Dexi/pi/pi_agent.py:44–60`; `AVR/pi/hardware.py:74–90`, `AVR/backend/dexi.py:143–163`, `AVR/backend/flows/container_pusher.py:50, 69–84`.
    - **What this is:** Pi drivers log failed/no-op actuator writes; the HTTP layer returns success when no exception escapes.
    - **Problem:** Missing LED/servo drivers can return HTTP 200 without actuation. AVR updates its cached servo state before sending and ignores repeated identical requests; after a lost extend/retract request, pressing that button again sends nothing. Initial Retract also sends nothing because the default cached state is already False.
    - **Fix:** Propagate command-delivery/driver failures, distinguish unknown from confirmed state, and allow explicit button retries. Do not claim physical position without feedback.
    - **If we skip it:** A route can claim the required LED signal without a working ring, or an AVR payload mechanism can stay extended after the operator asks to retract it.

## Should fix

20. **[P2] The passing tests do not establish flight safety.** Sources: `Dexi/backend/test_dexi.py:662–697, 932–987`; `Dexi/pi/test_flight_transport.py:23–58`; `Dexi/STABILITY_PLAN.md` test gates.
    - **What this is:** The offline route uses a simple position-response model; the native test loops ROS messages through private test topics.
    - **Problem:** The model has no real attitude dynamics/transport backlog and does not exercise real rosbridge/PX4 mode acceptance or competing publishers. The native test proves serialization on its own topics, not the production laptop transport. Both existing suites pass despite all 14 audit reproductions.
    - **Fix:** Turn these reproductions into expected-safe regression tests as fixes land. Add one reproducible delayed/noisy closed-loop scenario and PX4 SITL cases for cancellation, stale data, publisher loss and RC takeover through the actual transport.
    - **If we skip it:** A green self-check will keep approving code that fails at the exact transition or timing boundary seen in flight.

## Recorded evidence worth keeping separate from code defects

- `Dexi/backend/flight_logs/20261008-161127/events.txt:100–101`: -89° heading reset, immediately followed by an estimator-reset abort.
- `Dexi/backend/flight_logs/20261008-163255/events.txt:36`: reported z +7.01 versus requested -0.77 at climb failure. This establishes a large reported altitude mismatch, not the aircraft's actual height.
- `Dexi/backend/flight_logs/20261008-162517/events.txt:90`: the controller reports tag error increasing from 31 to 48 cm while steering. This does not by itself distinguish camera mounting, estimator frame changes, tilt geometry and vehicle response.
- `Dexi/backend/flight_logs/20261008-172433/events.txt:38`: reported roll -10° and pitch -2.3° before arm, after a Level Horizon command earlier in that recording. Do not assume the calibration fixed the attitude problem; the recording alone cannot identify whether the surface, calibration, estimator or vehicle attitude caused it.
- In that same recording, lines 66 and 76 report disarmed after Kill and then armed again at 17:24:43.074 without a further logged Arm request. Finding 1 demonstrates a possible software rearm path but does **not** establish the cause of this event; RC input, message order, another controller and the installed firmware require examination.

## Completed checks and coverage

Pre-fix review baseline. Current results are in *Implementation outcome* above.

- `Dexi/.venv/bin/python Dexi/backend/test_dexi.py --offline`: PASS.
- `Dexi/.venv/bin/python AVR/backend/test_avr.py`: PASS.
- `Dexi/.venv/bin/python autonomous_review_checks.py`: 14 defects reproduced, entirely with fake publishers/actuators; no aircraft clients created. The assertions describe current buggy behavior and are intentionally **not** a safety pass.
- `bash -n` on DEXI install/setup/update and AVR install/start scripts: PASS syntax only.
- Read active DEXI controller end to end, startup/dispatch, rosbridge/command layer, vision/detector/scanners, route progress/LED handling, dashboard event transport, recording/calibration checker, Pi agents/drivers, deployment and relevant tests. Read AVR raw/global flight control, mission handler, startup/dispatch, rosbridge/command layer, scanners, servo control and Pi runtime/install paths.
- Reviewed saved event logs and historical diagnostics as supporting evidence, not as current hardware state. Runtime self-checks append to the normal local logs; original recordings were not edited.

## Handoff plan

1. Fix and regress cancellation across Arm/Offboard/Land/Kill/Stop/restart; prove no command from a canceled attempt can execute later.
2. Establish sole ownership of both PX4 input streams, verified controller-loss behavior, and a watchdog that remains active during manual nudges and stopped-route holds.
3. Fix fresh coherent telemetry, startup pose/airborne checks, climb reset handling and truthful land confirmation.
4. Correct capture-time geometry, whole-fix rejection and bounded transit/search; then address UI, deployment and actuator reporting defects.
5. Run the actual transport in SITL with delays/dropouts/restarts before revisiting hover tuning and short physical route trials. Preserve `.ulg`, RC inputs and external video for the unexplained armed-state transition.

Verdict: fix cancellation and ownership/watchdog failures before further autonomous flight. There are multiple independent software defects; no single camera angle or gain change resolves this review.

Not checked: current aircraft/Pi processes, installed PX4/ROS/rosbridge versions and parameter values, actual motor/servo/LED outputs, RC behavior, Wi-Fi timing, physical camera calibration, full videos, PX4 `.ulg` logs, SITL, or competition-rule/CAD dimensions. RVR/Sphero ground-robot code, archived Node-RED implementations and unused laser/demo flows are outside this flight-focused review. No safety certification or proof of stable flight is implied.
