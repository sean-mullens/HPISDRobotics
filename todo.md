# DEXI physical acceptance checklist

`ENABLE_PX4` stays `False` until every required gate below has evidence attached
to the run folder. Do not substitute a dashboard green light or offline test pass
for a completed gate.

## 0. Before connecting a battery

- [ ] Use a clear indoor test area, a marked exclusion zone, eye protection, an RC pilot, and a separate safety observer. Confirm the RC kill/disarm procedure and the physical battery-disconnect procedure.
- [ ] Inspect airframe, props, motors, prop direction, fasteners, battery retention, camera mount, optical-flow/range sensor lens, AprilTag print scale, and LED wiring. Fix any damage or loose hardware first.
- [ ] Record the exact PX4 firmware version, vehicle ID, parameter export, laptop commit, Pi image/version, and battery state in a dated run folder.
- [ ] Keep a copy of the pre-test PX4 parameter export. Do not apply parameter values from old notes or this repository without reviewing them against the installed PX4 version.

## 1. Props-off integration

- [ ] Remove props. Power the drone, Pi, and laptop; join the DEXI Wi-Fi.
- [ ] Run `cd Dexi && .venv/bin/python backend/test_dexi.py --offline`, `python3 pi/test_pi.py`, and `python3 ../AVR/backend/test_avr.py`. Save the console output.
- [ ] Run `cd Dexi && .venv/bin/python backend/test_dexi.py` with the drone connected. It must report all required live topics, camera frames, health/status/control/landed telemetry, and no competing Offboard publisher/client.
- [ ] On the Pi, source the installed ROS environment and run `python3 pi/test_pi.py --native`; save its result.
- [ ] Open the dashboard locally. Verify camera, AprilTag overlay, tag IDs, route-next display, LED command delivery, Pi link, ROS link, and vision link. Verify an external/LAN browser cannot invoke dashboard actions.
- [ ] Verify RC mode switch immediately exits Offboard in telemetry. Verify Kill, Land, and Stop produce the expected command/status messages with props removed.
- [ ] Verify only the laptop controller can publish `/fmu/in/offboard_control_mode` and `/fmu/in/trajectory_setpoint`. Stop/disable any stock DEXI Offboard manager that remains active; pausing its UI is not enough.

## 2. PX4 SITL acceptance
`
- [ ] Reproduce the exact laptop → rosbridge → PX4 message path in SITL, using the installed PX4 message definitions where possible.
- [ ] Inspect received `OffboardControlMode` and `TrajectorySetpoint` messages. Confirm their timestamps, finite XYZ position/yaw values, `position=True`, `velocity=False`, and expected publication rate.
- [ ] Prove the lifecycle: Prepare stream → arm → Offboard → climb → hover/route → Land → fresh landed + disarmed confirmation.
- [ ] Force each abort and save the log: stale pose, invalid estimator health, estimator reset, mode exit/manual takeover, tilted vehicle, route-envelope breach during climb, navigation-worker stall, lost LED delivery, rejected Offboard request, and lost link.
- [ ] For every forced fault, prove no delayed arm/mode command resumes after Kill, Land, Stop, or reconnect.
- [ ] Verify the actual PX4 Offboard-loss behavior and timeout in SITL by terminating the laptop publisher and independently breaking the Pi/bridge path. Record the observed fallback; do not rely on a remembered parameter value.

## 3. Sensor and geometry calibration, props off

- [ ] Level the vehicle on a known-flat surface using the PX4/QGC calibration process. Reboot and confirm roll/pitch are plausible while stationary.
- [ ] Test RC Position mode without the laptop only after normal preflight checks. If it cannot hold position reliably, stop here: autonomy cannot compensate for a bad estimator.
- [ ] Place the vehicle over tag 0 and verify camera geometry in the debug panel: a tag physically ahead reads ahead, and a tag to the right reads right. Set and record only the needed camera rotation/mirror correction.
- [ ] Carry the disarmed vehicle through a slow, controlled tag walk with the camera active. Confirm capture timestamps progress, detections do not arrive stale/out of order, and native tag messages cannot affect navigation freshness.
- [ ] Measure and record helipad-to-tag-0 distance, tag spacing, lateral offset, tag size, and the physical route boundary. Compare them with configured values before any flight test.

## 4. Restrained / first powered test

- [ ] Install props only after sections 1–3 and SITL are reviewed. Use an open, obstacle-free area; keep people outside the exclusion zone and have the RC pilot hold control authority.
- [ ] Start with a short manual RC Position-mode hover. Abort for drift, vibration, poor optical flow, bad height, oscillation, unexpected yaw, or unreliable radio link. Save the flight log.
- [ ] Do not enable autonomous controls yet. Review the log for fresh coherent pose, landed/status/control telemetry, estimator aiding, camera latency, attitude, and range/height consistency.
- [ ] Repeat manual hover until behavior is repeatable. Resolve any estimator or airframe issue before proceeding.

## 5. Controlled autonomous progression

- [ ] With a safety pilot ready, set `ENABLE_PX4 = True` only for the approved test session. Re-run live readiness immediately before the test and keep the dashboard on localhost.
- [ ] First test only Prepare/stream and explicit cancellation with the vehicle secured or props removed. Confirm a refused Offboard request stops the stream.
- [ ] Next, perform a brief low-altitude Hover test over tag 0 with the safety pilot able to exit Offboard instantly. Verify LED flashing stays active, visual centering stays inside the tested leash, and Land confirms landed/disarmed telemetry.
- [ ] Review `events.txt`, `ticks.csv`, `tags.csv`, and video after every flight. Do not advance if any stale sample, envelope warning, clock jump, lost LED delivery, estimator reset, or unconfirmed landing occurred.
- [ ] Progress one bounded segment at a time: tag 0, then tag 0→1, then additional tags. Require repeated clean runs at each stage before increasing distance or speed.
- [ ] Test pilot takeover, Stop, Land, Kill, laptop disconnect, Pi/rosbridge disconnect, and a camera dropout in a controlled low-risk test. Each must end in the expected safe state without autonomous re-entry.

## 6. Handoff back to Codex

Bring back the dated run folder containing:

- PX4 parameter export and firmware/version details.
- Console output for live readiness and native DDS tests.
- SITL logs/screenshots for every required abort and fallback.
- Flight recordings (`events.txt`, `ticks.csv`, `tags.csv`, video) for every physical test.
- A short note listing any anomaly, even if it seemed transient.

I can then review the evidence, reconcile it with the controller thresholds, and
identify the remaining software or configuration work. Do not treat this checklist
as authorization for an unreviewed competition or unattended flight.
