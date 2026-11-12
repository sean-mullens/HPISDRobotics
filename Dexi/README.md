# Dexi

Laptop dashboard, vision, and Raspberry Pi hardware control for the DEXI-5.

> **Flight is disabled. Do not install PX4 parameters, spin props, or use Hover
> test / Fly route until the documented SITL and hardware acceptance gates have
> passed and `ENABLE_PX4` is explicitly enabled.** This repository's tests are
> offline checks, not flight approval.

## The four commands

Run these from the `Dexi/` directory.

| Command | When | What it does |
|---|---|---|
| `./install.sh` | Once on the laptop | Creates `.venv` and installs the dashboard and vision packages. |
| `./setup.sh` | Once for a new/reimaged Pi | Copies the Pi runtime, disables Node-RED, and installs the boot services. |
| `python3 main.py` | Every laptop session | Starts the dashboard and opens `http://127.0.0.1:1881/`. |
| `./update.sh` | After changing `pi/` or `config.py` | Copies those changes to the Pi and restarts its services. |
| `./doctor.sh` | Telemetry stale / can't fly | Checks Wi-Fi → Pi → rosbridge → micro-ROS agent → PX4 topics → camera, fixes the safe parts, prints the rest. |

There are no command-line options or environment variables. Change settings in
`config.py`.

## First installation

### 1. Install the laptop

```sh
cd Dexi
./install.sh
```

The installer keeps all Python packages in `Dexi/.venv`. `main.py` selects that
environment automatically, including when it is launched with `python3`.

### 2. Set up the Pi

Connect the laptop to the DEXI Wi-Fi network, verify that this works:

```sh
ssh dexi@192.168.4.1
```

Then run this on the laptop:

```sh
./setup.sh
```

Setup copies only the Pi runtime to `~/Dexi`, installs any missing GPIO, LED,
and rosbridge packages, disables the old Node-RED runtime, and creates these
boot services:

- `dexi-agent.service` — LED ring and GPIO control on port 8090.
- `dexi-rosbridge.service` — camera, battery, AprilTag, and PX4 websocket data
  on port 9090.

If the Pi is missing packages, it needs normal internet access during this one
step. The DEXI access-point network may not provide internet.

### 3. Run Dexi

Reconnect to the DEXI Wi-Fi network and run:

```sh
python3 main.py
```

The dashboard opens automatically. Its header shows live status for the Pi,
rosbridge, and vision. A disconnected chip identifies which side of the link is
missing.

## Routine updates

Laptop changes under `backend/` or `frontend/` need no deployment. Stop and
restart `python3 main.py`.

Changes under `pi/`, or connection changes in `config.py`, go to the Pi with:

```sh
./update.sh
```

`update.sh` copies the files over SSH, rewrites the service files and restarts
both Pi services (it's `setup.sh` without the stock-bringup patch). Re-run
`./setup.sh` instead when the Pi was reimaged, a dependency changed, or a
service was removed.

## Settings

All normal settings are in `config.py`:

- Pi address, SSH user, and agent port
- dashboard host and port
- browser launch and debug logging
- vision enable, frame rate, analysis width, and fake camera
- optional PX4 controls

The defaults match the stock DEXI image. `USE_FAKE_CAMERA = True` exercises the
vision pipeline without a drone. It is a plumbing check, not proof that
detection works under field lighting, motion blur, or viewing angles.

Physical calibration remains at the top of `pi/hardware.py`: GPIO mapping, LED
pin, LED count, brightness, and colors. Those values belong beside the hardware
driver because a real rig may need adjustment.

## Checks and logs

Run the local self-check after code changes:

```sh
.venv/bin/python backend/test_dexi.py
```

With the drone powered and the laptop on DEXI Wi-Fi, this also prints a read-only
flight-readiness report. Use `--offline` when only the simulated checks are wanted.

Logs:

- Laptop: `backend/log.txt`
- Pi agent: `pi/log.txt` on the Pi
- Pi services: `ssh dexi@192.168.4.1 'journalctl -u dexi-agent -u dexi-rosbridge -f'`

Useful service checks:

```sh
ssh dexi@192.168.4.1 'systemctl status dexi-agent dexi-rosbridge --no-pager'
curl http://192.168.4.1:8090/
```

If the camera is blank but the Pi chip is online, check the ROS camera topic on
the Pi:

```sh
ssh dexi@192.168.4.1
ros2 topic hz /cam0/image_raw/compressed
```

No frames there means the camera/ROS stack is not publishing; the laptop vision
code cannot manufacture the missing feed.

## What runs where

```text
Dexi/
├── main.py              laptop entry point
├── config.py            all normal settings
├── install.sh           laptop dependency install
├── setup.sh             one-time Pi configuration
├── update.sh            routine Pi deployment
├── backend/             dashboard, scanners, vision, and ROS client (laptop)
├── frontend/            dashboard pages (laptop)
└── pi/                  hardware agent and drivers (Pi)
```

Detection runs on the laptop using camera frames received through rosbridge.
AprilTags use OpenCV's `tag36h11` dictionary. Mission targets use feature and
geometry matching against the templates in `backend/vision/templates/`. Only
the selected dashboard scan mode controls the LED.

The optional PX4 flows are off by default because they can move the aircraft.
Set `ENABLE_PX4 = True` only after the test gates in `STABILITY_PLAN.md`,
a verified flight area and an emergency-stop procedure.

## Autonomous route (Phase 1)

### Flight and hover controls

**Not flight-ready.** The 2026-10-08 safety fixes pass offline mocks and a
simulated closed loop only. Keep `ENABLE_PX4 = False` until the test gates in
[`STABILITY_PLAN.md`](STABILITY_PLAN.md) pass with archived logs,
then do a props-off check before any restrained flight.

The dashboard uses one controller, `backend/flows/px4_raw_offboard.py`, publishing
through laptop rosbridge. With `ENABLE_PX4 = False` every flight action is refused
at the controller and dashboard (HTTP 403); Kill, Land and Stop route stay live.

What the controller requires before it streams, arms or enters Offboard:

- **Fresh, coherent telemetry.** `vehicle_odometry` alone supplies pose, velocity,
  attitude and the reset counter; NED frames only, every field finite. Armed/mode,
  landed state and every estimator-health flag need their own fresh samples.
  Samples carry PX4's source time mapped onto the laptop clock: replayed or old
  messages are never restamped as fresh (requires `UXRCE_DDS_SYNCT=1`). Pose expires
  after 1.0 s; the 2 Hz status/control-mode/failsafe topics and 1 Hz land detector
  after 1.5 s, so one lost packet doesn't land a healthy flight.
- **`vehicle_status` and `vehicle_land_detected` must actually arrive.** The
  2026-10-03 live diagnostic on this drone received only `vehicle_odometry`,
  `failsafe_flags` and `vehicle_control_mode`. Until both arrive, Arm, Hover and Fly
  route refuse ("landed state stale") and Land is never reported as confirmed. A
  `px4_msgs` build on the Pi that doesn't match the PX4 firmware is a likely cause
  (unverified). Rerun `.venv/bin/python backend/test_dexi.py` and clear its BLOCK lines.
- **Sole ownership.** The laptop's rosbridge must be the only publisher on
  `/fmu/in/offboard_control_mode` and `/fmu/in/trajectory_setpoint`, and the only
  rosbridge client. **Stop the stock DEXI offboard manager before flying**: pausing
  its setpoints leaves its heartbeat running, which keeps Offboard alive after the
  laptop is gone. The dashboard never pauses, resumes or kills it for you.
- **Camera calibration.** `/cam0/camera_info` must match the processed frame size.
  Tag corners are projected through the calibrated rays using the attitude at
  capture time, so tilt is not mistaken for offset. Camera header stamps must be
  real capture times.
- **Pi LED delivery.** The route refuses to continue when the LED ring command fails.

While streaming, every 20 Hz publication rechecks telemetry freshness, ownership,
estimator resets, tilt and (during navigation) that the worker is still updating.
Any failure lands; leaving Offboard on RC stops autonomy without sending Land.
Kill, Land and Stop cancel every pending arm/mode request immediately. Land reports
confirmed only on fresh land-mode telemetry, then touchdown plus disarm. Stop route
lands; it never leaves an unattended hold.

Hover test is one press: it arms, enters Offboard, climbs to the dashboard height,
then continuously centers over AprilTag 0 (`HOVER_TAG_ID`). It lands if telemetry
goes stale or the tag is lost. Start directly over tag 0 with AprilTag scan mode
enabled. Arm then Fly route on the pad still climbs first; if landed/airborne state
is unknown the route is refused. The camera overlay draws CMD (yellow: where the
controller is pushing) and PX4 VEL (cyan: where PX4 says it is moving).

The route keeps two envelopes: within `MAX_LATERAL_M` of the tag-corrected line,
and a takeoff-line envelope that no single tag fix can move (it widens by
`ENVELOPE_GROWTH` per metre for optical-flow drift). Place the drone square to the
tag line, within about 3°. Each transit/search has its own deadline and distance
limit, and a map fix inconsistent in position, spacing or direction is rejected whole.

Run `./setup.sh` while connected to DEXI Wi-Fi. It installs the hardware agent and
rosbridge (with every ROS overlay it sourced, checked for the PX4/camera message
packages) and disables the abandoned `dexi-flight.service`. `./update.sh` copies
later Pi-side changes. Neither command arms the aircraft or changes PX4 parameters.

Offline checks (mocks only, never command the aircraft):

```sh
.venv/bin/python backend/test_dexi.py --offline   # laptop: dashboard, controller, transport, vision
.venv/bin/python pi/test_pi.py                    # Pi code: drivers, HTTP agent, rosbridge launcher
```

`backend/test_dexi.py` includes a closed-loop route on a fake clock:
a lagged, tilting vehicle with a drifting estimator, delayed telemetry and
setpoints, and late, noisy, dropped camera frames. It is a timing/geometry
regression, not a substitute for PX4 SITL.

On the Pi with ROS sourced, `python3 pi/test_pi.py --native` also checks native
DDS serialization, the required inputs, their source ages, NED frames and camera
calibration. It sends no PX4 flight commands.

### Flight recordings

Every Prepare / Arm / Hover test / Fly starts a recording in
`backend/flight_logs/YYYYMMDD-HHMMSS/`. It ends 2 s after disarm, or 20 s after
the stream stops, so the descent is included:

| File | What's in it |
|---|---|
| `video.mp4` | Down camera at 10 fps with tag boxes, CMD/PX4 VEL arrows, and a text strip: time, mode, state, settle reason, height and its source, tag error, setpoint push, velocity, attitude, EKF aiding |
| `ticks.csv` | One row per PX4 pose update (~20 Hz) with the same numbers, plus PX4's accuracy guess (`eph`/`evh`), the raw rangefinder (`rng`), how close the position-broken check is to landing (`stuck`, lands at 0.45), how cleanly the tag was read (`tag_conf`, also `conf` in `tags.csv`), and from the MAVLink tap: flow quality and rate (`of_q`, `of_x`, `of_y`), vibration and accel clipping (`vib`, `clip`), EKF test ratios (`est_*`) |
| `tags.csv` | One row per tag sighting (`flight_check.py` input) |
| `events.txt` | The whole backend log for the flight, including the 60 s before it: button presses, commands, acks, state changes, PX4 failsafe flags, estimator aiding changes, live PX4 topics, ignored tag fixes, aborts (each with an `at abort:` line of what the controller saw), climb steering, and PX4's own messages (`PX4 says: ...`, low flow quality, accel clipping) from the listen-only MAVLink tap on the Pi's TCP 5760 (`backend/px4_mavlink_tap.py`, `ENABLED = False` there if pose stalls show up) |

The debug page (`/debug`) shows the same internals live: a Controller panel,
a scrolling Flight log with a Copy button, the PX4 topic rates, and a REC chip.
When a hover goes wrong, send the folder (or the copied log).

Tag distances use the tag itself as a ruler: metres = pixels × `TAG_SIZE_M` ÷ the
tag's side length in pixels. That needs no PX4 height and no camera field of view.
It replaced PX4's altitude, which on 2026-10-05 overstated height by up to 0.6 m
(the tag measured about 1.16 m when PX4 said 1.71 m), inflating every correction.
`TAG_SIZE_M = 0.127` (5 in), measured on the printed tags. Change it at the top of
`px4_raw_offboard.py` if you reprint them at another size.
Height shows as `tag` on the debug page while a tag is in view. Otherwise it comes
from a rangefinder if one is bridged, else from height above where you pressed Prepare.

Hover safety limits (top of `px4_raw_offboard.py`): the yaw sent to PX4 is at most
`YAW_STEP_DEG` (3°) off the current heading, so it only ever turns slowly and slightly.
The setpoint stays within `HOVER_LEASH_M` (0.3 m) of the drone, and moves at most
`HOVER_SPEED_MS` (0.2 m/s).

**Hover-test procedure is blocked pending SITL and hardware acceptance.** Preserve the
notes below as historical diagnostic context; they are not operating instructions.

Hover test steers off tag 0 from its first sighting, including during the climb.
Below about 0.3 m the camera can't see the tag, so drift off the pad is PX4's own
position hold. On 2026-10-05 that hold drifted the tag out of view in about 1 s. Before
blaming the hover code:
- **Level Horizon** (QGC → Vehicle Setup → Sensors) on a level surface. The drone sat at
  +2.5° roll on the ground at both headings, about a 0.4 m/s² sideways push on takeoff.
  Arming now logs a warning above `LEVEL_WARN_DEG`.
- **PX4 Position mode by RC, no laptop:** if it drifts there too, the optical flow
  sensor isn't tracking (texture/light under it, lens, flow/range calibration). PX4
  logged only about 10 cm while the floor slid 30+ cm. No backend code can fix that.
- Centre the drone **on** tag 0. The 16:46:57 attempt never saw it.

### Proving the camera and PX4 agree

Every tag sighting while setpoints stream (Prepare, hover test, route) is saved
to that flight's `tags.csv`. A floor tag never moves, so PX4 position plus the
camera offset should give the same point every time; `backend/flight_check.py`
fits the camera rotation, mirror, scale and delay that make that true:

1. **Placement check (props off, no PX4 needed).** Turn on AprilTag scan, hold the
   drone level about 0.7 m over tag 0, then watch "Tag is … of the nose" in the
   debug page's Controller panel. Move the drone so the tag is physically
   **ahead of the nose**: it must read `ahead`. Then move it so the tag is off the
   **drone's right side**: it must read `right`. If not, change **camera** (rotation)
   and **mirror** under Tune until both are right. They only change while disarmed,
   and only until restart, so copy the final values into `CAM_ROT_DEG` / `CAM_MIRROR`
   at the top of `px4_raw_offboard.py`.
2. Props off, optional: Prepare, then carry the drone in a ~1 m loop around tag 0
   for 30 s, then run `.venv/bin/python backend/flight_check.py`. For a log that
   never armed, it judges camera direction only. PX4 holds its position estimate on
   the ground (it reported 16% of the 2026-10-05 carry), so scale and delay can only
   come from a hover log. It refuses to judge at all when PX4 barely moved, and it
   drops sightings taken during a telemetry dropout. Even a carry "PASS" can be wrong:
   the 16:37 carry passed at 180°, but the 17:08 hover showed 180° was backwards.
   For a flown log, flight_check also runs the **push test**: after each push toward
   the tag, did the tag get closer? At 180° it got further away 87% of the time, so
   `CAM_ROT_DEG` is now 0. In flight, an error that grows 10 cm in 1.5 s while steering
   at the tag lands the drone with "camera direction wrong?".
3. **Blocked:** do not run a props-on hover test until a recorded SITL acceptance
   run and the hardware checklist approve it. If a later authorized test reports old
   camera frames, fix camera header stamps or ROS clock alignment and retest.

If `events.txt` shows `PX4 position telemetry: SILENT` or `ros link DOWN`, the
Wi-Fi/rosbridge link stalled, and the camera usually stalls with it. The camera
topic is throttled to `VISION_FPS` to keep that load off the Pi. In flight, a
stall lands the drone after `POS_STALE_S`.

### Route notes

**Fly route** does offboard → arm → climb → ID 0–6 → land, hands-off. The 7
tags are a fixed straight line 59" apart, so each tag the downward camera sees
re-anchors the drone's position and wipes optical-flow drift. The logic and all
tuning knobs are at the top of `backend/flows/px4_raw_offboard.py`.

Bring-up, in order:

1. **Walk test, props off.** Carry the drone over a printed practice line at
   hover height. The LED should run yellow→magenta with no black gaps, and
   `log.txt` `fix tag` lines should stay small. Sideways moves logged backwards
   → `CAM_MIRROR`; everything rotated → `CAM_ROT_DEG`.
2. Measure `HELIPAD_TO_TAG0_M`, `TAG0_SIDE_M`, `TOWER_H_M` from the OnShape CAD.
3. Do not change PX4 parameters from this document. Record the installed firmware,
   parameter export, SITL evidence, and reviewed values before any future change.
4. **Blocked:** no one-tag, two-tag, or full-route flight test until the acceptance
   checklist is complete.

When flight is eventually authorized, the route lands on lost position, a route or
fixed-envelope breach, or a failed bounded tag search. It does not intentionally pass
an unseen checkpoint (`MAX_BLIND_TAGS = 0`).
