# Dexi

Laptop dashboard, vision, and Raspberry Pi hardware control for the DEXI-5.

## The four commands

Run these from the `Dexi/` directory.

| Command | When | What it does |
|---|---|---|
| `./install.sh` | Once on the laptop | Creates `.venv` and installs the dashboard and vision packages. |
| `./setup.sh` | Once for a new/reimaged Pi | Copies the Pi runtime, disables Node-RED, and installs the boot services. |
| `python3 main.py` | Every laptop session | Starts the dashboard and opens `http://127.0.0.1:1881/`. |
| `./update.sh` | After changing `pi/` or `config.py` | Copies those changes to the Pi and restarts its services. |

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

`update.sh` copies the files over SSH and restarts both Pi services. Re-run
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
Set `ENABLE_PX4 = True` only after verifying the vehicle, flight area, and
emergency-stop procedure.

## Autonomous route (Phase 1)

### Onboard stability controller

Dashboard flight buttons now use `pi/flight_owner.py` on port 8091. The Pi
processes its camera locally, matches each capture to PX4 attitude, and publishes
native ROS setpoints. Laptop Wi-Fi carries commands/status, not the visual
control loop. `backend/flows/px4_raw_offboard.py` remains a legacy reference and
its old simulation is retained; the dashboard no longer starts that controller.

The new flow is prepare → arm → takeoff → acquire launch tag → center → settle.
Takeoff alone holds over the launch tag. Fly route repeats center/settle at each
checkpoint; detections and centering timeouts never skip a checkpoint. Nudge
buttons work only from a settled manual hold: 10 cm horizontally (25 cm total
offset limit) or 5 cm vertically. Camera-based stability uses a fixed takeoff
heading and allows the small tilt PX4 needs to correct drift.

Before first deployment, fill in the `STABILITY` section of `config.py`:

- Measured marker edge size, camera optical-to-body-FRD quaternion and mounting
  offset. CameraInfo must match the actual resolution and distortion model.
  Known-size tag pose supplies metric distance to the marker itself, avoiding
  confusion between floor range and raised-pad altitude.
- A private random `FLIGHT_TOKEN`, shared by the laptop and Pi. Movement commands
  require this token; status is read-only. Flight-start tickets and session
  sequence numbers prevent reconnects from replaying an old flight.
- A launch marker visible at hover height (default ID 7), distinct from route
  IDs 0–6. Measure the first leg in `control.first_distance`; subsequent spacing
  defaults to 59 inches.

Run `./setup.sh` once to install the new `dexi-flight.service`; subsequent code
updates use `./update.sh`. Its ROS environment must supply `rclpy`, `px4_msgs`,
`sensor_msgs`, NumPy and OpenCV with `aruco`. The launcher sources the Pi's ROS
and workspace overlays. Inspect `journalctl -u dexi-flight -f` for startup or
calibration failures. Deployment does not arm the aircraft or change PX4 parameters.

Stop competing Offboard controllers before flight. The owner checks publisher
discovery and refuses to arm while the stock manager or another writer is
present. Merely pausing stock setpoints does not guarantee exclusive heartbeat
ownership. The UI names the competing node. On a disarmed DEXI, DroneBlocks'
current workaround for the stock manager is
`sudo pkill -9 -f px4_offboard_manager`; its bringup service may recreate the
node after a restart. No service is automatically killed by this controller.

Validation is deliberately explicit: `camera_calibrated`,
`transport_validated`, and `fallback_validated` default to false. The UI reports
each blocker. Set them only after the respective calibration, installed-firmware
SITL/transport, and existing PX4 Offboard-loss tests pass. The controller needs
fresh NED odometry, control mode, vehicle status, failsafe flags, and landed
state; it does not substitute “manual” or “landed” for missing telemetry.

Run these checks:

```sh
.venv/bin/python backend/test_stability.py
.venv/bin/python backend/test_dexi.py --offline
```

The first simulates dynamics, sensor drift, camera delay/dropouts, expiring
leases, mode changes, tag gaps, and a two-tag route, and checks perspective
geometry. It never connects to hardware. The second includes these new checks
alongside the existing dashboard/vision tests.

On the Pi with ROS sourced, `python3 pi/test_flight_transport.py` checks native
DDS NaN preservation using private test topics. It sends no PX4 commands and is
not a substitute for the installed-firmware SITL checks in `STABILITY_PLAN.md`.
In an isolated simulator, verify mixed XY velocity/Z position control, land-mode
confirmation, manual takeover, laptop lease expiry, and Pi/controller failure.
Do not change hardware validation flags based only on the offline simulation.

Search defaults to disabled: tag loss brakes and lands if it cannot reacquire.
Enabling it requires both `control.search_radius` and a measured clear
`control.search_region = [forward, right, radius]` relative to launch. Segment
time, distance, lateral drift allowance, and stopping margins remain bounded.
Flight decisions and attitude/tag-error telemetry are logged locally on the Pi.

### Legacy route notes

The following describes the earlier laptop route; it is retained as historical
context and is not the dashboard's active flight implementation.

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
3. PX4 params: offboard-loss action = Land (`COM_OBL_RC_ACT`, `COM_OF_LOSS_T` ≈ 0.5),
   `MPC_XY_VEL_MAX` ≈ 1 m/s, and baro as height reference (`EKF2_HGT_REF`) with
   range aiding, so flying off the tower edge doesn't make it dip.
4. One tag, then two, then all seven: 10/10 before raising `SPEED_MS`.

Put the drone on the helipad nose toward ID 0. It lands by itself if it loses
position, drifts > `MAX_LATERAL_M` off the line, or misses two tags in a row.
Past 0:30, tell the referee before the run continues (rule 5.3.9).
