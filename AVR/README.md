# AVRCode — Python port of the AVR Node-RED backup

The AVR is a **pre-2025 AVR airframe with a DroneBlocks Compute Kit** bolted on,
so it runs the same DroneBlocks ROS 2 stack the DEXI-5 does — every
`ros2-websocket-server` in `backend/AVRNodeBackup.json` is `ws://192.168.4.1:9090`
and every actuator node is a `@droneblocks/node-red-dexi` one. The legacy Bell
AVR docs (Jetson VMC, PCC, MQTT on :18330) describe different hardware and do
**not** apply to the software here; they still cover the airframe.

Ports all 21 tabs of the backup. Five were enabled; the rest render their
widgets but only `.start()` and accept button presses with `AVR_ALL=1`.

**AVR flight is disabled, even with `AVR_ALL=1`.** The legacy controller has no
fresh-pose, mode or publisher-ownership supervision, so Arm, Takeoff, Offboard,
nudges, heartbeat and the checkpoint route all refuse. Only Land and Stop route
work: they stop the heartbeat/setpoint workers and send Land (acceptance and
touchdown are unconfirmed). Fly with DEXI's supervised controller instead.
Servo and LED buttons now report delivery failures, and Extend/Retract always
resend, so a lost command can be retried; position is never confirmed.

## Run it

`pi/install.sh` is one-time per machine and auto-detects laptop vs. Pi. After that:

```
    laptop                                    Pi (192.168.4.1)
    ------                                    ----------------
    bash pi/install.sh                        bash pi/install.sh   } once
    AVR_PI_URL=http://192.168.4.1:8088 \      (avr-agent.service starts
      python3 backend/main.py                  pi_agent.py on every boot)
```

On the Pi, `pi/install.sh` also **stops the Node-RED container** and installs
`avr-agent.service`, so the hardware agent is up after every reboot with nothing
to launch by hand. The agent listens on **:8088** (`:8080` is code-server on the
DroneBlocks image). Check it with `systemctl status avr-agent` /
`journalctl -u avr-agent -f`.

`main.py` opens the dashboard in your browser automatically
(`http://127.0.0.1:1880/` — one page, all tabs). The DEXI's dashboard is on
1881, so both drones can run side by side.

- **Copy to the Pi:** `scp -r AVR <user>@192.168.4.1:~/` (join the Pi's WiFi first).
- **No Pi / desk testing:** skip the Pi column and the `AVR_PI_URL` prefix — just
  `python3 backend/main.py`. The dashboard runs; hardware calls become log lines.
- `AVR_NO_BROWSER=1` to not auto-open. `AVR_UI_PORT=…` to change the port.

## First thing to run on a fresh drone

```sh
bash ~/AVR/pi/probe.sh 2>&1 | tee ~/AVR/pi/probe.txt
```

Read-only. It prints what this drone actually exposes — ROS service names and
their request fields, the topics the flows subscribe to, which LED/servo Python
backends are installed, whether a PCA9685 answers on I²C, and what is still
autostarting Node-RED. Everything the port had to guess is listed in
**Calibration** below; `probe.sh` is how you confirm each one.

## Logging — debugging "nothing works"

Every run writes a timestamped, tagged log of the whole seam — env vars,
rosbridge connect/subscribe/publish, every LED/servo/GPIO/PX4 command and where
it routed, every dashboard button press, every HTTP call to the Pi agent and its
result — to both the terminal and a `log.txt` file:

- **Laptop:** `backend/log.txt` (from `python3 backend/main.py`)
- **Pi:** `pi/log.txt` (from `pi_agent.py` / `avr-agent.service`; also mirrored to
  `journalctl -u avr-agent -f`)

Match timestamps between the two files to trace one button press end-to-end
across the laptop -> Pi hop. `AVR_DEBUG=0` drops the verbose per-call traces
(keeps warnings/errors); default (`1`) keeps everything.

## What works without the Pi's ROS stack

`pi_agent.py` (stdlib only, no install) drives the **LED ring, the servos and
GPIO / laser** over HTTP from the laptop. `pi/install.sh` runs it as
`avr-agent.service`; `pi/pi.sh` is the manual/foreground alternative (stop the
service first).

`pi.sh` *also* starts `rosbridge_server` **if it's installed** — that's what the
**camera feed, battery, AprilTag/YOLO and PX4** widgets need, along with
`led-effect` (rainbow/galaxy are animations owned by the DEXI `led_service`, so
they have no Pi-agent path). Without it those stay blank (no crash). Install it
with:

```sh
sudo apt install ros-$ROS_DISTRO-rosbridge-suite
```

## Layout

```
AVR/
├── backend/          runs on the laptop  (python3 backend/main.py)
│   ├── main.py           entry point: builds the flows, dashboard, rosbridge
│   ├── dashboard.py      the ui_* nodes — Flask + server-sent events
│   ├── dexi.py           led / led-effect / servo / write-gpio / arm / land —
│   │                     routes to pi_agent.py (AVR_PI_URL) or rosbridge
│   ├── rosbridge.py      ros2-websocket-server / subscribe / publish / service-call
│   │                     (roslibpy); logged no-op when the bridge is down
│   ├── context.py        Node-RED flow.get/set/keys + the dashboard comms bus
│   ├── logsetup.py       shared logger -> stderr + backend/log.txt (see Logging)
│   ├── flows/            one module per backup tab (see table below)
│   ├── test_avr.py       self-checks, no framework: python3 backend/test_avr.py
│   └── AVRNodeBackup.json    the archived original flow, reference only
├── frontend/
│   └── dashboard.html    the single page main.py serves at /
└── pi/               copied to the Pi  (bash ~/AVR/pi/install.sh once)
    ├── install.sh          one-time: deps, disable Node-RED, generate + install the service
    ├── probe.sh            read-only survey of what this drone actually exposes
    ├── nuke-nodered.sh     disables every way the image autostarts Node-RED
    ├── pi.sh               manual/foreground run + rosbridge (stop the service first)
    ├── pi_agent.py         HTTP agent on :8088 — led / gpio / servo from the laptop
    ├── test_pi.py          driver/HTTP failure checks, mocks only: python3 pi/test_pi.py
    ├── hardware.py         gpiozero + ServoKit + neopixel/rpi_ws281x; calibration on top
    └── logsetup.py         shared logger -> stderr + pi/log.txt (see Logging)
```

| flows/ module | backup tab(s) |
|---|---|
| `game_config.py` | **2026 "From Runway to Roots"** — the one place April Tag ID / mission image → LED colour is defined (`ROUTE_COLOR_BY_ID`, `MISSION_IMAGE_COLOR`, `BRIDGE_IMAGE_COLOR`), plus `RouteProgress`, the ordered-checkpoint tracker for the Phase 1 route (Rule 5.3.6) |
| `led_demo.py` | LED Demo — purple/teal/pink plus the `led-effect` rainbow/galaxy nodes |
| `april_tag_yolo_scanner.py` | April Tag Scanner + YOLO Demo, merged — `link out` to the LED controller is a direct call; also advances `RouteProgress` over the 0–6 checkpoint route |
| `mission_image_scanner.py` | **2026**, no Node-RED equivalent — consumes `/mission_image_detections` (Wheat/Water/Gasoline/Toxic/Bridge) the way the YOLO scanner consumes `/yolo_detections`; producing that topic (recommend OpenCV template matching over the fixed printed icons, not a YOLO model) is a vision-side deliverable, not code in this repo |
| `flash_led_controller.py` | Flash LED New — the switch/delayv flash loop is `_FlashLoop`; `loop activator` / `loop controller` arbitration; the backup's 4 colours widened to all 7 route colours plus a `missionImageState` source |
| `container_pusher.py` | Container Pusher Motors — the de-bounced extend/retract path; `RC_CONTROL=True` re-enables the aux6 RC path |
| `telemetry_ui.py` | Telemetry UI — camera feed, battery readouts, freeze frame |
| `compute_kit.py` | Compute Kit Servo Control + Compute Kit GPIO + Compute Kit Open Collector (all disabled) — the carrier-board bring-up tabs; run these first when the wiring is in question |
| `laser.py` / `laser_demo.py` | Laser / Laser Demo (both disabled) — GPIO 21/24; "fire repeatedly" is the delay(200ms) self-loop |
| `px4_telemetry.py` | PX4 Telemetry (disabled) |
| `px4_arm_takeoff_land.py` | PX4 Arm, Takeoff, and Land (disabled) |
| `px4_raw_offboard.py` | PX4 Raw Offboard Demo (disabled) — 10 Hz heartbeat + setpoint threads; **2026** `run_route()` chains 1 m nudges through the Phase 1 route, gated on `RouteProgress` reaching each checkpoint — open-loop, not visual-servo; tune `CHECKPOINT_TIMEOUT_S` and `STEP_M` against the real hardware |
| `avr_mission1.py` | AVR 2024 Mission 1 (disabled) — break-beam + AprilTag mission |

## Calibration — verify against your drone

The physical rig needs tuning a code port can't see. `pi/probe.sh` answers most
of these; `pi/log.txt` logs which pin and backend every call actually reached.

- **`pi/hardware.py`** top: `GPIO_PINS`, `SERVO_PINS`, the servo pulse bounds,
  `LED_PIN` (BCM 18), `LED_COUNT` (24), `LED_BRIGHTNESS`, `COLORS`.
- **Servo backend.** Compute Kit servo ports usually hang off a PCA9685, so
  `hardware.py` tries Adafruit `ServoKit` first (port number = channel number,
  matching the backup's `servoId`) and falls back to gpiozero PWM on
  `SERVO_PINS`. `probe.sh`'s `i2cdetect` says which you have.
- **`container_pusher.py`** `SERVO_PORTS = [1, 2]`. The backup set this flow
  variable from the Node-RED editor at runtime, so it is **not** recorded in
  `AVRNodeBackup.json` — this is the previous port's guess. The Compute Kit
  Servo Control tab's own comment says *"Attach two servos to compute kit ports
  0 and 1"*, so `[0, 1]` is the likelier truth. Same for `RETRACT_ANGLE` (45)
  and `EXTEND_ANGLE` (130).
- **`compute_kit.py`** pins come straight from the backup's node config: GPIO
  port 0 (LED circuit), open-collector port 15 (KY-008 laser, 250 ms pulses).
- **`write_gpio()` in `dexi.py`** — the backup's `write-gpio` nodes carry
  `boardtype: "computekit"` but no service name;
  `/dexi/gpio_writer_service/write_gpio` is assumed.
- **`/fmu/out/battery_status` shape** in `telemetry_ui.py` — reads `voltage_v` /
  `time_remaining_s`; a JSON string in `.data` is also accepted.
- PX4 message types left blank where the backup left them blank (rosbridge
  resolves them via `/rosapi/topic_type`).

## Not carried over

- Node-RED `debug` nodes → the logging system above.
- `image-preview` sidebar → the dashboard camera `<img>`.
- `AVR_LOCAL_HW=1` — the old in-process hardware path only worked when
  `main.py` itself ran on the Pi. `pi_agent.py` replaces it.
- Blink LED Demo, April Tag Demo, DEXI Offboard Manager, Video iframe and Pi
  Camera Subscriber: disabled demo tabs whose behaviour is already covered by
  the tabs above.
