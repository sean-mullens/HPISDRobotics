# DexiCode — Python port of the DEXI Node-RED backup

Ports **all 9 tabs** of `backend/DexiNodeBackup.json`. Four tabs were disabled in
the backup; their dashboard widgets still render, but the flow only `.start()`s
with `DEXI_ALL=1`.

## Run it

`pi/install.sh` is one-time per machine and auto-detects laptop vs. Pi. After that:

```
    laptop                                    Pi (192.168.4.1)
    ------                                    ----------------
    bash pi/install.sh                        bash pi/install.sh   } once
    DEXI_PI_URL=http://192.168.4.1:8088 \     (dexi-agent.service starts
      python3 backend/main.py                  pi_agent.py on every boot)
```

On the Pi, `pi/install.sh` also **stops the Node-RED container**
(`droneblocks/dexi-node-red`, `restart=no`) and installs `dexi-agent.service`, so
the hardware agent is up after every reboot with nothing to launch by hand. The
agent listens on **:8088** (`:8080` is code-server on the DEXI image). Check it
with `systemctl status dexi-agent` / `journalctl -u dexi-agent -f`.

`main.py` opens the dashboard in your browser automatically
(`http://127.0.0.1:1881/` — one page). That's it.

The page is laid out by match order: LED signal, Phase 1 route, Phase 2 scanners,
manual override, camera, flight. Header chips show whether the dashboard,
rosbridge and the Pi agent are actually reachable. LED hues are fixed by the
manual, so each swatch is paired with its name and checkpoint ID. The camera
card overlays detection boxes with their confidence.

## Scanning (April Tag / mission image / YOLO)

Detection runs **on the laptop**, on the camera frames that already arrive over
rosbridge — the Pi needs no extra nodes or packages. `flows/vision_pipeline.py`
decodes each frame and hands the results to the same scanner entry points the
ROS topics would have called, so if the Pi ever does publish
`/apriltag_detections` etc. both paths work and the scanners' existing dedupe
absorbs the overlap.

- **April Tags** — `cv2.aruco`, family **tag36h11**. Confirmed empirically:
  OpenCV decodes IDs 0–3 straight out of the manual's own Figure 13.
- **Mission images** — the Barrel/Barn icons by multi-scale template match plus
  a hue check, and the Bridge images geometrically (count the white bars on the
  black disc). Templates in `backend/vision/templates/`, cropped from Figures
  32, 35 and 39 of the Game Manual.
- **YOLO** — off by default. `DEXI_YOLO=1` runs stock `yolov8n`; the manual's
  animal/vehicle targets are all COCO classes, so no training is needed.
  Needs `pip install ultralytics`.

The camera card draws a box per detection, labelled with its confidence and
stroked in the LED colour that detection implies.

```sh
DEXI_FAKE_CAM=1 python3 backend/main.py    # synthetic targets, no drone needed
DEXI_VISION=0   python3 backend/main.py    # camera feed only, no detection
DEXI_VISION_FPS=4                          # detection rate (default 4)
```

`DEXI_FAKE_CAM=1` renders the real printed targets drifting across a frame so
the whole chain can be exercised on a desk. It is a fixture, not a simulator —
a clean run proves the plumbing, **not** that detection survives field
lighting, motion blur or off-axis viewing. Tune `ICON_SCALES`,
`ICON_MIN_SCORE` and `BRIDGE_FILL` at the top of `vision/detector.py` against
real camera frames.

## Logging — debugging "nothing works"

Every run writes a timestamped, tagged log of the whole seam — env vars, rosbridge
connect/subscribe/publish, every LED/GPIO/PX4 command and where it routed, every
dashboard button press, every HTTP call to the Pi agent and its result — to both
the terminal and a `log.txt` file, so a bad run leaves a record instead of
whatever scrolled off the screen:

- **Laptop:** `backend/log.txt` (from `python3 backend/main.py`)
- **Pi:** `pi/log.txt` (from `pi_agent.py` / `dexi-agent.service`; also mirrored to
  `journalctl -u dexi-agent -f`)

Match timestamps between the two files to trace one button press end-to-end
across the laptop -> Pi hop. `DEXI_DEBUG=0` drops the verbose per-call traces
(keeps warnings/errors); default (`1`) keeps everything.

## What works without the Pi's ROS stack

`pi_agent.py` (stdlib only, no install) drives the **LED ring** and **GPIO**
over HTTP from the laptop. `pi/install.sh` runs it as `dexi-agent.service`;
`pi/pi.sh` is the manual/foreground alternative (stop the service first).

`pi.sh` *also* starts `rosbridge_server` **if it's installed** on the Pi — that's what
the **camera feed, battery, AprilTag/YOLO and PX4** widgets need. Without it they
stay blank (no crash). Install it on the Pi with:

```sh
sudo apt install ros-$ROS_DISTRO-rosbridge-suite
```

and bring up the DEXI / PX4 ROS nodes that publish `/cam0/...`, `/fmu/out/...`,
`/apriltag_detections` etc. No code change can substitute for those.

## Layout

```
Dexi/
├── backend/          runs on the laptop  (python backend/main.py)
│   ├── main.py           entry point: builds the flows, dashboard, rosbridge
│   ├── dashboard.py      the ui_* nodes — Flask + server-sent events
│   ├── dexi.py           led / write-gpio / arm / disarm / land — routes to
│   │                     pi_agent.py (DEXI_PI_URL) or rosbridge
│   ├── rosbridge.py      ros2-websocket-server / subscribe / publish / service-call
│   │                     (roslibpy); logged no-op when the bridge is down
│   ├── context.py        Node-RED flow.get/set/keys + the dashboard comms bus
│   ├── logsetup.py       shared logger -> stderr + backend/log.txt (see Logging)
│   ├── flows/            one module per backup tab (see table below)
│   ├── vision/           detector + the Game Manual templates it matches
│   │   ├── detector.py       tag36h11, icon template match, bridge bar count
│   │   ├── fakecam.py        synthetic targets for desk testing
│   │   └── templates/        cropped from Game Manual figures 32 / 35 / 39
│   ├── test_dexi.py      self-checks, no framework: python backend/test_dexi.py
│   └── DexiNodeBackup.json   the archived original flow, reference only
├── frontend/
│   └── dashboard.html    the single page main.py serves at /
└── pi/               copied to the Pi  (bash ~/Dexi/pi/install.sh once)
    ├── install.sh          one-time: deps, disable Node-RED, generate + install the
    │                       dexi-agent.service unit (paths derived from the checkout,
    │                       not hardcoded) — runs pi_agent.py on :8088 every boot
    ├── nuke-nodered.sh     disables every way the DEXI image autostarts Node-RED
    ├── pi.sh               manual/foreground run + rosbridge (stop the service first)
    ├── pi_agent.py         HTTP agent on :8088 — receives led / gpio from the laptop
    ├── hardware.py         gpiozero + neopixel/rpi_ws281x drivers; calibration knobs on top
    └── logsetup.py         shared logger -> stderr + pi/log.txt (see Logging)
```

| flows/ module | backup tab |
|---|---|
| `game_config.py` | **2026 "From Runway to Roots"** — the one place April Tag ID / mission image → LED colour is defined (`ROUTE_COLOR_BY_ID`, `MISSION_IMAGE_COLOR`, `BRIDGE_IMAGE_COLOR`), plus `RouteProgress`, the ordered-checkpoint tracker for the Phase 1 route (Rule 5.3.6) |
| `april_tag_yolo_scanner.py` | April Tag/YOLO Scanner — `link out` to the LED controller is a direct call; now also advances `RouteProgress` for the full 0–6 checkpoint route |
| `mission_image_scanner.py` | **2026** — consumes `/mission_image_detections` (Wheat/Water/Gasoline/Toxic/Bridge images) the same way the YOLO scanner consumes `/yolo_detections`; producing that topic (recommend OpenCV template/feature matching over the fixed printed icons, not a YOLO model) is a vision-side deliverable, not code in this repo |
| `flash_led_controller.py` | Flash LED Controller — the switch/delayv flash loop is `_FlashLoop`; `loop activator` / `loop controller` arbitration; manual test switches now cover all 7 route colours (added yellow/orange/purple) plus a `missionImageState` source |
| `telemetry_ui.py` | Telemetry UI — camera feed, battery readouts, freeze frame; also forwards each frame to the detector |
| `vision_pipeline.py` | **2026**, no Node-RED equivalent — camera frame → April Tag / mission image / YOLO detection → the scanner tabs + the dashboard overlay |
| `px4_telemetry.py` | PX4 Telemetry (disabled) |
| `px4_arm_takeoff_land.py` | PX4 Arm, Takeoff, and Land (disabled) |
| `px4_raw_offboard.py` | PX4 Raw Offboard Demo (disabled) — 10 Hz heartbeat + setpoint threads; **2026** `run_route()` chains the same 1 m nudges through the Phase 1 route, gated on `RouteProgress` reaching each checkpoint — open-loop, not visual-servo; tune `CHECKPOINT_TIMEOUT_S` and the nudge distance against the real Pi6X Flow hardware |
| `avr_mission1.py` | AVR 2024 Mission 1 (disabled) — break-beam + AprilTag mission. no dashboard widget — not a 2026 mission |

## Calibration — verify against your DEXI image

The physical rig needs tuning a code port can't see:

- **`pi/hardware.py`** top: `GPIO_PINS`, `LED_PIN` (BCM 18), `LED_COUNT` (24),
  `LED_BRIGHTNESS`, `COLORS`. `pi/log.txt` logs `[hw] gpio 21 (BCM 21) <- True`
  on each call so you can confirm a pin.
- **`write_gpio()` in `dexi.py`** — the backup's `write-gpio` node had no service
  name; `/dexi/gpio_writer_service/write_gpio` is assumed (only used when going
  through rosbridge, not `DEXI_PI_URL`).
- **`/fmu/out/battery_status` shape** in `telemetry_ui.py` — reads `voltage_v` /
  `time_remaining_s`; a JSON string in `.data` is also accepted.
- PX4 message types left blank where the backup left them blank (rosbridge
  resolves them via `/rosapi/topic_type`).

## Not carried over

- Node-RED `debug` nodes → the logging system above.
- `image-preview` sidebar → the dashboard camera `<img>`.
- Widgets in disabled tabs render but their flows are gated behind `DEXI_ALL=1`.
