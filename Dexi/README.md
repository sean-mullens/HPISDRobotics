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
(`http://127.0.0.1:1881/` — one page, all tabs). That's it.

- **Copy to the Pi:** `scp -r Dexi dexi@192.168.4.1:~/` (join the Pi's WiFi first),
  or drop the `Dexi/` folder on the SD card's `bootfs` partition and, once booted,
  `cp -r /boot/firmware/Dexi ~/Dexi`.
- **No Pi / desk testing:** skip the Pi column and the `DEXI_PI_URL` prefix — just
  `python3 backend/main.py`. The dashboard runs; hardware calls become log lines.
- `DEXI_NO_BROWSER=1` to not auto-open. `DEXI_UI_PORT=…` to change the port.

## What works without the Pi's ROS stack

`pi_agent.py` (stdlib only, no install) drives the **LED ring** and **GPIO /
laser** over HTTP from the laptop. `pi/install.sh` runs it as `dexi-agent.service`;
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
│   ├── flows/            one module per backup tab (see table below)
│   ├── test_dexi.py      self-checks, no framework: python backend/test_dexi.py
│   └── DexiNodeBackup.json   the archived original flow, reference only
├── frontend/
│   └── dashboard.html    the single page main.py serves at /
└── pi/               copied to the Pi  (bash ~/Dexi/pi/install.sh once)
    ├── install.sh          one-time: deps, disable Node-RED, install the service
    ├── nuke-nodered.sh     disables every way the DEXI image autostarts Node-RED
    ├── dexi-agent.service  systemd unit — runs pi_agent.py on :8088 every boot
    ├── pi.sh               manual/foreground run + rosbridge (stop the service first)
    ├── pi_agent.py         HTTP agent on :8088 — receives led / gpio from the laptop
    └── hardware.py         gpiozero + neopixel/rpi_ws281x drivers; calibration knobs on top
```

| flows/ module | backup tab |
|---|---|
| `april_tag_yolo_scanner.py` | April Tag/YOLO Scanner — `link out` to the LED controller is a direct call |
| `flash_led_controller.py` | Flash LED Controller — the switch/delayv flash loop is `_FlashLoop`; `loop activator` / `loop controller` arbitration |
| `telemetry_ui.py` | Telemetry UI — camera feed, battery readouts, freeze frame |
| `laser.py` | Laser — GPIO 21/24; "fire repeatedly" is the delay(200ms) self-loop |
| `laser_demo.py` | Laser Demo (disabled) — subclass of `Laser` |
| `px4_telemetry.py` | PX4 Telemetry (disabled) |
| `px4_arm_takeoff_land.py` | PX4 Arm, Takeoff, and Land (disabled) |
| `px4_raw_offboard.py` | PX4 Raw Offboard Demo (disabled) — 10 Hz heartbeat + setpoint threads |
| `avr_mission1.py` | AVR 2024 Mission 1 (disabled) — break-beam + AprilTag mission |

## Calibration — verify against your DEXI image

The physical rig needs tuning a code port can't see:

- **`pi/hardware.py`** top: `GPIO_PINS`, `LED_PIN` (BCM 18), `LED_COUNT` (24),
  `LED_BRIGHTNESS`, `COLORS`. The laser is assumed on GPIO 21 (fire) / 24 (off) —
  `pi_agent` prints `[hw] gpio 21 (BCM 21) <- True` on each call so you can
  confirm the pin; fix here and in `flows/laser.py` if it differs.
- **`write_gpio()` in `dexi.py`** — the backup's `write-gpio` node had no service
  name; `/dexi/gpio_writer_service/write_gpio` is assumed (only used when going
  through rosbridge, not `DEXI_PI_URL`).
- **`/fmu/out/battery_status` shape** in `telemetry_ui.py` — reads `voltage_v` /
  `time_remaining_s`; a JSON string in `.data` is also accepted.
- PX4 message types left blank where the backup left them blank (rosbridge
  resolves them via `/rosapi/topic_type`).

## Not carried over

- Node-RED `debug` nodes → `print`.
- `image-preview` sidebar → the dashboard camera `<img>`.
- Widgets in disabled tabs render but their flows are gated behind `DEXI_ALL=1`.
