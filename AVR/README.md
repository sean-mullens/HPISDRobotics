# AVR (DEXI-10)

Laptop dashboard, vision, and Compute Kit hardware control for the AVR: a
pre-2025 AVR airframe with a DroneBlocks Compute Kit (Pi 5, Pixhawk 6X, Arducam
IMX708 USB camera). The 2026 Game Manual calls every AVR drone **DEXI-10** (§4.1).

It runs the same software as [`../Dexi`](../Dexi/README.md): the same dashboard,
laptop vision, supervised PX4 controller, recorder and Pi agent. On top of that
it adds a **Payload** panel for the DEXI-10's logistics job. Read Dexi's README
for how the controller, flight recordings and camera checks work; it applies
here unchanged.

> **Flight is disabled. Do not spin props or use Hover test / Fly route until
> the SITL and hardware acceptance gates in [`../todo.md`](../todo.md) and
> [`../Dexi/STABILITY_PLAN.md`](../Dexi/STABILITY_PLAN.md) have passed *on this
> airframe* and `ENABLE_PX4` is explicitly enabled.** A DEXI-5 pass does not
> carry over: this is a different frame, flight controller, flow sensor and camera.

## Commands

Run these from `AVR/`. Settings live in `config.py`. There are no flags or environment variables.

| Command | When | What it does |
|---|---|---|
| `./install.sh` | Once on the laptop | Creates `.venv` with the dashboard and vision packages. |
| `./setup.sh` | Once per new/reimaged Pi | Copies the Pi runtime to `~/AVR`, installs the LED/servo drivers (Pi 5 neopixel, PCA9685 ServoKit) and rosbridge, disables Node-RED and the stock offboard manager, installs `avr-agent` + `avr-rosbridge`. |
| `python3 main.py` | Every session | Dashboard on `http://127.0.0.1:1880/` (DEXI-5's is 1881). |
| `./update.sh` | After changing `pi/` or `config.py` | Copies them to the Pi and restarts the services. |
| `./doctor.sh` | When a dashboard panel is blank or a button fails | Checks laptop → cable → Pi agent → LED/servo drivers → rosbridge → PX4 → camera, fixes what's safe, lists the rest. |

Plug an Ethernet cable into the Compute Kit (`ssh dexi@10.42.0.1` must work). The Pi
hands the laptop an address with no gateway, so internet stays on your normal Wi-Fi.
No cable? Set `PI_ADDRESS` back to `192.168.4.1` and join the AVR's Wi-Fi, or use
`./hop.sh '<command>'` to hop onto it, run one command, and hop back. A USB cable to
the Pixhawk is QGroundControl's link; this software doesn't use it.

`setup.sh` replaces the earlier port's `avr-agent.service` (port 8088) in place.
The agent now listens on **8090**.

## DEXI-10's job (2026 "From Runway to Roots")

| Phase | DEXI-10 does | Dashboard |
|---|---|---|
| 1 (0:00–0:30) | Tag route ID 0→6 from the **bottom-left** Tower Helipad, left to right. LED colour shown before the next tag; magenta before landing (§5.2.2). | Autonomous route row + LED. Manual attempts only before 0:30. |
| 2 | **Logistics:** Barrels/Hay Bales to Barns (airborne, Rule 5.3.15; Top Opening 5 pts), Gasoline/Toxic Barrels into Freight Cars (inside 5 pts). **Seeding:** drop R/G/B Seeds into the active rows, one per section for the +1 bonus (§5.2.5). | Payload panel: Hold/Release, Seed gate Drop 1/Open/Close with a count. |
| 2 (backup) | Scan tags/images and signal, **only** if DEXI-5 can't (Rule 5.3.13). | Scanner mode + LED override. Each colour's hover text shows its Phase 2 meaning. |
| 3 (4:00–5:00) | Land on its own Tower Helipad, tilted < ~45° (parking, 3 pts). | Match clock in the header turns amber. |

The match clock is a countdown aid; the referee's clock is the one that counts.

## AVR-specific calibration

Measure these on the bench (props off) before trusting anything:

- **`backend/flows/payload.py`**: `PAYLOADS` maps each payload to a Compute Kit
  servo port with its closed/open angles, and `PULSE_MS` is how long "Drop 1"
  opens the seed gate. The defaults (ports 0/1, 45°/130°, 250 ms) are guesses,
  because no mechanism is recorded anywhere. Tune `PULSE_MS` until exactly one Seed falls.
- **`pi/hardware.py`**: `LED_SPI` (`/dev/spidev1.0`), `LED_COUNT` (78), `SERVO_PINS`
  (fallback only, used when no PCA9685 is found), `GPIO_PINS`.
- **`backend/flows/px4_raw_offboard.py`**:
  - `CAM_HFOV_DEG = 66` is the IMX708 standard lens; the wide lens is ~102°.
  - `CAM_ROT_DEG` / `CAM_MIRROR` depend on how the camera is mounted on *this*
    frame. Redo the placement check from Dexi's README.
  - `HELIPAD_TO_TAG0_M`, `TAG0_SIDE_M` and `TOWER_H_M` are for DEXI-10's own
    helipad, not DEXI-5's.
  - `TAG_SIZE_M` is 0.127 (5″, measured on the practice prints). The manual
    says the competition pattern is 6″ (0.152): re-measure at the event.
- `bash ~/AVR/pi/probe.sh` on the Pi is a read-only survey of the ROS
  topics/services, the LED/servo Python backends, and whether the PCA9685
  answers at 0x40.

## Checks and logs

```sh
.venv/bin/python backend/test_avr.py --offline   # mocks only: dashboard, controller, payload, vision
python3 pi/test_pi.py                            # Pi agent + drivers (mocks)
.venv/bin/python backend/test_avr.py             # + read-only live readiness (on AVR Wi-Fi)
```

Logs: `backend/log.txt` (laptop), `~/AVR/pi/log.txt` and
`journalctl -u avr-agent -u avr-rosbridge -f` (Pi). Flight recordings go to
`backend/flight_logs/` exactly as on DEXI-5.

## Layout

```text
AVR/
├── main.py  config.py  install.sh  setup.sh  update.sh  doctor.sh
├── backend/      dashboard, scanners, vision, PX4 controller, payload, recorder (laptop)
│   └── AVRNodeBackup.json   the original Node-RED flow, reference only
├── frontend/     dashboard.html, debug.html
└── pi/           pi_agent.py, hardware.py (LED + servos + GPIO), probe.sh, test_pi.py
```

The backup's Laser, LED Demo, YOLO, Compute Kit bring-up and AVR 2024 Mission 1
tabs were dropped. None of them appear in the 2026 manual; the payload panel
covers the servo bring-up.
