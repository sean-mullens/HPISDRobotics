# HPISD Robotics

Control code for three robots:

- **`AVR/`** — the AVR drone: a pre-2025 AVR airframe with a DroneBlocks Compute
  Kit. Python port of `AVR/backend/AVRNodeBackup.json` (all 21 Node-RED tabs).
- **`Dexi/`** — the DEXI-5 drone. Python port of
  `Dexi/backend/DexiNodeBackup.json` (all 9 tabs).
- **`RVR/`** — the Sphero RVR ground robot. A browser gamepad page streams
  controller input over a websocket to a Python backend that drives the RVR and
  an attached Arduino.

Both drones run the same DroneBlocks ROS 2 stack, so `AVR/` and `Dexi/` are the
same architecture with different flow sets: a laptop backend serving a
single-page dashboard, and a `pi/` hardware agent that replaces Node-RED on the
drone. Each has its own README with the full layout, calibration knobs and
bring-up steps.

## AVR drone (`AVR/`)

```sh
bash AVR/pi/install.sh                              # once per machine
AVR_PI_URL=http://192.168.4.1:8088 python3 AVR/backend/main.py   # dashboard :1880
python3 AVR/backend/test_avr.py                     # self-checks, no framework
bash ~/AVR/pi/probe.sh                              # on the Pi: what this drone exposes
```

## DEXI drone (`Dexi/`)

```sh
cd Dexi
./install.sh                                        # once on the laptop
./setup.sh                                          # once for a new/reimaged Pi
python3 main.py                                     # dashboard :1881
./update.sh                                         # after Pi-side changes
```

Different ports (1880 / 1881), so both dashboards can run side by side — though
each drone's Pi is its own WiFi AP at 192.168.4.1, so you can only be joined to
one at a time.

## Sphero RVR (`RVR/`)

```sh
pip install bleak websockets pyserial pyautogui
python3 RVR/backend/main.py       # websocket + serial bridge
```

Then open `RVR/frontend/dashboard.html` in a browser and connect a gamepad. Set
the Arduino serial port in `RVR/backend/main.py` to match your setup.

## Competition references

2026 season, "From Runway to Roots" — the game rules the `game_config.py` in
each drone encodes:

- [2026 Game Manual](https://irp.cdn-website.com/91d957a4/files/uploaded/2026+AVR+Game+Manual_From+Runway+to+Roots_20260825.pdf)
  · [Scoring tables](https://irp.cdn-website.com/91d957a4/files/uploaded/2026+From+Runway+to+Roots_Scoring+Tables.pdf)
  · [Pre-match checklist](https://irp.cdn-website.com/91d957a4/files/uploaded/2026+AVR+Pre-Match+Checklist.pdf)
  · [All team resources](https://www.theavr.org/resources)
- Hardware: [DroneBlocks Compute Kit install](https://www.youtube.com/playlist?list=PLxQx8K02En6v5iBFkHu5tw5fRqjLl7vKq)
  (the AVR's retrofit) · [DEXI 5 getting started](https://youtube.com/playlist?list=PLxQx8K02En6tmvVpP8kdBCflbKfnkGW8z)
- Software: [DroneBlocks/dexi](https://github.com/DroneBlocks/dexi)
  · [dexi_bringup](https://github.com/DroneBlocks/dexi_bringup) (ROS 2 service names)
- [AVR-2022 assembly docs](https://the-avr.github.io/AVR-2022/) — airframe only.
  Its software half (Jetson VMC, PCC, MQTT on :18330) is the legacy stack and
  does **not** describe either of these drones.
