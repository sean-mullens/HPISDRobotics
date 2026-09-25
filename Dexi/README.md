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
