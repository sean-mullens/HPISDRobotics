# HPISD Robotics

Control code for two robots:

- **`AVRCode/`** — the AVR drone. A Python program that runs the five active
  mission tabs (LED Demo, April Tag Scanner, Flash LED, Container Pusher Motors,
  Telemetry UI) and serves a web dashboard. Talks to the drone over a ROS 2
  rosbridge websocket, or drives Raspberry Pi hardware directly.
- **`RVR Code/`** — the Sphero RVR ground robot. A browser gamepad page streams
  controller input over a websocket to a Python backend that drives the RVR and
  an attached Arduino.

`AVR FINAL BACKUP DECEMBER 5.json` is the archived original Node-RED flow that
`AVRCode/` was ported from. It is kept for reference only.

## AVR drone (`AVRCode/`)

```sh
cd AVRCode
pip install -r requirements.txt

python main.py                             # dashboard: http://127.0.0.1:1880/
ROS2_WEBSOCKET_URL=ws://SIM_IP:9090 python main.py   # point at a remote bridge
AVR_LOCAL_HW=1 python main.py              # drive Pi servos/LEDs directly
python test_avr.py                         # self-checks, no test framework
```

With no rosbridge reachable, the dashboard still runs: ROS service calls become
logged no-ops and subscriptions attach once the bridge appears. See
`AVRCode/README.md` for the module layout and porting notes.

## Sphero RVR (`RVR Code/`)

```sh
cd "RVR Code"
pip install bleak websockets pyserial pyautogui
 
python scanbt.py        # scan BLE, find the RVR's address
python backend.py       # start the websocket + serial bridge
```

Then open `rvr.html` in a browser and connect a gamepad. Set the Arduino serial
port in `backend.py` (`/dev/tty.usbmodem101` by default) to match your setup.
