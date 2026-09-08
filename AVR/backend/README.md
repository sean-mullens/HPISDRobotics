# AVRCode — Python port of the AVR Node-RED flow

Ports the **5 enabled tabs** of `../flows.json` (LED Demo, April Tag Scanner,
Flash LED New, Container Pusher Motors, Telemetry UI). The 16 disabled demo tabs
were not ported.

```sh
pip install -r requirements.txt
python main.py                              # dashboard: http://127.0.0.1:1880/
ROS2_WEBSOCKET_URL=ws://SIM_IP:9090 python main.py
AVR_LOCAL_HW=1 python main.py               # drive Pi servos/LEDs directly (gpiozero/neopixel)
python test_avr.py                          # self-checks, no framework
```

No rosbridge? The dashboard still runs; ROS service calls become logged no-ops
and subscriptions attach once the bridge appears.

## Layout

| File | Was |
|---|---|
| `rosbridge.py` | DEXI `ros2-websocket-server` / `ros2-subscribe` / `ros2-service-call` (via `roslibpy`) |
| `dexi.py` | DEXI `led` / `led-effect` / `servo` / `write-gpio` request builders + routing |
| `hardware.py` | Raspberry Pi backend for `AVR_LOCAL_HW=1` — calibration knobs at the top |
| `dashboard.py` | the `ui_*` nodes (Flask + SSE) |
| `context.py` | Node-RED `flow.get/set/keys` + dashboard comms bus |
| `flows/led_demo.py` | tab "LED Demo" |
| `flows/flash_led.py` | tab "Flash LED New" — the switch/delay flash loop is now `FlashController` |
| `flows/april_tag.py` | tab "April Tag Scanner" — `link` nodes to Flash LED are a direct call |
| `flows/container_pusher.py` | tab "Container Pusher Motors" — `RC_CONTROL=True` re-enables the RC-aux path |
| `flows/telemetry.py` | tab "Telemetry UI" — `BATTERY=True` re-enables the disabled battery widgets |

## Not carried over

- Node-RED `debug` nodes → `print`.
- `image-preview` sidebar → the dashboard camera `<img>`.
- Disabled `/dexi/battery_state` and `/fmu/out/manual_control_setpoint` paths are
  ported but gated off (`BATTERY`, `RC_CONTROL`), matching their disabled state.
