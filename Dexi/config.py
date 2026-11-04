"""Dexi settings. Edit this file instead of adding command-line flags."""

# ------==== [CONNECTIONS] ====------
PI_ADDRESS = "192.168.4.1"       # DEXI Wi-Fi address
PI_USER = "dexi"                 # SSH login on the Pi
PI_AGENT_PORT = 8090              # 8080 and 8088 are used by the stock image
DASHBOARD_HOST = "127.0.0.1"     # actions are localhost-only; use an authenticated proxy for remote viewing
DASHBOARD_PORT = 1881             # local dashboard port

# ------==== [FEATURES] ====------
ENABLE_VISION = True              # camera detection; the camera still displays when off
ENABLE_PX4 = False               # opt in only after the documented SITL/props-off acceptance gates
USE_FAKE_CAMERA = False           # synthetic targets for desk testing without the drone
OPEN_BROWSER = True               # open the dashboard when main.py starts
DEBUG_LOGGING = True              # include per-command details in log.txt

# ------==== [VISION] ====------
VISION_FPS = 10.0                 # cap analysis work; 10 leaves room to sustain 8 FPS
VISION_WIDTH = 1280               # lower only if measured detection speed is too slow

PI_URL = f"http://{PI_ADDRESS}:{PI_AGENT_PORT}"
ROSBRIDGE_URL = f"ws://{PI_ADDRESS}:9090"  # rosbridge's standard port
PI_SSH = f"{PI_USER}@{PI_ADDRESS}"
