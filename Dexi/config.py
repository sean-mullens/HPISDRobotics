"""Dexi settings. Edit this file instead of adding command-line flags."""
import os

# ------==== [CONNECTIONS] ====------
PI_ADDRESS = "192.168.4.1"       # DEXI Wi-Fi address
# Nov 23: the brain (main.py) runs ON the Pi as dexi-brain.service - Wi-Fi dropping mid-route no longer ends it.
# the laptop only watches: ./watch.sh. DEXI_ONBOARD=1 comes from that service; running main.py on the laptop still works
ONBOARD = os.environ.get("DEXI_ONBOARD") == "1"
LINK_HOST = "127.0.0.1" if ONBOARD else PI_ADDRESS   # rosbridge, Pi agent, mavlink-router
PI_USER = "dexi"                 # SSH login on the Pi
PI_AGENT_PORT = 8090              # 8080 and 8088 are used by the stock image
DASHBOARD_HOST = "127.0.0.1"     # actions are localhost-only; use an authenticated proxy for remote viewing
DASHBOARD_PORT = 1881             # local dashboard port

# ------==== [FEATURES] ====------
ENABLE_VISION = True              # camera detection; the camera still displays when off
ENABLE_PX4 = True               # opt in only after the documented SITL/props-off acceptance gates
USE_FAKE_CAMERA = False           # synthetic targets for desk testing without the drone
OPEN_BROWSER = not ONBOARD        # open the dashboard when main.py starts
DEBUG_LOGGING = True              # include per-command details in log.txt

# ------==== [VISION] ====------
VISION_FPS = 10.0                 # cap analysis work; 10 leaves room to sustain 8 FPS
VISION_WIDTH = 1280               # lower only if measured detection speed is too slow
# which detector steers the route. "python" = vision/detector.py on camera frames (laptop: 1280 px, 10 fps).
# "native" = the Pi's own C apriltag node (/apriltag_detections): the CM4 can't run the python one at 10 fps
# (Mac: 64 ms/frame on one core at 640 px; CM4 is ~10x slower). Nov 14 route replayed at 640 px decoded as
# many tags as the live 1280 px run did, if "python" on the Pi is ever needed: VISION_WIDTH 640
NAV_TAGS = "native" if ONBOARD else "python"

PI_URL = f"http://{LINK_HOST}:{PI_AGENT_PORT}"
ROSBRIDGE_URL = f"ws://{LINK_HOST}:9090"  # rosbridge's standard port
PI_SSH = f"{PI_USER}@{PI_ADDRESS}"
