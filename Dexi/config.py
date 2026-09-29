"""Dexi settings. Edit this file instead of adding command-line flags."""

# ------==== [CONNECTIONS] ====------
PI_ADDRESS = "192.168.4.1"       # DEXI Wi-Fi address
PI_USER = "dexi"                 # SSH login on the Pi
PI_AGENT_PORT = 8090              # 8080 and 8088 are used by the stock image
DASHBOARD_HOST = "127.0.0.1"     # use 0.0.0.0 to open the dashboard to your LAN
DASHBOARD_PORT = 1881             # local dashboard port

# ------==== [FEATURES] ====------
ENABLE_VISION = True              # camera detection; the camera still displays when off
ENABLE_PX4 = True                # experimental arm, takeoff, land, and route controls
USE_FAKE_CAMERA = False           # synthetic targets for desk testing without the drone
OPEN_BROWSER = True               # open the dashboard when main.py starts
DEBUG_LOGGING = True              # include per-command details in log.txt

# ------==== [VISION] ====------
VISION_FPS = 10.0                 # cap analysis work; 10 leaves room to sustain 8 FPS
VISION_WIDTH = 1280               # lower only if measured detection speed is too slow

# ------==== [ONBOARD FLIGHT] ====------
FLIGHT_PORT = 8091
FLIGHT_TOKEN = ""                 # same private random token on laptop and Pi; setup copies this file
STABILITY = {
    "camera_calibrated": False,   # confirm /cam0/camera_info matches the actual resolution/crop
    "transport_validated": False, # set only after the native PX4 setpoint/SITL checks pass
    "fallback_validated": False,  # confirm existing PX4 Offboard-loss action by controller-loss test
    "tag_size_m": None,           # measured black marker edge, excluding white margin
    "camera_to_body_q": None,     # calibrated optical-camera -> body FRD quaternion [w,x,y,z]
    "camera_offset_body": [0.0, 0.0, 0.0],  # measure camera offset from vehicle origin, metres FRD
    "control": {"height": 1.0, "launch_tag": 7, "search_radius": 0.0},
}


PI_URL = f"http://{PI_ADDRESS}:{PI_AGENT_PORT}"
ROSBRIDGE_URL = f"ws://{PI_ADDRESS}:9090"  # rosbridge's standard port
PI_SSH = f"{PI_USER}@{PI_ADDRESS}"
