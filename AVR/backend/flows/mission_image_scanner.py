"""New tab: "Mission Image Scanner" (2026 "From Runway to Roots"). No Node-RED
equivalent - the AVR backup predates the 2026 game.

The manual's Object Recognition targets (Section 4.1) - Wheat/Water/Gasoline/
Toxic Fluid Barrel & Barn & Freight Car images, plus the 3 Bridge images - are
flat, fixed, high-contrast printed icons at known sizes, not natural-scene
classes like the YOLO scanner's truck/car/dog. Same architecture as
AprilTagYoloScanner though: this module only *consumes* detections published
to /mission_image_detections (a `label` + `confidence` per frame) and turns
them into LED Signals; producing that topic is a vision-team deliverable
(recommend OpenCV template/feature matching over a YOLO model, since these
targets are fiducial-like rather than natural objects - see the build plan).

Flow variables: missionImageToggle, previousMissionImageColor.
"""
from flows.game_config import BRIDGE_IMAGE_COLOR, MISSION_IMAGE_COLOR

LABEL_TO_COLOR = dict(MISSION_IMAGE_COLOR)
LABEL_TO_COLOR.update({f"bridge_{n}": color for n, color in BRIDGE_IMAGE_COLOR.items()})
# "blackout" (inactive Hangar/Barn/Freight Car/row) intentionally maps to no LED.


def mission_image_detection(payload):
    """(status, color) for the single best label in one frame's detections."""
    detections = (payload or {}).get("detections", []) or []
    if not detections:
        return "no mission image detected", "black"
    best = max(detections, key=lambda d: d.get("confidence", 0.0))
    label = best.get("label", "")
    if label == "blackout":
        return "blackout (inactive location)", "black"
    color = LABEL_TO_COLOR.get(label)
    if color is None:
        return f"unrecognized label: {label}", "black"
    return f"{label} detected ({round(best.get('confidence', 0.0) * 100)}% confident)", color


class MissionImageScanner:
    name = "Mission Image Scanner"
    ENABLED = True

    def __init__(self, ctx, ros, flash_led):
        self.ctx = ctx
        self.ros = ros
        self.flash_led = flash_led
        ctx.set("missionImageToggle", False)
        ctx.set("previousMissionImageColor", "black")

    def start(self):
        self.ros.subscribe("/mission_image_detections", self._on_detections,
                           message_type="apriltag_msgs/msg/AprilTagDetectionArray")

    # -- dashboard entry points -------------------------------------------
    def set_enabled(self, on):
        self.ctx.set("missionImageToggle", bool(on))

    # -- subscription -------------------------------------------------------
    def _on_detections(self, payload):
        status, color = mission_image_detection(payload)
        self.ctx.bus.emit("mission_image_status", status)
        if not self.ctx.get("missionImageToggle"):
            return
        if color != self.ctx.get("previousMissionImageColor"):
            self.ctx.set("previousMissionImageColor", color)
            self.flash_led.set_external("missionImageState", color)

    def stop(self):
        pass
