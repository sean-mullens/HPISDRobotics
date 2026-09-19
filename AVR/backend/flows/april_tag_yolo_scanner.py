"""Tabs: "April Tag Scanner" (enabled) + "YOLO Demo" (disabled) of AVRNodeBackup.json.

Merged into one module the way the DEXI backup already merges them - both feed
the same LED controller and share the confidence/toggle plumbing.

Subscribes /apriltag_detections and /yolo_detections, turns each into a status
string + colour, and (when the matching toggle is on and the colour changed)
forwards the colour to the Flash LED Controller - the Node-RED `link out` nodes.

2026 "From Runway to Roots": the AprilTag ID -> colour map now covers the full
7-checkpoint Phase 1 route (IDs 0-6) plus Hangar Hustle's IDs 1-3, both taken
from game_config.ROUTE_COLOR_BY_ID (the manual reuses the same 3 tags for both
purposes with the same colours). A RouteProgress tracks ordered checkpoint
advancement for the Phase 1 autonomy bonus (Rule 5.3.6).

Flow variables preserved: yoloThreshold, yoloToggle, aprilTagToggle,
previousYoloColor, previousAprilTagColor.
"""
import threading

from flows.game_config import ROUTE_COLOR_BY_ID, RouteProgress

APRILTAG_ID_TO_COLOR = ROUTE_COLOR_BY_ID
YOLO_VALID = {"truck": "blue", "car": "red", "motorcycle": "green",
              "cat": "blue", "bird": "green", "dog": "red"}
YOLO_RESET_S = 11.0


def apriltag_detections(payload):
    """Port of the AprilTag "get detections" function node -> (status, color)."""
    detections = (payload or {}).get("detections", []) or []
    if len(detections) > 1:
        return "multiple april tags detected", "black"
    if len(detections) == 1:
        color = APRILTAG_ID_TO_COLOR.get(detections[0].get("id"), "black")
        return color, color
    return "no april tags detected", "black"


def yolo_detections(payload, threshold):
    """Port of the YOLO "get detections" function node -> (status, color)."""
    detections = (payload or {}).get("detections", []) or []
    best_class, best_conf = "", 0.0
    for det in detections:
        conf = det.get("confidence", 0.0)
        if conf > best_conf and det.get("class_name") in YOLO_VALID:
            best_class, best_conf = det["class_name"], conf
    if best_class == "":
        return "No valid objects detected", "black"
    if best_conf < threshold:
        return (f"Not confident enough to activate: {best_class} "
                f"({round(best_conf * 100)}% Confident)"), "black"
    return (f"Detected: {best_class} ({round(best_conf * 100)}% Confident)",
            YOLO_VALID[best_class])


class AprilTagYoloScanner:
    name = "April Tag/YOLO Scanner"
    ENABLED = True

    def __init__(self, ctx, ros, flash_led):
        self.ctx = ctx
        self.ros = ros
        self.flash_led = flash_led
        ctx.set("yoloThreshold", 0.3)
        ctx.set("yoloToggle", False)
        ctx.set("aprilTagToggle", False)
        ctx.set("previousYoloColor", "black")
        ctx.set("previousAprilTagColor", "black")
        self._yolo_reset = None
        self.route = RouteProgress()
        self.reset_route()

    # -- Phase 1 route (dashboard: "Reset Route" / "Mark Manual") --------
    def reset_route(self, autonomous=True):
        self.route.reset(autonomous=autonomous)
        self.ctx.bus.emit("route_next_id", self.route.next_id)
        self.ctx.bus.emit("route_bonus_eligible", self.route.autonomous)

    def mark_route_manual(self):
        """Any manual stick input kills full-route bonus eligibility for this
        attempt, but checkpoint scoring for the rest of the route continues."""
        self.route.mark_manual()
        self.ctx.bus.emit("route_bonus_eligible", False)

    def start(self):
        self.ros.subscribe("/apriltag_detections", self._on_apriltag,
                           message_type="apriltag_msgs/msg/AprilTagDetectionArray")
        self.ros.subscribe("/yolo_detections", self._on_yolo,
                           message_type="apriltag_msgs/msg/AprilTagDetectionArray")

    # -- dashboard entry points -----------------------------------------
    def set_apriltag_enabled(self, on):
        self.ctx.set("aprilTagToggle", bool(on))

    def set_yolo_enabled(self, on):
        self.ctx.set("yoloToggle", bool(on))

    def set_threshold(self, percent):
        """ui_slider "Confidence Threshold" -> "set threshold" function node."""
        self.ctx.set("yoloThreshold", float(percent) / 100.0)
        self.ctx.bus.emit("yolo_threshold", int(percent))

    # -- subscriptions ---------------------------------------------------
    def _on_apriltag(self, payload):
        status, color = apriltag_detections(payload)
        self.ctx.bus.emit("apriltag_status", status)
        detections = (payload or {}).get("detections", []) or []
        if len(detections) == 1 and self.route.advance(detections[0].get("id")):
            self.ctx.bus.emit("route_next_id", self.route.next_id)
            if self.route.done:
                self.ctx.bus.emit("route_bonus_eligible", self.route.autonomous)
        if not self.ctx.get("aprilTagToggle"):
            return
        if color != self.ctx.get("previousAprilTagColor"):   # "avoid repeat messages"
            self.ctx.set("previousAprilTagColor", color)
            self.flash_led.set_external("aprilTagState", color)

    def _on_yolo(self, payload):
        status, color = yolo_detections(payload, self.ctx.get("yoloThreshold", 0.3))
        self.ctx.bus.emit("yolo_status", status)
        if not self.ctx.get("yoloToggle"):
            return
        self._arm_yolo_reset()
        if color != self.ctx.get("previousYoloColor"):
            self.ctx.set("previousYoloColor", color)
            self.flash_led.set_external("yoloState", color)

    def _arm_yolo_reset(self):
        """delay(11s) -> "Reset to black" change node."""
        if self._yolo_reset is not None:
            self._yolo_reset.cancel()

        def reset():
            self.ctx.bus.emit("yolo_status", "No valid objects detected")
            if self.ctx.get("previousYoloColor") != "black":
                self.ctx.set("previousYoloColor", "black")
                self.flash_led.set_external("yoloState", "black")

        self._yolo_reset = threading.Timer(YOLO_RESET_S, reset)
        self._yolo_reset.daemon = True
        self._yolo_reset.start()

    def stop(self):
        if self._yolo_reset is not None:
            self._yolo_reset.cancel()
