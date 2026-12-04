"""2026 AprilTag scanner.

Turns AprilTag detections into a status string + colour and, when enabled,
forwards a changed colour to the Flash LED Controller.

2026 "From Runway to Roots": the AprilTag ID -> colour map now covers the full
7-checkpoint Phase 1 route (IDs 0-6) plus Hangar Hustle's IDs 1-3, both taken
from game_config.ROUTE_COLOR_BY_ID (the manual reuses the same 3 tags for both
purposes with the same colours). A RouteProgress tracks ordered checkpoint
advancement for the Phase 1 autonomy bonus (Rule 5.3.6).

Flow variables: aprilTagToggle, previousAprilTagColor.
"""
from flows.game_config import ROUTE_COLOR_BY_ID, RouteProgress

APRILTAG_ID_TO_COLOR = ROUTE_COLOR_BY_ID


def apriltag_detections(payload):
    """Port of the AprilTag "get detections" function node -> (status, color)."""
    detections = (payload or {}).get("detections", []) or []
    if len(detections) > 1:
        return "multiple april tags detected", "black"
    if len(detections) == 1:
        color = APRILTAG_ID_TO_COLOR.get(detections[0].get("id"), "black")
        return color, color
    return "no april tags detected", "black"


def from_native(payload):
    """the Pi's C node (apriltag_msgs AprilTagDetectionArray) -> the python detector's shape.
    no w/h: it runs on the full /cam0 image, so the controller fills them from camera_info"""
    payload = payload or {}
    dets = [{"id": d.get("id"), "corners": [[c.get("x"), c.get("y")] for c in d.get("corners") or []],
             "center": [(d.get("centre") or {}).get("x"), (d.get("centre") or {}).get("y")],
             "confidence": min(1.0, (d.get("decision_margin") or 0) / 100)}   # margin ~0-200ish, not a probability
            for d in payload.get("detections") or [] if isinstance(d, dict) and not d.get("hamming")]   # bit-fixed reads = misreads
    return {**payload, "detections": dets, "_navigation_source": "native"}


class AprilTagScanner:
    name = "April Tag Scanner"
    ENABLED = True

    def __init__(self, ctx, ros, flash_led):
        self.ctx = ctx
        self.ros = ros
        self.flash_led = flash_led
        ctx.set("aprilTagToggle", True)
        ctx.set("previousAprilTagColor", "black")
        self.route = RouteProgress()
        self.tag_sink = None        # autonomous route's on_tags, wired in main.build
        self.navigation_owns_progress = False
        self.reset_route()

    # -- Phase 1 route (dashboard: "Reset Route" / "Mark Manual") --------
    def reset_route(self, autonomous=True):
        self.route.reset(autonomous=autonomous)
        self.ctx.bus.emit("route_next_id", self.route.next_id)
        self.ctx.bus.emit("route_bonus_eligible", self.route.autonomous)

    def start(self):
        self.set_apriltag_enabled(self.ctx.get("aprilTagToggle"))
        self.ros.subscribe("/apriltag_detections", lambda p: self.on_apriltag(from_native(p)),
                           message_type="apriltag_msgs/msg/AprilTagDetectionArray")

    # -- dashboard entry points -----------------------------------------
    def set_apriltag_enabled(self, on):
        enabled = bool(on)
        self.ctx.set("aprilTagToggle", enabled)
        self.ctx.bus.emit("scan_apriltag_state", enabled)
        if enabled:
            return
        previous = self.ctx.get("previousAprilTagColor")
        self.ctx.set("previousAprilTagColor", "black")
        if previous != "black":
            self.flash_led.set_external("aprilTagState", "black")
        self.ctx.bus.emit("apriltag_status", "off")

    # -- subscriptions ---------------------------------------------------
    def on_apriltag(self, payload):
        if not self.ctx.get("aprilTagToggle"):
            return
        if self.tag_sink is not None:
            self.tag_sink(payload)
        status, color = apriltag_detections(payload)
        self.ctx.bus.emit("apriltag_status", status)
        detections = (payload or {}).get("detections", []) or []
        previous = self.ctx.get("previousAprilTagColor")
        if len(detections) > 1 and previous in {APRILTAG_ID_TO_COLOR.get(d.get("id")) for d in detections}:
            color = previous            # higher up two tags share the frame - keep signalling the one we had
        if not self.navigation_owns_progress and len(detections) == 1 and self.route.advance(detections[0].get("id")):
            self.ctx.bus.emit("route_next_id", self.route.next_id)
            if self.route.done:
                self.ctx.bus.emit("route_bonus_eligible", self.route.autonomous)
        if color != self.ctx.get("previousAprilTagColor"):   # "avoid repeat messages"
            self.ctx.set("previousAprilTagColor", color)
            self.flash_led.set_external("aprilTagState", color)
