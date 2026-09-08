"""Tab: "April Tag Scanner" (flows.json id 54b45e7229ea3048).

Subscribes /apriltag_detections, maps tag id -> colour, shows the status text,
and (when the dashboard toggle is on) drives the Flash LED New controller via
what were Node-RED link nodes.
"""

ID_TO_COLOR = {1: "red", 2: "blue", 3: "green"}


def get_detections(payload):
    """Port of the "get detections" function node. Returns (status, color)."""
    detections = (payload or {}).get("detections", []) or []
    if len(detections) > 1:
        return "multiple april tags detected", "black"
    if len(detections) == 1:
        color = ID_TO_COLOR.get(detections[0].get("id"))
        return color, color  # status == color, exactly as the JS did
    return "no april tags detected", "black"


class AprilTagScanner:
    name = "April Tag Scanner"

    def __init__(self, ctx, ros, flash_led):
        self.ctx = ctx
        self.ros = ros
        self.flash_led = flash_led
        self.ctx.set("detectionToggle", False)

    def start(self):
        self.ros.subscribe("/apriltag_detections", self._on_detections)

    def set_enabled(self, on):
        """ui_switch "Enable April Tag Scanning" -> change flow.detectionToggle."""
        self.ctx.set("detectionToggle", bool(on))
        self.ctx.bus.emit("apriltag_enabled", bool(on))

    def _on_detections(self, payload):
        status, color = get_detections(payload)
        self.ctx.bus.emit("apriltag_status", status)
        if not self.ctx.get("detectionToggle"):
            return
        # switch "set led color": red/blue/green/black -> Flash <colour>/Off
        if color in ("red", "blue", "green"):
            self.flash_led.flash(color)
        elif color == "black":
            self.flash_led.flash("off")
