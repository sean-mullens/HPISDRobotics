"""New tab: "Mission Image Scanner" (2026 "From Runway to Roots").

The manual's Object Recognition targets (Section 4.1) are the fixed printed
Wheat, Water, Gasoline, Toxic Fluid, and Bridge images. This module consumes
their detections (a `label` + `confidence` per frame, from vision_pipeline.py) and turns them into LED
Signals.

Flow variables: missionImageToggle, previousMissionImageColor.
"""
from flows.game_config import BRIDGE_IMAGE_COLOR, MISSION_IMAGE_COLOR

ACQUIRE_FRAMES = 2
RELEASE_MISSES = 4

LABEL_TO_COLOR = dict(MISSION_IMAGE_COLOR)
LABEL_TO_COLOR.update({f"bridge_{n}": color for n, color in BRIDGE_IMAGE_COLOR.items()})
# "blackout" (inactive Hangar/Barn/Freight Car/row) intentionally maps to no LED.


class MissionImageScanner:
    name = "Mission Image Scanner"
    ENABLED = True

    def __init__(self, ctx, flash_led):
        self.ctx = ctx
        self.flash_led = flash_led
        self._pending_label = None
        self._pending_count = 0
        self._locked = None
        self._misses = 0
        ctx.set("missionImageToggle", False)
        ctx.set("previousMissionImageColor", "black")

    def start(self):
        self.set_enabled(self.ctx.get("missionImageToggle"))

    # -- dashboard entry points -------------------------------------------
    def set_enabled(self, on):
        enabled = bool(on)
        self.ctx.set("missionImageToggle", enabled)
        self.ctx.bus.emit("mission_scan_state", enabled)
        if enabled:
            self.ctx.bus.emit("mission_image_status", "ready - aim at a mission image")
            return
        self._pending_label = None
        self._pending_count = 0
        self._locked = None
        self._misses = 0
        self._set_color("black")
        self.ctx.bus.emit("mission_image_status", "off")

    # -- subscription -------------------------------------------------------
    def on_detections(self, payload):
        if not self.ctx.get("missionImageToggle"):
            return
        detections = (payload or {}).get("detections", []) or []
        best = max(detections, key=lambda d: d.get("confidence", 0.0)) if detections else None
        label = best.get("label") if best else None
        if label not in LABEL_TO_COLOR and label != "blackout":
            label = None

        if label is None:
            self._misses += 1
            # a blurred frame mid-pass is a miss, not evidence against the label
            # being acquired - only a real run of misses forgets it
            if self._misses >= RELEASE_MISSES:
                self._pending_label = None
                self._pending_count = 0
            if self._locked is not None and self._misses < RELEASE_MISSES:
                self.ctx.bus.emit("mission_image_status", f"holding {self._locked}")
                return
            self._locked = None
            self._set_color("black")
            self.ctx.bus.emit("mission_image_status", "no mission image detected")
            return

        self._misses = 0
        if label == self._locked:
            confidence = round(best.get("confidence", 0.0) * 100)
            self.ctx.bus.emit("mission_image_status", f"locked {label} ({confidence}%)")
            return

        if label == self._pending_label:
            self._pending_count += 1
        else:
            self._pending_label = label
            self._pending_count = 1
        if self._pending_count < ACQUIRE_FRAMES:
            self.ctx.bus.emit("mission_image_status",
                              f"acquiring {label} ({self._pending_count}/{ACQUIRE_FRAMES})")
            return

        self._locked = label
        self._pending_label = None
        self._pending_count = 0
        color = LABEL_TO_COLOR.get(label, "black")
        self._set_color(color)
        status = "blackout (inactive location)" if label == "blackout" else f"locked {label}"
        self.ctx.bus.emit("mission_image_status", status)

    def _set_color(self, color):
        if color == self.ctx.get("previousMissionImageColor"):
            return
        self.ctx.set("previousMissionImageColor", color)
        self.flash_led.set_external("missionImageState", color)

    def stop(self):
        pass
