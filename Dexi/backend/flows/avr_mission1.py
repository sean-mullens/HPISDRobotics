"""Tab: "AVR 2024 Mission 1" (backup id 6fe657fb81fc95dd, disabled).

Break-beam sensor on /dexi/gpio_input_22 arms the mission (white LED). While
armed, the first AprilTag seen on /detections sets the LED ring colour by tag id
(1=red, 2=blue, 3=yellow) and the mission resets 10 s later. Gated off by ENABLED.

Flow variables preserved: beam_detected, april_tag_detected.
"""
import threading

ID_TO_COLOR = {1: "red", 2: "blue", 3: "yellow"}


class AvrMission1:
    name = "AVR 2024 Mission 1"
    ENABLED = False

    def __init__(self, ctx, dexi, ros):
        self.ctx = ctx
        self.dexi = dexi
        self.ros = ros
        ctx.set("beam_detected", False)
        ctx.set("april_tag_detected", False)
        self._reset_timer = None

    def start(self):
        self.ros.subscribe("/dexi/gpio_input_22", self._on_beam,
                           message_type="std_msgs/msg/Bool")
        self.ros.subscribe("/detections", self._on_detections,
                           message_type="apriltag_msgs/msg/AprilTagDetectionArray",
                           throttle_rate=1000)

    def _on_beam(self, payload):
        broken = bool((payload or {}).get("data"))
        self.ctx.bus.emit("avr_beam", "white" if broken else "-")
        if broken and not self.ctx.get("beam_detected") \
                and not self.ctx.get("april_tag_detected"):
            self.ctx.set("beam_detected", True)
            self.dexi.led_color("white")

    def _on_detections(self, payload):
        if not self.ctx.get("beam_detected"):
            return
        detections = (payload or {}).get("detections") or []
        if not detections:
            self.ctx.bus.emit("avr_tag_id", "None")
            return
        tag_id = detections[0].get("id")
        self.ctx.set("april_tag_detected", True)
        self.ctx.bus.emit("avr_tag_id", tag_id)
        color = ID_TO_COLOR.get(tag_id)
        if color:
            self.dexi.led_color(color)
        self._arm_reset()

    def _arm_reset(self):
        """delay(10s) -> "reset flow vars" + "Black LED (off)"."""
        if self._reset_timer is not None:
            self._reset_timer.cancel()

        def reset():
            self.ctx.set("beam_detected", False)
            self.ctx.set("april_tag_detected", False)
            self.dexi.led_color("black")
            self.ctx.bus.emit("avr_beam", "-")
            self.ctx.bus.emit("avr_tag_id", "None")

        self._reset_timer = threading.Timer(10.0, reset)
        self._reset_timer.daemon = True
        self._reset_timer.start()

    def stop(self):
        if self._reset_timer is not None:
            self._reset_timer.cancel()
