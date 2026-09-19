"""Tab: "Telemetry UI" (backup id 0cab67f0eec0dc78, enabled).

Live camera feed to the dashboard plus battery voltage / flight-time-remaining
readouts and a freeze-frame capture. The rudimentary colour-grid map is a
static dashboard widget.
"""
import json
import math


def convert_to_timestamp(payload):
    """Port of the "Convert to timestamp" function node."""
    raw = float(payload["time_remaining_s"])
    hours = math.floor(raw / 3600)
    raw %= 3600
    minutes = math.floor(raw / 60)
    raw %= 60
    seconds = round(raw)
    return f"{hours} hrs, {minutes} min, {seconds} sec"


def round_voltage(payload):
    """Port of the "round voltage" function node."""
    return round(float(payload["voltage_v"]) * 100) / 100


class TelemetryUI:
    name = "Telemetry UI"
    ENABLED = True

    def __init__(self, ctx, ros, frame_sink=None):
        self.ctx = ctx
        self.ros = ros
        # one subscription, two consumers: the dashboard <img> and the
        # detector. Subscribing twice would double the camera bandwidth.
        self.frame_sink = frame_sink
        ctx.set("awaitingFreezeFrame", False)

    def start(self):
        self.ros.subscribe("/cam0/image_raw/compressed", self._on_frame)
        self.ros.subscribe("/fmu/out/battery_status", self._on_battery,
                           message_type="std_msgs/msg/String", throttle_rate=1000)

    # -- dashboard entry point ----------------------------------------
    def capture(self):
        """ui_button "Capture photo" -> change flow.awaitingFreezeFrame = true."""
        self.ctx.set("awaitingFreezeFrame", True)

    # -- subscriptions ---------------------------------------------------
    def _on_frame(self, payload):
        data = (payload or {}).get("data")
        if not data:
            return
        uri = f"data:image/jpeg;base64,{data}"
        # the detector republishes the frame it actually analysed, so that the
        # overlay boxes line up; only publish here when it is not running.
        if self.frame_sink is None or not self.frame_sink(data):
            self.ctx.bus.emit("camera_frame", uri)
        if self.ctx.get("awaitingFreezeFrame"):
            self.ctx.set("awaitingFreezeFrame", False)
            self.ctx.bus.emit("camera_freeze", uri)

    def _on_battery(self, payload):
        body = payload.get("data", payload)
        if isinstance(body, str):
            try:
                body = json.loads(body)
            except ValueError:
                return
        if "voltage_v" in body:
            self.ctx.bus.emit("battery_voltage", round_voltage(body))
        if "time_remaining_s" in body:
            self.ctx.bus.emit("battery_flight_time", convert_to_timestamp(body))
