"""Tab: "Telemetry UI" (flows.json id 830a2cf8f20b76fc).

Live camera feed to the dashboard. The battery nodes are disabled in flows.json
(`"d": true`); BATTERY keeps that off by default.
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


class TelemetryUI:
    name = "Telemetry UI"
    BATTERY = False  # disabled in flows.json

    def __init__(self, ctx, ros):
        self.ctx = ctx
        self.ros = ros

    def start(self):
        self.ros.subscribe("/cam0/image_raw/compressed", self._on_frame)
        if self.BATTERY:
            self.ros.subscribe("/dexi/battery_state", self._on_battery,
                               message_type="std_msgs/msg/String")

    def _on_frame(self, payload):
        # change node: msg.payload = msg.payload.data  (base64 jpeg)
        data = (payload or {}).get("data")
        if data:
            self.ctx.bus.emit("camera_frame", f"data:image/jpeg;base64,{data}")

    def _on_battery(self, payload):
        body = payload.get("data", payload)
        if isinstance(body, str):
            try:
                body = json.loads(body)
            except ValueError:
                return
        if "voltage_v" in body:
            self.ctx.bus.emit("battery_voltage", body["voltage_v"])
        if "time_remaining_s" in body:
            self.ctx.bus.emit("battery_flight_time", convert_to_timestamp(body))
