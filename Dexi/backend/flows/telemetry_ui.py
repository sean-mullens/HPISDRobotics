"""Tab: "Telemetry UI" (backup id 0cab67f0eec0dc78, enabled).

Live camera feed to the dashboard plus battery voltage / flight-time-remaining
readouts. The rudimentary colour-grid map is a
static dashboard widget.
"""
import json
import logging
import math
import time

from config import VISION_FPS

log = logging.getLogger("dexi.camera")
CAMERA_STALL_S = 1.0          # gap between camera frames worth a log line. Nov 9 18:06/18:10: 5-9 s gaps on the tower + in the air
                              # while PX4 telemetry stayed fresh - two routes landed "lost at tag 3"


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

    def start(self):
        # rosbridge base64-encodes every JPEG on the Pi; vision only uses VISION_FPS of them.
        # 2026-10-05 16:26: camera + PX4 stalled together mid-carry - drop the extras on the Pi side
        self.ros.subscribe("/cam0/image_raw/compressed", self._on_frame, throttle_rate=int(1000 / VISION_FPS))
        self.ros.subscribe("/fmu/out/battery_status", self._on_battery,
                           message_type="px4_msgs/msg/BatteryStatus", throttle_rate=1000)

    # -- subscriptions ---------------------------------------------------
    def _on_frame(self, payload):
        data = (payload or {}).get("data")
        if not data:
            return
        now, last = time.monotonic(), self.ctx.get("camera_at")
        if last is not None and now - last > CAMERA_STALL_S:     # late = stuck in the Wi-Fi; fresh = the Pi sent nothing
            sampled = payload.get("_sample_time")
            why = f"this one {now - sampled:.2f} s old - Pi side (camera/rosbridge sent nothing)" if sampled else \
                  "this one > 1 s old - Wi-Fi backlog (move the laptop closer/line of sight)"
            log.warning(f"camera stall: {now - last:.1f} s without a frame, {why}")
        self.ctx.set("camera_at", now)
        # vision republishes the exact frame its boxes belong to. When it is
        # unavailable this stays a plain live camera feed.
        if self.frame_sink is None or not self.frame_sink(data, payload.get("_sample_time"),
                                                        payload.get("_received_time"), payload.get("_source_time")):
            self.ctx.bus.emit("camera_frame", f"data:image/jpeg;base64,{data}")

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
