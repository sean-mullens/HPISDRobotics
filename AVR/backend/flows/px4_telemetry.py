"""Tab: "PX4 Telemetry" (backup id d94edfc7200152be, disabled).

PX4 battery percentage, throttled to 1 msg/s (the backup's `delay` nodes).
Position and flight mode come from PX4 Raw Offboard's subscriptions. Gated
off by ENABLED to match its disabled state.
"""


class PX4Telemetry:
    name = "PX4 Telemetry"
    ENABLED = False

    def __init__(self, ctx, ros):
        self.ctx = ctx
        self.ros = ros

    def start(self):
        self.ros.subscribe("/fmu/out/battery_status", self._on_battery, throttle_rate=1000)

    def _on_battery(self, payload):
        self.ctx.bus.emit("px4tel_battery", (payload or {}).get("remaining"))
