"""Tab: "PX4 Telemetry" (backup id d94edfc7200152be, disabled).

Four PX4 subscriptions throttled to 1 msg/s (the backup's `delay` nodes) feeding
position / battery / flight-mode readouts. Gated off by ENABLED to match its
disabled state.
"""


class PX4Telemetry:
    name = "PX4 Telemetry"
    ENABLED = False

    def __init__(self, ctx, ros):
        self.ctx = ctx
        self.ros = ros

    def start(self):
        self.ros.subscribe("/fmu/out/vehicle_odometry", self._on_odom, throttle_rate=1000)
        self.ros.subscribe("/fmu/out/sensor_combined", lambda m: None, throttle_rate=1000)
        self.ros.subscribe("/fmu/out/battery_status", self._on_battery, throttle_rate=1000)
        self.ros.subscribe("/fmu/out/vehicle_status", self._on_status, throttle_rate=1000)

    def _on_odom(self, payload):
        pos = (payload or {}).get("position") or [None, None, None]
        self.ctx.bus.emit("px4tel_x", pos[0])
        self.ctx.bus.emit("px4tel_y", pos[1])
        self.ctx.bus.emit("px4tel_z", pos[2])

    def _on_battery(self, payload):
        self.ctx.bus.emit("px4tel_battery", (payload or {}).get("remaining"))

    def _on_status(self, payload):
        self.ctx.bus.emit("px4tel_mode", (payload or {}).get("nav_state"))
