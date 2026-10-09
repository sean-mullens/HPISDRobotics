"""Tab: "PX4 Arm, Takeoff, and Land" (AVRNodeBackup.json, disabled).

Tracks global position (lat/lon/alt) and offers arm / takeoff / land / disarm.
Takeoff issues MAV_CMD_NAV_TAKEOFF to the current lat/lon at alt + 3 m (the
backup's "takeoff" function node). Gated off by ENABLED.

Flow variables preserved: drone_latitude, drone_longitude, drone_altitude.
"""
from dexi import CMD_NAV_TAKEOFF


class PX4ArmTakeoffLand:
    name = "PX4 Arm, Takeoff, and Land"
    ENABLED = False

    def __init__(self, ctx, dexi, ros):
        self.ctx = ctx
        self.dexi = dexi
        self.ros = ros

    def start(self):
        self.ros.subscribe("/fmu/out/vehicle_global_position", self._on_pos,
                           throttle_rate=1000)

    def _on_pos(self, payload):
        payload = payload or {}
        self.ctx.set("drone_latitude", payload.get("lat"))
        self.ctx.set("drone_longitude", payload.get("lon"))
        alt = payload.get("alt")
        self.ctx.set("drone_altitude", alt)
        self.ctx.bus.emit("atl_latitude", payload.get("lat"))
        self.ctx.bus.emit("atl_longitude", payload.get("lon"))
        if alt is not None:
            self.ctx.bus.emit("atl_altitude", round(alt * 100) / 100)

    # -- entry points (arm / takeoff / land / disarm nodes) --------------
    def _require_flight(self):
        raise PermissionError("AVR flight disabled: fresh telemetry and flight supervision are unavailable")

    def arm(self):
        self._require_flight()

    def takeoff(self):
        self._require_flight()
        alt = self.ctx.get("drone_altitude")
        self.dexi.vehicle_command(
            CMD_NAV_TAKEOFF, param1=-1, param2=0, param3=0, param4=0,
            param5=self.ctx.get("drone_latitude"),
            param6=self.ctx.get("drone_longitude"),
            param7=(alt + 3) if alt is not None else None,
        )

    def land(self):
        self.dexi.land()

    def disarm(self):
        self._require_flight()  # no trustworthy landed evidence; never guess
